// Golem additions to Box3D-Go. SPDX-License-Identifier: MIT
package box3d

import "errors"

// ErrSensorUpdateInvalid reports a world that cannot evaluate sensors on its own.
var ErrSensorUpdateInvalid = errors.New("box3d: invalid sensor update")

// sensorParallelThreshold is the sensor count from which the sensor pass uses the world's workers.
// Below it, waking them takes longer than the evaluation they would share.
const sensorParallelThreshold = 128

// sensorTreeRebuildPeriod is how many sensor updates pass between rebuilds of the kinematic tree.
const sensorTreeRebuildPeriod = 64

// UpdateSensors evaluates every sensor against the current body transforms
// without stepping the world: no time passes, nothing is solved and no contact
// is created. It is the sensor pass of Step on its own, for worlds whose bodies
// the caller places itself with SetTransform.
//
// The returned events are the overlaps that began or ended since the previous
// evaluation, by Step or UpdateSensors, and stay valid until the next one.
// Recorder worlds are rejected because the call is not in that format.
func (id WorldID) UpdateSensors() (SensorEvents, error) {
	w := getUnlockedWorldFromId(id)
	if w == nil || w.recording != nil {
		return SensorEvents{}, ErrSensorUpdateInvalid
	}
	w.locked = true
	arrayClear(&w.sensorBeginEvents)
	w.activeTaskCount = 0
	w.taskCount = 0
	if w.scheduler != nil {
		resetScheduler(w.scheduler)
	}

	// A step rebuilds the stale parts of its moving trees after the pair search. A world that is
	// only ever evaluated here would keep a tree shaped by reinsertion alone, so rebuild it now and
	// then. The pair search reads the moved marks a rebuild clears; every pair involves a dynamic
	// shape, so without one nothing waits for them.
	if bp := &w.broadPhase; bp.trees[DynamicBody].ProxyCount == 0 {
		w.sensorUpdates++
		if w.sensorUpdates%sensorTreeRebuildPeriod == 0 {
			bp.trees[KinematicBody].Rebuild(true)
		}
	}

	overlapSensors(w)

	assert(w.stack.allocation == 0, "world->stack.allocation == 0")
	assert(w.activeTaskCount == 0, "world->activeTaskCount == 0")

	// Swap the end event buffers as Step does, so events queued by shape and
	// body destruction since the last evaluation are reported with this one.
	w.endEventArrayIndex = 1 - w.endEventArrayIndex
	arrayClear(&w.sensorEndEvents[w.endEventArrayIndex])
	arrayClear(&w.contactEndEvents[w.endEventArrayIndex])
	w.locked = false
	return id.GetSensorEvents(), nil
}

// sphereSensorBoundsSlack keeps the bounding-sphere shortcut away from the
// overlap boundary, where only the exact distance query may decide.
const sphereSensorBoundsSlack = 1e-3

// sphereSensorAABB decides a sphere sensor's overlap with a visitor from the
// visitor's world bounds alone: bounds wholly outside the sphere cannot overlap
// it, and bounds wholly inside it hold a shape that does. Like
// sphereSensorBounds it leaves anything near the boundary undecided.
func sphereSensorAABB(center Vec3, radius float32, bounds AABB) (overlap, settled bool) {
	near := Sub(center, Clamp(center, bounds.LowerBound, bounds.UpperBound))
	if outer := radius + OverlapSlop() + sphereSensorBoundsSlack; Dot(near, near) > outer*outer {
		return false, true
	}
	far := Max(Abs(Sub(center, bounds.LowerBound)), Abs(Sub(center, bounds.UpperBound)))
	if inner := radius - sphereSensorBoundsSlack; inner > 0 && Dot(far, far) < inner*inner {
		return true, true
	}
	return false, false
}

// sphereSensorBounds decides a sphere sensor's overlap with a convex visitor
// from the visitor's enclosing and inscribed spheres. The true separation lies
// between the two bounds, so a visitor wholly outside the first or reaching
// inside the second is settled without the distance query; anything nearer the
// boundary than the slack is left to it, which keeps the reported overlaps
// exactly those of OverlapSphere.
func sphereSensorBounds(sensor *Sphere, sensorTransform Transform, visitor *shape, visitorTransform Transform) (overlap, settled bool) {
	var center Vec3
	var outer, inner float32
	switch visitor.typ {
	case SphereShape:
		center, outer, inner = visitor.sphere.Center, visitor.sphere.Radius, visitor.sphere.Radius
	case CapsuleShape:
		capsule := &visitor.capsule
		center = Lerp(capsule.Center1, capsule.Center2, 0.5)
		inner = capsule.Radius
		outer = mulAdd(capsule.Radius, 0.5, Distance(capsule.Center2, capsule.Center1))
	case HullShape:
		hull := visitor.hull
		center, inner = hull.Center, hull.InnerRadius
		reach := Max(Abs(Sub(hull.AABB.UpperBound, center)), Abs(Sub(hull.AABB.LowerBound, center)))
		outer = Length(reach)
	default:
		return false, false
	}
	gap := Distance(TransformPoint(sensorTransform, sensor.Center), TransformPoint(visitorTransform, center)) - sensor.Radius
	slop := OverlapSlop()
	if gap-outer > slop+sphereSensorBoundsSlack {
		return false, true
	}
	if gap-inner < slop-sphereSensorBoundsSlack {
		return true, true
	}
	return false, false
}

// SetTeleportMargin sets the least broad-phase margin of a non-static body's
// shapes after SetTransform moves them out of their fat bounds. The default,
// zero, keeps each shape's own margin, which is sized for solver motion: a body
// its caller places every step then leaves its fat bounds, and is reinserted
// in its tree, almost every step. A margin of a few steps' travel makes that
// rare at the price of slightly larger bounds for queries to reject.
func (id WorldID) SetTeleportMargin(margin float32) error {
	w := getUnlockedWorldFromId(id)
	if w == nil || w.recording != nil || !IsValidFloat(margin) || margin < 0 {
		return ErrSensorUpdateInvalid
	}
	w.teleportMargin = margin
	return nil
}

// sensorNeedsEvaluation reports whether the sensor pass must visit the sensor: it has events, or it still holds
// overlaps or hits whose ends it must report. Every other sensor would only swap two empty overlap arrays.
func sensorNeedsEvaluation(s *sensor) bool {
	return s.eventsEnabled || len(s.overlaps1) != 0 || len(s.overlaps2) != 0 || len(s.hits) != 0
}

// listSensor adds the sensor at sensorIndex to world.listedSensors, the sensors the sensor pass evaluates. Every
// non-solid shape is a sensor, so a world of query-only shapes holds far more sensors than it has with events;
// walking only the listed ones keeps the pass proportional to the sensors that can report anything.
func listSensor(world *world, sensorIndex int32) {
	s := &world.sensors[sensorIndex]
	if s.listIndex != NullIndex {
		return
	}
	s.listIndex = int32(len(world.listedSensors))
	world.listedSensors = append(world.listedSensors, sensorIndex)
}

// unlistSensor removes the sensor at sensorIndex from world.listedSensors, if it is listed.
func unlistSensor(world *world, sensorIndex int32) {
	s := &world.sensors[sensorIndex]
	listIndex := s.listIndex
	if listIndex == NullIndex {
		return
	}
	last := int32(len(world.listedSensors) - 1)
	moved := world.listedSensors[last]
	world.listedSensors[listIndex] = moved
	world.listedSensors = world.listedSensors[:last]
	if listIndex != last {
		world.sensors[moved].listIndex = listIndex
	}
	s.listIndex = NullIndex
}

// movedListedSensor points the list at the sensor that a removal swapped into sensorIndex.
func movedListedSensor(world *world, sensorIndex int32) {
	if listIndex := world.sensors[sensorIndex].listIndex; listIndex != NullIndex {
		world.listedSensors[listIndex] = sensorIndex
	}
}
