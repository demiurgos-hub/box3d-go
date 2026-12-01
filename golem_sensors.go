// Golem additions to Box3D-Go. SPDX-License-Identifier: MIT
package box3d

import (
	"cmp"
	"errors"
	"slices"
	"sort"
)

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
	// Visitor changes are not recorded while no sensor is listed, so a sensor joining the list is evaluated.
	s.stale = true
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

// The sensor pass is incremental. Upstream queries the broad-phase for every sensor on every pass; here a listed
// sensor keeps its overlaps until something that could change them happened:
//
//   - the sensor itself changed (its transform, geometry, filter, events flag or body state): sensor.stale;
//   - a shape that sensors can report changed inside bounds that overlap the sensor's: world.sensorChanges;
//   - anything this file does not follow changed (a step, a restored snapshot, a custom filter):
//     world.sensorsStale, which makes the next pass evaluate every listed sensor as upstream does.
//
// A sensor reports a shape only while the shape's broad-phase bounds overlap the sensor's bounds and their filters
// accept each other. Every change of a reportable shape is recorded with those bounds, before and after, and its
// filter, so a sensor that is not stale and that no record of the pass meets would rebuild exactly the overlaps it
// already holds. Events and their order are those of the full pass.

const (
	// sensorChangeFilters is how many distinct shape filters a pass records changes for. One more makes the
	// pass evaluate every sensor.
	sensorChangeFilters = 8
	// sensorChangeFloor is the least number of changed bounds a filter keeps before it falls back to their union.
	sensorChangeFloor = 256
	// sensorChangeScan is how many changed bounds one sensor compares before it is evaluated without an answer:
	// comparing many more would cost what the evaluation of a small sensor does.
	sensorChangeScan = 64
)

// sensorChangeGroup holds the changes of one pass to shapes that share a filter.
type sensorChangeGroup struct {
	filter Filter
	// bounds is the union of every changed bounds, including those dropped on overflow.
	bounds AABB
	// boxes are the changed bounds, sorted by keys once the pass begins.
	boxes []AABB
	// keys are the lower bounds of boxes along axis, and reach is the widest of boxes along it.
	keys  []float32
	axis  int
	reach float32
	// overflow means boxes is incomplete and bounds alone decides.
	overflow bool
}

// sensorChanges is what changed since the last sensor pass among the shapes sensors can report.
type sensorChanges struct {
	groups [sensorChangeFilters]sensorChangeGroup
	count  int
}

// recordSensorChange records that a shape with the filter changed while it held the broad-phase bounds.
func recordSensorChange(world *world, bounds AABB, filter Filter) {
	// Nothing reads the record of a pass that evaluates every sensor, and a sensor that joins the list is stale.
	if world.sensorsStale || len(world.listedSensors) == 0 {
		return
	}
	changes := &world.sensorChanges
	var group *sensorChangeGroup
	for i := 0; i < changes.count; i++ {
		if changes.groups[i].filter == filter {
			group = &changes.groups[i]
			break
		}
	}
	if group == nil {
		if changes.count == sensorChangeFilters {
			world.sensorsStale = true
			return
		}
		group = &changes.groups[changes.count]
		changes.count++
		group.filter, group.bounds, group.overflow = filter, bounds, false
		group.boxes = group.boxes[:0]
	} else {
		group.bounds = group.bounds.Union(bounds)
	}
	if group.overflow {
		return
	}
	// Sorting far more bounds than the pass has sensors would cost more than evaluating them.
	if len(group.boxes) >= max(sensorChangeFloor, 4*len(world.listedSensors)) {
		group.overflow = true
		return
	}
	group.boxes = append(group.boxes, bounds)
}

// noteVisitorChange records a change to the shape at its broad-phase bounds, if a sensor can report the shape:
// it has a proxy and sensor events. Callers pass the bounds the proxy held before the change and after it.
func noteVisitorChange(world *world, shape *shape, bounds AABB) {
	if shape.proxyKey == NullIndex || shape.flags&uint8(enableSensorEvents) == 0 {
		return
	}
	recordSensorChange(world, bounds, shape.filter)
}

// markSensorStale makes the next sensor pass evaluate the shape's sensor, if it is one.
func markSensorStale(world *world, shape *shape) {
	if shape.sensorIndex != NullIndex {
		world.sensors[shape.sensorIndex].stale = true
	}
}

// clearSensorChanges ends a sensor pass: the overlaps now match the world, so the record starts again.
func clearSensorChanges(world *world) {
	world.sensorChanges.count = 0
	world.sensorsStale = false
}

func axisValue(v Vec3, axis int) float32 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	}
	return v.Z
}

// sortSensorChanges orders each group's bounds along the axis they spread widest on, so that a sensor compares
// only the few that can reach it.
func sortSensorChanges(world *world) {
	changes := &world.sensorChanges
	for i := 0; i < changes.count; i++ {
		group := &changes.groups[i]
		if group.overflow {
			continue
		}
		extent := Sub(group.bounds.UpperBound, group.bounds.LowerBound)
		axis := 0
		if extent.Y > extent.X && extent.Y >= extent.Z {
			axis = 1
		} else if extent.Z > extent.X {
			axis = 2
		}
		group.axis = axis
		switch axis {
		case 0:
			slices.SortFunc(group.boxes, func(a, b AABB) int { return cmp.Compare(a.LowerBound.X, b.LowerBound.X) })
		case 1:
			slices.SortFunc(group.boxes, func(a, b AABB) int { return cmp.Compare(a.LowerBound.Y, b.LowerBound.Y) })
		default:
			slices.SortFunc(group.boxes, func(a, b AABB) int { return cmp.Compare(a.LowerBound.Z, b.LowerBound.Z) })
		}
		group.keys = group.keys[:0]
		group.reach = 0
		for j := range group.boxes {
			lower := axisValue(group.boxes[j].LowerBound, axis)
			group.keys = append(group.keys, lower)
			group.reach = MaxFloat(group.reach, axisValue(group.boxes[j].UpperBound, axis)-lower)
		}
	}
}

// sensorChangedAround reports whether a recorded change could alter the overlaps of the sensor shape: the filters
// accept each other and the bounds overlap, as the broad-phase query and b3SensorQueryCallback require of a
// visitor. It may report a change that alters nothing, never the reverse.
func sensorChangedAround(world *world, sensorShape *shape) bool {
	changes := &world.sensorChanges
	bounds := sensorShape.aabb
	for i := 0; i < changes.count; i++ {
		group := &changes.groups[i]
		if shouldShapesCollide(sensorShape.filter, group.filter) == false || overlapAABBV(bounds, group.bounds) == false {
			continue
		}
		if group.overflow {
			return true
		}
		// Bounds that overlap the sensor along the axis begin no further below it than the widest of them.
		// The slack covers the rounding of that subtraction.
		lower, upper := axisValue(bounds.LowerBound, group.axis), axisValue(bounds.UpperBound, group.axis)
		first := lower - group.reach
		first -= 1e-5 * (AbsFloat(first) + group.reach + 1)
		keys := group.keys
		start := sort.Search(len(keys), func(k int) bool { return keys[k] >= first })
		for k, scanned := start, 0; k < len(keys) && keys[k] <= upper; k, scanned = k+1, scanned+1 {
			if scanned == sensorChangeScan || overlapAABBV(bounds, group.boxes[k]) {
				return true
			}
		}
	}
	return false
}

// gatherDueSensors fills world.dueSensors with the listed sensors the pass evaluates. A listed sensor that stays
// out keeps its overlaps and raises no event, exactly as its evaluation would have found.
func gatherDueSensors(world *world) {
	due := world.dueSensors[:0]
	// A custom filter may answer differently from one pass to the next.
	if world.sensorsStale || world.fullSensorPass || world.customFilterFcn != nil {
		due = append(due, world.listedSensors...)
		world.dueSensors = due
		return
	}
	sortSensorChanges(world)
	for _, sensorIndex := range world.listedSensors {
		s := &world.sensors[sensorIndex]
		if s.stale || len(s.hits) != 0 || sensorChangedAround(world, &world.shapes[s.shapeId]) {
			due = append(due, sensorIndex)
			continue
		}
		// An evaluation that changes nothing leaves the previous overlaps equal to the current ones. A skipped
		// sensor holds the same, so its state is that of the full pass, snapshot bytes included.
		if s.settled == false {
			s.overlaps1 = append(s.overlaps1[:0], s.overlaps2...)
			s.settled = true
		}
	}
	world.dueSensors = due
}
