package box3d

import (
	"fmt"
	"testing"
)

func TestGolemUpdateSensorsEvaluatesWithoutStepping(t *testing.T) {
	for _, workers := range []uint32{1, 4} {
		t.Run(fmt.Sprint(workers), func(t *testing.T) {
			d := DefaultWorldDef()
			d.WorkerCount, d.Gravity = workers, Vec3Zero
			w := CreateWorld(&d)
			t.Cleanup(w.Destroy)

			// Above sensorParallelThreshold, so four workers share the pass.
			const count = 160
			sd := DefaultShapeDef()
			sd.IsSensor, sd.EnableSensorEvents = true, true
			vd := DefaultShapeDef()
			vd.EnableSensorEvents = true
			sensors, visitors := make([]ShapeID, count), make([]BodyID, count)
			for i := range count {
				x := float32(i) * 10
				sensors[i] = motionStepBody(w, KinematicBody, Pos{X: x}, Vec3Zero).CreateSphereShape(&sd, &Sphere{Radius: 2})
				visitors[i] = motionStepBody(w, KinematicBody, Pos{X: x, Z: 5}, Vec3Zero)
				visitors[i].CreateCapsuleShape(&vd, &Capsule{Center2: Vec3{Y: 1}, Radius: .5})
			}
			// A moving dynamic body shows that no time passes.
			drifter := motionStepBody(w, DynamicBody, Pos{Y: 100}, Vec3{X: 3})
			drifter.CreateSphereShape(&vd, &Sphere{Radius: .5})

			update := func(begin, end int32) SensorEvents {
				t.Helper()
				events, err := w.UpdateSensors()
				if err != nil {
					t.Fatal(err)
				}
				if events.BeginCount != begin || events.EndCount != end {
					t.Fatalf("events = %d begin, %d end; want %d, %d", events.BeginCount, events.EndCount, begin, end)
				}
				return events
			}
			update(0, 0)
			for i, visitor := range visitors {
				if i%2 == 0 {
					visitor.SetTransform(Pos{X: float32(i) * 10, Z: 1}, QuatIdentity)
				}
			}
			events := update(count/2, 0)
			for i, event := range events.BeginEvents {
				if event.SensorShapeId != sensors[2*i] {
					t.Fatalf("begin %d names sensor %v, want %v", i, event.SensorShapeId, sensors[2*i])
				}
			}
			update(0, 0)
			// A destroyed visitor and a visitor moved away both end; the rest persist.
			visitors[0].Destroy()
			visitors[2].SetTransform(Pos{X: 20, Z: 5}, QuatIdentity)
			events = update(0, 2)
			if events.EndEvents[0].SensorShapeId != sensors[0] || events.EndEvents[1].SensorShapeId != sensors[2] {
				t.Fatalf("end events name the wrong sensors: %+v", events.EndEvents)
			}
			if position := drifter.GetPosition(); position != (Pos{Y: 100}) {
				t.Fatalf("sensor update advanced the world: %v", position)
			}
			// A following step continues from the same overlap state.
			w.Step(1./60, 1)
			if stepped := w.GetSensorEvents(); stepped.BeginCount != 0 || stepped.EndCount != 0 {
				t.Fatalf("step repeated evaluated overlaps: %+v", stepped)
			}
		})
	}
}

// golemOverlapCount returns how many shapes overlap the box.
func golemOverlapCount(w WorldID, half float32) int {
	count := 0
	filter := DefaultQueryFilter()
	filter.MaskBits, filter.IgnoreShapeMask = ^uint64(0), true
	w.OverlapAABB(AABB{LowerBound: Vec3{-half, -half, -half}, UpperBound: Vec3{half, half, half}}, filter,
		func(ShapeID, any) bool { count++; return true }, nil)
	return count
}

func TestGolemUnlistedSensorSensesWithoutBeingFound(t *testing.T) {
	w := motionStepWorld(t)
	listed := DefaultShapeDef()
	listed.IsSensor, listed.EnableSensorEvents = true, true
	unlisted := listed
	unlisted.Unlisted = true
	visitorDef := DefaultShapeDef()
	visitorDef.EnableSensorEvents = true

	owner := motionStepBody(w, KinematicBody, Pos{}, Vec3Zero)
	sensor := owner.CreateSphereShape(&unlisted, &Sphere{Radius: 5})
	// A listed sensor of another body reports ordinary sensor shapes inside it, and is one itself.
	watcher := motionStepBody(w, KinematicBody, Pos{}, Vec3Zero).CreateSphereShape(&listed, &Sphere{Radius: 6})
	visitor := motionStepBody(w, KinematicBody, Pos{X: 3}, Vec3Zero)
	visitorShape := visitor.CreateCapsuleShape(&visitorDef, &Capsule{Center2: Vec3{Y: 1}, Radius: .5})

	if found := golemOverlapCount(w, 20); found != 2 {
		t.Fatalf("queries found %d shapes, want the watcher and the visitor only", found)
	}
	// seen applies one evaluation's events to the unlisted sensor's visitors and fails if another
	// sensor reported the unlisted one.
	inside := map[ShapeID]bool{}
	seen := func(step bool, want ...ShapeID) {
		t.Helper()
		var events SensorEvents
		if step {
			w.Step(1./60, 1)
			events = w.GetSensorEvents()
		} else {
			var err error
			if events, err = w.UpdateSensors(); err != nil {
				t.Fatal(err)
			}
		}
		for _, event := range events.EndEvents {
			if event.SensorShapeId == sensor {
				delete(inside, event.VisitorShapeId)
			}
		}
		for _, event := range events.BeginEvents {
			if event.VisitorShapeId == sensor {
				t.Fatalf("sensor %v reported the unlisted sensor", event.SensorShapeId)
			}
			if event.SensorShapeId == sensor {
				inside[event.VisitorShapeId] = true
			}
		}
		if len(inside) != len(want) {
			t.Fatalf("unlisted sensor holds %v, want %v", inside, want)
		}
		for _, id := range want {
			if !inside[id] {
				t.Fatalf("unlisted sensor holds %v, want %v", inside, want)
			}
		}
	}
	seen(false, watcher, visitorShape)
	// The sensor follows its body through teleports, stepping, type changes and re-enabling.
	owner.SetTransform(Pos{X: 40}, QuatIdentity)
	seen(false)
	owner.SetTransform(Pos{X: 6}, QuatIdentity)
	seen(false, watcher, visitorShape)
	owner.SetLinearVelocity(Vec3{X: 600})
	seen(true)
	owner.SetLinearVelocity(Vec3Zero)
	owner.SetTransform(Pos{X: 6}, QuatIdentity)
	seen(true, watcher, visitorShape)
	owner.SetType(DynamicBody)
	owner.SetType(KinematicBody)
	seen(true, watcher, visitorShape)
	owner.Disable()
	seen(true)
	owner.Enable()
	seen(true, watcher, visitorShape)
	// Shrunk in place, the sensor keeps only the watcher it still touches.
	sensor.SetSphere(&Sphere{Radius: 1})
	seen(false, watcher)
	if found := golemOverlapCount(w, 20); found != 2 {
		t.Fatalf("queries found %d shapes after the sensor changed, want 2", found)
	}
}

func TestGolemSensorSkipsTreesWithoutMatchingCategories(t *testing.T) {
	w := motionStepWorld(t)
	sd := DefaultShapeDef()
	sd.IsSensor, sd.EnableSensorEvents = true, true
	sd.Filter = Filter{CategoryBits: 2, MaskBits: 4}
	motionStepBody(w, KinematicBody, Pos{}, Vec3Zero).CreateSphereShape(&sd, &Sphere{Radius: 5})
	visitor := DefaultShapeDef()
	visitor.EnableSensorEvents = true
	visitor.Filter = Filter{CategoryBits: 8, MaskBits: 2}
	motionStepBody(w, StaticBody, Pos{X: 1}, Vec3Zero).CreateSphereShape(&visitor, &Sphere{Radius: .5})
	if events, _ := w.UpdateSensors(); events.BeginCount != 0 {
		t.Fatal("a sensor reported a category outside its mask")
	}
	// The first shape of a matching category makes its tree searched again.
	visitor.Filter.CategoryBits = 4
	motionStepBody(w, StaticBody, Pos{X: 2}, Vec3Zero).CreateSphereShape(&visitor, &Sphere{Radius: .5})
	if events, _ := w.UpdateSensors(); events.BeginCount != 1 {
		t.Fatalf("a newly matching static shape was missed: %+v", events)
	}
}

func TestGolemSphereSensorBoundsAgreeWithAnalyticOverlap(t *testing.T) {
	w := motionStepWorld(t)
	sd := DefaultShapeDef()
	sd.IsSensor, sd.EnableSensorEvents = true, true
	sensorId := motionStepBody(w, KinematicBody, Pos{}, Vec3Zero).CreateSphereShape(&sd, &Sphere{Center: Vec3{X: .5}, Radius: 4})
	vd := DefaultShapeDef()
	half, offset := Vec3{.75, .75, .9}, Vec3{Y: .75, Z: -.1}
	box := MakeOffsetBoxHull(half.X, half.Y, half.Z, offset)
	capsule := Capsule{Center1: Vec3{Y: .5}, Center2: Vec3{Y: 1.5}, Radius: .5}
	ball := Sphere{Center: Vec3{Y: 1}, Radius: .5}
	body := motionStepBody(w, KinematicBody, Pos{}, Vec3Zero)
	visitors := []ShapeID{body.CreateSphereShape(&vd, &ball), body.CreateCapsuleShape(&vd, &capsule), body.CreateHullShape(&vd, &box.Base)}
	world := getWorld(int(w.Index1) - 1)
	sensor := getShape(world, sensorId)
	// separation is the exact gap between the sensor sphere and the visitor, from closed forms.
	separation := func(visitor *shape, transform Transform) float32 {
		local := InvTransformPoint(transform, sensor.sphere.Center)
		switch visitor.typ {
		case SphereShape:
			return Distance(local, ball.Center) - ball.Radius - sensor.sphere.Radius
		case CapsuleShape:
			onAxis := Vec3{Y: ClampFloat(local.Y, capsule.Center1.Y, capsule.Center2.Y)}
			return Distance(local, onAxis) - capsule.Radius - sensor.sphere.Radius
		}
		inBox := Clamp(local, Sub(offset, half), Add(offset, half))
		return Distance(local, inBox) - sensor.sphere.Radius
	}
	settled, total := 0, 0
	for _, id := range visitors {
		visitor := getShape(world, id)
		// Sweep each visitor through the sensor's surface at several headings.
		for heading := 0; heading < 12; heading++ {
			q := MakeQuatFromAxisAngle(Normalize(Vec3{X: .3, Y: 1, Z: .2}), float32(heading)*.5)
			direction := RotateVector(q, Vec3{X: 1})
			for step := 0; step < 400; step++ {
				transform := Transform{P: Add(Vec3{X: .5}, MulSV(1+float32(step)*.02, direction)), Q: q}
				gap := separation(visitor, transform)
				got, ok := sphereSensorBounds(&sensor.sphere, TransformIdentity, visitor, transform)
				total++
				if !ok {
					continue
				}
				settled++
				if got != (gap < OverlapSlop()) {
					t.Fatalf("visitor %v at %v: bounds say %v with a gap of %v", visitor.typ, transform.P, got, gap)
				}
				if overlapSensor(sensor, TransformIdentity, visitor, transform) != got {
					t.Fatalf("visitor %v at %v: the sensor overlap ignored its bounds", visitor.typ, transform.P)
				}
			}
		}
	}
	if settled < total*3/4 {
		t.Fatalf("bounds settled only %d of %d placements", settled, total)
	}
}

func TestGolemTeleportMarginKeepsMovedBodiesFoundAndSensed(t *testing.T) {
	w := motionStepWorld(t)
	if err := w.SetTeleportMargin(-1); err == nil {
		t.Fatal("a negative teleport margin was accepted")
	}
	if err := w.SetTeleportMargin(.5); err != nil {
		t.Fatal(err)
	}
	sd := DefaultShapeDef()
	sd.IsSensor, sd.EnableSensorEvents, sd.Unlisted = true, true, true
	sensor := motionStepBody(w, KinematicBody, Pos{}, Vec3Zero).CreateSphereShape(&sd, &Sphere{Radius: 3})
	vd := DefaultShapeDef()
	vd.EnableSensorEvents = true
	const count = 40
	visitors := make([]BodyID, count)
	for i := range visitors {
		visitors[i] = motionStepBody(w, KinematicBody, Pos{X: 10, Z: float32(i)}, Vec3Zero)
		visitors[i].CreateSphereShape(&vd, &Sphere{Radius: .25})
	}
	inside := map[ShapeID]bool{}
	// Bodies wander in small steps for longer than a tree rebuild period; each evaluation must
	// match their positions exactly, whether or not a step left the fat bounds.
	for step := range 3 * sensorTreeRebuildPeriod {
		want := 0
		for i, visitor := range visitors {
			x := 4*float32((step+3*i)%20)/19 + .9
			visitor.SetTransform(Pos{X: x, Z: float32(i%3) * .1}, QuatIdentity)
			if Length(Vec3{X: x, Z: float32(i%3) * .1}) < 3.25 {
				want++
			}
		}
		events, err := w.UpdateSensors()
		if err != nil {
			t.Fatal(err)
		}
		for _, event := range events.EndEvents {
			delete(inside, event.VisitorShapeId)
		}
		for _, event := range events.BeginEvents {
			if event.SensorShapeId != sensor {
				t.Fatalf("unexpected sensor %v", event.SensorShapeId)
			}
			inside[event.VisitorShapeId] = true
		}
		if len(inside) != want {
			t.Fatalf("step %d: sensor holds %d visitors, want %d", step, len(inside), want)
		}
		if found := golemOverlapCount(w, 20); found != count {
			t.Fatalf("step %d: queries found %d of %d moved shapes", step, found, count)
		}
	}
}

func TestGolemSensorsWithoutEventsArePassedOver(t *testing.T) {
	for _, workers := range []uint32{1, 4} {
		t.Run(fmt.Sprint(workers), func(t *testing.T) {
			d := DefaultWorldDef()
			d.WorkerCount, d.Gravity = workers, Vec3Zero
			w := CreateWorld(&d)
			t.Cleanup(w.Destroy)

			// Query sensors without events, each overlapping a visitor, above sensorParallelThreshold.
			const count = 200
			quiet := DefaultShapeDef()
			quiet.IsSensor, quiet.EnableSensorEvents = true, false
			vd := DefaultShapeDef()
			vd.EnableSensorEvents = true
			sensors := make([]ShapeID, count)
			for i := range count {
				x := float32(i) * 10
				sensors[i] = motionStepBody(w, KinematicBody, Pos{X: x}, Vec3Zero).CreateSphereShape(&quiet, &Sphere{Radius: 2})
				motionStepBody(w, KinematicBody, Pos{X: x, Z: 1}, Vec3Zero).CreateSphereShape(&vd, &Sphere{Radius: .5})
			}
			update := func(begin, end int32) SensorEvents {
				t.Helper()
				events, err := w.UpdateSensors()
				if err != nil {
					t.Fatal(err)
				}
				if events.BeginCount != begin || events.EndCount != end {
					t.Fatalf("events = %d begin, %d end; want %d, %d", events.BeginCount, events.EndCount, begin, end)
				}
				return events
			}
			update(0, 0)
			update(0, 0)

			// Enabling events reports the overlap, disabling drops it with an end, and the sensor then stays quiet.
			sensors[7].EnableSensorEvents(true)
			if events := update(1, 0); events.BeginEvents[0].SensorShapeId != sensors[7] {
				t.Fatalf("begin names %v, want %v", events.BeginEvents[0].SensorShapeId, sensors[7])
			}
			update(0, 0)
			sensors[7].EnableSensorEvents(false)
			if events := update(0, 1); events.EndEvents[0].SensorShapeId != sensors[7] {
				t.Fatalf("end names %v, want %v", events.EndEvents[0].SensorShapeId, sensors[7])
			}
			update(0, 0)
			if overlaps := sensors[7].GetSensorCapacity(); overlaps != 0 {
				t.Fatalf("a sensor without events keeps %d overlaps", overlaps)
			}
			sensors[7].EnableSensorEvents(true)
			update(1, 0)

			// A step sees the same state as the sensor-only evaluation.
			w.Step(1./60, 1)
			if stepped := w.GetSensorEvents(); stepped.BeginCount != 0 || stepped.EndCount != 0 {
				t.Fatalf("step changed the overlap state: %+v", stepped)
			}
		})
	}
}

// golemCheckListedSensors fails unless world.listedSensors holds exactly the sensors that need evaluation, each
// knowing its position.
func golemCheckListedSensors(t *testing.T, id WorldID) {
	t.Helper()
	w := getWorldFromId(id)
	for i, sensorIndex := range w.listedSensors {
		if got := w.sensors[sensorIndex].listIndex; got != int32(i) {
			t.Fatalf("listed sensor %d at %d records position %d", sensorIndex, i, got)
		}
	}
	listed := 0
	for i := range w.sensors {
		s := &w.sensors[i]
		if s.listIndex != NullIndex {
			listed++
		} else if sensorNeedsEvaluation(s) {
			t.Fatalf("sensor %d needs evaluation but is not listed", i)
		}
	}
	if listed != len(w.listedSensors) {
		t.Fatalf("%d sensors record a position, %d are listed", listed, len(w.listedSensors))
	}
}

func TestGolemListedSensorsSurviveDestruction(t *testing.T) {
	for _, workers := range []uint32{1, 4} {
		t.Run(fmt.Sprint(workers), func(t *testing.T) {
			d := DefaultWorldDef()
			d.WorkerCount, d.Gravity = workers, Vec3Zero
			w := CreateWorld(&d)
			t.Cleanup(w.Destroy)

			// Every third sensor has events; all of them overlap a visitor. 400 sensors leave more than
			// sensorParallelThreshold listed.
			const count = 400
			loud, quiet := DefaultShapeDef(), DefaultShapeDef()
			loud.IsSensor, loud.EnableSensorEvents = true, true
			quiet.IsSensor, quiet.EnableSensorEvents = true, false
			vd := DefaultShapeDef()
			vd.EnableSensorEvents = true
			sensors := make([]ShapeID, count)
			visitors := make([]BodyID, count)
			evented := 0
			for i := range count {
				def := &quiet
				if i%3 == 0 {
					def = &loud
					evented++
				}
				x := float32(i) * 10
				sensors[i] = motionStepBody(w, KinematicBody, Pos{X: x}, Vec3Zero).CreateSphereShape(def, &Sphere{Radius: 2})
				visitors[i] = motionStepBody(w, KinematicBody, Pos{X: x, Z: 1}, Vec3Zero)
				visitors[i].CreateSphereShape(&vd, &Sphere{Radius: .5})
			}
			golemCheckListedSensors(t, w)
			update := func(begin, end int32) {
				t.Helper()
				events, err := w.UpdateSensors()
				if err != nil {
					t.Fatal(err)
				}
				if events.BeginCount != begin || events.EndCount != end {
					t.Fatalf("events = %d begin, %d end; want %d, %d", events.BeginCount, events.EndCount, begin, end)
				}
				golemCheckListedSensors(t, w)
			}
			update(int32(evented), 0)

			// Destroying sensors swaps others into their slots, listed or not; a destroyed evented sensor
			// ends its overlap.
			destroyedEvented := 0
			alive := make([]bool, count)
			for i := range alive {
				alive[i] = true
			}
			for _, i := range []int{count - 1, 0, 1, 2, 199, 200, 201, 333, 3, count - 2} {
				if i%3 == 0 {
					destroyedEvented++
				}
				sensors[i].GetBody().Destroy()
				alive[i] = false
				golemCheckListedSensors(t, w)
			}
			update(0, int32(destroyedEvented))

			// Disabling one sensor's events ends its overlap once; it leaves the list after the next pass.
			disabled := 6
			sensors[disabled].EnableSensorEvents(false)
			update(0, 1)
			update(0, 0)
			if getWorldFromId(w).sensors[sensors[disabled].getSensorIndexForTest()].listIndex != NullIndex {
				t.Fatal("a sensor without events and without overlaps stayed listed")
			}

			// Moving every visitor away ends the remaining evented overlaps.
			remaining := 0
			for i := range count {
				if alive[i] && i%3 == 0 && i != disabled {
					remaining++
				}
				visitors[i].SetTransform(Pos{X: float32(i) * 10, Z: 6}, QuatIdentity)
			}
			update(0, int32(remaining))
		})
	}
}

// getSensorIndexForTest returns the shape's index in world.sensors.
func (shapeId ShapeID) getSensorIndexForTest() int32 {
	return getShape(getWorld(int(shapeId.World0)), shapeId).sensorIndex
}
