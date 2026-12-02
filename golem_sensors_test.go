package box3d

import (
	"bytes"
	"fmt"
	"math/rand/v2"
	"slices"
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

// golemSensorUpdate evaluates the sensors and fails unless the pass reported the given events and queried the
// given number of sensors.
func golemSensorUpdate(t *testing.T, w WorldID, begin, end int32, queries int) SensorEvents {
	t.Helper()
	events, err := w.UpdateSensors()
	if err != nil {
		t.Fatal(err)
	}
	if events.BeginCount != begin || events.EndCount != end {
		t.Fatalf("events = %d begin, %d end; want %d, %d", events.BeginCount, events.EndCount, begin, end)
	}
	if got := getWorldFromId(w).sensorQueries; got != queries {
		t.Fatalf("the pass queried %d sensors, want %d", got, queries)
	}
	return events
}

func TestGolemSensorsRestUntilSomethingChangesAroundThem(t *testing.T) {
	for _, workers := range []uint32{1, 4} {
		t.Run(fmt.Sprint(workers), func(t *testing.T) {
			d := DefaultWorldDef()
			d.WorkerCount, d.Gravity = workers, Vec3Zero
			w := CreateWorld(&d)
			t.Cleanup(w.Destroy)
			if err := w.SetTeleportMargin(1); err != nil {
				t.Fatal(err)
			}

			// Static sensors ten metres apart, each holding one kinematic visitor: above sensorParallelThreshold,
			// so four workers share the first pass.
			const count = 200
			const seen, unseen = uint64(2), uint64(4)
			sd := DefaultShapeDef()
			sd.IsSensor, sd.EnableSensorEvents = true, true
			sd.Filter = Filter{CategoryBits: 1, MaskBits: seen}
			vd := DefaultShapeDef()
			vd.EnableSensorEvents = true
			vd.Filter = Filter{CategoryBits: seen, MaskBits: 1}
			sensors, sensorBodies := make([]ShapeID, count), make([]BodyID, count)
			visitors, visitorBodies := make([]ShapeID, count), make([]BodyID, count)
			at := func(i int, z float32) Pos { return Pos{X: float32(i) * 10, Z: z} }
			for i := range count {
				sensorBodies[i] = motionStepBody(w, StaticBody, at(i, 0), Vec3Zero)
				sensors[i] = sensorBodies[i].CreateSphereShape(&sd, &Sphere{Radius: 2})
				visitorBodies[i] = motionStepBody(w, KinematicBody, at(i, 1), Vec3Zero)
				visitors[i] = visitorBodies[i].CreateSphereShape(&vd, &Sphere{Radius: .5})
			}
			update := func(begin, end int32, queries int) SensorEvents {
				t.Helper()
				return golemSensorUpdate(t, w, begin, end, queries)
			}
			// one is a pass that queries a single sensor, which the event names if there is one, and then the
			// idle pass after it.
			one := func(begin, end int32, sensor int) {
				t.Helper()
				events := update(begin, end, 1)
				named := sensors[sensor]
				if begin == 1 {
					named = events.BeginEvents[0].SensorShapeId
				} else if end == 1 {
					named = events.EndEvents[0].SensorShapeId
				}
				if named != sensors[sensor] {
					t.Fatalf("the event names sensor %v, want %v", named, sensors[sensor])
				}
				update(0, 0, 0)
			}

			update(count, 0, count)
			// Idle sensors and idle visitors cause no queries.
			update(0, 0, 0)
			update(0, 0, 0)

			// A moved visitor leaves a static sensor and enters it again. The second move stays inside the bounds
			// the first one left in the broad-phase, so the tree hears nothing of it.
			visitorBodies[3].SetTransform(at(3, 2.6), QuatIdentity)
			one(0, 1, 3)
			fat := getWorldFromId(w).fatAABBs[visitors[3].Index1-1]
			visitorBodies[3].SetTransform(at(3, 2), QuatIdentity)
			if getWorldFromId(w).fatAABBs[visitors[3].Index1-1] != fat {
				t.Fatal("the short move left the broad-phase bounds of the visitor")
			}
			one(1, 0, 3)
			// A visitor that moves without crossing the surface of the sensor has it evaluated, without events.
			visitorBodies[3].SetTransform(at(3, 1.9), QuatIdentity)
			one(0, 0, 3)
			// A visitor teleported from one sensor into another ends in the first and begins in the second.
			visitorBodies[4].SetTransform(at(150, -1), QuatIdentity)
			update(1, 1, 2)
			visitorBodies[4].SetTransform(at(4, 1), QuatIdentity)
			update(1, 1, 2)
			update(0, 0, 0)

			// A moved sensor.
			sensorBodies[5].SetTransform(at(5, 20), QuatIdentity)
			one(0, 1, 5)
			sensorBodies[5].SetTransform(at(5, 0), QuatIdentity)
			one(1, 0, 5)

			// A destroyed visitor ends through its generation; one created in its place begins.
			visitorBodies[7].Destroy()
			one(0, 1, 7)
			visitorBodies[7] = motionStepBody(w, KinematicBody, at(7, 1), Vec3Zero)
			visitors[7] = visitorBodies[7].CreateSphereShape(&vd, &Sphere{Radius: .5})
			one(1, 0, 7)
			visitors[7].Destroy(false)
			one(0, 1, 7)
			visitors[7] = visitorBodies[7].CreateSphereShape(&vd, &Sphere{Radius: .5})
			one(1, 0, 7)

			// A disabled visitor and the same one enabled again; a disabled sensor likewise.
			visitorBodies[9].Disable()
			one(0, 1, 9)
			visitorBodies[9].Enable()
			one(1, 0, 9)
			sensorBodies[9].Disable()
			update(0, 1, 0)
			update(0, 0, 0)
			sensorBodies[9].Enable()
			one(1, 0, 9)

			// A body type change moves the proxy of the visitor to another tree.
			visitorBodies[10].SetType(StaticBody)
			one(0, 0, 10)
			visitorBodies[10].SetTransform(at(10, 5), QuatIdentity)
			one(0, 1, 10)
			visitorBodies[10].SetType(KinematicBody)
			visitorBodies[10].SetTransform(at(10, 1), QuatIdentity)
			one(1, 0, 10)

			// A filter change on the visitor and on the sensor, with and without the proxy reset.
			for _, invoke := range []bool{false, true} {
				visitors[11].SetFilter(Filter{CategoryBits: unseen, MaskBits: 1}, invoke)
				one(0, 1, 11)
				visitors[11].SetFilter(vd.Filter, invoke)
				one(1, 0, 11)
				sensors[12].SetFilter(Filter{CategoryBits: 1, MaskBits: unseen}, invoke)
				one(0, 1, 12)
				sensors[12].SetFilter(sd.Filter, invoke)
				one(1, 0, 12)
			}

			// The events flag of the visitor and of the sensor. A sensor without events is evaluated once more
			// to forget what it ended, and then leaves the list.
			visitors[13].EnableSensorEvents(false)
			one(0, 1, 13)
			visitors[13].EnableSensorEvents(true)
			one(1, 0, 13)
			sensors[14].EnableSensorEvents(false)
			update(0, 1, 0)
			update(0, 0, 0)
			update(0, 0, 0)
			sensors[14].EnableSensorEvents(true)
			one(1, 0, 14)

			// A changed shape: the visitor shrinks out of the sensor and the sensor grows to reach it.
			visitorBodies[15].SetTransform(at(15, 2.4), QuatIdentity)
			one(0, 0, 15)
			visitors[15].SetSphere(&Sphere{Radius: .2})
			one(0, 1, 15)
			sensors[15].SetSphere(&Sphere{Radius: 2.5})
			one(1, 0, 15)

			// A mover no sensor accepts, and one far from every sensor, wake nothing.
			stranger := motionStepBody(w, KinematicBody, at(20, 1.5), Vec3Zero)
			unseenDef := vd
			unseenDef.Filter = Filter{CategoryBits: unseen, MaskBits: 1}
			stranger.CreateSphereShape(&unseenDef, &Sphere{Radius: .5})
			distant := motionStepBody(w, KinematicBody, Pos{X: 55, Z: 500}, Vec3Zero)
			distant.CreateSphereShape(&vd, &Sphere{Radius: .5})
			update(0, 0, 0)
			stranger.SetTransform(at(20, .5), QuatIdentity)
			distant.SetTransform(Pos{X: 65, Z: 480}, QuatIdentity)
			update(0, 0, 0)

			// Many movers at once: every second visitor leaves and returns, and only their sensors are queried.
			for i := 30; i < count; i += 2 {
				visitorBodies[i].SetTransform(at(i, 4), QuatIdentity)
			}
			moved := (count - 30) / 2
			update(0, int32(moved), moved)
			for i := 30; i < count; i += 2 {
				visitorBodies[i].SetTransform(at(i, 1), QuatIdentity)
			}
			update(int32(moved), 0, moved)
			update(0, 0, 0)

			// A step evaluates every sensor from the same overlap state, and so does the pass after it.
			listed := len(getWorldFromId(w).listedSensors)
			w.Step(1./60, 1)
			if stepped := w.GetSensorEvents(); stepped.BeginCount != 0 || stepped.EndCount != 0 {
				t.Fatalf("step changed the overlap state: %+v", stepped)
			}
			if got := getWorldFromId(w).sensorQueries; got != listed {
				t.Fatalf("the step queried %d sensors, want all %d", got, listed)
			}
			update(0, 0, listed)
			update(0, 0, 0)

			// A custom filter can answer anything, so every pass is full while one is set.
			w.SetCustomFilterCallback(func(ShapeID, ShapeID, any) bool { return true }, nil)
			update(0, 0, listed)
			update(0, 0, listed)
			w.SetCustomFilterCallback(nil, nil)
			update(0, 0, listed)
			update(0, 0, 0)
		})
	}
}

// golemSensorTwin is one object of the randomized comparison, present in both worlds.
type golemSensorTwin struct {
	body   [2]BodyID
	shape  [2]ShapeID
	sensor [2]ShapeID
	// alive, enabled and the rest mirror what the test asked of both worlds.
	alive, enabled, hasSensor, moves bool
	events, sensorEvents             bool
	filter, sensorFilter             Filter
	radius                           float32
	position                         Pos
}

// golemSensorImage serializes the world as a snapshot does.
func golemSensorImage(w *world) ([]byte, *Recording) {
	rec := CreateRecording(0)
	buf := recBuffer{}
	serializeWorld(w, &buf, rec)
	return append([]byte(nil), recBufBytes(&buf)...), rec
}

func TestGolemIncrementalSensorsMatchTheFullPass(t *testing.T) {
	// The layouts spread the bodies over an area, up a column and on one spot, which the grid that files the
	// changes of a pass lays its cells out by.
	for _, layout := range []string{"area", "column", "spot"} {
		for _, workers := range []uint32{1, 4} {
			t.Run(fmt.Sprintf("%s/%d", layout, workers), func(t *testing.T) {
				// World 0 evaluates incrementally, world 1 queries every listed sensor on every pass as upstream does.
				var ids [2]WorldID
				var worlds [2]*world
				for k := range ids {
					d := DefaultWorldDef()
					d.WorkerCount, d.Gravity, d.EnableSleep = workers, Vec3Zero, false
					ids[k] = CreateWorld(&d)
					t.Cleanup(ids[k].Destroy)
					if err := ids[k].SetTeleportMargin(.75); err != nil {
						t.Fatal(err)
					}
					worlds[k] = getWorldFromId(ids[k])
				}
				worlds[1].fullSensorPass = true

				random := rand.New(rand.NewPCG(7, uint64(workers)))
				const extent = 120
				filters := []Filter{
					{CategoryBits: 1, MaskBits: 0xF},
					{CategoryBits: 2, MaskBits: 0xF},
					{CategoryBits: 4, MaskBits: 1 | 8},
					{CategoryBits: 8, MaskBits: 2 | 4},
					{CategoryBits: 2, MaskBits: 0xF, GroupIndex: -1},
					{CategoryBits: 1, MaskBits: 0, GroupIndex: 3},
				}
				pick := func() Filter { return filters[random.IntN(len(filters))] }
				place := func() Pos {
					switch layout {
					case "column":
						return Pos{X: random.Float32(), Y: random.Float32() * 3 * extent, Z: random.Float32()}
					case "spot":
						return Pos{X: random.Float32(), Y: random.Float32(), Z: random.Float32()}
					}
					return Pos{X: random.Float32() * extent, Y: random.Float32() * 4, Z: random.Float32() * extent}
				}
				box := MakeBoxHull(.4, .9, .4)
				big := MakeBoxHull(6, 3, 6)
				// A slab wide enough to span many cells of the grid the changes are filed in.
				slab := MakeBoxHull(25, .5, 25)

				// A twin is a kinematic body with a hit shape and, for most, an unlisted detection sphere, as the
				// beings of the game are. Every tenth is a static listed trigger box instead.
				var twins []*golemSensorTwin
				addSensor := func(twin *golemSensorTwin) {
					twin.hasSensor, twin.sensorEvents = true, random.IntN(8) != 0
					twin.sensorFilter, twin.radius = pick(), 2+random.Float32()*5
					sd := DefaultShapeDef()
					sd.IsSensor, sd.EnableSensorEvents, sd.Unlisted, sd.Filter = true, twin.sensorEvents, true, twin.sensorFilter
					for k := range ids {
						twin.sensor[k] = twin.body[k].CreateSphereShape(&sd, &Sphere{Radius: twin.radius})
					}
				}
				spawn := func() {
					twin := &golemSensorTwin{alive: true, enabled: true, position: place(), filter: pick()}
					trigger := len(twins)%10 == 9
					twin.moves = !trigger
					twin.events = trigger || random.IntN(6) != 0
					vd := DefaultShapeDef()
					vd.EnableSensorEvents, vd.Filter = twin.events, twin.filter
					vd.IsSensor = trigger
					kind := random.IntN(3)
					slabbed := len(twins)%25 == 12
					if slabbed {
						kind = 3
					}
					for k := range ids {
						if trigger {
							twin.body[k] = motionStepBody(ids[k], StaticBody, twin.position, Vec3Zero)
							twin.shape[k] = twin.body[k].CreateHullShape(&vd, &big.Base)
							continue
						}
						twin.body[k] = motionStepBody(ids[k], KinematicBody, twin.position, Vec3Zero)
						switch kind {
						case 3:
							twin.shape[k] = twin.body[k].CreateHullShape(&vd, &slab.Base)
						case 0:
							twin.shape[k] = twin.body[k].CreateHullShape(&vd, &box.Base)
						case 1:
							twin.shape[k] = twin.body[k].CreateCapsuleShape(&vd, &Capsule{Center2: Vec3{Y: 1.2}, Radius: .4})
						default:
							twin.shape[k] = twin.body[k].CreateSphereShape(&vd, &Sphere{Radius: .5})
						}
					}
					if !trigger && !slabbed && random.IntN(4) != 0 {
						addSensor(twin)
					}
					twins = append(twins, twin)
				}
				for range 260 {
					spawn()
				}

				var visitorIDs [2][64]ShapeID
				queries := [2]int{}
				compare := func(tick int, step bool) {
					t.Helper()
					var events [2]SensorEvents
					for k := range ids {
						if step {
							ids[k].Step(1./60, 1)
							events[k] = ids[k].GetSensorEvents()
						} else {
							var err error
							if events[k], err = ids[k].UpdateSensors(); err != nil {
								t.Fatal(err)
							}
						}
						queries[k] += worlds[k].sensorQueries
					}
					same := func(a, b ShapeID) bool { return a.Index1 == b.Index1 && a.Generation == b.Generation }
					if events[0].BeginCount != events[1].BeginCount || events[0].EndCount != events[1].EndCount {
						t.Fatalf("tick %d: %d begin and %d end events, the full pass has %d and %d", tick,
							events[0].BeginCount, events[0].EndCount, events[1].BeginCount, events[1].EndCount)
					}
					for i, event := range events[0].BeginEvents {
						if other := events[1].BeginEvents[i]; !same(event.SensorShapeId, other.SensorShapeId) || !same(event.VisitorShapeId, other.VisitorShapeId) {
							t.Fatalf("tick %d: begin event %d is %+v, the full pass has %+v", tick, i, event, other)
						}
					}
					for i, event := range events[0].EndEvents {
						if other := events[1].EndEvents[i]; !same(event.SensorShapeId, other.SensorShapeId) || !same(event.VisitorShapeId, other.VisitorShapeId) {
							t.Fatalf("tick %d: end event %d is %+v, the full pass has %+v", tick, i, event, other)
						}
					}
					// The stored overlap state, which a snapshot serializes, is the same sensor by sensor.
					if len(worlds[0].sensors) != len(worlds[1].sensors) {
						t.Fatalf("tick %d: %d sensors, the full pass has %d", tick, len(worlds[0].sensors), len(worlds[1].sensors))
					}
					for i := range worlds[0].sensors {
						a, b := &worlds[0].sensors[i], &worlds[1].sensors[i]
						if !slices.Equal(a.overlaps1, b.overlaps1) || !slices.Equal(a.overlaps2, b.overlaps2) || !slices.Equal(a.hits, b.hits) {
							t.Fatalf("tick %d: sensor %d holds %v then %v, the full pass holds %v then %v", tick, i,
								a.overlaps1, a.overlaps2, b.overlaps1, b.overlaps2)
						}
					}
					for _, twin := range twins {
						if !twin.alive {
							continue
						}
						for _, shapes := range [][2]ShapeID{twin.shape, twin.sensor} {
							if shapes[0] == (ShapeID{}) {
								continue
							}
							counts := [2]int{}
							for k := range ids {
								counts[k] = shapes[k].GetSensorData(visitorIDs[k][:])
							}
							if counts[0] != counts[1] {
								t.Fatalf("tick %d: a sensor reports %d overlaps, the full pass %d", tick, counts[0], counts[1])
							}
							for i := range counts[0] {
								if !same(visitorIDs[0][i], visitorIDs[1][i]) {
									t.Fatalf("tick %d: overlap %d is %v, the full pass has %v", tick, i, visitorIDs[0][i], visitorIDs[1][i])
								}
							}
						}
					}
				}

				// On one spot every sensor holds every body, which makes a tick slow to compare.
				ticks := 600
				if layout == "spot" {
					ticks = 150
				}
				compare(-1, false)
				for tick := range ticks {
					// Most ticks move a few beings a step; some move many, some nothing at all.
					movers := random.IntN(12)
					switch random.IntN(10) {
					case 0:
						movers = 0
					case 1:
						movers = len(twins) / 2
					}
					for range movers {
						twin := twins[random.IntN(len(twins))]
						if !twin.alive || (!twin.moves && random.IntN(20) != 0) {
							continue
						}
						if random.IntN(12) == 0 {
							twin.position = place()
						} else {
							twin.position.X += random.Float32() - .5
							twin.position.Z += random.Float32() - .5
							if layout == "column" {
								twin.position.Y += 4*random.Float32() - 2
							}
						}
						rotation := MakeQuatFromAxisAngle(Vec3{Y: 1}, random.Float32()*6)
						for k := range ids {
							twin.body[k].SetTransform(twin.position, rotation)
						}
					}
					for range random.IntN(3) {
						twin := twins[random.IntN(len(twins))]
						if !twin.alive {
							if random.IntN(2) == 0 {
								spawn()
							}
							continue
						}
						switch random.IntN(9) {
						case 0:
							for k := range ids {
								twin.body[k].Destroy()
							}
							twin.alive = false
						case 1:
							twin.enabled = !twin.enabled
							for k := range ids {
								if twin.enabled {
									twin.body[k].Enable()
								} else {
									twin.body[k].Disable()
								}
							}
						case 2:
							twin.filter = pick()
							invoke := random.IntN(2) == 0
							for k := range ids {
								twin.shape[k].SetFilter(twin.filter, invoke)
							}
						case 3:
							twin.events = !twin.events
							for k := range ids {
								twin.shape[k].EnableSensorEvents(twin.events)
							}
						case 4:
							if twin.hasSensor {
								twin.sensorFilter = pick()
								for k := range ids {
									twin.sensor[k].SetFilter(twin.sensorFilter, false)
								}
							}
						case 5:
							if twin.hasSensor {
								twin.sensorEvents = !twin.sensorEvents
								for k := range ids {
									twin.sensor[k].EnableSensorEvents(twin.sensorEvents)
								}
							}
						case 6:
							if twin.hasSensor {
								twin.radius = 2 + random.Float32()*5
								for k := range ids {
									twin.sensor[k].SetSphere(&Sphere{Radius: twin.radius})
								}
							}
						case 7:
							if twin.hasSensor {
								for k := range ids {
									twin.sensor[k].Destroy(false)
									twin.sensor[k] = ShapeID{}
								}
								twin.hasSensor = false
							} else if twin.moves {
								addSensor(twin)
							}
						case 8:
							spawn()
						}
					}

					switch {
					case tick%97 == 96:
						// A step continues from the state the passes left, and the passes from the state it leaves.
						compare(tick, true)
					case tick == 250 || tick == 251:
						// Each world restores its own snapshot: nothing of the incremental pass is serialized, and
						// both images are the same bytes.
						var images [2][]byte
						for k := range ids {
							image, rec := golemSensorImage(worlds[k])
							if !deserializeIntoShell(image, worlds[k], snapTestReader(rec)) {
								t.Fatalf("tick %d: world %d did not restore its snapshot", tick, k)
							}
							images[k] = image
						}
						if !bytes.Equal(images[0], images[1]) {
							t.Fatalf("tick %d: the snapshots differ", tick)
						}
						compare(tick, false)
					default:
						compare(tick, false)
					}
				}
				// On one spot every sensor holds every mover, so there is nothing to skip.
				if layout != "spot" && queries[0]*2 > queries[1] {
					t.Fatalf("the incremental passes queried %d sensors, the full passes %d", queries[0], queries[1])
				}
			})
		}
	}
}
