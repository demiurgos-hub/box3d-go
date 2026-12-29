package box3d

import (
	"math"
	"testing"
)

func TestGolemPreciseCastCoordinateEnvelopes(t *testing.T) {
	for _, origin := range []float32{0, 768, -768, 2304, -2304, 4090, -4090} {
		d := DefaultWorldDef()
		w := CreateWorld(&d)
		bd := DefaultBodyDef()
		bd.Position = Pos{X: origin + 3}
		body := w.CreateBody(&bd)
		sd := DefaultShapeDef()
		body.CreateSphereShape(&sd, &Sphere{Radius: 1})
		proxy := ShapeProxy{Points: []Vec3{{}}, Count: 1, Radius: .5}
		hit := false
		_, valid := w.PreciseCastShape(Pos{X: origin}, &proxy, Vec3{X: 6}, DefaultQueryFilter(), .000001, func(_ ShapeID, point Pos, _ Vec3, f float32, _ uint64, _, _ int, _ any) float32 {
			hit = true
			if AbsFloat(f*6-1.5) > .0001 || AbsFloat(point.X-(origin+2)) > .001 {
				t.Errorf("origin=%v distance=%v point=%v", origin, f*6, point)
			}
			return 1
		}, nil)
		if !valid || !hit {
			t.Errorf("origin=%v valid=%v hit=%v", origin, valid, hit)
		}
		w.Destroy()
	}
}

func TestGolemPreciseCastDoesNotUseSolverSlop(t *testing.T) {
	d := DefaultWorldDef()
	w := CreateWorld(&d)
	defer w.Destroy()
	bd := DefaultBodyDef()
	bd.Position = Pos{X: 2, Y: 2}
	body := w.CreateBody(&bd)
	sd := DefaultShapeDef()
	h := MakeBoxHull(.5, 2, 10)
	body.CreateHullShape(&sd, &h.Base)
	proxy := ShapeProxy{Points: []Vec3{{Y: -.5}, {Y: .5}}, Count: 2, Radius: .4}
	var hit bool
	var distance float32
	_, valid := w.PreciseCastShape(Pos{Y: .905}, &proxy, Vec3{X: 4}, DefaultQueryFilter(), .000001, func(_ ShapeID, _ Pos, n Vec3, f float32, _ uint64, _, _ int, _ any) float32 {
		hit = true
		distance = f * 4
		if n.X > -.999 {
			t.Fatal(n)
		}
		return 1
	}, nil)
	if !valid || !hit || AbsFloat(distance-1.1) > .00001 {
		t.Fatalf("valid=%v hit=%v distance=%v", valid, hit, distance)
	}
}

// The last steps of these casts are smaller than float32 can add: to world
// coordinates near 3 km (the advancement froze a few micrometres from contact and
// ran out of iterations), or to the fraction of a long sweep. The proxy carries
// its position in its points, so its origin does not help.
func TestGolemPreciseCastSettlesStepsLostInRounding(t *testing.T) {
	box := MakeBoxHull(.5, 2, 2)
	capsule := Capsule{Center1: Vec3{Y: -.6}, Center2: Vec3{Y: .6}, Radius: .3}
	// Each flight meets the box on its vertical edge at (-0.5, 2).
	for _, tc := range []struct {
		name                 string
		box                  bool
		position             Pos
		back, front, flight  Vec3
		gapError, pointError float64
	}{
		{"far box edge 1", true, Pos{3297, 60, 2684}, Vec3{3294.9673, 60.437763, 2685.8313}, Vec3{3295.4502, 60.32964, 2685.902}, Vec3{1.7365777, -0.3887332, 0.25421074}, 5e-4, 1e-3},
		{"far box edge 2", true, Pos{-2986, 60, 3002}, Vec3{-2987.5588, 59.926907, 3003.8484}, Vec3{-2987.073, 59.880398, 3003.9568}, Vec3{0.9432021, -0.09027796, 0.21042418}, 5e-4, 1e-3},
		{"far capsule 1", false, Pos{-3055, 60, 3221}, Vec3{-3056.4407, 60.259468, 3220.928}, Vec3{-3055.9417, 60.266525, 3220.8992}, Vec3{0.8408409, 0.011888519, -0.048682313}, 5e-4, 1e-3},
		{"far capsule 2", false, Pos{3204, 60, -3208}, Vec3{3202.1096, 60.155556, -3208.2676}, Vec3{3202.6042, 60.08187, -3208.2783}, Vec3{0.81485623, -0.12144188, -0.018092256}, 5e-4, 1e-3},
		{"long flight to box edge", true, Pos{}, Vec3{-24.856632, -0.48614943, 1.5002204}, Vec3{-24.357426, -0.46074885, 1.5123466}, Vec3{42.73107, 2.1742368, 1.0379703}, 1e-5, 2e-5},
		{"long flight to capsule", false, Pos{}, Vec3{-25.067968, 0.07081808, -0.17018425}, Vec3{-24.567995, 0.06869778, -0.16538584}, Vec3{43.41116, -0.18409994, 0.41663146}, 1e-5, 2e-5},
	} {
		t.Run(tc.name, func(t *testing.T) {
			d := DefaultWorldDef()
			w := CreateWorld(&d)
			defer w.Destroy()
			bd := DefaultBodyDef()
			bd.Position = tc.position
			body := w.CreateBody(&bd)
			sd := DefaultShapeDef()
			// The feature met is a vertical segment with a radius.
			x, z, half, radius := float64(tc.position.X), float64(tc.position.Z), float64(capsule.Center2.Y), float64(capsule.Radius)
			if tc.box {
				body.CreateHullShape(&sd, &box.Base)
				x, z, half, radius = x-.5, z+2, 2, 0
			} else {
				body.CreateCapsuleShape(&sd, &capsule)
			}
			proxy := ShapeProxy{Points: []Vec3{tc.back, tc.front}, Count: 2, Radius: .375}
			hits := 0
			_, valid := w.PreciseCastShape(Pos{}, &proxy, tc.flight, DefaultQueryFilter(), 1e-6, func(_ ShapeID, point Pos, _ Vec3, f float32, _ uint64, _, _ int, _ any) float32 {
				hits++
				// Contact is at the proxy's front, checked in float64.
				at := func(from, move float32) float64 { return float64(from) + float64(f)*float64(move) }
				px, py, pz := at(tc.front.X, tc.flight.X), at(tc.front.Y, tc.flight.Y), at(tc.front.Z, tc.flight.Z)
				if math.Abs(py-float64(tc.position.Y)) >= half {
					t.Fatalf("contact at height %v is not beside the segment", py)
				}
				distance := math.Hypot(px-x, pz-z)
				if gap := distance - radius - float64(proxy.Radius); math.Abs(gap) > tc.gapError {
					t.Errorf("fraction=%v leaves a gap of %g m", f, gap)
				}
				wantX, wantZ := x+(px-x)*radius/distance, z+(pz-z)*radius/distance
				if off := math.Hypot(math.Hypot(float64(point.X)-wantX, float64(point.Z)-wantZ), float64(point.Y)-py); off > tc.pointError {
					t.Errorf("point=%v is %g m off", point, off)
				}
				return 1
			}, nil)
			if !valid || hits != 1 {
				t.Fatalf("valid=%v hits=%d", valid, hits)
			}
		})
	}
}
