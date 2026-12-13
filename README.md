# box3d-go

Simulate 3D rigid bodies, detect collisions and track trigger zones in pure Go. The physics engine runs inside your game or server with no cgo or native libraries to install.

[Quick start](#quick-start) · [Go reference](https://pkg.go.dev/github.com/demiurgos-hub/box3d-go) · [Technical guide](GUIDE.md) · [Fork changes](GOLEM_PATCHES.md) · [Release notes](https://github.com/demiurgos-hub/box3d-go/releases)

![The example cube drops from 4.00 m to 2.19 m in 0.6 seconds and settles with its centre 0.50 m above the floor.](docs/drop.svg)

## Why this fork?

This fork extends [gataengine’s Go port](https://github.com/gataengine/box3d-go) of [Erin Catto’s Box3D](https://github.com/erincatto/box3d) for applications that control when bodies move and when to check for collisions.

- **Track trigger zones without advancing time.** If your game sets positions itself, call [`UpdateSensors`](GOLEM_PATCHES.md#sensor-evaluation-without-stepping) to find out which bodies entered or left a zone.
- **Test a movement before applying it.** [`CastMotion`](GOLEM_PATCHES.md#additive-query-extensions) checks two shapes as both move and rotate, including the path between their starting and ending poses.
- **Predict collisions.** [`SetSpeculativeCCD`](GOLEM_PATCHES.md#opt-in-native-speculative-ccd) checks for fast-moving pairs during a physics step. See the [limits for motor-driven bodies](GUIDE.md#known-limits-in-v010).

## Quick start

With **Go 1.27.1 or later**, run these commands in an empty directory. Skip the first line if you already have a Go module.

```sh
go mod init example.com/drop
go get github.com/demiurgos-hub/box3d-go@v0.1.0
```

### Drop a cube onto a floor

Save this as `main.go`. The floor is static by default. Gravity pulls the dynamic cube down from four metres above it.

```go
package main

import (
	"fmt"

	box3d "github.com/demiurgos-hub/box3d-go"
)

func main() {
	def := box3d.DefaultWorldDef()
	def.Gravity = box3d.Vec3{Y: -10}
	world := box3d.CreateWorld(&def)
	defer world.Destroy()

	// Box dimensions are half-extents, so the floor's top is at y = 0.
	shape := box3d.DefaultShapeDef()
	floorDef := box3d.DefaultBodyDef()
	floorDef.Position = box3d.Pos{Y: -1}
	floor := world.CreateBody(&floorDef)
	slab := box3d.MakeBoxHull(20, 1, 20)
	floor.CreateHullShape(&shape, &slab.Base)

	cubeDef := box3d.DefaultBodyDef()
	cubeDef.Type = box3d.DynamicBody
	cubeDef.Position = box3d.Pos{Y: 4}
	cube := world.CreateBody(&cubeDef)
	hull := box3d.MakeCubeHull(0.5)
	cube.CreateHullShape(&shape, &hull.Base)

	for range 120 {
		world.Step(1.0/60, 4)
	}
	fmt.Printf("y=%.2f\n", cube.GetPosition().Y)
}
```

Run `go run .` to simulate two seconds at 60 steps per second with four substeps per step.

```text
y=0.50
```

The cube is one metre tall. Its centre rests half a metre above the floor.

## Migrating from a fork replacement

If you used a `replace` directive to select this fork, change your imports from `github.com/gataengine/box3d-go` to `github.com/demiurgos-hub/box3d-go`. Then run these commands from your module root.

```sh
go mod edit "-dropreplace=github.com/gataengine/box3d-go"
go get github.com/demiurgos-hub/box3d-go@v0.1.0
go mod tidy
```

## Limits and compatibility

- Positions and simulation use `float32`. Results can differ from upstream Box3D. See [known limits in v0.1.0](GUIDE.md#known-limits-in-v010) before relying on replay or fast motor-driven movement.
- Recordings omit some fork extensions. For example, `UpdateSensors` rejects a world while it is recording. See [recording compatibility](GUIDE.md#recording-and-replay).
- Keep your source geometry. [Cooked hulls, meshes and height fields](golem_cook.go) depend on the engine version and memory layout.

## Credits and license

[MIT](LICENSE) © 2026 Erin Catto. The [gataengine authors](https://github.com/gataengine/box3d-go) ported Box3D to Go. This fork was developed for [Golem Engine](https://github.com/demiurgos-hub/golem-engine), a multiplayer game server framework. It works independently in any Go module.
