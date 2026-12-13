# box3d-go technical guide

[Quick start](README.md#quick-start) · [API reference](https://pkg.go.dev/github.com/demiurgos-hub/box3d-go) · [Fork changes](GOLEM_PATCHES.md)

This fork started from [gataengine’s Go port at `2a00e926a8d9`](https://github.com/gataengine/box3d-go/tree/2a00e926a8d92ae1d57a2e425aadebc4610b0ed5), based on [Erin Catto’s Box3D 0.2.0 at `efca0c184d40`](https://github.com/erincatto/box3d/tree/efca0c184d40fd6a82016983f1601c4d23965867). The Go port follows the C file structure and function order so you can compare implementations side by side.

The [file map](PROGRESS.md), [porting notes](LOOSE_ENDS.md), [API audit](PARITY_REPORT.md) and [benchmarks](PERFORMANCE.md) describe the original Go port. Consult [the fork notes](GOLEM_PATCHES.md) for subsequent changes to geometry, queries, sensors and the solver. Benchmark figures in the original report apply to the build and hardware it tested.

## Known limits in v0.1.0

- **Motor-driven collisions.** With speculative CCD alone, a fast motor can drive a sphere through a kinematic mesh or past a wall while it touches the floor. The [original fixtures](golem_native_outcome_test.go) reproduce both cases. The separate [TOI continuation tests](golem_toi_focused_test.go) cover these setups with `SetTOIContinuation(true)`. Read the [single-substep and geometry requirements](GOLEM_PATCHES.md#opt-in-local-coupled-toi-continuation) before enabling it.
- **Upstream comparisons.** The contact manifold and determinism tests report differences from the C reference. Avoid relying on identical simulation hashes between implementations.
- **Recording and snapshots.** Some runs of the upstream recording and snapshot tests also fail. Validate the specific scenes and builds that you intend to replay.

## API mapping

When translating a C example, drop the `b3` prefix and look for a method on the relevant ID. See the [naming rules](PARITY_REPORT.md#naming-rules) for exceptions.

| C | Go |
|---|---|
| `b3MakeBoxHull(…)` | `MakeBoxHull(…)` |
| `b3Body_SetTransform(bodyId, p, q)` | `bodyId.SetTransform(p, q)` (methods on `WorldID`, `BodyID`, `ShapeID`, `JointID`, `ContactID`) |
| `b3RevoluteJoint_SetSpringHertz(jointId, hz)` | `jointId.RevoluteJointSetSpringHertz(hz)` |
| `b3CreateBody(worldId, &def)`, `b3CreateRevoluteJoint(worldId, &def)` | `worldId.CreateBody(&def)`, `worldId.CreateRevoluteJoint(&def)` |
| `b3CreateHullShape(bodyId, &def, hull)` | `bodyId.CreateHullShape(&def, hull)` |
| `b3DestroyBody(bodyId)` | `bodyId.Destroy()` |
| `b3RecPlayer_StepFrame(player)`, `b3DestroyPlayer(player)` | `player.StepFrame()`, `player.Destroy()` |
| `b3DynamicTree_Create(n)`, `b3DynamicTree_Query(&tree, …)` | `CreateDynamicTree(n)`, `tree.Query(…)` |
| `b3BodyId`, `b3_dynamicBody`, `b3_toiStateHit` | `BodyID`, `DynamicBody`, `TOIStateHit` |
| `B3_MAX_MANIFOLD_POINTS` | `MaxManifoldPoints` |
| `B3_LINEAR_SLOP` (scaled by length units) | `LinearSlop()` |

- Pass slices for pointer and count pairs, as in `body.GetShapes(shapes)`. Functions such as `GetLengthAndNormalize` return multiple values in place of output pointers.
- C strings become Go strings with `""` for null. User data and callback contexts use `any`.
- IDs are comparable structs. A zero value is a null ID. Many ported functions signal failure with a null ID or `false`. Some fork extensions return errors. For example, `UpdateSensors` returns `(SensorEvents, error)`.
- Math types such as `Vec3`, `Quat`, `Transform`, `Matrix3` and `AABB` are plain structs. Use functions such as `Add`, `Cross` and `RotateVector`. Positions and transformations use single precision, including `Pos` and `WorldTransform`.
- Geometry accessors such as `GetHullPoints` return slices into the underlying data. Keep portable source geometry for rebuilding native images after an upgrade.

The Go port omits C allocator hooks, Tracy integration, double precision and the upstream samples application. See the [API audit](PARITY_REPORT.md#api-surface-audit) for details.

## Build tags

Run commands from the module root. The default build uses four scalar lanes and needs no experimental Go features.

| Tag | Effect |
| --- | --- |
| Default | Assertions enabled through `SetAssertFcn`, validation disabled |
| `box3d_noassert` | Compiles out `B3_ASSERT` checks |
| `box3d_validate` | Enables extra validation checks for debugging |
| `box3d_simd` | Enables the experimental [SIMD backend](#simd-backend) with `GOEXPERIMENT=simd` |
| `box3d_no8` | Omits the eight-lane AVX2 backend when combined with `box3d_simd` |

```sh
go test ./...
go test -tags box3d_validate ./...
go test -tags box3d_noassert ./...
```

## SIMD backend

The optional backend uses `simd/archsimd`. The following commands use Bash syntax.

```bash
GOEXPERIMENT=simd go build -tags box3d_simd ./...
GOEXPERIMENT=simd go build -tags box3d_simd,box3d_no8 ./...
GOEXPERIMENT=simd go test -tags box3d_simd ./...
GOEXPERIMENT=simd BOX3D_TEST_FORCE_WIDTH4=1 go test -tags box3d_simd ./...
```

- **arm64** uses four NEON lanes.
- **amd64** requires AVX even for four lanes. The SIMD build panics during initialization on CPUs without AVX, so use the default build on those machines. With AVX2 the package selects eight lanes at startup unless built with `box3d_no8`. Check with `GetSIMDWidth()` or switch back with `SetSIMDWidth(4)`.
- Other architectures keep the scalar implementation.

For the original Go port’s measurements, see [SIMD benchmarks](PERFORMANCE.md#simd-backend).

### Regenerating kernels

After editing `simd_wide.go`, `contact_solver_wide.go`, `convex_manifold_wide.go`, `simd_scalar.go` or `wide_lanes.go`, regenerate the eight-lane copies and check for drift.

```sh
go generate ./...
go run ./tools/widegen -check
```

The width-specific helpers in `wide_lanes8_amd64.go` and `simd_x8_amd64.go` are handwritten. Keep them in sync with `wide_lanes.go` and `simd_x4*.go`.

## Determinism

`WorldDef.WorkerCount` defaults to one. Higher counts use a goroutine pool. A custom scheduler can supply `EnqueueTask` and `FinishTask`.

[Determinism tests](determinism_test.go) compare simulation hashes across worker counts for scenes including a ragdoll, a wave pile and a mesh drop. The `*_golden_test.go` files compare individual operations and full scenes with data from the C generators in [testdata](testdata/). These checks cover specific inputs and configurations. Recheck your own scenarios when changing versions or build options.

The C reference uses `-ffp-contract=off`. Go can fuse a multiply and add on arm64 and amd64 v3. For equivalent rounding, use an explicit `float32` conversion on the product, as in `mulAdd` and `mulSub`. [The FMA guard](fma_guard_test.go) checks the assembly for both targets unless you pass `-short`.

## Recording and replay

Use `CreateRecording`, `world.StartRecording` and `SaveRecordingToFile` to capture a session. Use `CreatePlayer` and the methods on `RecPlayer` to play it back.

| Data | Compatibility |
| --- | --- |
| Recorded API calls | Start C recordings from an empty world and use compatible geometry and supported calls. Byte-for-byte compatibility varies by scene. |
| Geometry | This fork [widened hull topology](GOLEM_PATCHES.md#unreduced-hulls-widened-topology-and-small-mesh-triangles). Rebuild older hulls and dependent compounds from source. |
| Snapshots and keyframes | Use matching Go layouts for seeking and scrubbing. A C snapshot seed from a non-empty world is rejected. |
| Fork extensions | The recording format omits features including `ShapeDef.Unlisted`. Calls such as `UpdateSensors` and `PreciseCastShape` reject recording worlds. |

## Comparing a newer Box3D revision

1. Check out [Box3D](https://github.com/erincatto/box3d) separately. Compare the pinned C revision above with the target revision in that checkout.
2. Use the [file map](PROGRESS.md) to locate the matching Go source and tests. Preserve fork changes and document deviations in [the porting notes](LOOSE_ENDS.md) or [fork notes](GOLEM_PATCHES.md).
3. Review changes in the C determinism hashes and regenerate affected fixtures using the corresponding `testdata/*_gen.c` programs against the new C build.
4. From the Go module root, run `bash tools/parity_audit.sh /path/to/box3d` with the C checkout path. Review missing symbols and rerun the build and test matrix.
5. Update the tracked revisions and file map to distinguish the original port from later changes.
