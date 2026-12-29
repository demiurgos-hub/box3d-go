# Golem physics fork

Base: `gataengine/box3d-go` commit `2a00e926a8d92ae1d57a2e425aadebc4610b0ed5`.
Underlying Box3D source: `erincatto/box3d` commit `efca0c184d40fd6a82016983f1601c4d23965867`.
Original MIT attribution and port notes remain intact. This fork uses Go 1.27.1
and float32 positions, geometry and simulation. It does not change default cast semantics
or implement character pushing through manual impulses.

## Sensor evaluation without stepping

`WorldID.UpdateSensors` runs the sensor pass of `Step` on its own, for worlds
whose bodies the caller places itself with `SetTransform` and never simulates.
It clears the begin events, runs `b3OverlapSensors`, swaps the end event buffers
exactly as a step does and returns the events. No time passes and
no contact is created. A following `Step` continues from the same overlap state.
Recorder worlds are rejected.

A step rebuilds the stale parts of its moving trees after the pair search. A
world that is only ever evaluated would keep a kinematic tree shaped by
reinsertion alone, so `UpdateSensors` fully rebuilds that tree every
`sensorTreeRebuildPeriod` (64) calls. It does so only while the dynamic tree is
empty: the pair search reads the moved marks a rebuild clears, and every pair
involves a dynamic shape.

`ShapeDef.Unlisted` keeps a sensor out of the broad-phase. The shape keeps its
bounds and sensor state, so it reports its visitors as before, but no query
returns it, no other sensor reports it and it joins no pair. Large sensors on
moving bodies otherwise deepen every tree search around them and are reinserted
on almost every transform change. `b3CreateShapeProxy` returns after updating
the bounds; `markProxyMoved`, the bullet bounds pass and the world validation
accept the missing proxy. Recordings and the text dump do not carry the option;
the recording tripwire counts the field deliberately.

`broadPhase.categories` holds, per tree, every category bit a proxy has ever
carried. `b3SensorTask` skips a tree whose union misses the sensor's mask,
because the trees test categories at leaves only: a sensor that looks for
moving shapes no longer walks every static leaf under it. The union is never
narrowed and is recomputed from the proxies when a snapshot is restored.

The sensor pass evaluates fewer than `sensorParallelThreshold` (128) sensors on
the calling thread, in `Step` and `UpdateSensors` alike: waking the workers
takes longer than the evaluation they would share. Events are unchanged; the
task bit sets are merged as before.

`schedulerFinishTask` rechecks an unfinished task `finishSpinLimit` (65,536)
times before it yields, where upstream yields at once. Its `b3Yield` is an OS
thread yield that keeps the caller on its thread; the port's is
`runtime.Gosched`, which queues the calling goroutine and usually resumes it on
another thread with cold caches. A caller that waits only for a worker's last
block paid that on every parallel-for, which cost more than a sensor pass of a
thousand sensors saved. The yield remains for a caller that holds the only
processor. Results do not depend on it.

A sphere sensor settles most visitors from bounds before the distance query:
`sphereSensorAABB` from the visitor's world bounds, then `sphereSensorBounds`
from its enclosing and inscribed spheres. Each shortcut decides only when the
answer lies more than 1 mm from the overlap boundary and otherwise falls through
to the unchanged `b3OverlapSensor`. While checking the shortcuts against closed
forms, the distance query itself reported one false overlap in 4,800 placements:
a box hull 3.1 m outside a sphere, at distance zero after five iterations. The
shortcuts reject that placement; the query is not changed here.

Each sensor keeps a copy of its shape's `enableSensorEvents` flag, set on
creation and by `Shape_EnableSensorEvents` and derived from the restored shape
on snapshot restore. Every non-solid shape is a sensor, so a world of query-only
shapes holds tens of thousands of sensors without events, which upstream visits
on every pass only to swap two empty arrays and skip them without an event.
`world.listedSensors` holds the indices of the sensors that need evaluation: a
sensor with events, or one still holding overlaps or hits. The sensor pass and
`sensorParallelThreshold` range over that list, so a pass costs what the
sensors that can report anything cost. Event bits stay keyed by sensor index, so
events keep their order. A sensor joins the list on creation with events and
when its events are enabled; a sensor whose events were disabled leaves it after
the pass that reported its ends. Destroying a sensor unlists it and repoints the
list at the sensor swapped into its slot; a snapshot restore rebuilds the list.
A copied flag that is stale only in the enabled direction, as when a test writes
shape flags directly, still takes the full evaluation path.

The sensor pass is incremental between calls of `UpdateSensors`. Upstream
queries the broad-phase for every sensor on every pass, so a static trigger
tests the scenery inside it again each time and a world of idle bodies costs
what a busy one does. A sensor reports a shape only while the shape's
broad-phase bounds overlap the sensor's bounds and their filters accept each
other, so a listed sensor now keeps its overlaps until one of these happened:

- the sensor changed: `sensor.stale` is set by `SetTransform`, a proxy reset
  (geometry setters), `SetFilter`, `EnableSensorEvents`, body disabling,
  enabling and type changes, creation and joining the list;
- a shape with a proxy and sensor events changed around it:
  `noteVisitorChange` records the bounds the proxy held before the change and
  after it, with the shape's filter, in `world.sensorChanges`. It is called by
  `SetTransform`, also for a move that stays inside the fat bounds and never
  reaches the tree, by `b3CreateShapeProxy`, `b3DestroyShapeProxy` (which takes
  the world for this), `b3ResetProxy`, `SetFilter` under the old filter and the
  new, and `EnableSensorEvents`;
- something the record does not follow happened: `world.sensorsStale` is set by
  `Step`, a snapshot restore, `SetCustomFilterCallback` and a ninth distinct
  filter among the changes, and the next pass evaluates every listed sensor.
  A set custom filter does the same on every pass, and so does every pass of a
  step, so stepped worlds, recordings and replay evaluate as upstream does.

`gatherDueSensors` builds `world.dueSensors` on the calling thread before the
task runs: the stale sensors, those with hits, and those a recorded change
meets by `b3ShouldShapesCollide` and overlapping bounds. `b3SensorTask` and
`sensorParallelThreshold` range over that list, so a quiet pass wakes no
worker. Changes are grouped by filter, and each group files its bounds in a
grid over the two axes it spreads widest on, built when the first sensor of a
pass asks (`indexSensorChanges`). The grid takes its size from the changes: as
many cells as there are changed bounds, in the proportions of the area they
cover, and no cell smaller than the average changed bounds. A sensor compares
the changes filed under the cells it touches, exactly; bounds that span more
than `sensorChangeSpan` (16) cells are kept aside and compared with every
sensor, and a sensor that touches as many cells as there are changes compares
them all. A first version sorted the changes along one axis instead, which made
a standing sensor compare every change in its stripe across the whole map and
cost more than the skipped evaluations saved once half the bodies moved. A
group that outgrows `max(256, 4 x listed sensors)` keeps only its union. The
check may evaluate a sensor that changes nothing, never the reverse, so events
and their order are those of the full pass. A sensor that merged hits
stays stale, because an overlap known only from a hit ends at the next pass; a
disabled sensor and one without events stay stale until they are unlisted.

A skipped sensor copies its current overlaps over its previous ones once
(`sensor.settled`), which is what an evaluation that changes nothing leaves, so
the stored state and the snapshot bytes are those of the full pass. Nothing of
this is serialized. `world.fullSensorPass` keeps the full pass for tests and
`world.sensorQueries` counts the sensors the last pass queried.

`WorldID.SetTeleportMargin` sets the least fat-bounds margin `SetTransform`
gives a non-static body's shapes. The default, zero, keeps each shape's own
margin, which is capped at 5 cm for solver motion, so a body its caller places
every step is reinserted in its tree almost every step.

Focused tests cover evaluation with one and four workers against teleported and
destroyed visitors, an untouched moving dynamic body and a following step; an
unlisted sensor through teleports, stepping, type changes, disabling, shape
replacement and queries; a tree that gains its first matching category; both
bounds shortcuts against closed-form sphere, capsule and box distances;
sensors without events that are enabled, disabled and enabled again among two
hundred quiet ones, and listed and unlisted sensors destroyed in mixed order
with the list checked after each change, with one and four workers; and bodies wandering under a
teleport margin across three rebuild periods. For the incremental pass, with one
and four workers: two hundred idle sensors and visitors that cause no query; a
visitor that leaves and enters a static sensor, once by a move the tree never
sees; a moved sensor; a destroyed, recreated, disabled and enabled visitor; a
body type change; filter, events-flag and geometry changes on either side; a
mover no sensor accepts; a step, a custom filter; and randomized ticks of two
worlds, one with `fullSensorPass`, compared on events in order, stored
overlaps, `GetSensorData` and snapshot bytes across steps and restores, with
the bodies spread over an area, up a column and on one spot, and slabs wide
enough to span many grid cells among them.
These establish behaviour, not workload capacity.

## Height-field main diagonal and explicit quantization

`HeightFieldDef.MainDiagonal` splits every cell along its
`(column, row)-(column + 1, row + 1)` diagonal instead of upstream's fixed
`(column + 1, row)-(column, row + 1)` split. The choice is stored in
`HeightFieldData.Diagonal`, which occupies former padding, so the blob size,
`HeightFieldVersion` and hashes of upstream-layout fields are unchanged. All
triangle sites (triangle lookup, ray and shape casts, overlap, triangle queries
and the mover) share one quarter-turn relabelling of the cell corners, so the
shared diagonal remains triangle edge 2 and clockwise winding keeps its
meaning. Edge concavity for the main diagonal is derived by a general
shared-edge pass using the upstream separation and 5-degree tests; the upstream
loop remains in use for the default split.

`HeightFieldDef.CompressedHeights` with a positive `HeightStep` stores caller
samples verbatim instead of truncating authored floats against the global
range. Each height is `GlobalMinimumHeight + HeightStep * sample`; bounds come
from the decompressed samples. The text dump format does not carry either
option.

Focused tests check the main-diagonal triangle layout and edge numbering,
verbatim samples, that the general flag pass reproduces upstream flags exactly
for both windings, and that ray casts, sphere casts and overlaps on a holed
main-diagonal field agree with an explicitly triangulated mesh within 1e-4 m.

## Precise query prefix pruning

`PreciseCastShape` now uses the existing native dynamic-tree `BoxCast` traversal
instead of visiting every broadphase leaf in the full swept AABB. Positive
callback fractions monotonically shorten later tree traversal and the bounds
used for mesh/compound leaf discovery. Equal-fraction candidates remain eligible,
including different body-type trees, compound children and mesh triangle ties.
The narrowphase retains the original complete translation, tolerance and
arithmetic, so pruning does not rescale reported fractions or witnesses.
Only traversal bounds receive conservative float32 rounding padding.

Callback order is unspecified, as for native casts. Negative callback fractions
ignore the reported shape without shortening the remaining search; one leaves
the current bound unchanged. Zero terminates the entire world cast, matching the
native cast contract; the previous overlap-wrapper implementation stopped only
the current body-type tree. An initial zero-fraction hit does not itself stop
traversal when the callback continues. Default upstream cast APIs are unchanged.

Focused tests retain the old full-sweep traversal as an unculled oracle and
compare exact hit records, nearest deterministic identities, material IDs,
backface policy and mesh/compound feature ties at 0, 768 and 2304 metres. A
64-shape case checks candidate reduction without dropping its equal-fraction
pair. Existing precise terrain, initial-overlap, nested-reader and concurrent
query regressions remain part of the compact check. Frozen evidence lives under
`precise-prefix-20261112-01` in the external validation workspace; this establishes
query equivalence for those cases, not workload capacity or release readiness.

## Unreduced hulls, widened topology and small mesh triangles

`CreateHullUnreduced` accepts raw point clouds larger than the native output
limits, including repeated and interior points, but fails when construction
still has outside points after exhausting its budget. It uses the existing
float32 hull tolerances and topology limits; it does not silently return the
budget-reduced hull that `CreateHull` intentionally permits. The original API
and its intentional vertex-budget simplification remain available.

Hull topology and SAT feature indices now use uint16, with bounded limits of
256 vertices, 512 faces and 768 full edges. Hull native image version changes
from `0x6B1E39D4A87C25F3` to `0x6B1E39D4A87C25F4`; native world snapshot version
is 12. Old native images require recooking; old snapshots are rejected. Compound
version derives from the new hull version. Float32 geometry is unchanged.
Simplex vertex caches remain uint8 because the maximum vertex index is 255.
Support queries above 128 points use an exact scalar scan, preserving the
original mantissa-index fast path for smaller hulls without reducing precision.

Contact feature pairs hold uint16 indices, but `EncodeFeaturePair` preserves all
legacy uint32 identities and contact/query layouts. Two 14-bit indices and two
one-bit owners occupy documented disjoint fields; bits 15 and 31 are reserved,
so the invalid all-ones sentinel cannot alias a valid pair. Named encode/decode
helpers reject out-of-range inputs and regression tests exercise legacy values,
high indices, roundtrips, injectivity and sentinel rejection.

`CreateMeshPreserveSmallTriangles` retains every float32 nonzero-area triangle
instead of applying the default `0.01 * LinearSlop()^2` area cutoff. Zero-area
faces retain native omission/counting behavior. The adapter still rejects any
triangle-count change, so no authored face is silently lost. Original mesh
cooking defaults, mesh image layout and vertex-welding behavior are unchanged.

Focused regression evidence is under `cook-support-20261112-01` in the external
validation workspace. The actual deco-95 capture retains 63,182 triangles,
including 84 nonzero faces discarded by the default cutoff. The same captured
priority sources now cook unreduced hulls up to 167 vertices, 284 faces and 894
half-edges. Prior failures remain preserved. Representative topology, contact,
query and independent native-image reference checks cover this format change;
they do not qualify the full content catalog or workload capacity.

## Retirement of global physical motion refinement

The unshipped `WorldID.StepMotion` API, its subdivision settings/results/errors,
global admission predictor, post-solve path certification and universal
penetration guard have been removed. Earlier ledger entries describing that
experiment are historical records, not current solver behavior. Exact source,
held working changes and their hashes were preserved before removal under
`motion-retirement-20261112-01` in the external validation workspace.

`StepObserved` retains exactly one native step, owned body/contact/event samples,
observer locking and the existing solver-iteration override. Shared observation
types, event-copy scratch, iteration access and moving-mesh cache invalidation
now live in focused files. Observation itself performs no additional candidate
search; enabled native CCD policies can perform their ordinary candidate casts.
`CastMotion`, `MotionBounds`, `MotionIntervals` and their bounded local geometric
search remain active public query and swept-sensor functionality. They do not
subdivide or re-run physical simulation.

Physical regressions migrate to fixed 80Hz native steps: braking near an obstacle,
initial penetration recovery, resting hulls, feasible rising support under a
ceiling, tiny bullets and the portable compound's flattened floor/wall leaves.
Migration checks over committed `0a96446` expose motor-induced motion through a
stationary kinematic mesh and repeated motor motion through the flattened wall
after its first TOI clip. Both remain explicit required native coverage cases
until native scheduling/response is corrected.
The direct baked-native-compound floor/wall failure is separately preserved as
an upstream capability diagnostic; portable compounds use flattened leaves and
passing that path does not qualify the direct baked representation.

The old CCD-disabled compound case retains its disabled-CCD meaning. The old
kinematic compression fixture eventually leaves less room than its passenger's
diameter; it requires host transport clipping/rejection, not an impossible native
nonpenetration guarantee. Its exact fixture and diagnostic remain preserved.
Static low-ceiling character sweeps are only partial host-policy coverage;
moving-support passenger transport requires its own integration regression.

## Immutable kinematic targets and native sensor hits

Enabled speculative-CCD worlds retain kinematic shape metadata, full swept
bounds and trajectories before parallel body finalization. The native post-solve
continuous pass queries this immutable tree for every fast dynamic body, including
motion introduced by a motor or contact solve after initial prediction. A target's
bullet flag cannot exclude its fixed kinematic trajectory. Upstream dynamic-bullet
ordering remains unchanged. This is coverage for detection; it does not by itself
repair repeated motor contact response.

Native swept sensor admission now checks the TOI state as well as its fraction.
A mesh miss with a default zero fraction must not synthesize an entry. Valid
crossings and initial overlap retain their native classifications.

Focused geometry, scalar/SIMD and race evidence is preserved under
`motion-retirement-20261112-01` in the external validation workspace, including
zero/+2304m target poses, bullet policies and one/eight-worker sensor cases.
The native upstream core suite also passes with the sensor-state correction;
the separately recorded required motor-continuation failures remain open.

## Opt-in native speculative CCD

`WorldID.SetSpeculativeCCD` adds targeted moving-pair prediction to native
stepping. It is disabled by default. The engine enables it with its continuous
world policy; ordinary upstream worlds keep their native scheduling. The normal
velocity and position integrators predict unconstrained motion on copies,
including forces, damping, rotation, locks and speed limits. Shapes whose motion
exceeds the native safety-factor extent threshold query a temporary swept-bounds
tree; moving meshes always participate because their inner extent cannot safely
represent a thin surface. Candidate pairs are deduplicated and sorted before
the native time-of-impact call. Sensors and collision filters retain their roles.

An upcoming hit supplies a native contact manifold to the normal constraint
solver. Future contact generation uses nearby pair coordinates and private
future AABBs, retaining mesh features/materials and avoiding distant-world COM
rounding. Contact anchors are returned to their start orientations and carry
the initial separation along the predicted normal. Response, friction and
equal/opposite impulses remain solver-owned. This adds no adaptive time steps,
global penetration certificate or manually applied push impulse. Native static
sweeps remain separate. Portable compounds use individual native convex leaves;
direct native CompoundShape predictive pairs keep upstream coverage.

Nonconvergent TOI, absent manifolds and incompatible rotating predictive planes
are explicit errors. `StepObserved` still returns the attempted step's owned
body/contact sample before propagating the error; a transactional engine must
fault the complete frame. Raw Step callers must check `SpeculativeCCDError`.
Pre-solve rejection is a valid contact filter, and its callback receives world
coordinates. Predictive manifolds and native pair-begin notifications do not
establish geometric touching or a gameplay hit. The adapter filters separating
zero-impulse contacts and observes sensors independently.

`SpeculativeCCDStats` counts unique swept candidates, filtered moving-pair TOI
calls and predictive manifolds for the attempted step; it excludes all built-in
post-solve continuous sweeps. Upstream recording refuses this mode because the recording
format does not encode the policy. Engine portable checkpoints reconstruct it
from their versioned world configuration instead.

Regressions cover fast crossing spheres, translating/rotating meshes, sleeping
targets, common motion, perpendicular crossing paths, filters, pre-solve
rejection, contact reuse, material/triangle identity, nonzero local COM, callback
coordinates at 0 and +/-2304m, force-duration parity and worker repeatability.
Focused immutable-source scalar, SIMD and race checks are retained under
`speculative-geometry-20261112-01` in the external validation workspace. These
checks do not qualify the full workload or every solver-induced acceleration.

## Native post-TOI contact response

The pinned upstream C `src/solver.c` clips a time-of-impact pose but retains its
impact velocity for the next contact solve. The pinned `contact_solver.c` and
`contact_solver_wide.inl` do not distinguish that handoff from an ordinary soft
overlap constraint. A 10mm-radius sphere moving at 400m/s through a 20mm wall is
detected and clipped to X=-0.015m, then the following soft solve integrates to
X=+0.071274m before relaxation removes its velocity. This behavior is inherited
from upstream, not a missing Go translation.

Native continuous stepping now uses a hard normal-velocity constraint for
closing contact points whose participating body had a TOI in the previous step.
The existing bounded recovery bias, accumulated impulses, friction, restitution
and equal/opposite dynamic-body response remain in the ordinary solver. The
marker is sampled during preparation, before integration clears transient body
flags. Separated speculative contacts retain their original bias. Scalar
overflow, four-wide and generated eight-wide kernels implement the same rule.
There are no extra steps, swept-pair scans, gameplay impulses or query tolerance
changes. Non-TOI contacts retain their original arithmetic.

Regressions cover the small fast sphere at 240/80Hz and one/eight workers,
restitution/friction, dynamic-target momentum at 1:1/1:10/1:100 mass ratios,
simultaneous floor support, overflow constraints, ordinary contact parity and
worker-repeatable falling ragdolls. Old pinned-C golden trajectories change at
TOI contacts. `testdata/golem_post_toi` contains independently generated corrected
C references, the exact C patch, compiler/options/hashes and baseline comparison
provenance; original upstream fixtures remain unchanged. Before applying the
patch, the same compiler reproduces original text/operation/registry references
and determinism hashes. Corrected C one/four-worker output agrees with Go;
raw recording seed-snapshot padding is excluded under the original fixture's
comparison contract. Production remains `CGO_ENABLED=0`; C is offline evidence.

This fixes the demonstrated free-impact handoff, not arbitrary multi-contact
crushing. A fast small bullet hitting a thin dynamic plate backed by a static
wall still exposes insufficient native one-pass contact propagation. The failing
fixture and iteration diagnostic are retained under the external validation
workspace; no tolerance or global-step change masks that qualification gap.

## Additive query extensions

- Motion traversal uses caller-owned small proxy arrays and nonescaping compound
  callbacks. Per-call admission/contact scratch is reused across microsteps;
  observer samples retain independent body/contact/manifold storage. Allocation
  regressions cover mesh/compound casts and retained contacts. These changes do
  not reduce geometry traversal, alter solver cadence, or establish capacity.
- `ShapeID.CastMotion` reads both body trajectories with linear origins and
  shortest-arc slerped rotations. Full rotational bounds and existing leaf BVHs
  retain child/triangle identity. Conservative advancement uses support-plane
  lower bounds and reports nonconvergence instead of clearance. Exact initial
  touching/penetration remains distinct from its positive tolerance band.
  Near face contact, existing manifold normals can resolve a GJK witness that
  is no longer a separating plane. A stalled representable fraction gets a
  geometry probe bounded by one quarter of the query tolerance; an unresolved
  probe remains an explicit error. Fixed-substep resting hull/mesh regressions
  cover these cases in addition to the large-displacement fixtures.
  Triangle/triangle and one-sided rotating triangle queries explicitly fail.
  `MotionBounds` exposes the complete swept bound for caller candidate indexing.
- `WorldID.PreciseCastShape` uses geometric conservative advancement with a
  caller-selected distance tolerance, independent of the solver's rest gap.
  This fixes the approximately 5 mm rounded-shape sweep bias for Golem queries
  without changing upstream `ShapeCast`. Nonconvergence is an explicit failure.
  Focused regressions cover capsule/box distance and sphere casts at origin,
  Â±768, Â±2304 and near the Â±4096 metre coordinate envelope.
- `ShapeID.ClosestPointFeature`: bounded closest points on primitive solids,
  triangle meshes, heightfields (including holes), and baked compounds. Results
  include child/triangle/local feature identity and user material identity;
  equal-distance ties have an explicit ordering.
- `ShapeID.CapsulePenetrations`: caller-buffer contacts including deep hull and
  triangle core overlap, using the existing collision manifolds. Returns the
  full required contact count so overflow cannot masquerade as a complete result.
  One-sided/two-sided triangle behavior is explicit. Contacts are individual
  constraints, not a single global minimum translation for a concave scene.
- `ShapeID.ProxyPenetrations`: equivalent contact results for spheres, capsules
  and unrounded full-dimensional convex proxies (including rotated boxes).
  Convex proxies cook a temporary hull; rounded or degenerate proxies fail.
- `ShapeID.PairPenetration`: the deepest leaf contact, A-to-B normal, witnesses,
  per-side features/materials, and exact touching/penetrating state. No solver
  slop is subtracted. Triangle/triangle pairs explicitly remain unsupported.
- `QueryFilter.IgnoreShapeMask`: opt-in query visibility independent of solid
  collision masks; the requested category mask is always enforced.
- `QueryFilter.BackFaces`: opt-in two-sided ray/shape casts for mesh, terrain and
  compound leaves. Original `ShapeCast` numerical margins, fraction clipping and
  initial-overlap behavior are retained. The stale upstream ShapeCast comment
  now describes the actual fraction-zero initial-overlap result. OverlapShape
  remains an unoriented candidate query; ProxyPenetrations supplies side policy.
- Deep capsules crossing a cooked coplanar seam use face contacts when adjacency
  identifies an artificial flat edge. MeshDef.IdentifyEdges must be enabled.
  Reflected geometry and reverse-side queries preserve edge identity/flatness.
- `ComputeHeightFieldQueryAABB` conservatively includes compression/float32
  rounding error. Internal world bounds, terrain sweep traversal and new queries
  use it. Legacy `ComputeHeightFieldAABB` and cooked source bytes stay unchanged.
  The C shape golden's single heightfield-AABB line checks conservative bounds
  within the error budget; every other C line and registry remains byte-exact.
- `MarshalHullData` and `MarshalMeshData` return owned cooked backend images for
  versioned artifacts. They accept only geometry built by this package, and do
  not introduce a parser for untrusted images or a portable mesh format.
- Queries reject invalid/stale inputs and locked worlds. They read current poses,
  apply no filters and may inspect disabled-body geometry. They require the same
  external tick ownership as the rest of the library.

Feature identifiers are valid only for unchanged cooked geometry, not durable
content IDs. No new query is currently added to upstream record/replay: callers
must record their inputs/results separately when reproducing gameplay queries.
Flagged queries explicitly reject upstream record/replay because its format has
no fields for the extensions; default recorder bytes are preserved. Engine query
recording must retain the independent contracts. One-sided rotational queries,
triangle/triangle penetration, rounded generic convex penetration, snapshot query
views, solver qualification and cross-platform runtime execution remain separate
work. No solver parity or workload qualification is inferred from unit tests.

## Observed native stepping

`WorldID.StepObserved` performs exactly one native `Step(dt, 1)` and copies body
paths, contact manifolds and events for a locked, read-only observer. Constraint
passes are explicit and default to the upstream 1/1 values. It does not perform
global motion admission, geometric path certification, adaptive subdivision or
an additional penetration check. Native world CCD remains independent of this
observation seam. Observer failure returns after simulation; transactional hosts
must reject the whole frame without rewinding an individual body. Existing
moving-mesh cache invalidation remains necessary before collision detection.

Focused tests compare the observed and ordinary native paths, force/torque and
elapsed time, retain owned contact data, and verify invalid-input rejection and
post-step observer failure. This observation seam is not a qualification claim
for native CCD coverage or workload capacity.

## Opt-in motion admission

`WorldID.StepMotion` subdivides a requested duration, predicts both moving bodies,
and uses the ordinary solver for every contact impulse. Admission recomputes
semi-implicit acceleration after reducing time and bounds near-contact predicted
free motion to one quarter of the speculative distance. It does not shrink this
time budget toward zero as penetration approaches its allowed bound: a finite
solver step is necessary for contact recovery. Actual-path and endpoint checks
still enforce the unchanged penetration bound. Its casts target geometric contact,
using contact distance only as an early stopping accuracy; unlike public motion
queries, they do not require intersection with an inflated tolerance band.
Actual solver trajectories are
checked afterward, including every convex/triangle leaf, so unpredicted joint or
gyroscopic motion cannot silently pass a new obstacle. Conservative unresolved
paths, excessive overlap and work caps fault the enclosing frame; this is not a
rollback or a guarantee that every motor command succeeds. Existing penetration
may recover within a monotonically decreasing initial depth bound. Kinematic
crush prevention remains a host transport policy; an unresolvable crush faults.

The default upstream `Step`, solver CCD, recording format and arithmetic remain
unchanged. This extension preserves external forces and torques over internal
microsteps, copies every microstep's body-origin poses/manifolds/events, and locks
the world during observation. Samples omit static bodies. Actual microstep and
candidate-pair counts are returned. Moving bounds use sweep-and-prune; dynamic
shapes query the existing static tree. Dense moving overlap can still be costly,
and these tests are not a capacity qualification.

For moving meshes, the opt-in path invalidates the upstream world-space triangle
cache before each solver step. Otherwise a stationary passenger can retain an
empty triangle cache while the mesh rotates into it. Motion admission is
two-sided, but the ordinary mesh solver still obeys authored triangle winding.
Dynamic concave geometry and arbitrary rotating-mesh equivalence remain
unqualified. Default settings use a 1 mm solver admission contact distance,
independent of caller-selected precise query tolerances and a separate 1 cm solver
penetration limit, 0.01 rad maximum rotation and a 2,048 microstep cap per call.
The admission distance exceeds a float32 position ULP at Golem's Â±4,096 metre
envelope; that comparison alone is not a geometry-error qualification. It does
not inflate placement or geometric query results.

## Validation

Focused regression tests cover deep/initial overlaps, exact touching versus
positive gaps, rotated convexes, both pair orders, witnesses, mirrored triangle
seams, compound/material/feature identity, terrain holes and quantization,
buffer overflow, destroyed handles, invalid inputs, independent query masks,
backface casts and unchanged initial-overlap cast behavior. Motion fixtures cover
crossing dynamics, translating mesh push, a rotating mesh striking a stationary
passenger, exact force/gravity duration, sensor entry/exit retention, braking,
initial overlap recovery, crush failure, and explicit rejection of motor-driven
crossings hidden by initial contact with a different compound leaf. Full upstream tests
also check C golden compatibility and compile-time no-FMA behavior on amd64 and
arm64. Test logs, caches and temporary files belong under
`D:/Demiurgos/tests/physics-validation/box3d` (caches at its parent), outside Git.

## Scalar mesh transform specialization

The default scalar lane backend now transforms candidate mesh triangles directly
instead of copying four-lane vectors through each multiplication and addition.
The multiplication/addition parentheses, float32 rounding, inclusive culling
boundaries, triangle order, SAT-cache clearing and all manifold policies are
unchanged. This does not reuse stale manifolds, skip candidate geometry, change
solver slop, or alter the existing SIMD backend. Moving-mesh cache invalidation
remains the separate motion extension's responsibility.

`TestGolemMeshScalarMatchesWideTransforms` checks bit equality against the original
wide expression across 2,000 seeded input batches; the boundary/cache regression
checks inclusive contact culling and survivor order. The full upstream scalar
golden/determinism suite and no-FMA compile guard pass under Go 1.27.1. The existing
`GOEXPERIMENT=simd -tags box3d_simd` backend also passed its upstream suite before
this specialization; build experiments and target CPU requirements must remain
explicit in qualification manifests. No workload performance pass is implied.

## Query scratch and deepest-contact reduction

`ShapeID.ProxyPenetrationDeepest` returns the first deepest result in the existing
`ProxyPenetrations` traversal order, including exact touching and one-sided
backface behavior. It retains one result even when a dense mesh produces many
contacts; callers do not allocate and retry an all-contact buffer. Both APIs use
the same collision/manifold path. Convex proxy cooking and internal geometry
traversal can still allocate; this is not an allocation-free query guarantee.

Proxy penetration and precise world casts now pool per-call callback state,
clearing caller references before returning it. The cast leaf math, candidate
ordering, child/triangle tie ordering, callback clipping and failure semantics
are unchanged. Each nested or concurrent reader owns separate scratch state.
Regressions compare sphere/capsule/hull deepest results against overflowing
dense-mesh contact lists, exact touch/gap/penetration, backfaces, invalid inputs,
reentrant clipping callbacks and concurrent readers. Qualification must still
measure the complete current source; no timing or release pass follows from
these allocation changes alone.

## Parallel-joint warm-start hemisphere

The parallel constraint permits free twist around its frame Z axis. The solve
pass selects a consistent quaternion hemisphere, but the upstream prepare and
torque-reporting paths previously used the unflipped orientation. After free
twist passed pi, their Jacobians could reverse against the retained impulses and
inject large tilt velocities. The opt-in world policy
`SetConsistentParallelWarmStart(true)` makes `parallel_joint.go` use the solve
hemisphere for preparation and force reporting too. Golem enables it for every
world, including non-CCD worlds. Upstream defaults and C-reference recordings
remain unchanged. The policy is reset on world creation and lies outside the
upstream serialized layout; native recordings do not retain it. Golem portable
checkpoints recreate the policy with the adapter. This changes solver Jacobians,
without adding movement impulses or changing casts.

`TestGolemParallelFreeTwistKeepsWarmStartHemisphere` continuously twists native-Z
and rotated-Y constraints through several revolutions while applying a transverse
load, checking alignment and finite torque. Engine fixtures also verify that an
upright Y-axis constraint permits yaw while resisting tilt.

## Exact triangle-face touching in geometric queries

Solver-style reciprocal normalization could leave a flat triangle normal one
float32 ULP short of unit length, reporting positive penetration for an exactly
touching capsule. Query-only sphere/capsule face contacts now use a scaled cross
product, direct component division and local plane distance. Poses, geometry and
the calculation remain float32. No overlap tolerance, upstream cast or solver
manifold is changed. Pair queries also retain feature identity and witnesses for
touching contacts, instead of returning a classification with empty identity.
The same local triangle plane bounds approximate edge contacts, so a finite
triangle cannot report deeper penetration than its containing infinite plane.
This covers GJK edge witnesses on a coplanar mesh without treating small positive
penetrations as zero.

`TestGolemTriangleFaceDoesNotInventPlacementPenetration` reproduces the rejected
workload spawn on its authored mesh grid, then tests exact touch, positive gaps,
10 micrometre overlap, and the 0.1/1 mm reference thresholds for spheres/capsules.

## Motion cadence and constraint convergence

`StepMotion` defaults to a maximum 1/240-second internal step, four velocity
iterations and two relaxation iterations. The opt-in counts are bounded at 16;
ordinary `Step` keeps its upstream counts and golden behavior. Additional
constraint passes use the same time boundary and do not integrate positions or
forces again. Only the final relaxation pass accumulates its physical normal
impulse, including scalar, overflow and wide/SIMD kernels, so force reporting and
restitution do not multiply with the relaxation count. A rounding-sized time
remainder is integrated in the preceding admitted step instead of a nanosecond
step that would rescale cached impulses and interrupt sleeping.

A regression reproduces a falling jointed grid that previously spent thousands
of microsteps near 9.97mm penetration. It preserves the server's float32 substep
endpoint arithmetic; four identical literal deltas hid that failure. The fixed
admission keeps the existing 5mm predicted-motion cap, 240Hz maximum delta and
actual geometric validation. Work-limit errors retain the last limiting pair's
depth, bound and predicted closure for diagnosis; no query tolerance is changed.

Actual path validation refines ambiguous leaf intervals against fresh geometry,
with an explicit bounded refinement count (default 8,192). It does not treat a
stale projected normal as fresh penetration or collapse compound children into
a union MTD. The 10mm solver penetration policy has a separate 1-micrometre
float32 classification allowance; reported depths remain unchanged and no
query or placement threshold changes. Initial overlap may recover without
increasing its inherited bound. Exhaustion, real excess penetration and
unresolved motion still reject the whole frame.

Engine regressions cover a dense 5,000-triangle floor with rotating, falling,
jointed boxes at one/eight workers, a sleeping six-body mass-ratio stack,
restitution energy, 100:1 momentum transfer and complete manifold force. These
checks preserve the original contact tuning and do not qualify workload capacity.

## Complete motion contact intervals

`ShapeID.MotionIntervals` retains connected convex-leaf contact intervals, then
unions overlapping children/triangles without collapsing concave exit/re-entry.
Translation uses forward/reverse convex casts. Rotation recursively bounds both
separation and overlap: a support plane certifies separation, while an inscribed
ball in an inner Minkowski support hull certifies overlap. Boundary brackets
enclose geometric contact within the requested distance tolerance. The deepest
manifold point is never treated as a union MTD or an interior certificate.

The result reports caller-buffer truncation and bounded refinement work. More
than 16,384 retained leaf intervals or refinements fails explicitly; unsupported
triangle/triangle and one-sided rotating-triangle pairs do not become misses.
Regressions cover a thin sphere crossing, compound unions and re-entry, rotating
initial/final overlap with a separated middle, hull/hull and triangle/hull motion.
Engine integration replays swept sensor boundaries after the locked solver has
returned, before each retained endpoint, using only private pending contact
history. Accepted shutdown history is unchanged by rejected frames. Normal
sensor-free simulation retains its immediate observer path.

Interval enumeration certifies all swept-bounds leaf candidates directly, rather
than requiring an earlier conservative-advancement hit. That redundant cast could
approach an exact rotational endpoint tangency asymptotically. Public additive
motion casts now use a bounded distance-band search only after rotational
advancement fails to converge. This search distinguishes the positive query band
from geometric overlap and never reports clear on unresolved band evidence.
Solver admission retains its original advancement policy. Adjacent numerical contact fragments
merge only when the entire intervening span is certified within the original
distance tolerance; no tolerance increase or time epsilon is used. Regression
cases cover both tangent endpoints, separated near misses and float32 world
offsets of 0 and Â±2,304m. Translation and upstream default casts are unchanged.

## Analytic precise sphere/triangle sweeps

The additive precise-cast path solves sphere/triangle face, finite edge-capsule
and vertex intersections directly. This avoids stalled GJK fractions on long
casts against real terrain vertices. It prefers the actual geometric contact;
the caller's distance band is only used when the exact cast misses. Tiny edges
that the upstream capsule-ray helper approximates remain on the generic precise
path, and upstream casts/solver semantics are unchanged.

Frozen float32 triangles and queries from the two-tile Unity reference capture
(source SHA-256 `1945a6b09cb71b9757ffe15f93aaf999489e9022f07c75ca4e835858cd575aae`)
are checked against independently calculated analytic roots. At +2,304m, the
remaining strict Unity-comparison discrepancies have Golem distance error below
7 micrometres and world-point error below 0.116mm. Unity's rounded world-witness
normal differs from the geometric face normal in two cases; one Unity distance
is 0.129mm from the independent analytic result. Preserve both comparison records
instead of changing geometric normals or relaxing query thresholds. These checks
do not establish full scene, platform or workload qualification.

## Precise sweeps settle steps lost in rounding

`PreciseCastShape` could advance to within a few micrometres of contact and
then report nonconvergence. The remaining step was too small for float32: added
to coordinates 3 km from the origin, which lie 0.24 mm apart, it left the shapes
where they were until the 64 iterations ran out; added to the fraction of a long
sweep, it left the fraction unchanged. A proxy that carries its world position
in its points is exposed to this whatever its query origin.

Both cases now end in a contact when the shapes still approach each other and
the gap exceeds the caller's tolerance by no more than one float32 epsilon of
the largest length in the calculation: the translation, the relative position
and the two witness points. The hit is reported at the fraction reached. A wider
gap remains an explicit failure. The iteration limit and the tolerance are
unchanged, and the added work runs only where the sweep used to fail, so sweeps
that converged keep their exact results.

`TestGolemPreciseCastSettlesStepsLostInRounding` holds six such sweeps, against
a capsule and a box edge, at 3 km and over 40 m flights, and checks each contact
in float64. This does not improve the accuracy of float32 geometry far from the
origin.

## Native rotational and relative mesh CCD candidates

Native `Step` now includes intermediate rotational geometry in its CCD candidate
bounds. Endpoint AABBs can miss a long body passing an obstacle between its two
endpoint orientations. Rotating geometry is conservatively enclosed by its
centre-of-mass segment and geometry radius; this changes candidate traversal,
not the native TOI algorithm, contact slop or physical geometry. Float32 bounds
include an arithmetic allowance and world-coordinate conversion rounds outward.

Mesh TOI traversal uses both bodies' relative translation and rotation. The mesh
endpoint transform is used for its endpoint-side test, and an endpoint-only
plane rejection is disabled when either orientation changes. Initial backface
policy remains unchanged. Static mesh versus nonrotating shape retains the
original candidate-bound arithmetic. Per-triangle native `TimeOfImpact` still
decides whether a candidate is hit. These corrections can change native CCD
outcomes for previously missed rotational or moving-mesh candidates; they do
not add motion microsteps, post-solve guards or manual response impulses.

Regressions cover a native rotating rod whose impact lies outside endpoint
bounds at 0, +768 and -2304 metres, translating/rotating mesh TOI, common-motion
and backface misses, and sampled intermediate bounds for sphere/capsule/hull
sweeps with nonzero centres of mass. Frozen native-step diagnostics separately
retain translating/rotating kinematic meshes passing passive bodies: those
require CCD scheduling and solver-response coverage beyond this geometry patch.
Dynamic concave simulation remains outside the supported contract. No workload,
platform or complete moving-mesh qualification follows from these regressions.

`testdata/golem_native_sweep` retains independently generated pinned-C reference
outputs after the documented post-TOI contact correction and candidate-bounds
patch. Only affected world/recording/replay/shape and deterministic expectations
select this reference; original upstream and contact-only fixtures remain
unchanged. The C text results agree at one/four workers. This is an explicit
corrected-source comparison, not a claim that unmodified upstream matches.


## Opt-in local coupled TOI continuation

`SetTOIContinuation(true)` replaces the opted-in world's original per-body solid
CCD finalization with bounded, candidate-driven local contact-island response.
It uses the native shape TOI routines, swept broadphase candidates, contact/joint
membership, scalar contact/joint preparation and impulse accumulation. It does
not repeat external force/damping integration, replay warm starts, advance the
world clock per observation, or globally subdivide/recast the world. Defaults
remain unchanged when this capability is disabled. The current contract requires
exactly one native substep; Golem supplies four calls per 20 Hz frame.

The position-only NGS phase follows the structure of Box2D 2.4.1
`b2ContactSolver::SolveTOIPositionConstraints` (native 5 mm linear slop, 0.75 TOI
Baumgarte, bounded correction), rebuilding native manifolds and world inertia
before preparing velocity rows. Only actually admitted impact features replace
positive speculative gap bias with restitution-only impact semantics, including
the restitution fallback. Other island rows retain native speculative behavior.
Eight local joint-first/contact passes reuse native kernels; current-interval
joint accumulators and original force/torque/spring budgets are retained without
applying warm starts again. Newly joined sleeping joints cold-start their stale
cache. Disabled endpoints are excluded. Local spherical joint reaction thresholds
use the impact pose, not the original world's pose.

The earliest-event heap invalidates stale candidates on participant revision.
Relative linear/angular motion determines subsequent CCD eligibility; initially
eligible bullets preserve all-solid-leaf coverage. Native static, sleeping dynamic
and sleeping kinematic trees supplement the owned moving-sweep tree. PreSolve
rejection removes the candidate at its current participant revisions. Native
CompoundShape contacts require flattened convex/mesh leaves for both static and
moving bodies; unsupported native compound admission fails explicitly. Golem's
authoring adapter already flattens compound leaves. Dynamic concave simulation
remains unsupported. Native recording is rejected while continuation is enabled.

`StepObserved` owns common-time poses/velocities and complete geometric contact
samples. Continuation `Contacts` have zero impulse totals. `ImpulseContacts`
contains actual solver-response witnesses, rebased to the sampled body COM, with
`TotalNormalImpulse` deltas reported exactly once. These witnesses do not establish
sensor/geometric overlap. Ordinary fallback retains combined Contacts semantics,
with stale sleeping-contact impulses zeroed using captured current-step solved
graph membership and contact generation. `ImpulseDuration` is the original native
interval even for zero-time impact samples; elapsed sample Delta sums to that
interval. Completed position corrections are observed once, not each NGS iterate.
Whole-step speculative/continuation work totals appear on the first owned sample
only, so early observer rejection still records attempted work.

Native discrete sensor lifecycle remains enabled. The old per-body swept sensor
pass is superseded: callers must replay continuous sensor intervals over the owned
trajectory samples (Golem does so). Native recording/replay does not claim to
represent this opt-in policy. Observer or continuation failure leaves the advanced
native state; transactional hosts must reject/restore the whole frame.

Limits before work/owned allocation: 256 impact events, 4096 local bodies, 65535
local contact rows, 1000000 candidate visits, 65536 position work visits, 1024
owned samples, and 1048576 owned body/contact rows. Exceeding a limit is an explicit
`ErrTOIContinuation`, not a clear sweep. `TOIContinuationStats` reports Candidates,
PairTests, Events, IslandBodies and ContactRows; the last two sum work across
impact solves, not unique world objects.

Focused evidence: supported centered plate masses 0.1 and 1 retain containment
and energy, with maximum wall penetration 3.556022 mm and 0.1505334 mm over 240
80 Hz intervals; motor/static-wall and motor/kinematic-mesh cases remain contained.
Momentum, restitution, force/gravity duration and exactly-once owned impulse samples
pass. Concrete lifecycle checks cover PreSolve rejection, disabled joint endpoints,
sleeping kinematic targets, bullet all-leaf coverage and sleeping impulse suppression.
Local preparation/retained-budget tests cover all native solving joint families.
These checks do not establish full-size workload performance or platform qualification.

Canonical references (algorithm attribution, not unchanged-C parity):
- https://github.com/erincatto/box2d/blob/v2.4.1/src/dynamics/b2_island.cpp#L375-L427
- https://github.com/erincatto/box2d/blob/v2.4.1/src/dynamics/b2_contact_solver.cpp#L761-L789


## Avoid static-cardinality scans and unused TOI workspace setup

Observed start poses and predictive participants enumerate enabled nonstatic
solver sets, including sleeping dynamics/kinematics, then restore stable body-ID
ordering. They no longer traverse the complete body slot array merely to discard
static/disabled entries. Predictive body-ID storage is reused; observation storage
remains owned by its sample.

Continuation checks actual post-solver shape/bullet eligibility before allocating
private body copies, maps or a swept tree. It shares the same shape inner-extent,
angular motion, moving-mesh and bullet-all-leaf predicates as candidate generation.
Moving native compound rejection remains explicit. If no shape qualifies, the
previous no-event publication arithmetic and superseded per-body CCD policy are
preserved without constructing an island workspace. Eligibility is recomputed
from every interval's actual solver output; prior predictive counters never gate
required collision work.

Baseline evidence is the immutable full-count Windows profile
`runs/capacity-profile-20261112-01/cpu.pprof` in the validation workspace. The owner
StepObserved chain accounted for 3.98 s cumulative CPU (native Step 2.16 s,
observer 1.54 s) during a 7.35 s profile window; predictive setup was 0.33 s.
Those attribution values are diagnostic, not an allocation estimate or proof this
optimization alone meets capacity. Focused SIMD continuation/joint controls and
an additional static-heavy participant/no-work-to-fast-impact regression pass.
Full workload improvement remains to be measured on the subsequent frozen source.


## Conservative rounded-shape mesh candidate culling

The existing mesh survivor stage now also culls sphere/capsule triangle AABBs
against the rounded shape's body-local bounds plus the native rounded kernel's
existing `SpeculativeDistance`. Radius/margin arithmetic rounds outward with
`Nextafter32` and retains the existing float32 broadphase roundoff allowance.
This changes no contact, query or solver threshold. Hull culling arithmetic is
unchanged. Scalar and SIMD stages preserve surviving triangle/feature order and
the complete cached triangle index list. Only provably disjoint triangles avoid
the rounded narrowphase call.

Skipped capsule triangles retain their prior separated simplex cache rather than
running GJK merely to refresh it. This is an intentional internal cache difference,
not an omitted valid contact. The original pinned-C mesh-contact fixture includes
these cache bytes, so `OriginalUnculledKernelMatchesC` explicitly exercises the
retained unculled kernel and leaves the C artifact unchanged. The optimized path
is separately compared against that same kernel: full manifold structs, contact
features/order, material values, query bounds and retained impulse matching are
identical over repeated forward/reverse sphere/capsule motion on a rotated,
mirrored nonplanar mesh at +2304/+768 coordinates. Outward bounds, existing
scalar/wide survivor tests and motor/static-wall/kinematic-mesh controls pass.

Read-only reference dependency audit found no other mesh-cache digest comparator:
leaf manifold goldens call unchanged leaf kernels; world/replay state hashes cover
body poses/velocities; recording-C comparison skips the native seed snapshot.
Native snapshot layout and triangle cache serialization are unchanged. This audit
is not a claim that an unexecuted full reference suite passed.

Profile support: `capacity-profile-20261112-01/cpu.pprof` attributes 1.04 s
cumulative CPU to `CollideTriangleAndCapsule`, within 2.77 s of mesh contact work.
The optimization's workload effect remains unmeasured until the next coordinated
frozen-source run. Focused evidence is retained in `native-rounded-cull-20261112-01`;
no broad matrix, timing workload or reference regeneration was performed here.


## Bounded rounded-contact storage and cached triangle metadata

The rounded mesh contact kernels emit at most one sphere point or two capsule
points per triangle. Their temporary point buffer now uses that bound plus the
minimum headroom required by the unchanged four-free-slot survivor-loop guard;
hull clipping retains its original 32-point capacity. No triangle or valid
contact is dropped to enforce the reduced allocation. A focused regression runs
the actual rounded kernels at their maximum point output through the final
triangle, including single-triangle and full 512-triangle buffers.

Surviving mesh vertices are already present in the transformed survivor buffer.
The second pass now reads only triangle indices and edge flags, preserving native
mirrored winding and inverse-concavity mapping without reconstructing vertices.
Height-field geometry handling, contact recycling policy and all contact thresholds remain
unchanged. The retained original kernel uses its original allocation and complete
triangle reconstruction; the pinned-C fixture remains unchanged. Optimized versus
original full-manifold, material, feature-order and impulse comparisons therefore
cover both new changes as well as the earlier conservative rounded cull.

Native continuation eligibility still computes its original angular chord and
thresholds. Only when that computed chord is exactly zero does it avoid evaluating
the rotation radius multiplied by zero. Nonzero rotation follows identical
arithmetic and conservative eligibility.

Profile motivation is `capacity-profile-20261112-02/cpu.pprof`: mesh contact point
buffer allocation/zeroing accounts for 0.64 s CPU and repeated triangle extraction
for 0.41 s across the captured full workload. Those attribution values are not
predicted latency savings. Focused evidence belongs in
`native-mesh-storage-20261112-01`; workload impact requires a later frozen run.
