# Stages 0-3 data contracts

Updated 2026-11-30. Rust library APIs below are local implementation contracts, not
course service/action messages. Current P5 API and submission details remain unresolved.

## Implemented 2D foundation

- `Point2` contains finite `f64` X/Z coordinates, accessed through methods. Constructors
  reject NaN/infinity. Coordinates use consistent local world-distance units.
- `Bounds2` is a nondegenerate rectangle with finite positive spans and finite diagonal.
  Both minimum and maximum boundary coordinates are valid. Degenerate or numerically
  overflowing rectangles are rejected. Distances between its points remain finite.
- `Disk` is a finite center with finite nonnegative radius. Closed-disk membership is
  blocked, including tangency and the center of a zero-radius disk. Negative radii fail.
- `World2` owns immutable bounds and disks; obstacle access is read-only. Overlap and
  obstacles extending outside bounds are allowed. A free point is in bounds and outside
  all disks. This is a point-robot fixture model, with no footprint inflation, not a
  conversion of any course world. Endpoint validity does not validate an edge.
- `InputError` distinguishes invalid data from a well-formed blocked point. No parser
  turns invalid input into a collision-free outcome. Types expose no unchecked setters.
- `Sampler` uses SplitMix64 and explicit wrapping `u64` arithmetic. All seeds are valid.
  Each `unit()` consumes one integer and maps its upper 53 bits to `[0, 1)`. Each 2D
  `sample()` consumes exactly two draws, X then Z; it never retries blocked candidates.
  Floating-point rounding may reach an inclusive rectangle boundary. `mul_add` makes
  the mapping explicit. The integer stream is fixed; tests pin initial seed-zero values.
  This is for reproducibility, not cryptographic use or a proof of sampling quality.
- The example uses seed 42 by default or one explicit decimal `u64` argument. It prints
  12 candidates from `demo_world()`: bounds `[-5,5] x [-5,5]`, disk center `(0,0)`, radius 1.
  It performs no planning. Keep the recorded seed and draw sequence to replay a run.

## Implemented incremental 2D search (stage 1)

The shared `search::Engine` owns trees, RNG, and resumable state for both adapters.
`rrt::Planner` owns its 2D world through that engine. It does not access
a renderer, socket, keyboard, global robot, or wall clock. Tree array indices are fixed:
0 is Start, 1 is Goal. Swapping roles only changes the active index. A node has a checked
point and a parent index into its tree; parents precede children, so ancestry is acyclic.
Tree/node accessors are read-only. Nearest-neighbor ties favor the first stored node.

`PlannerConfig::new(step, max_work, max_nodes)` requires finite `0 < step <= 1`, positive
total work allowance, and at least two nodes (the roots). Initialization rejects blocked
or out-of-bounds roots. Identical valid roots immediately yield a one-point solution.
Initialization scans obstacles synchronously; this is outside tick scheduling.

`tick(NonZeroUsize)` resumes the current outer iteration and returns work performed,
phase, and status. One work unit is a sample/phase transition, one nearest-node distance,
one disk/segment test, one accepted-node append, one parent hop, or one output node.
Extend starts Connect in the other tree; a blocked attempt swaps roles. Connect preserves
its target and extends along the same ray over later ticks. There is no loop that finishes
Connect or reconstructs a whole path within one primitive. Vector allocations have
amortized cost; the budget is a deterministic operation bound, not a real-time deadline.
Ticks stop at a completed outer-attempt boundary. Callers control how often to tick.
Equal seeds and configuration give the same result
regardless of the tick budget/partition. Timers and rendering are adapter responsibilities.

`Status` distinguishes Running, Solved, Exhausted(Work/Nodes), Cancelled, and Failed
(required edge arithmetic could not be evaluated). Terminal
ticks do zero work. `cancel()` ends only a running search; it cannot revoke a completed
solution. Construct a new planner to reset all trees, RNG, state, and statistics. Only
Solved exposes a path; partial reconstruction never appears as a valid solution.

`steer()` uses Euclidean X/Z distance, snaps exactly to a target within one step, and
returns no progress if finite precision cannot represent a positive displacement within
the limit. A tiny inward roundoff margin prevents oversized steps. It never claims that
two merely close but unequal states are connected. Accepted edges use an analytic
closest-point closed-segment/disk test; tangency is blocked. Scaled relative geometry
avoids squared-distance overflow, with a conservative 16-epsilon scaled clearance margin.
Unrepresentable relative arithmetic/underflow fails closed, which can reject valid edges
in extreme coordinate ranges. This is conservative floating-point geometry, not a proof
of exact arithmetic. Rectangle convexity keeps accepted segments in bounds.

Reconstruction traces both parent chains incrementally, reverses the start half, appends
the goal half, and omits the duplicate meeting point. Every path element belongs to an
accepted tree vertex. The robot adapter now generalizes metric, steering, and collision
over all base/joint DOFs; see [MOTION_PLANNING.md](MOTION_PLANNING.md).

## Local trace/view adapter (implemented, not a course schema)

`examples/rrt2d.rs` runs the Rust planner and writes self-contained HTML plus JSON version 1.
It records every tick, final trees, and the ordered path (null if exhausted). Nodes have
point and parent; frames contain per-tree prefix counts, phase, status, and work. The u64
seed is serialized as a string to preserve values beyond JavaScript integer precision.
Scenes and all strings embedded in the script are fixed internal labels, not user HTML.

`viewer/rrt2d.html` is a canvas replay adapter with both tree colors, highlighted solution,
pause/play, previous/next tick, seek, and speed. It contains no planner implementation.
The solution is shown only on the final Solved frame. Drawing can scan the displayed
vertices; its cost is outside planner tick accounting. The CLI computes the trace before
opening the page; this is not live browser execution of Rust or course trajectory playback.
Changing seed/scene requires regenerating the trace. A viewer can open the generated file
directly without a server. Do not export these local fields as unconfirmed course messages.

## Implemented robot collision contracts (stage 2)

The authoritative local implementation details are in
[ROBOT_COLLISION.md](ROBOT_COLLISION.md). `math3`, `robot`, and `collision` now provide
checked rigid transforms, local geometry boxes, owned topology, complete FK, arbitrary
configuration queries, explicit collision identity, and a local pose-gallery view.
The original policies below are now implemented where described; future planning-only
requirements remain separately identified.

These policies preserve the user's archived-project plan until the current P5 contract
defines its own frames and geometry. They must be rechecked when adapting current assets.

- Local planning world is right-handed, Y-up. The implemented stage 3 base state is X translation, Z translation,
  then rotation about world Y in radians. Y translation and rotations about X/Z are zero.
  Do not interpret a URDF's conventional Z-axis yaw as rotation about Y.
- Implemented stage 3 search layout: `[base_x, base_z, rotation_y, joint_values...]`. The
  implemented collision `Configuration` holds a rigid base transform and a joint vector;
  it can evaluate arbitrary nonplanar base poses. A model
  supplies the explicit stable list of movable joint names; no HashMap iteration order.
  Fixed joints affect transforms but contribute no DOF. All branches must be represented.
- Implemented deterministic depth-first/root-first traversal with child order retained from the
  model. External name-based messages map into that list; an actual P5 ordering wins.
  Position values and transforms are finite, with exact vector dimensions and checked
  bounded joint limits. Name-based external messages remain a future adapter contract.
- Revolute and prismatic joints obey supplied finite ordered limits. Continuous rotation
  has no hard position limits but needs a documented finite sampling interval. Missing
  prismatic ranges require explicit configuration; do not invent them. Use radians for
  rotation and world-distance units for translation, including prismatic axis convention.
- Stage 3 uses raw Euclidean angular differences; wraparound optimization is
  deferred. Validate exact all-zero home against limits and collision. Invalid/nonplanar
  starts fail explicitly, without silently clamping or moving the user's start.
- Implemented rigid transforms use column-major 4x4 matrices: `(row, col) = 4*col+row`, column
  vectors, link-to-world stacks, and explicit world-to-link inversion for collision queries.
  Compose base, joint origin, and joint motion in that order. An imported asset-to-world
  orientation is explicit, not hidden in individual math operations.
- Links now retain explicit local AABBs (or explicitly geometry-free frames).
  `Aabb3::from_geometry` bakes a supplied mesh/geometry box's scale and origin into link
  coordinates. Mesh bounds cannot be inferred from p4 link names. No file assets have
  been converted; a current URDF/mesh importer remains pending.
- Implemented base X/Z checks against the ground rectangle and all link boxes against sphere obstacles.
  Self-collision and whole-robot-within-boundary checks are outside the archived baseline.
  A new current P5 contract may change these policies; record any change before coding it.

## P4 reuse assessment and asset inventory

Read-only reference: `/Users/zeta/Documents/autorob/project4-student-kit`.

| Component | Reuse assessment |
| --- | --- |
| `src/robot.rs` | Owned topology, joint types/origins/axes/limits useful; link geometry not retained |
| `src/kinematics.rs` | Column-major math and chain FK useful; full-tree collision requires base/global transforms |
| `src/gateway.rs`, `src/middleware.rs` | Possible service transport base; no action/goal/cancel/feedback matches found during inspection; action lifecycle must be assessed separately |
| `robots_副本/pan_tilt.urdf`, `dual_arm_cleaner.urdf`, `fetch/fetch.urdf` | Located reference robot assets; geometry/frame compatibility not verified |
| `robots_副本/robot_dual_arm_cleaner.js`, `kineval_cleaner_preview.js` | Located legacy assets; not imported or executed |
| Current P5 world files / service specs / action specs | Not present locally or linked as a current spec on the inspected public P5 page |

No p4 source or assets were copied. Do not import the IK server or its submission archive
wholesale. Preserve attribution/licenses if later reusing source or models.

## Adapter boundary and outstanding decisions

The current public [P5 page](https://autorob.org/projects/project5/) still supplies only
an algorithm label and archived assignment link (rechecked 2026-11-30). We have no
confirmed P5 endpoints, request/response fields, action goal/feedback/result schemas,
timing/cancel/preemption policy, obstacle serialization, or submission build contract.
The course portal previously required sign-in; no authenticated P5 instructions were read.

Implement pure algorithms independently. Add course transport/host adapters once their
contract is established. The local replay already consumes tree/path data while keeping
rendering geometry out of library state. A real Follow Trajectory action is separate from legacy n/b
node playback. Do not create a dummy server or `make run` that implies checkpoint support.
