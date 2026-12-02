# Stage 3: configuration-space RRT-Connect

Implemented locally, 2026-11-30. Typed Rust models and the local viewer do not establish
the current course service/action contract or hosted grading interface.

## State, ranges, and metric

`motion::PlanarState` contains `[base_x, base_z, rotation_about_Y, joint_values...]`.
Joint order is `Robot::movable_joints()`, including every movable joint on every branch.
Values must be finite, have the correct dimension, and lie in explicit search ranges.
Forbidden base coordinates have no entries; conversion creates exactly zero Y translation
and X/Z rotation. Importing a `Configuration` rejects even tiny forbidden components,
without projection/clamping. Y rotation is extracted into its principal interval using
atan2; joint values are copied unchanged.

Distance is raw unweighted Euclidean norm over ALL entries (hypot accumulation), angles
in radians, with no wraparound shortcut. This is the local mixed-unit policy; verify a
future course metric before changing it. Steering enforces finite `0 < step <= 1`, with
a conservative roundoff margin, exact target snapping, and numerical-stall rejection.
Home is an exact zero vector, not a pose inferred from a renderer.

`RobotSpace::model_ranges` derives base X/Z and bounded-joint intervals, requiring an
explicit Y-rotation interval and one finite interval per continuous joint. `RobotSpace::new`
may narrow ranges or lock dimensions using equal endpoints. Ranges must fit world/model
limits and have finite aggregate diagonal. Each sampled dimension consumes one RNG draw,
including locked dimensions. Missing prismatic bounds are never invented.

## Shared engine and bounded work

`search::Engine` implements the two-tree algorithm, nearest scan, Connect, reconstruction,
work/node caps, and cancellation. `rrt::Planner` and `MotionPlanner` provide 2D and robot
adapters. Existing 2D APIs, accepted paths, and work totals are retained.
Each tick resumes at most ONE outer RRT-Connect attempt, stopping at its boundary even
if budget remains. A long attempt suspends and retains its target. All edge/FK/collision
work is resumable, including nearest scans and path reconstruction.

State sampling, steering, metrics, and node copying cost O(D) for D dimensions. A robot
pose job initializes O(D+L) state for L links, then a quantum computes ONE link transform,
tests ONE link/sphere pair, or advances a cursor. These are operation budgets, not
hard real-time guarantees; allocation, endpoint validation, cloning a request snapshot,
JSON serialization, and drawing have their own costs. No callback runs many outer attempts.

Defaults: step 0.4, tick budget 128, total work 2,000,000, node cap 10,000, edge resolution
0.05. Resolution must lie in `[0.0001, 1]`; a <=1-unit extension checks <=10,000 poses.
Intermediate states cover every DOF and include the exact endpoint. FK and collision
use stage 2's shared per-link math and box/sphere predicate. A hit traps the edge;
arithmetic failure yields terminal `Status::Failed`, never a free edge. Partial paths
remain hidden unless status is Solved. Terminal ticks do zero work.

Finite edge samples DO NOT certify continuous swept collision freedom. Independent tests
sample returned paths more densely (0.005 units). Boxes remain conservative geometry;
self-collision, triangle/mesh tests, and swept-volume detection are not implemented.

## Request and playback behavior

`MotionPlanner::new` snapshots the current pose and validates its planarity, dimensions,
ranges, limits, and collision, plus the all-zero home. Invalid/colliding home fails before
search. Identical valid endpoints yield one node. Roots retain Start/Goal identity while
roles swap. Reconstruction produces an ordered start-to-home path with one meeting point.

`PlanningSession` owns display state separately from the captured start. A running search
returns Busy to new plan requests; display movement cannot change its roots. A NEW
ACCEPTED request replaces old trees/path and resets traversal; a rejected invalid request
leaves an existing plan intact. `motion_plan()` is read-only. `step_path(true/false)` clamps
the cursor and assigns the complete selected configuration directly, without joint
controllers or hidden interpolation. Search cancellation is separate from any future
Follow Trajectory action protocol.

## Fixtures and live inspection

`arm` locks base Z/Y-rotation and searches X plus one folding joint. Both endpoints have
joint zero; the sphere at X=-1 blocks every base-only passage, so the arm must fold,
cross, and return to zero. `mixed` has a five-link branched robot and six searched DOFs:
base X/Z/Y-rotation, shoulder, continuous elbow, and prismatic tool. Neither is a current
course-provided asset.

```sh
make robot-demo                       # arm; http://127.0.0.1:8766/
make robot-demo ROBOT_SCENE=mixed      # stop the first server before switching
make robot-export SEED=42             # output/robot-plan.json
python3 test_support/check_robot_plan.py
python3 test_support/check_robot_viewer.py
```

The live `robot_plan --serve PORT arm|mixed` example binds loopback only. The browser
requests Rust ticks asynchronously one at a time; JavaScript performs no planning/FK/
collision. `m` requests a plan, `n`/`b` directly traverses it. Sliders move display state,
breadcrumbs/path are highlighted, and detected collisions identify a link. Controls use
a serialized request queue and support clamped endpoint playback even after moving the
display independently. Busy/input errors remain visible until another user command.

PRIVATE DEMO routes: GET `/`, `/state`; POST `/plan`, `/tick`, `/pose`, `/initial`,
`/next`, `/previous`. Plan body is a decimal u64 seed; pose body is a comma-separated full
state. This is HTTP for local inspection, not rosbridge, the course 2D RRT Service, or
Follow Trajectory. The small server caps headers/bodies, applies read/write timeouts,
closes connections, and recovers from invalid/disconnected clients. Port 0 is supported
for isolated integration tests. No course `make run` or submission contract is invented.

`--export SEED arm|mixed output.json` writes model/range/world metadata, initial display,
all trees, ordered `motion_plan`, and per-tick reports through the same session/core.
Seeds are strings to preserve u64 precision. Independent Python derives FK and world-space
closest points for every tree edge and denser path samples over eight seeds per fixture.
Live HTTP tests cover locking, snapshots, bounded ticks, direct traversal/clamping, stale
plan reset, collision feedback, invalid requests, and recovery. RRT-Star, stage 4 broad
asset testing, current course integration, and hosted verification remain outstanding.
