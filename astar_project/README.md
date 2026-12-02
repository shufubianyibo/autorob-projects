# AutoRob A* and MBot navigation

This project runs a C++ publish/subscribe hub, heap services, and a four-connected
A* planner. `make build` builds offline; `make run` serves newline-delimited
TCP/JSON on `127.0.0.1:9095`. `make map` publishes the course example map.
`make test` runs the existing course regression suite.

## MBot Bridge

The command-line frontend in `scripts/mbot_bridge.py` connects to an MBot's
WebSocket server, reads `SLAM_MAP` and `SLAM_POSE`, publishes the converted map to
the local planner, calls `/plan_path`, and validates the returned path. With
`--execute`, it sends `CONTROLLER_PATH` and polls the SLAM pose until arrival or
timeout. It uses no ROS or LCM libraries. The external MBot connection is
WebSocket JSON; the existing local gateway remains TCP/JSON.

Prerequisites: Python 3.10+, a C++17 compiler and Make, a running MBot Bridge and
SLAM on the robot, and network access to its port (default `5005`). Install the
optional Python dependency once, separately from the offline C++ build:

```sh
python3 -m venv .venv-mbot
.venv-mbot/bin/python -m pip install -r requirements-mbot.txt
make build
make run
```

In another terminal, enter the robot's IP or domain and the goal's **SLAM map
coordinates in meters**. The default operation fetches and plans, then prints
the controller payload without sending it:

```sh
.venv-mbot/bin/python scripts/mbot_bridge.py --host robot.example.edu --port 5005 --goal -0.16 0.37
```

To drive the robot along that route, run:

```sh
.venv-mbot/bin/python scripts/mbot_bridge.py --host robot.example.edu --port 5005 \
  --goal 1.36 -0.94 --robot-radius 0.20 --execute
```

Use a dedicated runtime for MBot navigation: do not run `make map`, other map
publishers, or concurrent navigation clients against it. The course gateway has
one shared map and does not provide transactional map-and-plan operations.

The adapter base64-decodes row-major signed int8 map cells. Negative values become
free; zero (unknown) and positive values become blocked. Verify that this sign
convention matches the real robot map before driving. Origin and resolution are
preserved. Blocked cells and map edges are expanded conservatively for a circular
footprint. Set `--robot-radius` to an enclosing robot radius **plus desired
clearance**; `0.20 m` is a configurable starting value, not a measured MBot size.
The planner returns cell centers, so the navigation target is the goal cell's
center. Waypoint headings are in radians along the next segment; final heading
matches the preceding segment. The client doesn't enforce a final robot heading.

If an endpoint is rejected, inspect the map and pose without starting the local
planner or sending any path/velocity command:

```sh
.venv-mbot/bin/python scripts/mbot_bridge.py --host robot.example.edu --port 5005 \
  --goal 0.4 -0.3 --diagnose
```

The report identifies the start and goal cells, their raw signed occupancy,
whether clearance excludes them, the nearest unknown/occupied cell, and map
bounds. `--goal 1.0 0.5` is an absolute SLAM map location, not a displacement
relative to the robot. Diagnose before changing the footprint radius; reducing
it can admit routes that the real robot cannot fit through.

If the **start** is raw-free but rejected, the robot is near an occupied or unknown
cell under the configured footprint model. `actual_point_clearance_m` measures
from the reported pose to the nearest blocked cell square or map edge;
`actual_disk_fits` compares that distance with your configured radius. The grid
check is more conservative because it covers positions throughout the start
cell, not just its center. `grid_radius_upper_bound_m_exclusive` is a geometric
diagnostic, **not** a suggested robot radius. If a disk fits but the cell still
fails, move to a location with more margin for the grid representation.

Measure a circle enclosing the robot's footprint about its reported pose reference
point and add your desired clearance, then pass that value with `--robot-radius`
on every navigation command. The default is not hardware calibration. If the
measured radius does not fit at the current start, reposition the robot in more
open space and retry. If the reported obstacle is not real, inspect the SLAM map
and localization. The client does not clear obstacles, relocate the reported
start, or reduce the footprint automatically.

`--timeout` bounds connection/read and planner waits (default 5 seconds).
`--navigation-timeout` defaults to 120 seconds; `--poll-interval` to 0.25 seconds;
`--goal-tolerance` to 0.05 meters from the final cell center. A fresh pose is read
before path publication, and a changed start cell aborts the operation. Missing,
stale (reported by the Bridge), invalid, or timed-out reads abort without sending
a path. After a path send is attempted, an interrupt, monitoring error, or navigation
timeout triggers a best-effort zero-velocity command. A separate command is:

```sh
.venv-mbot/bin/python scripts/mbot_bridge.py --host mbot.local --port 5005 --stop
```

The Bridge sends no publish acknowledgment: a successful send doesn't prove the
controller accepted a path or stop. Whether zero velocity cancels an active path
is unverified in the supplied specification. Planning uses one map snapshot;
there is no dynamic obstacle detection or automatic replanning. Real hardware
behavior still requires validation on the MBot.

## Docker launcher

```sh
bash launch_mbot_docker.bash --host 192.168.1.42 --port 5005 --goal 1.0 0.5
bash launch_mbot_docker.bash --host 192.168.1.42 --port 5005 --goal 1.0 0.5 --execute
```

This builds the image, starts a dedicated C++ runtime inside it, waits for readiness,
and runs the MBot frontend. The container is removed on exit; interrupts are
forwarded to the frontend so it can attempt a stop. No inbound ports are needed.
Use a robot address reachable from Docker's network; mDNS names such as
`mbot.local` may require using the numeric IP instead. The first image build
requires network access for its base image, compiler packages, and Python package.
The repository contains no FK launcher, so this launcher is standalone.

## Verification and scope

```sh
.venv-mbot/bin/python -m unittest discover -s local_tests -p 'test_mbot_bridge.py' -v
make test
```

The MBot tests use a local mock WebSocket server and the real C++ planner, including
error/timeout cases and path publication. They do not drive hardware. The separate
instructor requests for RX200 rosbridge support, robot descriptions, and a graphical
FK frontend are not implemented by this MBot adapter.

## Autonomous exploration with existing SLAM

`scripts/mbot_explore.py` chooses scanning destinations automatically. It reads the
robot's existing SLAM map and pose, detects free/unknown boundaries, evaluates
reachable viewpoints with a 360-degree occlusion-aware sensor model, and calls
our C++ `/plan_path` service. It executes short path segments and checks updated
maps between and during segments. It does not implement or reset SLAM itself.

Start SLAM on the robot, then `make run` on your computer. Use a dedicated runtime
with no other map publishers. Supply **measured footprint radius plus clearance**
and **usable sensor range**, both in meters. No assumed hardware dimensions are
provided for exploration. For example, set shell variables to your measured values:

```sh
export MBOT_HOST=your-robot-ip
# Set ROBOT_RADIUS_M and SENSOR_RANGE_M to your measured values first.
.venv-mbot/bin/python scripts/mbot_explore.py \
  --host "$MBOT_HOST" --robot-radius "$ROBOT_RADIUS_M" \
  --sensor-range "$SENSOR_RANGE_M" --log exploration.jsonl
```

Without `--execute`, the program selects and plans one destination, prints the
short path, and exits without publishing to the robot. No manually entered goal
is needed. The current implementation assumes a centered 360-degree planar range
sensor; limited-FOV cameras, sensor offsets and blind spots require a different
sensor model before hardware use.

The supplied Bridge specification says that zero velocity **may not cancel an
active controller path**. Verify that behavior on the actual controller before
using autonomous execution. Once verified, enable continuous exploration:

```sh
.venv-mbot/bin/python scripts/mbot_explore.py \
  --host "$MBOT_HOST" --robot-radius "$ROBOT_RADIUS_M" \
  --sensor-range "$SENSOR_RANGE_M" --execute --controller-stop-verified \
  --log exploration.jsonl
```

The flag records your controller verification; it does not implement cancellation.
On failure or interruption during motion, the client attempts a zero-velocity
command. Network loss can prevent that command reaching the robot; this client
cannot replace an onboard watchdog or collision protection. No hardware was moved
while developing this feature.

Defaults: 0.3 m segment distance, 20 s segment timeout, 600 s total duration,
0.25 s polling, 0.5 s scanning wait, and three fresh stable no-frontier scans for
completion. Arrival tolerance honors `--goal-tolerance` (default 0.03 m). A separate check
requires distance reduction of at least the smaller of 2 cm and 20% of initial
distance; a stationary robot cannot pass simply because tolerance is large.
Already-near targets are skipped without claiming motion. Tolerance is independent
of map resolution. Straight sections are compacted to endpoints;
corners are preserved and all original dense path cells remain collision-checked.
`segment_sent` and `segment_progress` events record target distance and tolerance
to distinguish a stopped-short controller from a robot that never moved.
Before sending, small pose changes during planning are allowed up to
`--max-start-shift` (default 0.1 m) only when the entire cell rectangle connecting
the fresh pose to the original path start has footprint clearance. This handles
SLAM jitter across grid boundaries without clearing obstacles or accepting large
pose jumps. The connector remains checked during execution; `start_revalidated`
logs the old and new poses when the grid cell changes.
`--strategy nearest` provides a baseline;
`--strategy gain` ranks estimated new cells per travel distance plus a fixed
0.25 m scan-cost equivalent. Estimates stop at the first unknown cell per ray;
only actual SLAM observations update coverage. This does not guarantee a shortest
whole-maze route.

Map and pose must contain positive advancing `utime` timestamps. Backward timestamps,
changed map geometry, stalled timestamps, invalid starting clearance and failed
paths abort. Identical map contents are allowed if timestamps advance. The bridge
has no session ID or localization confidence: resets that preserve geometry and
monotonic timestamps, or pose jumps from loop closure, cannot all be identified
reliably. Restart the client after resetting SLAM; do not reset mid-exploration.
Map checks are performed at polling frequency, not as a real-time safety loop.

Results distinguish `complete_observable_component`, `unresolved_frontiers`,
`map_boundary`, `plan_only`, and errors/timeouts. Unknown outside enclosing walls
can remain unknown. Blocked or exhausted candidates do not count as completion.
A frontier with no new map information is excluded until the map changes; the
cycle/time budgets bound repeated attempts. Logs contain decisions, poses, map
timestamps, paths and results, but not full map snapshots. Mapping output remains
in onboard SLAM; saving/exporting it uses the robot's existing facilities.

Docker supports the same client through the `explore` subcommand:

```sh
bash launch_mbot_docker.bash explore --host "$MBOT_HOST" \
  --robot-radius "$ROBOT_RADIUS_M" --sensor-range "$SENSOR_RANGE_M"
```

Run offline verification with no robot, Python dependencies or running planner:

```sh
make test-exploration
python3 scripts/simulate_exploration.py --maze branches
python3 scripts/simulate_exploration.py --maze loop
```

The simulator reveals hidden maze cells only through finite-range rays blocked by
walls. It uses the same exploration selector and a BFS route on the partial map;
real operation uses the existing C++ A*. The fixtures test coverage, not real SLAM
noise or controller dynamics. On these fixtures both strategies observe all free
cells; the gain strategy travels 2.7 m versus 3.2 m on the loop, and both travel
2.5 m on the branching fixture. These small deterministic results are not a general
performance claim. Global frontier-tour optimization is deferred.

Implementation plan: `agent-notes/MBOT_EXPLORATION_IMPLEMENTATION.md`.
Research design and references: `agent-notes/MBOT_EXPLORATION_DESIGN.md`.
Algorithm references: [Yamauchi's frontier exploration](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf),
[explore_lite](https://github.com/hrnr/m-explore), and
[receding-horizon next-best-view planning](https://github.com/ethz-asl/nbvplanner).
This implementation adapts the concepts without copying their source code.

### Reducing stop-and-go exploration

`--step-distance` controls the normal path prefix. Optional `--max-step-distance`
extends it along the initial straight run through already observed, inflated free
cells, ending at the next corner or the configured maximum. All original dense
cells and the start connector are revalidated before and during movement. This
uses mapped free space, not predicted visibility through unknown cells. It does
not change the robot controller's velocity settings.

For example, `--step-distance 0.15 --max-step-distance 0.4` permits longer straight
segments while retaining short segments around turns. Use `--scan-wait 0.5` to
reduce deliberate stationary waits only if SLAM updates adequately; restore a
longer wait if mapping falls behind. Continue using calibrated footprint/range.

Decision events report `acquire_s` and `selection_s`; path events report
`planning_s`; progress events report map/pose acquisition time. These expose
latency rather than assuming every delay is controller motion. One multi-source
stand-off search replaces repeated overlapping searches for individual clusters.
