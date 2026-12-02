# AutoRob Project 5: Motion Planning (Rust)

Stages 0-3: a dependency-free Rust library with validated geometry, deterministic sampling,
2D/full-configuration RRT-Connect, full-tree robot FK, and link-box/sphere collision detection.
The planner checks full line segments, caps work per tick, and produces an ordered path.
Robot plans include the planar base and every movable joint, ending at exact zero home.
RRT-Star, the course 2D service, and Follow Trajectory action remain pending.

Requires Rust >= 1.85.1 and Cargo. Build and run without network access:

```sh
make build
make test
make plan-demo SEED=42 SCENE=detour
make collision-demo
make robot-export SEED=42
make demo SEED=42
make fmt
make lint
```

Open `output/rrt2d.html` in a browser to inspect both trees and the highlighted solution.
It is a self-contained replay of Rust-recorded ticks, with pause, speed, step, and seek
controls; it uses no server, network assets, or JavaScript planner. `output/rrt2d.json`
contains the same numerical trace for independent checks. Supported constructed scenes:
`empty`, `detour`, `narrow`, `blocked`. A blocked run displays budget exhaustion and no path.
The default step is 0.5, with at most 128 work units per tick, 300,000 total work units,
and 10,000 vertices. These are local demo settings, not course API requirements.

```sh
python3 test_support/check_rrt2d.py
```

This independently checks exported trees, paths, budgets, replay, and CLI errors across
32 scene/seed runs. For another output file:
`cargo run --offline --locked --example rrt2d -- 42 narrow output/narrow.html`.
The example writes HTML and JSON at the requested location. An exhausted search is a
normal recorded result, not a proof that a general scene has no solution.

Or run `cargo run --offline --locked --example sample2d -- 42` directly. The demo emits
12 CSV candidates in a constructed X-Z world with one circular obstacle. Equal seeds
reproduce the stream. These are samples, not a collision-free route or trajectory.
Invalid seeds/extra arguments exit with an error. `make clean` removes build artifacts.

`make collision-demo` writes `output/collision3d.html` and its JSON data. Open the HTML
to move through 585 discrete Rust-evaluated poses and see a colliding link as red wireframe.
The library accepts arbitrary configurations; this local gallery has a finite pose grid.
Run `python3 test_support/check_collision3d.py` for independent analytic FK/collision checks.
[Robot collision contracts](docs/ROBOT_COLLISION.md) describe topology, frames, geometry,
limits, numerical handling, and the boundary policy. Models currently use typed Rust data;
there is no URDF/mesh importer or current course adapter.

For the live robot planner, run `make robot-demo`, then open
[the local viewer](http://127.0.0.1:8766/). Press **m** to plan and **n** / **b** to traverse
the route. Sliders can move the display during planning. The arm fixture requires folding
to pass its obstacle; `ROBOT_SCENE=mixed` selects the branched six-DOF fixture. Stop the
server before starting another on the same port. This viewer uses live Rust queries;
the earlier 2D and collision galleries are recorded data.

`python3 test_support/check_robot_plan.py` independently validates 16 robot plans with
denser path samples. `python3 test_support/check_robot_viewer.py` starts its own temporary
loopback server to test requests/playback. See [motion contracts](docs/MOTION_PLANNING.md)
for state/metric conventions, scheduling, edge resolution, and remaining collision limits.

[Data contracts](docs/DATA_CONTRACTS.md) distinguish implemented 2D types from future
robot and integration decisions. Internal development logs are excluded from this public source snapshot.

The [current P5 page](https://autorob.org/projects/project5/) does not publish a service/
action schema or P5 archive contract as of November 30, 2026. No course gateway or `make run`
target is provided yet; the examples are local tools, not a graded runtime.
No course API, robot asset format, or hosted pass is implied by the library API.
