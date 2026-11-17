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
