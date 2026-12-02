# Project 3 (Forward Kinematics) — student kit

RX-200 support: [setup and control guide](docs/RX200.md). Run `make rx200`
after installing the optional WebSocket dependency. The viewer accepts the
robot host, port, namespace, and ROS version, displays measured joint feedback,
and forwards explicitly enabled timed arm trajectories through rosbridge.
The original `make run` and `make demo` workflows remain available.

中文复习入口：[项目导读、可能的改错考点与测试写法](docs/中文复习与改错测试指南.md)。
核心 C++ 源码、头文件及关键测试辅助代码中已补充中文设计说明。

动手练习：[Project 3 Bug Hunt（六题、分级提示、可运行检查与独立答案）](practice/project3_bug_hunt/README.md)。

速查：[公式符号 ↔ 函数与代码变量速记表](docs/公式符号与代码变量速记表.md)。

测试选值：[极大/极小、正负等价、边界与 mutation 对照表](docs/特殊测试值与mutation对照表.md)。

考前重点：[最终速记表：transforms.cpp 与三类已公布 mutation](docs/最终速记表_transforms重点.md)。

Current implementation: completed Phases 1–10, including the graded FK runtime,
optional servo/FSM demo, live viewer, local portfolio and tested submission package.
Run `make build`, `make run`, and `make test`. The runtime starts with an empty parameter store on
`127.0.0.1:9095`. Set `robot_description` to URDF text through
`/param_server/set_param`; the loader polls every 100 ms and reports acceptance
through `/robot_state_publisher/description_status`. An invalid description
preserves the previous robot. Subscribe to `/tf` (`tf/tfMessage`) for complete
parent-to-child transforms at 10 Hz, including fixed joints. Publish
`/joint_states` (`sensor_msgs/JointState`) to move revolute, continuous and
prismatic joints. Each message replaces the previous positions: omitted movable
joints return to zero; unknown and fixed joint names are ignored. Rotational
axes are normalized, prismatic axes are used as written, and FK does not clamp
positions to limits. Rotations use unit quaternions and `T_origin * T_motion(q)`.
The incoming `header.stamp` is copied to both output topics. Before joint input,
positions and stamps are zero. Successful robot reloads reset both to zero;
rejected descriptions preserve the current robot, positions and stamp.
Joint-state messages received before any robot is loaded are discarded.

Example JointState payload after loading the cleaner:

```json
{"header":{"stamp":{"sec":1,"nanosec":0}},"name":["left_lift_joint","left_slide_joint"],"position":[0.05,0.08]}
```

Subscribe to `/xform_world` (`xform_world/MatrixTransformArray`) for every
link's world matrix, including the root, at 10 Hz. Matrices use column-major
order; translation occupies indices 12–14. The root defaults to identity.
Publishing `/global_pose` (`geometry_msgs/Pose`) moves the entire robot and
persists across reloads. Each `/tf` snapshot completely replaces the world
node's edges; an empty `/tf` produces an empty world snapshot. A pose sent before
loading is retained. Global pose changes only world matrices; local `/tf` and
joint-state timestamps stay unchanged. Both topics continue publishing without
new inputs, so late subscribers receive current complete snapshots. Phase 6 TCP
tests check full 3D root composition, dynamic joints, steady rates and reloads.
Phase 7 adds fragmented Fetch uploads with both wire lines near 1 MiB, exact
parameter roundtrips, invalid reloads preserving nonzero FK, and a 1,000-joint
chain followed by smaller robot replacements.

Run `make demo` to start the runtime plus the external Python servo/FSM. It loads
the cleaner and `fsm/cleaner.json`, then repeats home → push → retract → lift →
slide → slide_back. Ctrl-C stops the demo and its owned runtime. Port 9095 must
be free. Python 3 and the C++ build tools are required; no Python packages.

The servo publishes every movable joint at about 10 Hz and approaches targets
with gain 4/s. Unlike the graded FK engine, the servo clamps bounded joints to
URDF limits. Send `/joint_trajectory` with `joint_names` and `points`; the last
point supplies targets, and unnamed joints keep their targets. Targets received
before a matching robot loads are retained; shared joint positions survive a
reload, clamped to the new limits. Rejected descriptions leave the servo intact.

Demo services use the standard service-response envelope:

- `/fsm/update_logic`: validate and start a table in the format in `spec/FK_API.md`.
- `/fsm/get_logic`: read the current table.
- `/fsm/set_running`: `{"data": false}` pauses transitions; `true` resumes and
  republishes the current target. Omit `data` to query. The servo continues toward
  its last target while the FSM is paused.
- `/fsm/fire_transition`: `{"transition": "next"}` takes a named transition while running.
- `/joint_state_publisher/reset`: reset bounded joints to limit midpoints and
  continuous joints to zero, updating their targets. Pause the FSM first for manual control.

`/fsm/status` reports the current state, elapsed time, running flag and last
transition at about 10 Hz. The basic FSM is in memory; optional save/load/list
services are not implemented. Edit `fsm/cleaner.json` to change startup logic.
The choreography demonstrates joint-space motion only; it does not lift the base
or simulate contact. The Phase 9 live viewer and local portfolio are available with `make viewer`
at http://127.0.0.1:8001/ and `/portfolio.html`. See `viewer/README.md`
for recording and static website integration; no remote website is deployed.

`make run` still starts only the graded nodes and gateway, with no robot loaded
or source motion messages published. Phase plans and audit/test records are in
`agent-notes/`. `submission.tar.gz` is the Phase 10 source package, including the demo, tests
and local portfolio/video. Recreate it with `./make_submission.sh` (no argument).
The default packages this project root; explicit language arguments package
starter directories instead and should not be used for this completed project.
The archive omits compiled binaries and caches and builds offline with the
bundled C++ dependencies. Linux/course-image execution remains unverified.

The demonstration robot is `robots/dual_arm_cleaner.urdf`: a 30 cm circular
chassis with independent left/right prismatic arms, each with 0–10 cm outward
travel and a 6 cm-wide pusher. `base_link` connects to a fixed `chassis_link`
and two arm links; each arm has a fixed pusher link. At zero configuration,
arm centers are `(0, ±0.075, 0.025)` m and pusher centers are
`(0, ±0.13, 0.025)` m. Every arm/pusher corner is inside the chassis footprint.
The arms sit beneath the chassis; the model omits wheels, guides and actuators.
At the specified maximum travel the outer pusher faces would reach
`y = ±0.235` m, 8.5 cm beyond the chassis radius. This is a geometry calculation,
not a tested physical pushing capability. Nonzero joint transforms are covered
by the Phase 5 TCP tests.

Two bottom step-support chains add six links and six joints, for twelve links
and eleven joints total (six prismatic, five fixed). Each chain is
`base_link → left/right_lift_link → left/right_slide_link → left/right_support_foot`.
The lift joint extends downward along `-Z` by 0–0.05 m; the slide joint extends
forward along `+X` by 0–0.08 m. The foot mount is fixed. Zero-pose lift/slide
origins are `(0.07, ±0.06, 0.035)` m and foot origins are
`(0.07, ±0.06, 0.011)` m. All bottom boxes retract inside the chassis footprint,
above the floor and beneath its underside. The original side arms are unchanged.

KinEval export and preview instructions are in `robots/KINEVAL_README.md`.
The preview offers Retracted, Lifted, and Lifted + forward slide buttons.
Lifted presets explicitly raise the displayed chassis by 5 cm; this is a
schematic configuration, not computed contact, dynamics or climbing behavior.
The Project 3 runtime now computes nonzero FK from external joint states;
the KinEval preset viewer remains separate and does not consume those topics.
Extending support feet does not automatically lift the chassis in runtime FK.

There is no runtime demo loader. With `make run` running in another terminal,
explicitly load the new demo using this standard-library TCP client:

```sh
python3 - <<'PY'
import json, socket
from pathlib import Path
with socket.create_connection(('127.0.0.1', 9095), timeout=3) as sock:
    request = {'op': 'call_service', 'service': '/param_server/set_param',
               'id': 'load-cleaner', 'args': {'name': 'robot_description',
               'value': Path('robots/dual_arm_cleaner.urdf').read_text()}}
    sock.sendall((json.dumps(request) + '\n').encode())
    print(json.loads(sock.makefile('rb').readline()))
PY
```

The reply confirms storage; acceptance is reported separately through
`/robot_state_publisher/description_status`. `make test` verifies acceptance and
both transform topics for the cleaner. The old `robots/pan_tilt.urdf` remains
as a regression fixture.
The parser supports generic trees, validates first visual geometry without
retaining it for rendering, and uses the bundled pugixml XML parser.

`include/{json,middleware,gateway}.hpp` and their matching `src/*.cpp` files
are reused unchanged from the sibling Project 1 `pendularm_project`, retaining
their original namespace. Its license is preserved in
`third_party/pendularm-LICENSE`. No ROS or FK libraries are used.

Everything you need for Project 3, without the rest of the course repo.

- **`docs/PROJECT3_*.md`**: start here. This is the assignment handout: overview, learning
  goals, the checkpoint ("Zero Configuration FK Transforms"), the final requirements, and how
  you are graded.
- **`spec/FK_API.md`**: the exact contract. It covers the node graph (`param_server`,
  `robot_state_publisher`, `robot_world_state_publisher`, and the recommended
  `joint_state_publisher` and `finite_state_machine`), the `/param_server/set_param` and
  `/param_server/get_param` services, `robot_description` and its description status,
  `/joint_states` in, `/tf` and `/xform_world` out, and what `make run` and `make demo` must
  start.
- **`spec/ROBOT_DESCRIPTION.md`**: which URDF descriptions are valid, which elements and
  attributes are read, and the defaults that apply when they are missing.
- **`spec/ROSBRIDGE_PROTOCOL.md`**: the external TCP/JSON transport on `127.0.0.1:9095`, reused
  unchanged from Projects 1 and 2. Project 3 requires your gateway to accept request lines of
  at least 1 MiB, because real robot descriptions are large (see `spec/FK_API.md`).
- **`starter/`**: four alternative starting points (`c/`, `cpp/`, `python/`, `rust/`). Choose
  **one**. Each is a placeholder: a `Makefile` (`build`, `run`, `demo`, `clean`), a `main`
  program that prints a `TODO` line, and a small example of reading a URDF with that language's
  bundled XML parser. The starters include no middleware and no nodes: bring your Project 1
  middleware and write the nodes yourself. See `starter/README.md`.
- **`robots/fetch/fetch.urdf`**: a real robot description (the Fetch mobile manipulator) to try
  your runtime on, redistributed unmodified under CC BY-NC-SA 4.0. See
  `robots/fetch/LICENSE.md`.
- **`make_submission.sh`**: run
  `./make_submission.sh` to package this completed root project into a correctly shaped
  `submission.tar.gz`. Its `Makefile` is at the archive root, which is what the autograder
  expects.

## Test results and mutation checks

`make test` prints one `PASS/FAIL readable test name` line per test. Full build
and failure diagnostics are in `build/test-results.log`; any failure returns
a nonzero exit status. `make mutation-test` checks four deliberate FK/parser
bugs in temporary copies, with details in `build/mutation-results.log`. See
`test_support/COVERAGE.md` for the PDF-to-test coverage map and verification limits.

## Grader-owned runtime tests

The grader starts `make run` before executing each file in `tests/`. This
directory contains five discoverable `test_*.py` TCP-client scripts. They
never bind port 9095, build code, start/stop runtimes, or require an empty store.
They explicitly establish their robot, joint state and global pose; parameter
names are unique. Run them only against a running graded runtime.

`make test` invokes the required `tests/run_tests.py` entry point, which delegates
to the local suite. The entry point does not match `test_*.py` discovery.

Local lifecycle/demo/C++/mutation checks and reusable helpers live in
`test_support/`, outside the grader's test discovery. `make test` still runs
the full local suite and requires port 9095 to be free. `make mutation-test`
also requires a free port and remains a separate, slower developer check.
`make test-grader` reproduces grader execution with one runtime, a 30-second
limit per script, then repeats in reverse order without restarting the server.
Its detailed log is `build/grader-test-results.log`.
