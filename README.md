# AutoRob — Robotics Projects

C++, Python, and Rust: A* navigation, pendulum-arm dynamics, forward kinematics, and Jacobian-based inverse kinematics.

Coursework portfolio of **Han Sun ([shufubianyibo](https://github.com/shufubianyibo))**. This repository collects source snapshots from local projects so they can be browsed directly from my personal GitHub profile.

## Main projects

### [Jacobian-based inverse kinematics — Project 4](project4-student-kit/)

A Rust runtime that loads robot descriptions from URDF and exposes services for computing robot Jacobians, taking an inverse-kinematics step, and iteratively solving for a target pose. It supports Jacobian-transpose and damped pseudoinverse methods, position-only and full-pose targets, and joint-limit handling during iterative solving. The numerical implementation includes Gaussian elimination with pivoting and rotation-vector orientation errors, without an external linear-algebra or kinematics library.

Start with [`src/ik.rs`](project4-student-kit/src/ik.rs), [`src/kinematics.rs`](project4-student-kit/src/kinematics.rs), and the [project README](project4-student-kit/README.md). The repository includes analytic and finite-difference checks, singularity and orientation edge cases, and TCP service tests.

### [Forward kinematics and robot visualization — Project 3](project3-student-kit/)

A C++ runtime that parses URDF robot trees, combines fixed and movable joint transforms, and publishes local transforms and world-frame matrices. Joint-state input drives revolute, continuous, and prismatic joints. A separate servo and finite-state-machine demo animates a custom dual-arm cleaner, with a browser viewer for inspecting motion.

Explore [`src/transforms.cpp`](project3-student-kit/src/transforms.cpp), the [robot model](project3-student-kit/robots/dual_arm_cleaner.urdf), and the [viewer](project3-student-kit/viewer/). The project connects geometric computation, runtime messaging, and an interactive demonstration.

### [Pendularm dynamics and control — Project 2](pendularm_project/)

A C++17 simulation and service runtime for two- and three-link planar arms, covering numerical dynamics, PID trajectory tracking, closed-form inverse kinematics, goal handling, and timed trials. Python regression and mutation tests exercise numerical behavior and runtime lifecycle boundaries.

The [project README](pendularm_project/README.md), [`src/`](pendularm_project/src/), and [local tests](pendularm_project/local_tests/) provide the implementation and validation entry points.

### [A* planning and MBot navigation](astar_project/)

A four-connected grid planner integrated with a C++ publish/subscribe gateway and a Python MBot bridge. The bridge reads SLAM maps and poses over WebSocket JSON, converts occupancy data, expands obstacles for robot clearance, and validates planned waypoints. Planning and diagnostic modes are available before explicitly requesting robot execution.

Read [`src/astar_node.cpp`](astar_project/src/astar_node.cpp), [`scripts/mbot_bridge.py`](astar_project/scripts/mbot_bridge.py), and the [navigation setup](astar_project/README.md).

## All projects

| Project | Source files |
| --- | ---: |
| [project4-student-kit](project4-student-kit/) | 33 |
| [astar_project](astar_project/) | 31 |
| [project3-student-kit](project3-student-kit/) | 64 |
| [pendularm_project](pendularm_project/) | 51 |

## Running the projects

Each directory is independent. Read its README, build file, tests, and `PORTFOLIO.md` before running. Original course infrastructure, data, or toolchains may be required. This publication checks source packaging; it does not certify that every historical project builds on a current machine.

## Attribution

These are individual and collaborative course projects. Course starter code, supplied tests, and third-party dependencies are included where needed. Original credits and licenses are retained. Each `PORTFOLIO.md` links to the source repository and records its base commit and commit authors when available. Source-file counts include tests and scaffolding and are not a measure of individually authored work. Snapshots were collected on 2026-11-17; original working directories were left unchanged.
