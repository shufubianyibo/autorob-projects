# AutoRob Project 4 — Rust final submission

The runtime serves newline-delimited TCP/JSON on `127.0.0.1:9095`:

- `/param_server/set_param` and `/param_server/get_param`
- `/ik/robot_jacobian`
- `/ik/solve_robot_step`
- `/ik/solve_robot`

## Build and run

```sh
make build
make run
```

Run these from the extracted project root. No arguments, environment variables or network
are needed. Cargo builds offline with the lockfile and bundled source in `vendor/`, selected
by `.cargo/config.toml`. The declared minimum Rust version is 1.85.1; local testing used
Rust 1.87 on macOS. There are no external kinematics or linear-algebra libraries.
`make clean` removes Cargo build output.

The runtime starts with no robot loaded and no joint-state publishers or subscribers.
Load the URDF string through `/param_server/set_param` as `robot_description`.
Each IK response, including errors, reports the matching `description_version` (0 before
any load). Valid and invalid models are cached by version. The newest invalid description
is rejected until a valid replacement is set; the parameter server stores arbitrary JSON.

## IK behavior

Requests use the exact fields in `spec/IK_API.md`. All calculations use the root-link frame.
The Jacobian has N rows of six values, in root-to-tip movable-joint order; fixed transforms
contribute to FK and other branches are excluded. Omitted joint positions are zero.

Both step and solve support `JacobianTranspose` and `JacobianPseudoinverse`, with
position-only or full-pose targets. Pseudoinverse uses the requested damping squared and
student-written Gaussian elimination with pivoting. Full pose uses the rotation vector of
`R_target R_actual^T`, stable near zero and pi and invariant to quaternion sign.

Supply `method`, `step_length`, `damping` and `ik_position_only` explicitly. Positive finite
step length and nonnegative finite damping are required. Position-only requests ignore
orientation; full-pose targets must contain a unit quaternion (1e-6 norm tolerance).
Singular/ill-conditioned or nonfinite systems return controlled errors; no hidden damping
is substituted. The spec leaves undamped singular systems unspecified.

Standalone Jacobian and step calls never clamp or retain joint configurations. Iterative
solve clamps revolute/prismatic joints only, leaves continuous joints unbounded, checks
convergence before updating, and reports the final errors of the returned configuration.
`result` equals `converged`; unreachable targets return normal nonconvergence responses.
Position-only final orientation error is null. Zero iterations is accepted as evaluation-only;
out-of-limit starting configurations are projected before evaluation (both are unspecified
inputs in the course contract). Counts and tolerances are validated.

Services share one in-process parameter snapshot. Builtin IK runs synchronously, so queued
requests wait for the current solve. It does not use the middleware's external-provider
request timeout. Measured solve/queued-request timing and limits are in the readiness notes.

## Validation

With `make run` already running:

```sh
make test
```

There are 25 external test groups. Earlier assertions are retained within grouped entry
points. Tests cover independent analytic steps, independent FK/finite differences, real
robots, large/fragmented messages, versions, malformed input, concurrency, convergence,
limits, orientation edge cases and performance. Only Python's standard library is used.

```sh
cargo test --offline --locked
cargo fmt --check
cargo clippy --offline --all-targets -- -D warnings
```

For a lifecycle check with port 9095 free, run `python3 test_support/check_checkpoint.py`.
Despite its historical name, it runs the entire final suite, verifies all three IK services
at empty startup and checks restart. It refuses an occupied port and owns only its own process.

## Final archive

```sh
python3 test_support/package_final.py
python3 test_support/verify_final.py
```

The submission is `final-submission/submission.tar.gz`, with its SHA256 sidecar. The Makefile
is at the archive root. Source, offline dependencies/licenses, tests/fixtures, specs and notes
are included; binaries, caches, copied C++ references and nested archives are excluded.
The verifier extracts into a new temporary directory, uses an empty Cargo home, runs offline
build/test/clean/rebuild and the TCP suite, and compares the archive with source files.

The older root `submission.tar.gz` and `submission.sha256` are checkpoint artifacts;
do not upload those for the final. See `agent-notes/FINAL_READINESS.md` for exact evidence
and unverified course-platform checks. No hosted upload or grading result is implied.
