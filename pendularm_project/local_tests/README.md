# Test coverage and mutation checks

This directory contains local runtime-owning tests. Grader-facing scripts are
in `../tests/` and only connect to the runtime the grader has already started.
Use `make test` when `make run` is up; use `make test-local` with port 9095
free. `test_grader_compat.py` reproduces the external lifecycle for both arm
sizes and verifies that the grader-owned process remains alive.

Run `make test-local` from the project root. Python 3 and a local C++17 compiler are
the only test dependencies. Port 9095 must be available; suites start and stop
their own runtime sequentially and refuse to attach to an existing server.

Standard output contains only `PASS readable test name` or `FAIL readable test
name`, including build failures. Parameterized cases include their method or
input in the name. Compiler logs, assertion details, and runtime diagnostics go
to standard error. A failure returns a nonzero exit status; subsequent suites
still execute after behavioral failures. A build failure stops execution to
avoid testing stale binaries. Skipped/expected-failure tests are failures.

Examples:

```text
PASS Euler uses old velocity, not semi-implicit Euler
PASS Midpoint advances time, position and velocity at its half stage
FAIL 3-link Christoffel indices and gravity signs satisfy M*a + H + G = torque
```

To save output separately: `make test-local > results.txt 2> diagnostics.txt`.
Standalone scripts still support `python3 local_tests/test_actions.py ./build/pendularm`.
The unified runner includes the previously separate audit probes.

## Assignment coverage

Page numbers refer to the repository's 12-page instruction PDF. Expected values
come from hand calculations, analytic solutions, independent energy/geometry
oracles, or externally observable lifecycle contracts. Tests do not compare
source text to an expected implementation.

| PDF concepts | Checks in the complete `make test-local` suite | Common bugs detected |
| --- | --- | --- |
| pp. 2–3: offline build, foreground server, default/2/3 launch, signals | gateway launch/build/run tests; build result | ignored environment, detached process, unavailable service at startup |
| pp. 3–4: checkpoint initial values, sample count, isolation, malformed input | checkpoint, simulation, numerical and audit suites | off-by-one results, lost initial velocity, shared plant state, failed recovery |
| p. 4: precedence, associativity, unary minus, functions, literals, trailing tokens | parser unit/service cases | left-associative powers, conventional rather than specified unary precedence, partial parses |
| pp. 8–9: Euler, Midpoint, velocity Verlet, RK4 | analytic accuracy, convergence order, exact stage time/q/v, actual live-step checks | new-velocity Euler, frozen time/state, missing predictor, incorrect RK4 weights, ignored method selection |
| pp. 7–8: uniform rods, relative angles, M/H/G, coupling | 2-link closed forms; 2/3-link independent energy mass and finite-difference Christoffel oracle; gravity gradient; SPD; energy conservation; live probes | missing inertia, half/full length confusion, wrong derivative indices/signs, uncoupled 3-link dynamics |
| pp. 5–7: independent optional fields and side-effect-free queries | parameters, integrator, gain, pause, enable service tests | whole-request rollback, lost valid fields, query restoring defaults |
| pp. 5–7: P/I/D, anti-windup, enable/gain/reset semantics | PID unit/lifecycle tests, exact effort values, saturation/unwinding, live controller tests | wrong sign, omitted dt, position-difference D term, one-sided clamp, gain reset, stale setpoint after reset |
| pp. 4–7: final trajectory point and velocity fallback | controller trajectory suite and commanded-velocity regression | first waypoint selected, old velocity retained, malformed position overwrites valid command |
| pp. 5–7: pause freezes physics and integral, keeps publishing | simulation pause tests and pause/resume effort delta regression | clock/integral advancing while paused, wall-time integral jump after resume |
| pp. 6–8: stable tracking, PD gravity offset, integral correction, effort=G | controller convergence held continuously for 0.2 s, independent gravity load calculation | transient crossing mistaken for settling, hidden gravity compensation, unused integral |
| p. 8: large-dt instability and server recovery | large-dt audit and end-to-end tests | hidden timestep clamping, numerical failure terminates server, broken reset recovery |
| pp. 9–10: closed-form 2/3-link IK | exact folded/extended boundaries, inner/outer rejection, live lengths, unequal-length quadrant round trips, wrist orientation | atan quadrant loss, bad cosine coefficient, cached lengths, wrong wrist offset/q3 |
| pp. 10–11: goal validation, preemption, feedback/result, continuous dwell | action contract suite; measured Cartesian feedback oracle; deterministic dwell inputs | invalid goal cancels current goal, wrong publication order, duplicate results, wrong distance, paused or noncontinuous dwell |
| p. 11: trial services, status, skip/restart/count/expiry | trial suite; duplicate old-result injection after skip; end-to-end responsiveness | skip counts reached, stale ID accepted, restart keeps counts, stop/expiry leaves old fields |
| Protocol reused by PDF | gateway and Phase 1–2 audit tests | fragmented/coalesced frames, numeric ID precision, spoofed/stale replies, slow clients, receive EOF discards asynchronous reply |

Internal topology and absence of forbidden libraries still require source review;
behavioral tests alone cannot prove those properties. Instability protection,
domain-error null encoding, work limits, and trial wall-clock duration are
documented repository policies where the PDF permits implementation choices.

## Deliberate mutation validation

Run `make test-mutations` to compile 17 representative, deliberately incorrect
variants of integrators, dynamics, PID, IK, and action dwell. It first verifies
the unmodified baseline. Every variant replaces one object in a temporary
directory and runs the exact numerical contracts; repository source files and
normal build objects are preserved. Temporary files are cleaned automatically.

`PASS Tests detect bug: ...` means a named assertion caught that mutation.
A surviving mutation, missing mutation fixture, compile error, crash, or timeout
reports `FAIL` and a nonzero exit code. Compile failures are not counted as
successful detections. These checks demonstrate representative sensitivity;
they do not claim to detect every possible mutation. They are optional because
they compile many variants. `make test-local` always runs the assertions that catch
them against the real implementation.
