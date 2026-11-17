# Grader-facing tests

1. The top-level `test` target must invoke `tests/run_tests.py` directly. It
   connects to the already-running runtime and propagates real failure exits:

   ```make
   test:
   	@$(PYTHON) tests/run_tests.py
   ```

   Start `make run` in one terminal, then run `make test` in another. The
   runner never builds, launches, or stops the server. A missing server fails.
2. Keep runtime-owning, C++ compilation, lifecycle, and mutation checks in
   `local_tests/`; run them with `make test-local` while port 9095 is free.

The grader starts `make run` before executing scripts in this directory.
`test_project.py` connects to that existing server on `127.0.0.1:9095` without
arguments. It never binds a listening port, compiles code, launches a process,
or sends process signals. It restores service configuration when finished and
leaves the server running. Every result uses `PASS/FAIL readable test name`;
failures return a nonzero exit code and print details to stderr.

The seven checks cover checkpoint integrators and initial values, parser rules
and rejection/recovery, independent partial parameter/gain updates, paused
publication and checkpoint isolation, IK geometry/live lengths, action
validation/preemption, and trial expiry/field cleanup. The script detects the
running arm's link count and has a 25-second budget, below the grader's
30-second timeout.

Run against an already-started server with `make test`, `make test-external`, or
`python3 tests/test_project.py`. Missing servers are a real test failure; these
tests do not silently skip checks or start a replacement server.

The full local suite, lifecycle tests, C++ tests, and mutation tooling are in
`local_tests/`. Use `make test-local` with port 9095 free; use `make test-mutations`
for compilation of deliberate incorrect variants. Those runtime-owning and
compilation-heavy tests must not be copied into this directory for grading.
See [local coverage and mutation guide](../local_tests/README.md).
