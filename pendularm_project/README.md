# Project 2 — Pendularm (C++17)

中文学习入口：[找 bug 与回归测试复习指南](docs/BUG_HUNTING_ZH.md)。
`src/`、`include/` 及测试中的中文注释解释公式、边界条件和状态语义。

The project root is the submission root. Runtime sources are in `src/`, headers
in `include/`, grader-facing checks in `tests/`, and the complete local suite in
`local_tests/`.

```sh
make build
ARM_SIM_LINKS=2 make run
# Alternatively: ARM_SIM_LINKS=3 make run
make test
make clean
```

`make build` uses the local C++17 compiler without downloading dependencies.
`make run` stays in the foreground and listens on `127.0.0.1:9095`;
`ARM_SIM_LINKS` defaults to `2`. Tests additionally require Python 3.

With `make run` already running, `make test` invokes `tests/run_tests.py` and
prints one readable `PASS test name` or `FAIL test name` per grader-facing check,
with diagnostics on standard error and a nonzero exit code on failure.
`make test-local` builds and executes the complete local suite and audit probes.
`make test-mutations` verifies that the numerical tests detect 17 deliberate
bugs in temporary copies. See [test coverage](local_tests/README.md) for the mapping
to the instruction PDF and details about mutation checks.

`make test-local` owns its runtime and needs port 9095 free. `make test` and its
alias `make test-external` leave the running server process alive.
Only connection-based tests belong in `tests/`, because the grader starts
`make run` itself before discovering that directory. Local lifecycle and
mutation tests stay in `local_tests/`.

Create the submission archive with:

```sh
./make_submission.sh
```

`./make_submission.sh cpp` is also accepted for compatibility. The script works
from any working directory and writes `submission.tar.gz` beside itself. The
archive contains `Makefile`, `src/`, `include/`, and available tests, documentation,
README, LICENSE, and the packaging script. It excludes build products, Python
caches, agent notes, prompts, and previous archives. `Makefile` is directly at the
archive root; no `starter/` directory is required.

Assignment references:

- `docs/PROJECT2_PENDULARM.md`: project requirements and service/topic contracts.
- `spec/ROSBRIDGE_PROTOCOL.md`: TCP/JSON transport.
- `docs/layouts/`: original language-layout examples, retained as references.

The implementation covers Phases 1–6: gateway, numerical checkpoint, general
2/3-link dynamics, live simulation, PID tracking, closed-form IK, single-goal
action handling, and the timed trial harness. Audit findings are in
`agent-notes/AUDIT.md`. Older plan sections may reference the former
`starter/cpp/` layout; those paths now refer to this project root.
