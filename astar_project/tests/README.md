# Tests discovered by the autograder

The grader starts `make run` before executing `tests/test_*.py`.
`test_course_contracts.py` is an ordinary TCP client of that existing runtime. It
never starts/stops a server, binds port 9095, registers service providers, compiles
mutants, or assumes no map has arrived. It publishes its own maps and removes only
its own subscriptions when its sockets close. It runs well within the observed
30-second per-script budget and may run repeatedly against the same runtime.

To reproduce the grader manually, start `make run` in one terminal, then run:

```sh
python3 tests/test_course_contracts.py
```

For the full local suite, stop the runtime first and use `make test`. Its workers,
lifecycle tests and mutation tools live in `local_tests/`, outside grader discovery.
`make test-mutations` is local-only and also requires an unused port 9095.
