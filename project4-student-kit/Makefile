.PHONY: build run clean test test-phase1 test-phase2 test-phase3
build:
	cargo build --offline --locked
run:
	cargo run --offline --locked
# Your own tests in tests/ (tests/README.md): start `make run` first.
test:
	@python3 tests/run_tests.py $(TESTS)
# Phase 1 checks only; the supplied Jacobian example is for a later phase.
test-phase1:
	@python3 tests/run_tests.py test_infrastructure.py
# Pure model/chain/FK checks; no running server required.
test-phase2:
	cargo test --offline --locked --test phase2
test-phase3:
	cargo test --offline --locked --test phase3
clean:
	cargo clean
