#!/usr/bin/env python3
"""One PASS/FAIL line per check; details go to stderr; failures never stop later suites."""
import argparse
import contextlib
import importlib
import io
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import traceback
import unittest

ROOT = Path(__file__).resolve().parent.parent
SUITES = (
    "test_gateway", "test_checkpoint", "test_simulation", "test_control",
    "test_actions", "test_trials", "test_end_to_end", "test_audit_phase12",
    "test_audit_phase3", "test_regressions", "test_reporting", "test_grader_compat",
)
UNITS = {
    "test_json": "JSON Unicode, numeric IDs, parsing and queued router lifecycle",
    "test_numerics": "Parser precedence, integrator accuracy and checkpoint cancellation",
    "test_dynamics": "Rod inertia, gravity, coupling, positive mass matrix and energy",
    "test_pid": "PID velocity derivative, integral clamp and controller lifecycle",
    "test_kinematics": "Closed-form IK reach boundaries and continuous simulation-time dwell",
}


def report(ok, name):
    print(f"{'PASS' if ok else 'FAIL'} {name}", flush=True)


def readable(test):
    description = test.shortDescription()
    if description:
        return description
    ident = test.id().split(".")
    method = re.sub(r"^test_[ayz]_", "test_", ident[-1])
    group = ident[0].removeprefix('test_').replace('_', ' ')
    return f"{group}: {method.removeprefix('test_').replace('_', ' ')}"


class Results(unittest.TestResult):
    def __init__(self, output):
        super().__init__()
        self.output = output
        self.subtests = set()

    def emit(self, ok, name):
        print(f"{'PASS' if ok else 'FAIL'} {name}", file=self.output, flush=True)

    def addSuccess(self, test):
        super().addSuccess(test)
        if test.id() not in self.subtests:
            self.emit(True, readable(test))

    def addFailure(self, test, err):
        super().addFailure(test, err)
        self.emit(False, readable(test))

    def addError(self, test, err):
        super().addError(test, err)
        self.emit(False, readable(test))

    def addSubTest(self, test, subtest, err):
        super().addSubTest(test, subtest, err)
        self.subtests.add(test.id())
        self.emit(err is None, f"{readable(test)} {subtest._subDescription()}")

    def addSkip(self, test, reason):
        # Required tests must execute; a skipped check cannot silently look green.
        super().addSkip(test, reason)
        self.emit(False, f"{readable(test)} (skipped: {reason})")

    def addExpectedFailure(self, test, err):
        super().addExpectedFailure(test, err)
        self.emit(False, f"{readable(test)} (expected failure)")

    def addUnexpectedSuccess(self, test):
        super().addUnexpectedSuccess(test)
        self.emit(False, f"{readable(test)} (unexpected success)")


def suite_main(module, binary):
    # Existing standalone clients consume the runtime path when importing gateway.
    sys.argv = [__file__, str(Path(binary).resolve())]
    result = Results(sys.stdout)
    captured = io.StringIO()
    try:
        with contextlib.redirect_stdout(captured), contextlib.redirect_stderr(captured):
            suite = unittest.defaultTestLoader.loadTestsFromModule(importlib.import_module(module))
            suite.run(result)
    except Exception:
        report(False, f"{module}: test discovery or execution")
        traceback.print_exc(file=sys.stderr)
        return 1
    ok = (result.wasSuccessful() and result.testsRun > 0 and
          not result.skipped and not result.expectedFailures)
    if not ok:
        for test, detail in result.errors + result.failures:
            print(f"\n{readable(test)}\n{detail}", file=sys.stderr)
        if captured.getvalue():
            print(captured.getvalue(), file=sys.stderr)
        if result.testsRun == 0 and not result.errors:
            report(False, f"{module}: no tests executed")
    return 0 if ok else 1


def command(args, name, timeout=180, structured=False):
    try:
        process = subprocess.Popen(args, cwd=ROOT, text=True, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, start_new_session=True)
        try:
            stdout, stderr = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            # Kill our suite and its runtime together if a mutation causes a hang.
            os.killpg(process.pid, signal.SIGKILL)
            stdout, stderr = process.communicate()
            report(False, f"{name}: exceeded {timeout}s deadline")
            print(stdout+stderr, file=sys.stderr)
            return False
        result = subprocess.CompletedProcess(args, process.returncode, stdout, stderr)
    except (OSError, subprocess.TimeoutExpired) as error:
        report(False, name)
        print(str(error), file=sys.stderr)
        return False
    if structured:
        lines = result.stdout.splitlines()
        valid = bool(lines) and all(re.fullmatch(r"(?:PASS|FAIL) .+", line) for line in lines)
        if valid:
            print(result.stdout, end="", flush=True)
        else:
            report(False, f"{name}: invalid or missing test output")
        ok = result.returncode == 0 and valid and not any(line.startswith("FAIL ") for line in lines)
        if result.returncode and valid and not any(line.startswith("FAIL ") for line in lines):
            report(False, f"{name}: process exited {result.returncode}")
    else:
        ok = result.returncode == 0
        report(ok, name)
    if not ok:
        print(f"\n{name}: exit={result.returncode}\n{result.stderr}", file=sys.stderr)
        if not structured or not valid:
            print(result.stdout, file=sys.stderr)
    elif result.stderr:
        # Do not hide sanitizer/runtime diagnostics emitted by successful processes.
        print(result.stderr, file=sys.stderr)
    return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--make", default="make")
    parser.add_argument("--suite", choices=SUITES)
    parser.add_argument("--binary", default=str(ROOT / "build/pendularm"))
    args = parser.parse_args()
    if args.suite:
        return suite_main(args.suite, args.binary)
    # The build is inside the runner so even a compiler failure has a named FAIL.
    if not command(shlex.split(args.make) + ["--no-print-directory", "test-binaries"],
                   "Build runtime and test executables offline", timeout=300):
        return 1
    ok = True
    for binary, label in UNITS.items():
        ok = command([str(ROOT / "build" / binary)], label) and ok
    ok = command([str(ROOT / "build/test_contracts")], "Exact numerical and dynamics contracts",
                 structured=True) and ok
    for module in SUITES:
        ok = command([sys.executable, __file__, "--suite", module, "--binary", args.binary],
                     module, structured=True) and ok
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
