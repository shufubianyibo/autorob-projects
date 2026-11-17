#!/usr/bin/env python3
"""One result line per test. Full diagnostics go to build/test-results.log."""
import contextlib
import importlib
import io
import os
from pathlib import Path
import re
import subprocess
import sys
import unittest
import traceback

ROOT = Path(__file__).resolve().parents[1]
CATEGORIES = {'test_phase1': 'Gateway and parameters', 'test_phase2': 'URDF validation',
              'test_phase3': 'Zero FK', 'test_phase4': 'World FK', 'test_phase5': 'Dynamic FK',
              'test_phase6': 'Global pose and topics', 'test_phase7': 'Robustness',
              'test_phase8': 'Demo and isolation', 'test_phase10': 'Startup',
              'test_cleaner': 'Cleaner geometry', 'test_contract': 'Mutation guards',
              'test_reporting': 'Test reporter'}


LABELS = {
    'test_phase3.test_fetch': 'Fetch includes every fixed and movable joint',
    'test_phase3.test_rejection_and_reload': 'rejected URDF retains TF and accepted reload removes old joints',
    'test_phase3.test_rotations_branching_and_generic_names': 'RPY order and branch traversal preserve generic robot frames',
    'test_phase2.test_camera_reject_and_replace': 'description status tracks accepted rejected and replacement versions',
    'test_phase5.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp': 'origin precedes motion; rotation axes normalized; prism axes unnormalized; no FK clamp',
    'test_phase5.test_replacement_ignored_names_empty_and_repeated_messages': 'omitted joints reset; fixed unknown names ignored; stamps copied verbatim',
    'test_phase5.test_scaled_rotation_axes': 'tiny and huge rotation axes remain finite and normalized',
    'test_phase4.test_00_no_output_then_external_tf_stamp_and_replacement': 'external TF stamps preserved and complete trees replaced rather than merged',
    'test_phase6.test_00_pose_before_first_robot_and_latest_pose': 'global pose persists before load and transforms every link including root',
    'test_phase8.test_00_cleaner_choreography': 'FSM reaches all six choreography states from observed joint arrival',
    'test_phase8.test_controls_servo_and_reload': 'servo follows last point and limits; invalid FSM rejected; targets survive reload',
}


def label(test):
    if isinstance(test, unittest.TestCase):
        name = LABELS.get(test.__class__.__module__+'.'+test._testMethodName,
                          re.sub(r'^test_(?:\d+_)?', '', test._testMethodName).replace('_', ' '))
        return f'{CATEGORIES.get(test.__class__.__module__, test.__class__.__module__)} / {name}'
    return str(test).replace('\n', ' ')


class Results(unittest.TestResult):
    def __init__(self, output, diagnostics):
        super().__init__()
        self.output, self.diagnostics = output, diagnostics
        self.failed = set()

    def startTest(self, test):
        super().startTest(test)
        self.diagnostics.write('\n=== '+label(test)+' ===\n')

    def failure(self, test, error):
        self.failed.add(id(test))
        self.diagnostics.write(self._exc_info_to_string(error, test)+'\n')

    def addFailure(self, test, error):
        super().addFailure(test, error)
        self.failure(test, error)

    def addError(self, test, error):
        super().addError(test, error)
        self.failure(test, error)
        # setUpClass/tearDownClass errors have no startTest/stopTest pair.
        if not isinstance(test, unittest.TestCase):
            print('FAIL '+label(test), file=self.output, flush=True)

    def addSubTest(self, test, subtest, error):
        super().addSubTest(test, subtest, error)
        if error:
            self.diagnostics.write(str(subtest)+'\n')
            self.failure(test, error)

    def addSkip(self, test, reason):
        super().addSkip(test, reason)
        self.failed.add(id(test))
        self.diagnostics.write('NOT EXECUTED: '+reason+'\n')
        if not isinstance(test, unittest.TestCase):
            print('FAIL '+label(test), file=self.output, flush=True)

    def addExpectedFailure(self, test, error):
        super().addExpectedFailure(test, error)
        self.failure(test, error)  # never label a known failure PASS

    def addUnexpectedSuccess(self, test):
        super().addUnexpectedSuccess(test)
        self.failed.add(id(test))

    def stopTest(self, test):
        print(('FAIL ' if id(test) in self.failed else 'PASS ')+label(test), file=self.output, flush=True)
        super().stopTest(test)

    def wasSuccessful(self):
        return super().wasSuccessful() and not self.failed


def suite():
    result = unittest.TestSuite()
    # Preserve module-local ordering and class lifecycle; imported test harnesses
    # must not be rediscovered or start a competing runtime.
    names = ['test_phase1', 'test_phase2', 'test_phase3', 'test_phase4', 'test_cleaner',
             'test_phase5', 'test_phase6', 'test_phase7', 'test_phase8', 'test_phase10',
             'test_contract', 'test_reporting']
    for name in names:
        module = importlib.import_module(name)
        for value in vars(module).values():
            if isinstance(value, type) and issubclass(value, unittest.TestCase) and value.__module__ == name:
                result.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(value))
    return result


def main():
    os.chdir(ROOT)
    output = sys.stdout
    (ROOT/'build').mkdir(exist_ok=True)
    with (ROOT/'build/test-results.log').open('w') as log:
        for name, command in [('offline C++ build', ['make', '--no-print-directory', 'build', 'build/test_robot']),
                              ('C++ parser structure defaults and numeric spellings', ['./build/test_robot'])]:
            try:
                completed = subprocess.run(command, stdout=log, stderr=log, timeout=180)
                success = completed.returncode == 0
            except (OSError, subprocess.TimeoutExpired) as error:
                log.write(str(error)+'\n')
                success = False
            print(('PASS ' if success else 'FAIL ')+name, file=output, flush=True)
            if not success:
                return 1
        results = Results(output, log)
        with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            try:
                suite().run(results)
            except Exception:
                traceback.print_exc(file=log)
                print("FAIL test runner infrastructure", file=output, flush=True)
                return 1
        return 0 if results.wasSuccessful() else 1


if __name__ == '__main__':
    raise SystemExit(main())
