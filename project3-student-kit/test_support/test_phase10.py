#!/usr/bin/env python3
"""Measure readiness of the entire graded pipeline from make run startup."""
import time
import unittest
from test_phase1 import Phase1Tests
from test_phase2 import Phase2Tests
from test_phase5 import Phase5Tests


class IntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.started = time.monotonic()
        Phase1Tests.setUpClass.__func__(cls)

    stop = classmethod(Phase1Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load
    verify_snapshot = Phase5Tests.verify_snapshot

    def test_full_pipeline_ready_within_ten_seconds(self):
        text = ('<robot><link name="root"/><link name="tip"/>'
                '<joint name="joint" type="fixed"><parent link="root"/>'
                '<child link="tip"/><origin xyz="0.1 0.2 0.3"/></joint></robot>')
        self.load(text)
        self.verify_snapshot(text, {}, {'sec': 0, 'nanosec': 0})
        elapsed = time.monotonic()-self.started
        self.assertLess(elapsed, 10)
        print(f'Full pipeline ready in {elapsed:.3f} s', flush=True)


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(IntegrationTests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
