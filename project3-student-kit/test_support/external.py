"""Adapters for grader-owned runtimes. No bind, subprocess, kill, or build."""
import contextlib
import importlib
from pathlib import Path
import sys
import unittest
import uuid
from run_tests import Results
from test_phase1 import Client
from test_phase2 import Phase2Tests


class Parameters(unittest.TestCase):
    def setUp(self):
        self.client = Client()
        self.addCleanup(self.client.close)
        self.name = 'test-'+uuid.uuid4().hex

    def test_values_roundtrip_and_versions_are_per_parameter(self):
        for version, value in enumerate([None, True, 123, 1.25, '雪"\\\n', [1, {}], {'nested': [False]}], 1):
            self.assertEqual(self.client.call('set_param', {'name': self.name, 'value': value})['values']['version'], version)
            reply = self.client.call('get_param', {'name': self.name})
            self.assertTrue(reply['result'])
            self.assertEqual(reply['values'], {'value': value, 'version': version})
        self.assertEqual(self.client.call('set_param', {'name': self.name+'other'})['values']['version'], 1)

    def test_missing_parameters_and_invalid_names_do_not_succeed(self):
        reply = self.client.call('get_param', {'name': self.name})
        self.assertFalse(reply['result'])
        self.assertEqual(reply['values'], {'value': None, 'version': 0})
        for args in ({}, {'name': None}, {'name': 7}):
            for op in ('get_param', 'set_param'):
                reply = self.client.call(op, args)
                self.assertFalse(reply['result'])
                self.assertTrue(reply['status'])


def attached(base):
    # 中文导读：评分器拥有运行进程；适配器只连 TCP，不自行启动/停止服务。
    # 每个用例显式建立 pose/robot/state，不依赖测试顺序或服务的初始空状态。
    @classmethod
    def setup_class(cls):
        # A connect failure is a real failure: never launch a replacement server.
        client = Client()
        try:
            client.call('get_param', {'name': 'robot_description'})
        finally:
            client.close()

    def setup(self):
        base.setUp(self)
        # Each case establishes its world frame even if previous scripts left a pose.
        self.client.send(op='publish', topic='/global_pose', msg={
            'position': {'x': 0, 'y': 0, 'z': 0},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}})
        self.client.call('get_param', {'name': 'robot_description'})

    def load(self, description, accepted=True):
        status = Phase2Tests.load(self, description, accepted)
        if accepted:
            # Joint-state retention on reload is unspecified. Explicitly set zero
            # so output expectations don't depend on that implementation choice.
            self.client.send(op='publish', topic='/joint_states', msg={
                'header': {'stamp': {'sec': 0, 'nanosec': 0}}, 'name': [], 'position': []})
            self.client.call('get_param', {'name': 'robot_description'})
        return status

    return type(base.__name__, (base,), {'__module__': base.__module__,
                 'setUpClass': setup_class, 'tearDownClass': classmethod(lambda cls: None),
                 'setUp': setup, 'load': load})


def run(groups):
    suite = unittest.TestSuite()
    for module_name, class_name, excluded in groups:
        base = getattr(importlib.import_module(module_name), class_name)
        cls = attached(base)
        for name in unittest.defaultTestLoader.getTestCaseNames(base):
            if name not in excluded:
                suite.addTest(cls(name))
    output = sys.stdout
    # Grader directory may be read-only; preserve detailed errors on stderr.
    result = Results(output, sys.stderr)
    result.failfast = True  # defective runtimes should fail quickly, not exhaust the grader budget
    with contextlib.redirect_stdout(sys.stderr):
        suite.run(result)
    return 0 if result.wasSuccessful() else 1
