#!/usr/bin/env python3
"""Black-box demo choreography, servo controls and graded-runtime isolation."""
import json
import os
import select
import signal
import socket
import subprocess
import time
import unittest
from test_phase1 import Client, ROOT, Phase1Tests


class DemoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(('127.0.0.1', 9095))
        cls.process = subprocess.Popen(['make', 'demo'], cwd=ROOT, start_new_session=True,
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        cls.addClassCleanup(cls.stop)
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            if cls.process.poll() is not None:
                raise AssertionError(cls.process.stdout.read().decode())
            try:
                c = Client()
                c.send(op='call_service', service='/fsm/get_logic', args={}, id='ready')
                reply = c.read()
                c.close()
                if reply.get('result'):
                    return
            except OSError:
                pass
            time.sleep(.05)
        raise AssertionError('demo not ready')

    stop = classmethod(Phase1Tests.stop.__func__)

    def setUp(self):
        self.client = Client()
        self.addCleanup(self.client.close)

    def service(self, service, args):
        self.client.send(op='call_service', service=service, args=args, id='test')
        response = self.client.read()
        self.assertEqual(response['id'], 'test')
        return response

    def subscriber(self, topic):
        c = Client()
        self.addCleanup(c.close)
        c.send(op='subscribe', topic=topic, type='test', id='subscribe')
        self.assertEqual(c.read()['id'], 'subscribe')
        return c

    def test_00_cleaner_choreography(self):
        status = self.subscriber('/fsm/status')
        seen = set()
        deadline = time.monotonic()+15
        while len(seen) < 6 and time.monotonic() < deadline:
            msg = status.read()['msg']
            self.assertTrue(msg['running'])
            seen.add(msg['current_state'])
        self.assertEqual(seen, {'home', 'push', 'retract', 'lift', 'slide', 'slide_back'})
        self.assertTrue(self.client.call('get_param', {'name': '/robot_state_publisher/description_status'})['values']['value']['accepted'])

    def test_controls_servo_and_reload(self):
        self.assertTrue(self.service('/fsm/set_running', {'data': False})['result'])
        self.assertFalse(self.service('/fsm/fire_transition', {'transition': 'next'})['result'])
        old = self.service('/fsm/get_logic', {})['values']
        bad = json.loads(json.dumps(old))
        bad['states'][0]['transitions'][0]['next_state'] = 'missing'
        self.assertFalse(self.service('/fsm/update_logic', bad)['result'])
        self.assertEqual(self.service('/fsm/get_logic', {})['values'], old)
        self.assertFalse(self.service('/fsm/set_running', {'data': 1})['result'])
        self.assertTrue(self.service('/joint_state_publisher/reset', {})['result'])
        self.client.send(op='publish', topic='/joint_trajectory', msg={
            'joint_names': ['left_extension', 'right_extension', 'future'],
            'points': [{'positions': [0, 0, 0]}, {'positions': [.3, -.2, .4]}]})
        c = self.subscriber('/joint_states')
        arrivals, left = [], []
        for _ in range(18):
            msg = c.read()['msg']
            positions = dict(zip(msg['name'], msg['position']))
            self.assertEqual(len(positions), 6)
            self.assertTrue(all(0 <= value <= (.1 if 'extension' in n else .05 if 'lift' in n else .08)
                                for n, value in positions.items()))
            left.append(positions['left_extension'])
            arrivals.append(time.monotonic())
        self.assertGreater(17/(arrivals[-1]-arrivals[0]), 5)
        self.assertTrue(any(.05 < p < .099 for p in left), left)
        self.assertAlmostEqual(left[-1], .1, delta=.001)
        self.assertAlmostEqual(positions['right_extension'], 0, delta=.001)
        # Target for a not-yet-loaded joint must survive and be used after reload.
        text = '<robot><link name="r"/><link name="tip"/><joint name="future" type="prismatic"><parent link="r"/><child link="tip"/><limit lower="0" upper="1"/></joint></robot>'
        self.client.call('set_param', {'name': 'robot_description', 'value': text})
        deadline = time.monotonic()+4
        while time.monotonic() < deadline:
            msg = c.read()['msg']
            if msg['name'] == ['future'] and abs(msg['position'][0]-.4) < .001:
                break
        else:
            self.fail('retained trajectory target did not converge after reload')
        logic = {'initial_state': 'a', 'states': [
            {'name': 'a', 'target': {'joint_names': ['future'], 'positions': [.2]}, 'epsilon': .001,
             'transitions': [{'name': 'go', 'next_state': 'b'}]},
            {'name': 'b', 'target': {'joint_names': ['future'], 'positions': [.3]}, 'epsilon': .001, 'transitions': []}]}
        self.assertTrue(self.service('/fsm/update_logic', logic)['result'])
        self.assertEqual(self.service('/fsm/fire_transition', {'transition': 'go'})['values']['current_state'], 'b')
        self.assertTrue(self.service('/fsm/set_running', {'data': False})['result'])
        self.assertTrue(self.service('/fsm/set_running', {'data': True})['values']['running'])


class IsolationTests(unittest.TestCase):
    setUpClass = classmethod(Phase1Tests.setUpClass.__func__)
    stop = classmethod(Phase1Tests.stop.__func__)

    def test_make_run_has_no_demo_publishers(self):
        c = Client()
        self.addCleanup(c.close)
        for topic in ('/joint_states', '/joint_trajectory', '/global_pose', '/fsm/status'):
            c.send(op='subscribe', topic=topic, type='test', id=topic)
            self.assertEqual(c.read()['id'], topic)
        self.assertFalse(select.select([c.socket], [], [], .4)[0])
        self.assertFalse(c.call('get_param', {'name': 'robot_description'})['result'])


if __name__ == '__main__':
    suite = unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromTestCase(cls)
                               for cls in (DemoTests, IsolationTests))
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
