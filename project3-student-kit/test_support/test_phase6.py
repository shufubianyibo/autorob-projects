#!/usr/bin/env python3
"""Global composition, complete periodic snapshots, late clients and reloads over TCP."""
import math
import time
import unittest
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests
from test_phase3 import quaternion_matrix
from test_phase4 import identity, product
from test_phase5 import MIXED, Phase5Tests, oracle

ZERO = {'sec': 0, 'nanosec': 0}


class Phase6Tests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load
    publish_state = Phase5Tests.publish_state

    def pose(self, xyz=(0, 0, 0), q=(0, 0, 0, 1)):
        orientation = dict(zip(('x', 'y', 'z', 'w'), q))
        self.client.send(op='publish', topic='/global_pose', msg={
            'position': dict(zip(('x', 'y', 'z'), xyz)),
            'orientation': orientation, 'extra': 'ignored'})
        self.client.call('get_param', {'name': 'robot_description'})
        matrix = identity()
        rotation = quaternion_matrix(orientation)
        for row in range(3):
            matrix[row][:3] = rotation[row]
            matrix[row][3] = xyz[row]
        return matrix

    def subscribe(self, topic):
        client = Client()
        self.addCleanup(client.close)
        start = time.monotonic()
        client.send(op='subscribe', topic=topic, type='test', id='phase6')
        self.assertEqual(client.read()['id'], 'phase6')
        return client, start

    def check(self, client, topic, text, state, stamp, global_pose):
        message = client.read()
        self.assertEqual(message['topic'], topic)
        entries = message['msg']['transforms']
        edges, world = oracle(text, state)
        expected = edges if topic == '/tf' else world
        self.assertEqual(len(entries), len(expected))
        self.assertEqual({e['child_frame_id'] for e in entries}, set(expected))
        for entry in entries:
            child = entry['child_frame_id']
            self.assertEqual(entry['header']['stamp'], stamp)
            if topic == '/tf':
                parent, target = edges[child]
                self.assertEqual(entry['header']['frame_id'], parent)
                transform = entry['transform']
                actual = identity()
                rotation = quaternion_matrix(transform['rotation'])
                for r, key in enumerate(('x', 'y', 'z')):
                    actual[r][:3] = rotation[r]
                    actual[r][3] = transform['translation'][key]
            else:
                target = product(global_pose, world[child])
                self.assertEqual(entry['header']['frame_id'], 'global_frame')
                self.assertEqual(len(entry['matrix']), 16)
                actual = [[entry['matrix'][4*c+r] for c in range(4)] for r in range(4)]
            for r in range(4):
                for c in range(4):
                    self.assertAlmostEqual(actual[r][c], target[r][c], delta=1e-8)

    def snapshots(self, text, state, stamp, global_pose, count=1):
        for topic in ('/tf', '/xform_world'):
            client, start = self.subscribe(topic)
            # Check the FIRST publication, not a later matching snapshot.
            self.check(client, topic, text, state, stamp, global_pose)
            latency = time.monotonic()-start
            # 100 ms timer plus 50 ms scheduling/transport allowance.
            self.assertLess(latency, 0.15)
            arrivals = [time.monotonic()]
            for _ in range(count-1):
                self.check(client, topic, text, state, stamp, global_pose)
                arrivals.append(time.monotonic())
            if count > 1:
                rate = (count-1)/(arrivals[-1]-arrivals[0])
                self.assertGreaterEqual(rate, 5)
                self.assertLess(max(b-a for a, b in zip(arrivals, arrivals[1:])), 0.2)
                print(f'{topic}: {rate:.2f} Hz; first complete message {latency*1000:.1f} ms', flush=True)
            client.close()

    def test_00_pose_before_first_robot_and_latest_pose(self):
        # First test runs on a fresh make run, before any TF exists.
        pose = self.pose((1, -2, 3), (0.5, -0.5, 0.5, 0.5))
        self.load(MIXED)
        self.snapshots(MIXED, {}, ZERO, pose)
        state, stamp = {'hinge_joint': 0.08, 'slide_joint': 0.06, 'spin_joint': -2}, {'sec': 71, 'nanosec': 321}
        self.publish_state(state, stamp)
        self.snapshots(MIXED, state, stamp, pose)
        pose = self.pose((-3, 4, -2), (1/math.sqrt(2), 0, 0, 1/math.sqrt(2)))
        self.snapshots(MIXED, state, stamp, pose)
        pose = self.pose()
        self.snapshots(MIXED, state, stamp, pose)

    def test_periodic_current_complete_topics_without_new_inputs(self):
        self.load(MIXED)
        pose = self.pose((2, -3, 1), (0.5, 0.5, -0.5, 0.5))
        state, stamp = {'hinge_joint': -0.07, 'slide_joint': 0.08, 'spin_joint': 2.1}, {'sec': 72, 'nanosec': 987654321}
        self.publish_state(state, stamp)
        # Wait several publishing periods before joining; no input during sampling.
        time.sleep(0.35)
        self.snapshots(MIXED, state, stamp, pose, count=16)

    def test_reload_replaces_both_topics_and_preserves_pose(self):
        pose = self.pose((0.4, -0.2, 0.7), (0.5, -0.5, -0.5, 0.5))
        self.load(MIXED)
        self.publish_state({'spin_joint': 1}, {'sec': 73, 'nanosec': 1})
        clients = {topic: self.subscribe(topic)[0] for topic in ('/tf', '/xform_world')}
        # Drain old frames up to the first new frame; then require exclusively new trees.
        for filename in ('dual_arm_cleaner.urdf', 'pan_tilt.urdf'):
            text = (ROOT/'robots'/filename).read_text()
            self.load(text)
            edges, world = oracle(text, {})
            for topic, client in clients.items():
                names = set(edges if topic == '/tf' else world)
                deadline = time.monotonic()+2
                while time.monotonic() < deadline:
                    entries = client.read()['msg']['transforms']
                    if {e['child_frame_id'] for e in entries} == names:
                        break
                else:
                    self.fail('reload never reached '+topic)
                for _ in range(3):
                    self.check(client, topic, text, {}, ZERO, pose)
            self.snapshots(text, {}, ZERO, pose)


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Phase6Tests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
