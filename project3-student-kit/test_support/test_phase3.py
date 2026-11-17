#!/usr/bin/env python3
"""Independent matrix-oracle checks of zero-configuration /tf over TCP."""
import math
import select
import time
import unittest
import xml.etree.ElementTree as ET
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests


def multiply(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def rpy_matrix(r, p, y):
    sr, cr, sp, cp, sy, cy = math.sin(r), math.cos(r), math.sin(p), math.cos(p), math.sin(y), math.cos(y)
    return multiply(multiply([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]],
                             [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]),
                    [[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def quaternion_matrix(q):
    x, y, z, w = (q[k] for k in ('x', 'y', 'z', 'w'))
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


class Phase3Tests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load

    def subscribe(self):
        client = Client()
        self.addCleanup(client.close)
        client.send(op='subscribe', topic='/tf', type='tf/tfMessage', id='tf')
        self.assertEqual(client.read()['id'], 'tf')
        return client

    def tf(self, client):
        message = client.read()
        self.assertEqual(message['op'], 'publish')
        self.assertEqual(message['topic'], '/tf')
        return message['msg']['transforms']

    def verify(self, text, entries):
        joints = ET.fromstring(text).findall('joint')
        self.assertEqual(len(entries), len(joints))
        by_child = {entry['child_frame_id']: entry for entry in entries}
        self.assertEqual(len(by_child), len(entries))
        for joint in joints:
            entry = by_child[joint.find('child').get('link')]
            self.assertEqual(entry['header'], {'frame_id': joint.find('parent').get('link'),
                                             'stamp': {'sec': 0, 'nanosec': 0}})
            origin = joint.find('origin')
            xyz = [0, 0, 0] if origin is None else list(map(float, origin.get('xyz', '0 0 0').split()))
            rpy = [0, 0, 0] if origin is None else list(map(float, origin.get('rpy', '0 0 0').split()))
            transform = entry['transform']
            for key, expected in zip(('x', 'y', 'z'), xyz):
                self.assertAlmostEqual(transform['translation'][key], expected, delta=1e-8)
            q = transform['rotation']
            self.assertAlmostEqual(sum(v*v for v in q.values()), 1, delta=1e-10)
            actual, expected = quaternion_matrix(q), rpy_matrix(*rpy)
            for r in range(3):
                for c in range(3):
                    self.assertAlmostEqual(actual[r][c], expected[r][c], delta=1e-8)

    def test_00_no_tf_before_valid_robot(self):
        client = self.subscribe()
        self.assertFalse(select.select([client.socket], [], [], 0.25)[0])
        self.load('<robot/>', False)
        self.assertFalse(select.select([client.socket], [], [], 0.25)[0])

    def test_camera_complete_periodic_and_late_subscription(self):
        text = (ROOT / 'robots/pan_tilt.urdf').read_text()
        self.load(text)
        client = self.subscribe()
        start = time.monotonic()
        first = self.tf(client)
        self.assertLess(time.monotonic() - start, 0.2)
        self.verify(text, first)
        self.assertEqual({e['child_frame_id'] for e in first}, {'pan_link', 'tilt_link', 'camera_link'})
        arrivals = [time.monotonic()]
        for _ in range(10):
            self.verify(text, self.tf(client))
            arrivals.append(time.monotonic())
        self.assertGreaterEqual(10 / (arrivals[-1] - arrivals[0]), 5)
        self.assertLess(max(b-a for a, b in zip(arrivals, arrivals[1:])), 0.25)

    def test_rotations_branching_and_generic_names(self):
        rotations = [(0.3, -0.7, 1.2), (math.pi, 0, 0), (0, math.pi, 0),
                     (0, 0, math.pi), (0.8, math.pi/2, -0.4)]
        links = '<link name="root&amp;frame"/>' + ''.join(f'<link name="child{i}"/>' for i in range(5))
        joints = ''
        for i, angles in enumerate(rotations):
            kind = ['fixed', 'revolute', 'continuous', 'prismatic', 'fixed'][i]
            # A branch plus a chain; /tf must still contain local, not accumulated, origins.
            parent = 'root&amp;frame' if i < 3 else f'child{i-1}'
            joints += (f'<joint name="j{i}" type="{kind}"><parent link="{parent}"/>'
                       f'<child link="child{i}"/><origin xyz="{i} -0.2 0.4" '
                       f'rpy="{" ".join(map(str, angles))}"/><axis xyz="2 3 4"/>'
                       '<limit lower="-10" upper="10"/></joint>')
        text = '<robot>' + joints + links + '</robot>'
        self.load(text)
        self.verify(text, self.tf(self.subscribe()))

    def test_rejection_and_reload(self):
        text = (ROOT / 'robots/pan_tilt.urdf').read_text()
        accepted = self.load(text)
        rejected = self.load('<robot/>', False)
        self.assertEqual(rejected['loaded_version'], accepted['loaded_version'])
        self.verify(text, self.tf(self.subscribe()))
        self.load('<robot><link name="only_root"/></robot>')
        self.assertEqual(self.tf(self.subscribe()), [])
        # A new subscriber cannot receive old robot frames after accepted status.
        replacement = '<robot><link name="new"/><link name="tool"/><joint name="mount" type="fixed"><parent link="new"/><child link="tool"/></joint></robot>'
        self.load(replacement)
        self.verify(replacement, self.tf(self.subscribe()))

    def test_fetch(self):
        text = (ROOT / 'robots/fetch/fetch.urdf').read_text()
        self.load(text)
        self.verify(text, self.tf(self.subscribe()))


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Phase3Tests))
    raise SystemExit(not result.wasSuccessful())
