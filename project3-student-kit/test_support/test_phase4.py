#!/usr/bin/env python3
"""End-to-end world FK checks with independent row-major matrix calculations."""
import math
import select
import time
import unittest
import xml.etree.ElementTree as ET
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests
from test_phase3 import rpy_matrix


def identity():
    return [[int(r == c) for c in range(4)] for r in range(4)]


def product(a, b):
    return [[sum(a[r][k]*b[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def local(xyz, rpy):
    result = identity()
    rotation = rpy_matrix(*rpy)
    for r in range(3):
        result[r][:3] = rotation[r]
        result[r][3] = xyz[r]
    return result


def expected_world(text, global_matrix=None):
    robot = ET.fromstring(text)
    edges = []
    links = {link.get('name') for link in robot.findall('link')}
    children = set()
    for joint in robot.findall('joint'):
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        origin = joint.find('origin')
        xyz = [0, 0, 0] if origin is None else list(map(float, origin.get('xyz', '0 0 0').split()))
        rpy = [0, 0, 0] if origin is None else list(map(float, origin.get('rpy', '0 0 0').split()))
        edges.append((parent, child, local(xyz, rpy)))
        children.add(child)
    root, = links - children
    poses = {root: identity() if global_matrix is None else global_matrix}
    while edges:
        remaining = []
        for parent, child, matrix in edges:
            if parent in poses:
                poses[child] = product(poses[parent], matrix)
            else:
                remaining.append((parent, child, matrix))
        assert len(remaining) < len(edges)
        edges = remaining
    return poses


class Phase4Tests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    load = Phase2Tests.load

    def setUp(self):
        Phase2Tests.setUp(self)
        self.global_pose()

    def global_pose(self, position=(0, 0, 0), yaw=0):
        self.client.send(op='publish', topic='/global_pose', msg={
            'position': dict(zip(('x', 'y', 'z'), position)),
            'orientation': {'x': 0, 'y': 0, 'z': math.sin(yaw/2), 'w': math.cos(yaw/2)},
            'extra': 'ignored'})
        # Same-connection service reply provides a processing barrier.
        self.client.call('get_param', {'name': 'robot_description'})

    def subscribe(self):
        client = Client()
        self.addCleanup(client.close)
        client.send(op='subscribe', topic='/xform_world', type='xform_world/MatrixTransformArray', id='world')
        self.assertEqual(client.read()['id'], 'world')
        return client

    def world(self, client, names):
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            message = client.read()
            self.assertEqual(message['topic'], '/xform_world')
            entries = message['msg']['transforms']
            if {entry['child_frame_id'] for entry in entries} == set(names):
                self.assertEqual(len(entries), len(names))
                return entries
        self.fail('world snapshot did not update')

    def verify(self, entries, expected, stamp=None):
        if stamp is None:
            stamp = {'sec': 0, 'nanosec': 0}
        self.assertEqual({e['child_frame_id'] for e in entries}, set(expected))
        for entry in entries:
            self.assertEqual(entry['header'], {'frame_id': 'global_frame', 'stamp': stamp})
            matrix = entry['matrix']
            self.assertEqual(len(matrix), 16)
            self.assertEqual([matrix[i] for i in [3, 7, 11, 15]], [0, 0, 0, 1])
            for c in range(4):
                for r in range(4):
                    self.assertAlmostEqual(matrix[4*c+r], expected[entry['child_frame_id']][r][c], delta=1e-8)

    def test_00_no_output_then_external_tf_stamp_and_replacement(self):
        client = self.subscribe()
        self.assertFalse(select.select([client.socket], [], [], 0.2)[0])
        stamp = {'sec': 12, 'nanosec': 345}
        edge = {'header': {'stamp': stamp, 'frame_id': 'external_root'}, 'child_frame_id': 'tip',
                'transform': {'translation': {'x': 1, 'y': 2, 'z': 3},
                              'rotation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}
        self.client.send(op='publish', topic='/tf', msg={'transforms': [edge]})
        expected = {'external_root': identity(), 'tip': local([1, 2, 3], [0, 0, 0])}
        self.verify(self.world(client, expected), expected, stamp)
        edge['header']['frame_id'] = 'replacement_root'
        edge['child_frame_id'] = 'replacement_tip'
        self.client.send(op='publish', topic='/tf', msg={'transforms': [edge]})
        expected = {'replacement_root': identity(), 'replacement_tip': local([1, 2, 3], [0, 0, 0])}
        self.verify(self.world(client, expected), expected, stamp)
        self.client.send(op='publish', topic='/tf', msg={'transforms': []})
        self.assertEqual(self.world(client, []), [])

    def test_camera_end_to_end_and_periodic(self):
        text = (ROOT/'robots/pan_tilt.urdf').read_text()
        self.load(text)
        expected = expected_world(text)
        client = self.subscribe()
        start = time.monotonic()
        entries = self.world(client, expected)
        self.assertLess(time.monotonic()-start, 0.2)
        self.verify(entries, expected)
        camera = next(e for e in entries if e['child_frame_id'] == 'camera_link')
        for value, target in zip(camera['matrix'][12:15], [0.05, 0, 0.20]):
            self.assertAlmostEqual(value, target)
        arrivals = [time.monotonic()]
        for _ in range(10):
            self.verify(self.world(client, expected), expected)
            arrivals.append(time.monotonic())
        self.assertGreaterEqual(10/(arrivals[-1]-arrivals[0]), 5)

    def test_rotated_branch_global_pose_and_rejected_reload(self):
        text = '''<robot><link name="tool"/><link name="base"/><link name="arm"/><link name="branch"/>
<joint name="tool_mount" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz="1 0 0" rpy="0.3 -0.2 0.7"/></joint>
<joint name="shoulder" type="fixed"><parent link="base"/><child link="arm"/><origin xyz="0 0 0.5" rpy="0 0 1.5707963267948966"/></joint>
<joint name="branch_mount" type="fixed"><parent link="base"/><child link="branch"/><origin xyz="-1 2 0" rpy="3.141592653589793 0 0"/></joint></robot>'''
        accepted = self.load(text)
        client = self.subscribe()
        expected = expected_world(text)
        self.verify(self.world(client, expected), expected)
        self.assertAlmostEqual(expected['tool'][0][3], 0)
        self.assertAlmostEqual(expected['tool'][1][3], 1)
        self.global_pose((3, -2, 1), math.pi/2)
        expected = expected_world(text, local([3, -2, 1], [0, 0, math.pi/2]))
        # Fresh subscription avoids already queued frames from before the pose update.
        self.verify(self.world(self.subscribe(), expected), expected)
        rejected = self.load('<robot/>', False)
        self.assertEqual(rejected['loaded_version'], accepted['loaded_version'])
        self.verify(self.world(self.subscribe(), expected), expected)
        replacement = '<robot><link name="new_root"/><link name="new_tip"/><joint name="j" type="fixed"><parent link="new_root"/><child link="new_tip"/></joint></robot>'
        self.load(replacement)
        expected = expected_world(replacement, local([3, -2, 1], [0, 0, math.pi/2]))
        self.verify(self.world(client, expected), expected)

    def test_fetch_and_large_end_to_end(self):
        text = (ROOT/'robots/fetch/fetch.urdf').read_text()
        self.load(text)
        expected = expected_world(text)
        self.assertEqual(len(expected), 26)
        self.verify(self.world(self.subscribe(), expected), expected)
        camera = (ROOT/'robots/pan_tilt.urdf').read_text()
        large = camera.replace('<robot name=', '<!--'+'x'*1000000+'--><robot name=', 1)
        self.load(large)
        expected = expected_world(camera)
        self.verify(self.world(self.subscribe(), expected), expected)


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Phase4Tests))
    raise SystemExit(not result.wasSuccessful())
