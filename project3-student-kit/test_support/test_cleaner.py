#!/usr/bin/env python3
"""Cleaner description and retracted FK; deliberately no nonzero motion test."""
import itertools
import math
import unittest
import xml.etree.ElementTree as ET
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests
from test_phase3 import Phase3Tests
from test_phase4 import Phase4Tests, expected_world


class CleanerTests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load
    world = Phase4Tests.world
    verify_world = Phase4Tests.verify

    def test_cleaner_retracted_pipeline_and_geometry(self):
        text = (ROOT/'robots/dual_arm_cleaner.urdf').read_text()
        model = ET.fromstring(text)
        status = self.load(text)
        self.assertEqual(status['root_link'], 'base_link')
        expected = expected_world(text)
        positions = {'base_link': [0, 0, 0], 'chassis_link': [0, 0, 0.075],
                     'left_arm_link': [0, 0.075, 0.025], 'right_arm_link': [0, -0.075, 0.025],
                     'left_pusher_link': [0, 0.13, 0.025], 'right_pusher_link': [0, -0.13, 0.025]}
        for side, y in [('left', 0.06), ('right', -0.06)]:
            positions[f'{side}_lift_link'] = [0.07, y, 0.035]
            positions[f'{side}_slide_link'] = [0.07, y, 0.035]
            positions[f'{side}_support_foot'] = [0.07, y, 0.011]
        self.assertEqual(set(expected), set(positions))
        joints = model.findall('joint')
        self.assertEqual(len(joints), 11)
        sliders = {j.get('name'): j for j in joints if j.get('type') == 'prismatic'}
        self.assertEqual(set(sliders), {'left_extension', 'right_extension',
                                      'left_lift_joint', 'right_lift_joint', 'left_slide_joint', 'right_slide_joint'})
        self.assertEqual(sum(j.get('type') == 'fixed' for j in joints), 5)
        swings = {j.get('name'): j for j in joints if j.get('type') == 'revolute'}
        self.assertEqual(swings, {})
        for side in ['left', 'right']:
            for joint, axis, upper in [(sliders[f'{side}_lift_joint'], [0, 0, -1], 0.05),
                                       (sliders[f'{side}_slide_joint'], [1, 0, 0], 0.08)]:
                self.assertEqual(list(map(float, joint.find('axis').get('xyz').split())), axis)
                self.assertEqual(float(joint.find('limit').get('lower')), 0)
                self.assertAlmostEqual(float(joint.find('limit').get('upper')), upper)
        for name, axis in [('left_extension', [0, 1, 0]), ('right_extension', [0, -1, 0])]:
            joint = sliders[name]
            self.assertEqual(list(map(float, joint.find('axis').get('xyz').split())), axis)
            self.assertEqual(float(joint.find('limit').get('lower')), 0)
            self.assertEqual(float(joint.find('limit').get('upper')), 0.10)
        for topic in ['/tf', '/xform_world']:
            client = Client()
            self.addCleanup(client.close)
            client.send(op='subscribe', topic=topic, type='test', id=topic)
            self.assertEqual(client.read()['id'], topic)
            if topic == '/tf':
                entries = client.read()['msg']['transforms']
                self.assertEqual(len(entries), 11)
                Phase3Tests.verify(self, text, entries)
            else:
                entries = self.world(client, expected)
                self.verify_world(entries, expected)
                for entry in entries:
                    for actual, target in zip(entry['matrix'][12:15], positions[entry['child_frame_id']]):
                        self.assertAlmostEqual(actual, target, delta=1e-9)
        radius = float(model.find("link[@name='chassis_link']/visual/geometry/cylinder").get('radius'))
        self.assertEqual(radius, 0.15)
        # Check complete box footprints, not just their link origins.
        for link in model.findall('link'):
            name = link.get('name')
            if name in ['base_link', 'chassis_link']:
                continue
            dimensions = list(map(float, link.find('visual/geometry/box').get('size').split()))
            visual_origin = link.find('visual/origin')
            offset = [0, 0, 0] if visual_origin is None else list(map(float, visual_origin.get('xyz').split()))
            center = [a+b for a, b in zip(positions[name], offset)]
            for sx, sy in itertools.product([-1, 1], repeat=2):
                corner = (center[0]+sx*dimensions[0]/2, center[1]+sy*dimensions[1]/2)
                self.assertLess(math.hypot(*corner), radius)
            self.assertGreaterEqual(center[2]-dimensions[2]/2, 0)
            self.assertLessEqual(center[2]+dimensions[2]/2, 0.045)  # chassis underside
            if 'pusher' in name:
                self.assertGreaterEqual(dimensions[0], 0.05)


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(CleanerTests))
    raise SystemExit(not result.wasSuccessful())
