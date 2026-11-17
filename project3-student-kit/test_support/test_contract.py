#!/usr/bin/env python3
"""Small asymmetric fixtures target the PDF's common FK/URDF mutations."""
import math
import unittest
from test_phase2 import Phase2Tests
from test_phase5 import Phase5Tests


class ContractTests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load
    publish_state = Phase5Tests.publish_state
    verify_snapshot = Phase5Tests.verify_snapshot

    def check_robot(self, xml, state=None):
        self.load(xml)
        stamp = {'sec': 0, 'nanosec': 0}
        if state is not None:
            stamp = {'sec': 982, 'nanosec': 987654321}
            self.publish_state(state, stamp)
        self.verify_snapshot(xml, state or {}, stamp)

    def test_missing_axis_means_positive_x_not_z(self):
        for kind in ('prismatic', 'revolute', 'continuous'):
            with self.subTest(kind=kind):
                self.check_robot(f'<robot><link name="tip"/><link name="root"/><joint name="j" type="{kind}"><parent link="root"/><child link="tip"/><limit lower="-2" upper="2"/></joint></robot>', {'j': .7})

    def test_visual_collision_inertia_and_mimic_do_not_change_fk(self):
        self.check_robot('''<robot><link name="tip"><visual><origin xyz="9 8 7" rpy="1 2 3"/><geometry><box size="1 2 3"/></geometry></visual><visual><geometry><sphere radius="9"/></geometry></visual><collision><origin xyz="8 7 6"/></collision><inertial><origin xyz="5 4 3"/></inertial></link><link name="root"/>
<joint name="j" type="prismatic"><parent link="root"/><child link="tip"/><limit lower="-1" upper="1"/><mimic joint="absent" multiplier="50" offset="99"/></joint></robot>''', {'j': .2})

    def test_nested_joint_and_link_tags_are_not_robot_members(self):
        self.check_robot('''<robot><gazebo><link/><joint name="bad" type="floating"/></gazebo><link name="tip"/><link name="root"/>
<joint name="j" type="fixed"><parent link="root"/><child link="tip"/><origin xyz="1 2 3"/></joint><transmission><joint name="j"/></transmission></robot>''')

    def test_xml_entities_and_unicode_names_survive_json_roundtrip(self):
        self.check_robot('''<robot><link name="tip&quot;&amp;&lt;雪"/><link name="r&amp;&#65;"/>
<joint name="j&quot;&amp;" type="continuous"><parent link="r&amp;A"/><child link="tip&quot;&amp;&lt;雪"/><axis xyz="0 2 0"/></joint></robot>''', {'j"&': .8})

    def test_each_rpy_axis_and_pi_rotations_remain_finite(self):
        for xyz in ('1 0 0', '0 1 0', '0 0 1'):
            for angle in (math.pi, -math.pi, math.pi-1e-8):
                rpy = ' '.join(str(float(v)*angle) for v in xyz.split())
                with self.subTest(rpy=rpy):
                    self.check_robot(f'<robot><link name="r"/><link name="t"/><joint name="j" type="fixed"><parent link="r"/><child link="t"/><origin xyz=".13 -.27 .39" rpy="{rpy}"/></joint></robot>')

    def test_two_link_planar_arm_matches_hand_calculated_tip(self):
        # 手算锚点：父关节绕 Z 转 pi/2，把后代局部的 (2,0,0) 转成世界 (0,2,0)。
        # 它可独立发现 world 乘法反序；仅比较零角度无法区分这两种实现。
        xml = '''<robot><link name="tip"/><link name="root"/><link name="elbow"/>
<joint name="a" type="continuous"><parent link="root"/><child link="elbow"/><axis xyz="0 0 2"/></joint>
<joint name="b" type="fixed"><parent link="elbow"/><child link="tip"/><origin xyz="2 0 0"/></joint></robot>'''
        self.check_robot(xml, {'a': math.pi/2})
        from test_phase1 import Client
        c = Client()
        self.addCleanup(c.close)
        c.send(op='subscribe', topic='/xform_world', type='test', id='hand')
        c.read()
        tip = next(t for t in c.read()['msg']['transforms'] if t['child_frame_id'] == 'tip')
        for actual, expected in zip(tip['matrix'][12:15], [0, 2, 0]):
            self.assertAlmostEqual(actual, expected, delta=1e-8)

    def test_fixed_zero_axis_and_malformed_ignored_limits_are_accepted(self):
        self.check_robot('''<robot><link name="r"/><link name="t"/><joint name="j" type="fixed"><parent link="r"/><child link="t"/><axis xyz="0 0 0"/><limit lower="bad" upper="bad"/></joint></robot>''')

    def test_all_four_visual_shapes_are_accepted_without_loading_mesh_files(self):
        for shape in ['<box size="1 2 3"/>', '<cylinder radius=".2" length=".4"/>',
                      '<sphere radius=".3"/>', '<mesh filename="package://absent/model.dae" scale="1 2 3"/>']:
            with self.subTest(shape=shape):
                self.check_robot('<robot><link name="r"/><link name="t"><visual><geometry>'+shape+
                                 '</geometry></visual></link><joint name="j" type="fixed"><parent link="r"/><child link="t"/></joint></robot>')

    def test_optional_velocity_effort_and_empty_axis_do_not_block_joint_updates(self):
        xml = '<robot><link name="r"/><link name="t"/><joint name="j" type="prismatic"><parent link="r"/><child link="t"/><axis/><limit lower="-1" upper="1"/></joint></robot>'
        self.load(xml)
        stamp = {'sec': 303, 'nanosec': 42}
        self.client.send(op='publish', topic='/joint_states', msg={
            'header': {'stamp': stamp}, 'name': ['j'], 'position': [.4]})
        self.client.call('get_param', {'name': 'robot_description'})
        self.verify_snapshot(xml, {'j': .4}, stamp)

    def test_wrong_vector_lengths_and_bad_fixed_axis_reject_without_replacing_robot(self):
        valid = '<robot><link name="r"/><link name="t"/><joint name="j" type="fixed"><parent link="r"/><child link="t"/></joint></robot>'
        accepted = self.load(valid)
        for extra in ['<axis xyz="0 bad 0"/>', '<origin xyz="1 2 3 4"/>',
                      '<origin rpy=""/>', '<origin xyz="1_000 0 0"/>']:
            with self.subTest(extra=extra):
                status = self.load(valid.replace('</joint>', extra+'</joint>'), False)
                self.assertEqual(status['loaded_version'], accepted['loaded_version'])
                self.verify_snapshot(valid, {}, {'sec': 0, 'nanosec': 0})


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(ContractTests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
