#!/usr/bin/env python3
"""Dynamic FK over TCP; independent Rodrigues + homogeneous-matrix oracle."""
import math
import time
import unittest
import xml.etree.ElementTree as ET
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests
from test_phase3 import quaternion_matrix
from test_phase4 import identity, local, product


MIXED = '''<robot>
<link name="tool"/><link name="root"/><link name="hinge"/><link name="slider"/><link name="spinner"/>
<joint name="hinge_joint" type="revolute"><parent link="root"/><child link="hinge"/>
<origin xyz="0.2 -0.3 0.5" rpy="0.3 -0.4 0.7"/><axis xyz="1 2 -3"/><limit lower="-0.1" upper="0.1"/></joint>
<joint name="slide_joint" type="prismatic"><parent link="hinge"/><child link="slider"/>
<origin xyz="0.1 0.2 0.3" rpy="0.2 0.3 1.5707963267948966"/><axis xyz="2 -1 0.5"/><limit lower="-0.1" upper="0.1"/></joint>
<joint name="spin_joint" type="continuous"><parent link="root"/><child link="spinner"/>
<origin xyz="-0.2 0.4 0" rpy="-0.6 0.2 -0.1"/><axis xyz="0 0 4"/></joint>
<joint name="fixed_mount" type="fixed"><parent link="slider"/><child link="tool"/>
<origin xyz="0.1 0 0.2" rpy="0 3.141592653589793 0"/></joint></robot>'''


def oracle(text, positions):
    # 中文导读：独立 oracle 用 Rodrigues + 矩阵，避免照抄 C++ 四元数公式产生同源错误。
    robot = ET.fromstring(text)
    edges, children = {}, set()
    for joint in robot.findall('joint'):
        origin = joint.find('origin')
        xyz = [0, 0, 0] if origin is None else list(map(float, origin.get('xyz', '0 0 0').split()))
        rpy = [0, 0, 0] if origin is None else list(map(float, origin.get('rpy', '0 0 0').split()))
        axis_node = joint.find('axis')
        axis = [1, 0, 0] if axis_node is None else list(map(float, axis_node.get('xyz', '1 0 0').split()))
        kind = joint.get('type')
        value = positions.get(joint.get('name'), 0)
        motion = identity()
        if kind == 'prismatic':
            for r in range(3):
                motion[r][3] = value * axis[r]
        elif kind in ('continuous', 'revolute'):
            # Rodrigues is independent of the runtime's quaternion multiplication.
            norm = math.hypot(*axis)
            x, y, z = [a/norm for a in axis]
            skew = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
            unit = [x, y, z]
            c, s = math.cos(value), math.sin(value)
            for r in range(3):
                for col in range(3):
                    motion[r][col] = c*(r == col)+(1-c)*unit[r]*unit[col]+s*skew[r][col]
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        edges[child] = (parent, product(local(xyz, rpy), motion))
        children.add(child)
    root, = {link.get('name') for link in robot.findall('link')}-children
    world = {root: identity()}
    pending = dict(edges)
    while pending:
        completed = []
        for child, (parent, transform) in pending.items():
            if parent in world:
                world[child] = product(world[parent], transform)
                completed.append(child)
        assert completed, 'invalid oracle tree'
        for child in completed:
            del pending[child]
    return edges, world


class Phase5Tests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load

    def publish_state(self, positions, stamp):
        self.client.send(op='publish', topic='/joint_states', msg={
            'header': {'stamp': stamp}, 'name': list(positions), 'position': list(positions.values()),
            # Present but ignored, even when not aligned with the position array.
            'velocity': [999], 'effort': []})
        self.client.call('get_param', {'name': 'robot_description'})

    def verify_snapshot(self, text, positions, stamp):
        # 测试顺序：先等名称集合和 stamp 匹配当前输入，再检查数值，避免误读队列里的旧帧。
        # 这里只适用于已知正确基线；移植到其他实现时应按课程 1e-4 容差设计断言。
        edges, world = oracle(text, positions)
        for topic, expected_names in [('/tf', set(edges)), ('/xform_world', set(world))]:
            client = Client()
            self.addCleanup(client.close)
            client.send(op='subscribe', topic=topic, type='test', id='sub')
            self.assertEqual(client.read()['id'], 'sub')
            deadline = time.monotonic()+2
            while time.monotonic() < deadline:
                message = client.read()
                entries = message['msg']['transforms']
                if (set(e['child_frame_id'] for e in entries) == expected_names and
                        all(e['header']['stamp'] == stamp for e in entries)):
                    break
            else:
                self.fail('timed out waiting for current dynamic '+topic)
            self.assertEqual(message['topic'], topic)
            self.assertEqual(len(entries), len(expected_names))
            for entry in entries:
                child = entry['child_frame_id']
                if topic == '/tf':
                    parent, expected = edges[child]
                    self.assertEqual(entry['header']['frame_id'], parent)
                    transform = entry['transform']
                    q = transform['rotation']
                    self.assertAlmostEqual(sum(v*v for v in q.values()), 1, delta=1e-10)
                    actual = identity()
                    rotation = quaternion_matrix(q)
                    for r, key in enumerate(('x', 'y', 'z')):
                        actual[r][:3] = rotation[r]
                        actual[r][3] = transform['translation'][key]
                else:
                    expected = world[child]
                    self.assertEqual(entry['header']['frame_id'], 'global_frame')
                    self.assertEqual(len(entry['matrix']), 16)
                    actual = [[entry['matrix'][4*c+r] for c in range(4)] for r in range(4)]
                for r in range(4):
                    for c in range(4):
                        self.assertAlmostEqual(actual[r][c], expected[r][c], delta=1e-8,
                                               msg=f'{topic} {child} [{r},{c}]')
            client.close()

    def test_mixed_motion_nonunit_axes_rotated_origins_no_clamp(self):
        # 非对称、非零、多轴混合输入能区分乘法顺序；全零或纯 Z 旋转容易掩盖错误。
        # 本例越界输入是本地额外回归；规范承诺的评分输入中 revolute/prismatic 不越界。
        self.load(MIXED)
        # Outside tiny URDF limits deliberately: FK must not clamp.
        for index, spin in enumerate([1.75*math.pi, -1.75*math.pi, math.pi]):
            state = {'hinge_joint': 0.8, 'slide_joint': 0.7, 'spin_joint': spin}
            stamp = {'sec': 100+index, 'nanosec': 123456789}
            self.publish_state(state, stamp)
            self.verify_snapshot(MIXED, state, stamp)

    def test_replacement_ignored_names_empty_and_repeated_messages(self):
        # 两条状态消息才能测出“替换误写成合并”；第二条故意省略第一条出现过的关节。
        self.load(MIXED)
        state = {'hinge_joint': 0.7, 'slide_joint': -0.5, 'spin_joint': 2}
        self.publish_state(state, {'sec': 200, 'nanosec': 1})
        self.verify_snapshot(MIXED, state, {'sec': 200, 'nanosec': 1})
        replacement = {'slide_joint': 0.25, 'unknown_joint': 123, 'fixed_mount': 9}
        stamp = {'sec': 199, 'nanosec': 987654321}  # timestamp is copied, not ordered or regenerated
        for _ in range(2):
            self.publish_state(replacement, stamp)
            self.verify_snapshot(MIXED, replacement, stamp)
        self.publish_state({}, {'sec': 201, 'nanosec': 0})
        self.verify_snapshot(MIXED, {}, {'sec': 201, 'nanosec': 0})

    def test_reload_resets_and_rejection_preserves_dynamic_state(self):
        # 拒绝必须保留旧状态；成功重载归零则是当前实现策略，不是课程统一要求。
        accepted = self.load(MIXED)
        state = {'hinge_joint': -1.2, 'slide_joint': 0.2}
        stamp = {'sec': 300, 'nanosec': 10}
        self.publish_state(state, stamp)
        self.verify_snapshot(MIXED, state, stamp)
        rejected = self.load('<robot/>', False)
        self.assertEqual(rejected['loaded_version'], accepted['loaded_version'])
        self.verify_snapshot(MIXED, state, stamp)
        # Same joint names in a new robot must still use the documented reset policy.
        self.load(MIXED)
        self.verify_snapshot(MIXED, {}, {'sec': 0, 'nanosec': 0})
        camera = (ROOT/'robots/pan_tilt.urdf').read_text()
        self.load(camera)
        self.verify_snapshot(camera, {}, {'sec': 0, 'nanosec': 0})

    def test_cleaner_side_arms_lift_and_slide(self):
        text = (ROOT/'robots/dual_arm_cleaner.urdf').read_text()
        self.load(text)
        states = [
            {'left_extension': 0.1, 'right_extension': 0.1},
            {'left_lift_joint': 0.05, 'right_lift_joint': 0.05},
            {'left_slide_joint': 0.08, 'right_slide_joint': 0.08},
            {'left_lift_joint': 0.05, 'right_lift_joint': 0.05,
             'left_slide_joint': 0.08, 'right_slide_joint': 0.08}]
        for index, state in enumerate(states):
            stamp = {'sec': 400+index, 'nanosec': 8}
            self.publish_state(state, stamp)
            self.verify_snapshot(text, state, stamp)
        # Independent hand-calculated position: no automatic chassis lifting.
        _, poses = oracle(text, states[-1])
        self.assertAlmostEqual(poses['left_support_foot'][0][3], 0.15)
        self.assertAlmostEqual(poses['left_support_foot'][2][3], -0.039)

    def test_fetch_nonzero_positions(self):
        text = (ROOT/'robots/fetch/fetch.urdf').read_text()
        state = {}
        for joint in ET.fromstring(text).findall('joint'):
            kind = joint.get('type')
            if kind == 'continuous':
                state[joint.get('name')] = -1.25*math.pi
            elif kind in ('revolute', 'prismatic'):
                limit = joint.find('limit')
                low, high = float(limit.get('lower', 0)), float(limit.get('upper', 0))
                state[joint.get('name')] = low+0.4*(high-low)
        self.load(text)
        stamp = {'sec': 500, 'nanosec': 42}
        self.publish_state(state, stamp)
        self.verify_snapshot(text, state, stamp)

    def test_scaled_rotation_axes(self):
        for i, scale in enumerate(['1e-200', '1e200']):
            text = MIXED.replace('1 2 -3', f'{scale} 0 0')
            self.load(text)
            state, stamp = {'hinge_joint': math.pi}, {'sec': 600+i, 'nanosec': 0}
            self.publish_state(state, stamp)
            self.verify_snapshot(text, state, stamp)


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Phase5Tests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
