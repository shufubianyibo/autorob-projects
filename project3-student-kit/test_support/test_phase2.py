#!/usr/bin/env python3
"""Description handling over external TCP, reusing the Phase 1 runtime harness."""
import time
import unittest
from test_phase1 import Client, Phase1Tests, ROOT


class Phase2Tests(unittest.TestCase):
    setUpClass = classmethod(Phase1Tests.setUpClass.__func__)
    stop = classmethod(Phase1Tests.stop.__func__)

    def setUp(self):
        self.client = Client()
        self.addCleanup(self.client.close)

    def load(self, description, accepted=True):
        # set 成功只说明存储完成；取返回的版本，轮询同一版本的 description_status 才算加载完成。
        # 本 helper 假设测试期间无其他客户端改描述；并发写入时规范允许跳过中间版本。
        response = self.client.call('set_param', {'name': 'robot_description', 'value': description})
        self.assertTrue(response['result'])
        version = response['values']['version']
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            response = self.client.call('get_param', {'name': '/robot_state_publisher/description_status'})
            if response['result'] and response['values']['value']['version'] >= version:
                status = response['values']['value']
                self.assertEqual(status['version'], version)
                self.assertEqual(status['accepted'], accepted, status)
                self.assertEqual(bool(status['error']), not accepted)
                if accepted:
                    self.assertEqual(status['loaded_version'], version)
                return status
            time.sleep(0.02)
        self.fail('description status did not arrive within 2 seconds')

    def test_00_reject_before_first_load(self):
        status = self.load(None, False)
        self.assertEqual(status['loaded_version'], 0)
        self.assertEqual(status['root_link'], '')

    def test_camera_reject_and_replace(self):
        camera = self.load((ROOT / 'robots/pan_tilt.urdf').read_text())
        self.assertEqual(camera['root_link'], 'base_link')
        rejected = self.load('<robot><link name="broken"></robot>', False)
        self.assertEqual(rejected['loaded_version'], camera['loaded_version'])
        self.assertEqual(rejected['root_link'], 'base_link')
        replacement = self.load('<robot><link name="new_root"/></robot>')
        self.assertEqual(replacement['root_link'], 'new_root')

    def test_invalid_descriptions_preserve_model(self):
        previous = self.load('<robot><link name="retained"/></robot>')
        invalid = [42, {}, '', '   ', '<wrong/>', '<robot/>',
                   '<robot><link/></robot>', '<robot><link name="a"/><link name="b"/></robot>',
                   '<robot><link name="a"/></robot><robot/>',
                   'garbage<robot><link name="a"/></robot>',
                   '<robot><link name="a"/></robot>garbage']
        def joint(content, attrs='name="j" type="fixed"'):
            return ('<robot><link name="a"/><link name="b"/>'
                    f'<joint {attrs}>{content}</joint></robot>')
        edges = '<parent link="a"/><child link="b"/>'
        invalid += [joint(edges, 'type="fixed"'), joint(edges, 'name="j"'),
                    joint(edges, 'name="j" type="floating"'), joint('<parent link="a"/>'),
                    joint('<parent link="missing"/><child link="b"/>'),
                    joint(edges, 'name="j" type="revolute"'),
                    joint(edges + '<limit lower="two"/>', 'name="j" type="prismatic"'),
                    joint(edges + '<origin xyz="1 2"/>'),
                    joint(edges + '<origin rpy="0 nope 0"/>'),
                    joint(edges + '<axis xyz="0,0,1"/>')]
        for shape in ['<box/>', '<box size="1 2"/>', '<sphere radius="x"/>',
                      '<cylinder radius="1"/>', '<mesh/>', '<capsule/>', '']:
            invalid.append('<robot><link name="a"><visual><geometry>' + shape +
                           '</geometry></visual></link></robot>')
        # One root plus a disconnected cycle must terminate and reject.
        invalid.append('<robot><link name="r"/><link name="a"/><link name="b"/>'
                       '<joint name="ab" type="fixed"><parent link="a"/><child link="b"/></joint>'
                       '<joint name="ba" type="fixed"><parent link="b"/><child link="a"/></joint></robot>')
        for description in invalid:
            with self.subTest(description=description):
                status = self.load(description, False)
                self.assertEqual(status['loaded_version'], previous['loaded_version'])
                self.assertEqual(status['root_link'], 'retained')

    def test_real_xml_defaults_and_large_description(self):
        text = '''  <?xml version="1.0"?>
<robot xmlns:xacro="http://example.test" xmlns="urn:robot">
<!-- <joint name="ignored"> --><?test ok?>
<joint name="joint" type="continuous"><parent link="r&amp;&#65;"/><child link="child"/>
<origin xyz="+1 .25 3." rpy="1e-400 -2E+0 1.5e-1"></origin><axis/>
<limit lower="ignored"/></joint>
<link name="child"><visual><geometry><mesh filename="package://camera"/></geometry></visual></link>
<link name="r&amp;A"/><gazebo><![CDATA[<joint>ignored]]><joint/><link/></gazebo>
</robot>'''.replace('\n', '\r\n')
        self.assertEqual(self.load(text)['root_link'], 'r&A')
        text = '<robot><!--' + 'x' * 1000000 + '--><link name="large_root"/></robot>'
        self.assertEqual(self.load(text)['root_link'], 'large_root')
        fetch = self.load((ROOT / 'robots/fetch/fetch.urdf').read_text())
        self.assertEqual(fetch['root_link'], 'base_link')


if __name__ == '__main__':
    # Avoid discovering the imported harness as a second test class.
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Phase2Tests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(not result.wasSuccessful())
