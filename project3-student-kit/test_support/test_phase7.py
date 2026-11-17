#!/usr/bin/env python3
"""Robustness through external TCP: wire bounds, real XML, and atomic loads."""
import json
import time
import unittest
from test_phase1 import Client, ROOT
from test_phase2 import Phase2Tests
from test_phase5 import MIXED, Phase5Tests


class Phase7Tests(unittest.TestCase):
    setUpClass = classmethod(Phase2Tests.setUpClass.__func__)
    stop = classmethod(Phase2Tests.stop.__func__)
    setUp = Phase2Tests.setUp
    load = Phase2Tests.load
    publish_state = Phase5Tests.publish_state
    verify_snapshot = Phase5Tests.verify_snapshot

    def responsive(self):
        start = time.monotonic()
        reply = self.client.call('get_param', {'name': 'robot_description'})
        self.assertLess(time.monotonic()-start, 2)
        return reply

    def test_fragmented_near_mib_fetch_and_roundtrip(self):
        fetch = (ROOT/'robots/fetch/fetch.urdf').read_text()
        self.load(fetch)
        self.verify_snapshot(fetch, {}, {'sec': 0, 'nanosec': 0})
        request = {'op': 'call_service', 'service': '/param_server/set_param',
                   'id': 'near-mib', 'args': {'name': 'robot_description', 'value': fetch+'<!-- -->'}}
        encode = lambda: json.dumps(request, ensure_ascii=False).encode()+b'\n'
        target = 1024*1024-4096  # allow differing JSON escaping and service envelopes
        padding = target-len(encode())
        description = fetch+'<!-- '+('x'*padding)+'-->'
        request['args']['value'] = description
        wire = encode()
        self.assertGreater(len(wire), 1024*1024-8192)
        self.assertLessEqual(len(wire), 1024*1024)
        sender = Client()
        self.addCleanup(sender.close)
        # An incomplete JSON line must not block other connections or replace the robot.
        sender.socket.sendall(wire[:len(wire)//2])
        self.assertEqual(self.responsive()['values']['value'], fetch)
        for start in range(len(wire)//2, len(wire), 8191):
            sender.socket.sendall(wire[start:start+8191])
        reply = sender.read()
        self.assertTrue(reply['result'])
        version = reply['values']['version']
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            status = self.client.call('get_param', {'name': '/robot_state_publisher/description_status'})['values']['value']
            if status['version'] == version:
                break
            time.sleep(0.02)
        else:
            self.fail('large Fetch not processed in 2 seconds')
        self.assertTrue(status['accepted'], status)
        self.assertEqual(status['loaded_version'], version)
        sender.send(op='call_service', service='/param_server/get_param',
                    id='roundtrip', args={'name': 'robot_description'})
        raw = sender.stream.readline()
        self.assertGreater(len(raw), 1024*1024-8192)
        self.assertLessEqual(len(raw), 1024*1024)
        self.assertEqual(json.loads(raw)['values'], {'value': description, 'version': version})
        self.verify_snapshot(description, {}, {'sec': 0, 'nanosec': 0})
        self.publish_state({'torso_lift_joint': 0.2}, {'sec': 701, 'nanosec': 9})
        self.verify_snapshot(description, {'torso_lift_joint': 0.2}, {'sec': 701, 'nanosec': 9})
        print(f'Near-MiB Fetch: request {len(wire)} bytes, reply {len(raw)} bytes', flush=True)

    def test_rejected_loads_preserve_dynamic_snapshot_then_recover(self):
        accepted = self.load(MIXED)
        state, stamp = {'hinge_joint': 0.07, 'slide_joint': -0.08, 'spin_joint': 1.2}, {'sec': 702, 'nanosec': 123}
        self.publish_state(state, stamp)
        invalid = [None, [], ' ', MIXED[:-8], MIXED.replace('type="fixed"', 'type="planar"'),
                   MIXED.replace('link="tool"', 'link="missing"'),
                   MIXED.replace('xyz="1 2 -3"', 'xyz="1 2 nope"'),
                   MIXED.replace('<limit lower="-0.1" upper="0.1"/>', ''),
                   MIXED.replace('<link name="tool"/>', '<link name="tool"><visual><geometry><capsule/></geometry></visual></link>'),
                   MIXED.replace('</robot>', '<link name="disconnected"/></robot>'),
                   MIXED.replace('</robot>', '<link name="root"/></robot>'),
                   MIXED.replace('</robot>', '<!--'+'x'*1000000)]
        for index, text in enumerate(invalid):
            with self.subTest(case=index):
                status = self.load(text, False)
                self.assertEqual(status['loaded_version'], accepted['loaded_version'])
                self.assertEqual(status['root_link'], accepted['root_link'])
                self.assertEqual(self.responsive()['values']['value'], text)
                self.verify_snapshot(MIXED, state, stamp)
        cleaner = (ROOT/'robots/dual_arm_cleaner.urdf').read_text()
        self.load(cleaner)
        self.verify_snapshot(cleaner, {}, {'sec': 0, 'nanosec': 0})
        self.responsive()

    def test_large_actual_tree_and_successive_replacements(self):
        # 1,000 joints exercise model traversal and large output frames, not just XML padding.
        links = ''.join(f'<link name="n{i}"/>' for i in range(1001))
        joints = ''.join(f'<joint name="j{i}" type="fixed"><parent link="n{i-1}"/>'
                         f'<child link="n{i}"/><origin xyz="0.001 0 0"/></joint>' for i in range(1, 1001))
        tree = '<robot>'+links+joints+'</robot>'
        for text in [tree, (ROOT/'robots/fetch/fetch.urdf').read_text(), MIXED]:
            self.load(text)
            self.verify_snapshot(text, {}, {'sec': 0, 'nanosec': 0})
            self.responsive()


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Phase7Tests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
