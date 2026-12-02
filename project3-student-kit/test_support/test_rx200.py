"""RX200 validation and TCP-to-rosbridge integration, no arm required."""
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import time
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from demo import Connection, ROOT
from rx200_bridge import Bridge, JOINTS, MODEL, configuration, feedback, trajectory


def target(value=0):
    return dict(joint_names=list(reversed(JOINTS)), points=[dict(
        positions=[value]*5, time_from_start={'sec': 3, 'nanosec': 0})])


class RX200Tests(unittest.TestCase):
    def test_configuration(self):
        self.assertEqual(configuration({'host':'::1'})['url'], 'ws://[::1]:9090')
        self.assertEqual(configuration({'host':'robot.local','secure':True,'ros':1})['ros'],1)
        for data in ({'host':'ws://robot'}, {'host':'robot','port':True}, {'host':'robot','port':0},
                     {'host':'robot','namespace':'../rx200'}, {'host':'robot','ros':3}):
            with self.assertRaises(ValueError): configuration(data)

    def test_feedback_mapping(self):
        m=feedback(dict(name=list(JOINTS)+['left_finger'], position=[0]*5+[.02],
                        header={'stamp':{'secs':12,'nsecs':34}}))
        self.assertEqual(m['header']['stamp'], {'sec':12,'nanosec':34})
        self.assertEqual(dict(zip(m['name'],m['position']))['right_finger'],-.02)
        for names, values in ((['waist'], [0]), (list(JOINTS), [float('nan')]*5),
                              (list(JOINTS), [0]*4), (['waist']*5, [0]*5)):
            with self.assertRaises(ValueError): feedback(dict(name=names,position=values))

    def test_trajectory_reorders_and_validates_all_points(self):
        measured=dict.fromkeys(JOINTS,0)
        m=target();m['points'][0]['positions']=[.1,.2,.3,.4,.5]
        result=trajectory(m,measured,2)
        self.assertEqual(result['traj']['points'][0]['positions'],[.5,.4,.3,.2,.1])
        self.assertEqual(result['cmd_type'],'group')
        self.assertEqual(trajectory(m,measured,1)['traj']['points'][0]['time_from_start'],{'secs':3,'nsecs':0})
        bad=[]
        b=target();b['points'][0]['positions'][0]=100;bad.append(b)
        b=target();b['points'][0]['positions'][0]=float('inf');bad.append(b)
        b=target();b['points']*=2;bad.append(b)
        b=target();b['joint_names']=['waist']*5;bad.append(b)
        b=target(1);b['points'][0]['time_from_start']['sec']=0;b['points'][0]['time_from_start']['nanosec']=100000000;bad.append(b)
        b=target();b['points'][0]['velocities']=[0]*5;bad.append(b)
        for b in bad:
            with self.assertRaises(ValueError): trajectory(b,measured,2)

    def test_model_joint_fidelity(self):
        mesh=ET.parse(ROOT/'robots/rx200/rx200.urdf')
        preview=ET.parse(MODEL)
        self.assertEqual([ET.tostring(j) for j in mesh.findall('joint')],
                         [ET.tostring(j) for j in preview.findall('joint')])
        self.assertEqual(len(preview.findall('link')),13)

    def test_disarmed_stale_and_queue_behavior(self):
        b=Bridge()
        with self.assertRaises(ValueError): b.arm(True)
        with self.assertRaises(ValueError): b.command(target())
        b.received=time.monotonic();b.state.update(connected=True,ros=2,positions=dict.fromkeys(JOINTS,0))
        b.arm(True);b.command(target());b.arm(False)
        self.assertTrue(b.commands.empty())
        b.arm(True);b.received-=2
        with self.assertRaises(ValueError): b.command(target())
        self.assertFalse(b.status()['armed'])


class MockWebsocket:
    class WebSocketTimeoutException(Exception): pass

    def __init__(self):
        self.sent=[];self.incoming=queue.Queue();self.closed=False

    def create_connection(self,*args,**kwargs): return self
    def settimeout(self,*args): pass
    def send(self,raw): self.sent.append(json.loads(raw))
    def recv(self):
        try: return self.incoming.get(timeout=.02)
        except queue.Empty: raise self.WebSocketTimeoutException()
    def close(self): self.closed=True


def until(fn, timeout=4):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        value=fn()
        if value: return value
        time.sleep(.02)
    raise AssertionError('Timed out waiting for condition')


class RX200IntegrationTests(unittest.TestCase):
    def test_mock_rosbridge_through_real_runtime(self):
        # Use the local suite's lifecycle harness; integration test owns its runtime.
        import socket
        with socket.socket() as probe: probe.bind(('127.0.0.1',9095))
        runtime=subprocess.Popen([str(ROOT/'main')],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        b=Bridge();ws=MockWebsocket();control=bus=None
        try:
            def ready():
                try:
                    c=Connection();c.close();return True
                except OSError: return False
            until(ready)
            import threading
            config=configuration({'host':'mock'})
            b.state.update(config)
            b.thread=threading.Thread(target=b.run,args=(config,ws));b.thread.start()
            until(lambda:b.status()['connected'])
            self.assertEqual(ws.sent[0]['topic'],'/rx200/joint_states')
            self.assertEqual(ws.sent[1]['type'],'interbotix_xs_msgs/msg/JointTrajectoryCommand')
            control=Connection();bus=Connection()
            bus.send(op='subscribe',topic='/xform_world',type='test')
            ws.incoming.put(json.dumps(dict(op='publish',topic='/rx200/joint_states',msg=dict(
                name=list(JOINTS),position=[.1]*5,header={'stamp':{'sec':7,'nanosec':8}}))))
            until(lambda:b.status()['positions'])
            while True:
                m=bus.read()
                if (m.get('op')=='publish' and len(m['msg']['transforms'])==13 and
                    m['msg']['transforms'][0]['header']['stamp']=={'sec':7,'nanosec':8}):
                    frames={t['child_frame_id']:t['matrix'] for t in m['msg']['transforms']}
                    self.assertIn('rx200/ee_gripper_link',frames)
                    self.assertAlmostEqual(frames['rx200/shoulder_link'][0],math.cos(.1))
                    self.assertAlmostEqual(frames['rx200/shoulder_link'][1],math.sin(.1))
                    self.assertAlmostEqual(frames['rx200/shoulder_link'][14],.06566)
                    break
            b.arm(True)
            bus.send(op='publish',topic='/joint_trajectory',msg=target(.2))
            until(lambda:any(m['op']=='publish' for m in ws.sent))
            self.assertEqual(ws.sent[-1]['msg']['traj']['points'][0]['positions'],[.2]*5)
            until(lambda:not b.status()['armed'],timeout=2)
            count=len(ws.sent)
            bus.send(op='publish',topic='/joint_trajectory',msg=target(.3))
            time.sleep(.15);self.assertEqual(len(ws.sent),count)
            b.disconnect();self.assertTrue(ws.closed)
        finally:
            b.disconnect()
            for c in (control,bus):
                if c:c.close()
            runtime.terminate();runtime.wait(timeout=3)


if __name__=='__main__': unittest.main()
