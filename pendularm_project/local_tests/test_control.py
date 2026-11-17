#!/usr/bin/env python3
"""Black-box Phase 4 PID and trajectory checks."""

import math
# 中文导读：先验证 PID 接口和状态语义，再观察带重力时的收敛与平衡力矩。
import select
import time
import unittest

import test_gateway as gateway


class ControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    def setUp(self):
        # Each test owns its initial controller/plant state. A subscriber opened
        # before reset can otherwise consume effort buffered from the last test.
        gateway.GatewayTests.setUp(self)
        gateway.GatewayTests.stop()
        gateway.GatewayTests.launch("2")
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self,client,service,args,ident="control"):
        client.send(op="call_service",service=service,id=ident,args=args)
        response=client.read(timeout=3)
        self.assertEqual(response["op"],"service_response")
        self.assertEqual(response["service"],service)
        self.assertEqual(response["id"],ident)
        return response

    def subscribe_states(self):
        client=self.client()
        client.send(op="subscribe",topic="/joint_states",type="sensor_msgs/JointState",id="states")
        self.assertEqual(client.read()["level"],"info")
        return client

    def state(self,subscriber,timeout=1):
        message=subscriber.read(timeout)
        self.assertEqual(message["op"],"publish")
        self.assertEqual(message["topic"],"/joint_states")
        return message["msg"]

    def latest_state(self,subscriber):
        latest=self.state(subscriber)
        while b"\n" in subscriber.buf or select.select([subscriber.sock],[],[],.002)[0]:
            latest=self.state(subscriber)
        return latest

    def trajectory(self,client,positions,velocities=None,first=None):
        points=[]
        if first is not None:
            points.append({"positions":first,"velocities":[0]*len(first)})
        final={"positions":positions}
        if velocities is not None:
            final["velocities"]=velocities
        points.append(final)
        client.send(op="publish",topic="/joint_trajectory",msg={
            "header":{"stamp":{"sec":0,"nanosec":0},"frame_id":""},
            "joint_names":[f"joint{i+1}" for i in range(len(positions))],
            "points":points})
        client.barrier()

    @staticmethod
    def gravity_load(position,masses,lengths,gravity):
        n=len(position)
        phi=[]
        running=0
        for q in position:
            running+=q; phi.append(running)
        result=[0.0]*n
        for link in range(n):
            for joint in range(link+1):
                jacobian_y=0.0
                for segment in range(joint,link+1):
                    coefficient=.5*lengths[link] if segment==link else lengths[segment]
                    jacobian_y+=coefficient*math.cos(phi[segment])
                result[joint]+=masses[link]*gravity*jacobian_y
        return result

    def test_a_services_partial_updates_and_disabled_default(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller,states=self.client(),self.subscribe_states()
        enabled=self.service(caller,"/pid_controller/enable",{})
        self.assertTrue(enabled["result"]); self.assertFalse(enabled["values"]["data"])
        gains=self.service(caller,"/pid_controller/set_gains",{})
        self.assertEqual(gains["values"],{"kp":[100,100],"ki":[20,20],"kd":[20,20]})
        mixed=self.service(caller,"/pid_controller/set_gains",
                           {"kp":[2,3],"ki":[1,-1],"kd":[4,5]})
        self.assertFalse(mixed["result"]); self.assertTrue(mixed["status"])
        self.assertEqual(mixed["values"],{"kp":[2,3],"ki":[20,20],"kd":[4,5]})
        invalid=self.service(caller,"/pid_controller/enable",{"data":"yes"})
        self.assertFalse(invalid["result"]); self.assertFalse(invalid["values"]["data"])
        sample=self.state(states)
        self.assertEqual(sample["effort"],[0,0])

    def test_trajectory_final_point_velocity_fallback_and_invalid_preservation(self):
        caller,publisher,states=self.client(),self.client(),self.subscribe_states()
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":0,"masses":[1000,1000],"lengths":[1,1]})
        self.service(caller,"/arm_sim/reset",{})
        self.service(caller,"/pid_controller/set_gains",{"kp":[1,1],"ki":[0,0],"kd":[1,1]})
        self.trajectory(publisher,[.4,-.3],velocities=[9],first=[10,10])
        self.service(caller,"/pid_controller/enable",{"data":True})
        self.service(caller,"/arm_sim/pause",{"data":False})
        deadline=time.monotonic()+1
        observed=None
        while time.monotonic()<deadline:
            sample=self.state(states)
            if any(abs(x)>1e-6 for x in sample["effort"]): observed=sample; break
        self.assertIsNotNone(observed)
        self.assertAlmostEqual(observed["effort"][0],.4,delta=.03)
        self.assertAlmostEqual(observed["effort"][1],-.3,delta=.03)

        self.service(caller,"/arm_sim/pause",{"data":True})
        before=self.latest_state(states)["effort"]
        self.trajectory(publisher,[1],velocities=[100,100])
        self.service(caller,"/arm_sim/pause",{"data":False})
        after=self.state(states)["effort"]
        for a,b in zip(after,before): self.assertAlmostEqual(a,b,delta=.08)

    def test_gain_preservation_enable_clear_and_reset(self):
        caller,publisher,states=self.client(),self.client(),self.subscribe_states()
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":0,"masses":[10,10],"lengths":[1,1]})
        self.service(caller,"/arm_sim/set_integrator",{"method":"rk4","timestep":.001})
        self.service(caller,"/arm_sim/reset",{})
        self.service(caller,"/pid_controller/set_gains",{"kp":[0,0],"ki":[10,10],"kd":[0,0]})
        self.trajectory(publisher,[1,0])
        self.service(caller,"/pid_controller/enable",{"data":True})
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.12)
        self.service(caller,"/arm_sim/pause",{"data":True})
        accumulated=self.latest_state(states)["effort"][0]
        self.assertGreater(accumulated,.7)

        self.service(caller,"/pid_controller/set_gains",{"ki":[20,20]})
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.025)
        self.service(caller,"/arm_sim/pause",{"data":True})
        preserved=self.latest_state(states)["effort"][0]
        self.assertGreater(preserved,1.5*accumulated)

        self.service(caller,"/pid_controller/enable",{"data":False})
        self.service(caller,"/pid_controller/enable",{"data":True})
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.025)
        self.service(caller,"/arm_sim/pause",{"data":True})
        cleared=self.latest_state(states)["effort"][0]
        self.assertLess(cleared,.7)

        self.service(caller,"/arm_sim/reset",{})
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.025)
        self.service(caller,"/arm_sim/pause",{"data":True})
        reset=self.latest_state(states)
        self.assertTrue(all(abs(x)<1e-12 for x in reset["position"]+reset["velocity"]+reset["effort"]))

    def test_pd_gravity_offset_and_integral_correction(self):
        # ki=0 与 ki>0 对照检验积分作用；只测零重力会漏掉稳态误差问题。
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller,publisher,states=self.client(),self.client(),self.subscribe_states()
        target=[.25,-.35]
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":9.81,"masses":[1,1],"lengths":[1,1]})
        self.service(caller,"/arm_sim/set_integrator",{"method":"rk4","timestep":.001})
        self.service(caller,"/arm_sim/reset",{})
        self.service(caller,"/pid_controller/set_gains",
                     {"kp":[180,180],"ki":[0,0],"kd":[35,35]})
        self.trajectory(publisher,target)
        self.service(caller,"/pid_controller/enable",{"data":True})
        self.service(caller,"/arm_sim/pause",{"data":False})
        deadline=time.monotonic()+4
        pd=None
        while time.monotonic()<deadline:
            pd=self.state(states)
        pd_error=max(abs(a-b) for a,b in zip(pd["position"],target))
        self.assertGreater(pd_error,.05,"PD unexpectedly removed gravity offset")
        self.assertLess(max(abs(v) for v in pd["velocity"]),.08)

        self.service(caller,"/pid_controller/set_gains",{"ki":[45,45]})
        deadline=time.monotonic()+8
        corrected=None
        while time.monotonic()<deadline:
            sample=self.state(states)
            error=max(abs(a-b) for a,b in zip(sample["position"],target))
            if error<.04 and max(abs(v) for v in sample["velocity"])<.06:
                corrected=sample; break
        self.assertIsNotNone(corrected,"integral gain did not remove gravity offset")
        corrected_error=max(abs(a-b) for a,b in zip(corrected["position"],target))
        self.assertLess(corrected_error,pd_error/2)

    def test_z_convergence_and_gravity_effort_both_link_counts(self):
        # 同时约束位置误差和速度，避免把瞬间经过目标误判为稳定收敛。
        for links,target in (("2",[.25,-.35]),("3",[.2,-.3,.2])):
            gateway.GatewayTests.stop(); gateway.GatewayTests.launch(links)
            caller,publisher,states=self.client(),self.client(),self.subscribe_states()
            n=int(links); ones=[1]*n
            self.service(caller,"/arm_sim/pause",{"data":True})
            self.service(caller,"/arm_sim/set_params",{"gravity":9.81,"masses":ones,"lengths":ones})
            self.service(caller,"/arm_sim/set_integrator",{"method":"rk4","timestep":.001})
            self.service(caller,"/arm_sim/reset",{})
            self.service(caller,"/pid_controller/set_gains",
                         {"kp":[180]*n,"ki":[45]*n,"kd":[35]*n})
            self.trajectory(publisher,target)
            self.service(caller,"/pid_controller/enable",{"data":True})
            self.service(caller,"/arm_sim/pause",{"data":False})
            deadline=time.monotonic()+8
            settled=None
            inside_since=None
            while time.monotonic()<deadline:
                sample=self.state(states)
                error=max(abs(a-b) for a,b in zip(sample["position"],target))
                speed=max(abs(x) for x in sample["velocity"])
                if error<.04 and speed<.06:
                    if inside_since is None: inside_since=time.monotonic()
                    if time.monotonic()-inside_since>=.2:
                        settled=sample
                        break
                else:
                    inside_since=None
            self.assertIsNotNone(settled,f"{links}-link controller did not converge")
            expected=self.gravity_load(settled["position"],ones,ones,9.81)
            for actual,load in zip(settled["effort"],expected):
                self.assertAlmostEqual(actual,load,delta=1.5)


if __name__=="__main__":
    unittest.main(verbosity=2)
