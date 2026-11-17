#!/usr/bin/env python3
"""Black-box Phase 5 inverse-kinematics and action checks."""

import math
# 中文导读：IK 测几何往返；action 测拒绝、抢占、取消和连续停留。
import time
import unittest

import test_gateway as gateway


class ActionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self,client,service,args,ident="action"):
        client.send(op="call_service",service=service,id=ident,args=args)
        response=client.read(timeout=3)
        self.assertEqual(response["op"],"service_response")
        self.assertEqual(response["service"],service)
        self.assertEqual(response["id"],ident)
        return response

    def observe(self,*topics):
        client=self.client()
        for index,topic in enumerate(topics):
            client.send(op="subscribe",topic=topic,type="test",id=f"sub-{index}")
            self.assertEqual(client.read()["level"],"info")
        return client

    @staticmethod
    def fk(positions,lengths):
        # Python 独立计算 FK，避免用运行时同一份实现生成期望答案。
        x=y=phi=0.0
        for q,length in zip(positions,lengths):
            phi+=q; x+=length*math.cos(phi); y+=length*math.sin(phi)
        return x,y,phi

    def assert_round_trip(self,response,target,lengths,check_phi):
        self.assertTrue(response["result"],response)
        positions=response["values"]["positions"]
        self.assertEqual(len(positions),len(lengths))
        x,y,phi=self.fk(positions,lengths)
        self.assertAlmostEqual(x,target["x"],delta=1e-9)
        self.assertAlmostEqual(y,target["y"],delta=1e-9)
        if check_phi:
            desired=target.get("phi",0)
            self.assertAlmostEqual(math.remainder(phi-desired,2*math.pi),0,delta=1e-9)

    def test_ik_round_trip_boundaries_and_live_lengths(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller=self.client()
        for target in ({"x":1.1,"y":.4},{"x":2,"y":0},
                       {"x":0,"y":0,"phi":"ignored"}):
            self.assert_round_trip(self.service(caller,"/ik/solve",target),target,[1,1],False)
        self.assertFalse(self.service(caller,"/ik/solve",{"x":2.01,"y":0})["result"])
        self.service(caller,"/arm_sim/set_params",{"lengths":[2,1]})
        self.assertFalse(self.service(caller,"/ik/solve",{"x":.5,"y":0})["result"])
        self.assert_round_trip(self.service(caller,"/ik/solve",{"x":1,"y":0}),
                               {"x":1,"y":0},[2,1],False)
        self.service(caller,"/arm_sim/set_params",{"lengths":[1,1]})
        self.assert_round_trip(self.service(caller,"/ik/solve",{"x":.5,"y":0}),
                               {"x":.5,"y":0},[1,1],False)

        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("3")
        caller=self.client(); lengths=[1,1,1]
        q=[.2,-.5,.7]; x,y,phi=self.fk(q,lengths)
        target={"x":x,"y":y,"phi":phi}
        self.assert_round_trip(self.service(caller,"/ik/solve",target),target,lengths,True)
        q=[.3,-.2,-.1]; x,y,_=self.fk(q,lengths)
        self.assert_round_trip(self.service(caller,"/ik/solve",{"x":x,"y":y}),
                               {"x":x,"y":y},lengths,True)
        for invalid in ({"y":0},{"x":1,"y":0,"phi":"bad"},
                        {"x":3,"y":0,"phi":math.pi}):
            response=self.service(caller,"/ik/solve",invalid)
            self.assertFalse(response["result"]); self.assertTrue(response["status"])
        self.assertTrue(self.service(caller,"/ik/solve",target)["result"])

    def test_action_validation_preemption_cancel_and_order(self):
        # 有效目标→无效新目标→错误取消 ID→有效新目标，检查保存与抢占顺序。
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller=self.client()
        observer=self.observe("/ik_action/result","/joint_trajectory","/ik_action/feedback")
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":0})
        self.service(caller,"/arm_sim/reset",{})
        first=self.service(caller,"/ik_action/send_goal",
                           {"x":0,"y":2,"epsilon":.01,"success_hold":1})
        self.assertTrue(first["result"]); first_id=first["values"]["goal_id"]
        command=observer.read()
        self.assertEqual(command["topic"],"/joint_trajectory")
        feedback=observer.read()
        self.assertEqual(feedback["topic"],"/ik_action/feedback")
        self.assertEqual(feedback["msg"]["goal_id"],first_id)
        self.assertEqual(len(feedback["msg"]["positions"]),2)

        rejected=self.service(caller,"/ik_action/send_goal",{"x":3,"y":0})
        self.assertFalse(rejected["result"]); self.assertTrue(rejected["status"])
        mismatch=self.service(caller,"/ik_action/cancel_goal",{"goal_id":"wrong"})
        self.assertFalse(mismatch["result"])

        second=self.service(caller,"/ik_action/send_goal",
                            {"x":-2,"y":0,"epsilon":.02,"success_hold":1})
        self.assertTrue(second["result"]); second_id=second["values"]["goal_id"]
        self.assertNotEqual(first_id,second_id)
        old_result=observer.read()
        self.assertEqual(old_result["topic"],"/ik_action/result")
        self.assertEqual(old_result["msg"]["goal_id"],first_id)
        self.assertEqual(old_result["msg"]["outcome"],"preempted")
        replacement=observer.read()
        self.assertEqual(replacement["topic"],"/joint_trajectory")
        commanded=replacement["msg"]["points"][-1]["positions"]
        x,y,_=self.fk(commanded,[1,1])
        self.assertAlmostEqual(x,-2,delta=1e-9)
        self.assertAlmostEqual(y,0,delta=1e-9)
        replacement_feedback=observer.read()
        self.assertEqual(replacement_feedback["topic"],"/ik_action/feedback")
        self.assertEqual(replacement_feedback["msg"]["goal_id"],second_id)

        canceled=self.service(caller,"/ik_action/cancel_goal",{"goal_id":second_id})
        self.assertTrue(canceled["result"])
        result=observer.read()
        self.assertEqual(result["topic"],"/ik_action/result")
        self.assertEqual(result["msg"]["goal_id"],second_id)
        self.assertEqual(result["msg"]["outcome"],"preempted")
        self.assertFalse(self.service(caller,"/ik_action/cancel_goal",{})["result"])

    def test_pause_aware_dwell_zero_hold_reset_and_no_auto_enable(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller=self.client(); observer=self.observe("/ik_action/feedback","/ik_action/result")
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":0})
        self.service(caller,"/arm_sim/reset",{})
        self.assertFalse(self.service(caller,"/pid_controller/enable",{})["values"]["data"])

        goal=self.service(caller,"/ik_action/send_goal",
                          {"x":2,"y":0,"epsilon":.001,"success_hold":.05})
        goal_id=goal["values"]["goal_id"]
        feedback=observer.read()
        self.assertEqual(feedback["topic"],"/ik_action/feedback")
        self.assertEqual(feedback["msg"]["elapsed"],0)
        time.sleep(.1)
        observer.quiet()
        self.assertFalse(self.service(caller,"/pid_controller/enable",{})["values"]["data"])

        self.service(caller,"/arm_sim/pause",{"data":False})
        reached=None; deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            message=observer.read()
            if message["topic"]=="/ik_action/result": reached=message["msg"]; break
        self.assertIsNotNone(reached)
        self.assertEqual(reached["goal_id"],goal_id)
        self.assertEqual(reached["outcome"],"reached")
        self.assertLessEqual(reached["final_distance"],.001)

        self.service(caller,"/arm_sim/pause",{"data":True})
        immediate=self.service(caller,"/ik_action/send_goal",
                               {"x":2,"y":0,"epsilon":.001,"success_hold":0})
        immediate_id=immediate["values"]["goal_id"]
        seen=[]
        while len(seen)<2:
            seen.append(observer.read())
        self.assertEqual([m["topic"] for m in seen],
                         ["/ik_action/feedback","/ik_action/result"])
        self.assertEqual(seen[-1]["msg"]["goal_id"],immediate_id)
        self.assertEqual(seen[-1]["msg"]["outcome"],"reached")

        active=self.service(caller,"/ik_action/send_goal",
                            {"x":0,"y":2,"epsilon":.001,"success_hold":1})
        active_id=active["values"]["goal_id"]
        self.assertEqual(observer.read()["topic"],"/ik_action/feedback")
        self.service(caller,"/arm_sim/reset",{})
        reset_result=observer.read()
        self.assertEqual(reset_result["topic"],"/ik_action/result")
        self.assertEqual(reset_result["msg"]["goal_id"],active_id)
        self.assertEqual(reset_result["msg"]["outcome"],"preempted")
        observer.quiet()

    def test_z_action_drives_enabled_controller_to_target(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller=self.client(); observer=self.observe("/ik_action/feedback","/ik_action/result")
        target_q=[.4,-.6]; x,y,_=self.fk(target_q,[1,1])
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/set_params",{"gravity":0,"masses":[1,1],"lengths":[1,1]})
        self.service(caller,"/arm_sim/set_integrator",{"method":"rk4","timestep":.001})
        self.service(caller,"/arm_sim/reset",{})
        self.service(caller,"/pid_controller/set_gains",
                     {"kp":[180,180],"ki":[45,45],"kd":[35,35]})
        self.service(caller,"/pid_controller/enable",{"data":True})
        goal=self.service(caller,"/ik_action/send_goal",
                          {"x":x,"y":y,"epsilon":.04,"success_hold":.05})
        goal_id=goal["values"]["goal_id"]
        self.service(caller,"/arm_sim/pause",{"data":False})
        reached=None; feedback_count=0; deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            message=observer.read()
            if message["topic"]=="/ik_action/feedback":
                feedback_count+=1
                self.assertEqual(message["msg"]["goal_id"],goal_id)
                self.assertGreaterEqual(message["msg"]["distance_remaining"],0)
            else:
                reached=message["msg"]; break
        self.assertIsNotNone(reached,"action did not reach target")
        self.assertGreater(feedback_count,2)
        self.assertEqual(reached["goal_id"],goal_id)
        self.assertEqual(reached["outcome"],"reached")
        self.assertLessEqual(reached["final_distance"],.04)


if __name__=="__main__":
    unittest.main(verbosity=2)
