#!/usr/bin/env python3
"""Black-box Phase 3 simulator checks using the existing TCP client helper."""
import math
# 中文导读：验证自由落体、暂停/复位、实时积分器及 checkpoint 与机械臂的隔离。
import select
import time
import unittest

import test_gateway as gateway


class SimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    def setUp(self):
        gateway.GatewayTests.setUp(self)
        gateway.GatewayTests.stop()
        gateway.GatewayTests.launch("2")
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self,client,service,args,ident="sim"):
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
        # 服务与订阅连接不同，可能残留更新前的状态；先读完当前可用帧。
        # 暂停仍持续发布，不能等到连接永久没有数据。
        while b"\n" in subscriber.buf or select.select([subscriber.sock],[],[],.003)[0]:
            latest=self.state(subscriber)
        return latest

    def test_free_fall_shape_rate_pause_and_reset(self):
        caller=self.client(); states=self.subscribe_states()
        initial=self.state(states)
        n=len(initial["name"])
        self.assertEqual(initial["name"],[f"joint{i+1}" for i in range(n)])
        self.assertEqual(initial["effort"],[0]*n)
        samples=[self.state(states) for _ in range(5)]
        self.assertTrue(any(abs(q)>1e-5 for q in samples[-1]["position"]))
        self.assertTrue(any(abs(v)>1e-5 for v in samples[-1]["velocity"]))
        stamps=[s["header"]["stamp"]["sec"]+s["header"]["stamp"]["nanosec"]*1e-9 for s in samples]
        self.assertTrue(all(a<=b for a,b in zip(stamps,stamps[1:])))
        self.assertGreater(stamps[-1],stamps[0])

        response=self.service(caller,"/arm_sim/pause",{"data":True})
        self.assertTrue(response["result"]); self.assertTrue(response["values"]["data"])
        self.latest_state(states)
        frozen=[self.state(states) for _ in range(3)]
        self.assertTrue(all(s["position"]==frozen[0]["position"] for s in frozen))
        frozen_stamps=[s["header"]["stamp"] for s in frozen]
        self.assertTrue(all(stamp==frozen_stamps[0] for stamp in frozen_stamps))
        self.assertTrue(self.service(caller,"/arm_sim/pause",{})["values"]["data"])
        invalid=self.service(caller,"/arm_sim/pause",{"data":"yes"})
        self.assertFalse(invalid["result"])
        self.assertTrue(invalid["values"]["data"])

        reset=self.service(caller,"/arm_sim/reset",{})
        self.assertTrue(reset["result"])
        self.assertEqual(reset["values"],{"position":[0]*n,"velocity":[0]*n})
        after=self.latest_state(states)
        self.assertEqual(after["position"],[0]*n)
        self.assertEqual(after["velocity"],[0]*n)
        self.assertEqual(after["effort"],[0]*n)
        self.assertEqual(after["header"]["stamp"],{"sec":0,"nanosec":0})

    def test_integrator_service_and_all_live_methods(self):
        caller=self.client(); states=self.subscribe_states()
        self.service(caller,"/arm_sim/pause",{"data":True})
        current=self.service(caller,"/arm_sim/set_integrator",{})
        self.assertEqual(current["values"],{"method":"rk4","timestep":.001})
        mixed=self.service(caller,"/arm_sim/set_integrator",{"method":"bad","timestep":.002})
        self.assertFalse(mixed["result"]); self.assertTrue(mixed["status"])
        self.assertEqual(mixed["values"],{"method":"rk4","timestep":.002})
        mixed=self.service(caller,"/arm_sim/set_integrator",{"method":"euler","timestep":0})
        self.assertFalse(mixed["result"])
        self.assertEqual(mixed["values"],{"method":"euler","timestep":.002})
        for method in ("euler","midpoint","verlet","rk4"):
            self.service(caller,"/arm_sim/reset",{})
            response=self.service(caller,"/arm_sim/set_integrator",{"method":method,"timestep":.001})
            self.assertTrue(response["result"],response)
            self.service(caller,"/arm_sim/pause",{"data":False})
            deadline=time.monotonic()+1
            moved=False
            while time.monotonic()<deadline:
                if any(abs(x)>1e-4 for x in self.state(states)["position"]):
                    moved=True; break
            self.assertTrue(moved,method)
            self.service(caller,"/arm_sim/pause",{"data":True})

    def test_parameters_affect_live_dynamics_and_checkpoint_is_isolated(self):
        caller=self.client(); states=self.subscribe_states()
        self.service(caller,"/arm_sim/pause",{"data":True})
        self.service(caller,"/arm_sim/reset",{})
        params=self.service(caller,"/arm_sim/set_params",{"gravity":0})
        self.assertTrue(params["result"])
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.06)
        self.service(caller,"/arm_sim/pause",{"data":True})
        time.sleep(.025)
        zero_g=self.latest_state(states)
        self.assertTrue(all(abs(x)<1e-14 for x in zero_g["position"]+zero_g["velocity"]))

        self.service(caller,"/arm_sim/set_params",{"gravity":9.81})
        self.service(caller,"/arm_sim/pause",{"data":False})
        time.sleep(.06)
        self.service(caller,"/arm_sim/pause",{"data":True})
        time.sleep(.025)
        moving=self.latest_state(states)
        self.assertTrue(any(abs(x)>1e-4 for x in moving["position"]))
        frozen_position=moving["position"]
        frozen_stamp=moving["header"]["stamp"]
        checkpoint=self.service(caller,"/arm_sim/integration_step",
            {"function":"t","x0":0,"dt":.001,"steps":2000,"integrator":"rk4"})
        self.assertTrue(checkpoint["result"])
        after=self.latest_state(states)
        self.assertEqual(after["position"],frozen_position)
        self.assertEqual(after["header"]["stamp"],frozen_stamp)

    def test_z_both_link_counts_and_coupled_motion(self):
        for links in ("2","3"):
            gateway.GatewayTests.stop()
            gateway.GatewayTests.launch(links)
            caller=self.client(); states=self.subscribe_states()
            params=self.service(caller,"/arm_sim/set_params",{})
            self.assertEqual(len(params["values"]["lengths"]),int(links))
            samples=[self.state(states) for _ in range(8)]
            for sample in samples:
                for key in ("name","position","velocity","effort"):
                    self.assertEqual(len(sample[key]),int(links))
                self.assertEqual(sample["effort"],[0]*int(links))
            if links=="3":
                self.assertTrue(all(abs(value)>1e-5 for value in samples[-1]["velocity"]))
            self.service(caller,"/arm_sim/pause",{"data":True})
            for method in ("euler","midpoint","verlet","rk4"):
                self.assertTrue(self.service(caller,"/arm_sim/reset",{})["result"])
                self.assertTrue(self.service(caller,"/arm_sim/set_integrator",
                    {"method":method,"timestep":.001})["result"])
                self.service(caller,"/arm_sim/pause",{"data":False})
                deadline=time.monotonic()+.5
                while time.monotonic()<deadline:
                    if any(abs(value)>1e-5 for value in self.state(states)["velocity"]):
                        break
                else:
                    self.fail(f"{links}-link {method} did not advance")
                self.service(caller,"/arm_sim/pause",{"data":True})


if __name__=="__main__":
    unittest.main(verbosity=2)
