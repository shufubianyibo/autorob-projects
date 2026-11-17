#!/usr/bin/env python3
"""Independent black-box probes for the Phase 3 live arm simulation."""

import math
# 中文导读：独立验证初始重力加速度、三连杆耦合和大步长不稳定后的恢复。
# make test-local 已收录本脚本；与其他黑盒脚本串行执行。
import select
import time
import unittest

import test_gateway as gateway


class Phase3AuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self, client, service, args, ident="phase3-audit"):
        client.send(op="call_service", service=service, id=ident, args=args)
        reply = client.read(timeout=3)
        self.assertEqual(reply["op"], "service_response")
        self.assertEqual(reply["service"], service)
        self.assertEqual(reply["id"], ident)
        return reply

    def subscribe_states(self):
        client = self.client()
        client.send(op="subscribe", topic="/joint_states",
                    type="sensor_msgs/JointState", id="phase3-states")
        self.assertEqual(client.read()["level"], "info")
        return client

    def state(self, subscriber, timeout=1):
        message = subscriber.read(timeout)
        self.assertEqual(message["op"], "publish")
        self.assertEqual(message["topic"], "/joint_states")
        return message["msg"]

    def drain_state(self, subscriber):
        latest = self.state(subscriber)
        while b"\n" in subscriber.buf or select.select([subscriber.sock], [], [], .002)[0]:
            latest = self.state(subscriber)
        return latest

    @staticmethod
    def stamp(state):
        stamp = state["header"]["stamp"]
        return stamp["sec"] + stamp["nanosec"] * 1e-9

    def short_run_acceleration(self, caller, states, masses):
        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": True})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/set_params",
                                     {"masses": masses, "lengths": [1] * len(masses),
                                      "gravity": 9.81})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/set_integrator",
                                     {"method": "euler", "timestep": .0001})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/reset", {})["result"])
        self.drain_state(states)
        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": False})["result"])
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            sample = self.state(states)
            elapsed = self.stamp(sample)
            if elapsed >= .01:
                self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": True})["result"])
                return [velocity / elapsed for velocity in sample["velocity"]]
        self.fail("simulation timestamp did not advance")

    def test_two_link_initial_gravity_acceleration(self):
        gateway.GatewayTests.stop()
        gateway.GatewayTests.launch("2")
        caller, states = self.client(), self.subscribe_states()
        measured = self.short_run_acceleration(caller, states, [1, 1])
        expected = [-9 * 9.81 / 7, 12 * 9.81 / 7]
        print(f"INITIAL_ACCEL measured={measured} expected={expected}", flush=True)
        for actual, target in zip(measured, expected):
            self.assertTrue(math.isclose(actual, target, rel_tol=.015, abs_tol=.02),
                            (actual, target))

    def test_three_link_parameter_coupling_and_shapes(self):
        gateway.GatewayTests.stop()
        gateway.GatewayTests.launch("3")
        caller, states = self.client(), self.subscribe_states()
        baseline = self.short_run_acceleration(caller, states, [1, 1, 1])
        heavy_tip = self.short_run_acceleration(caller, states, [1, 1, 10])
        sample = self.drain_state(states)
        self.assertEqual(sample["name"], ["joint1", "joint2", "joint3"])
        self.assertEqual(sample["effort"], [0, 0, 0])
        self.assertTrue(all(math.isfinite(x) for x in sample["position"] + sample["velocity"]))
        differences = [abs(a - b) for a, b in zip(baseline, heavy_tip)]
        print(f"COUPLING baseline_accel={baseline} heavy_tip_accel={heavy_tip}", flush=True)
        self.assertGreater(max(differences[:2]), .1,
                           "changing link 3 did not influence upstream acceleration")

    def test_large_timestep_diverges_and_reset_recovers(self):
        caller, states = self.client(), self.subscribe_states()
        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": True})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/set_params",
                                     {"masses": [1, 1], "lengths": [1, 1],
                                      "gravity": 9.81})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/set_integrator",
                                     {"method": "rk4", "timestep": 1})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/reset", {})["result"])
        self.drain_state(states)
        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": False})["result"])

        stamps = []
        maximum = 0
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            sample = self.state(states)
            stamps.append(self.stamp(sample))
            maximum = max(maximum, *(abs(x) for x in sample["position"] + sample["velocity"]))
            if maximum > 100 or (len(stamps) >= 5 and len(set(stamps[-5:])) == 1):
                break
        print(f"LARGE_DT max_abs_state={maximum} stamps_tail={stamps[-5:]}", flush=True)
        self.assertTrue(maximum > 100 or (len(stamps) >= 5 and len(set(stamps[-5:])) == 1),
                        "large timestep neither diverged nor halted numerical advancement")

        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": True})["result"])
        reset = self.service(caller, "/arm_sim/reset", {})
        self.assertTrue(reset["result"])
        self.assertEqual(reset["values"], {"position": [0, 0], "velocity": [0, 0]})
        self.assertTrue(self.service(caller, "/arm_sim/set_integrator",
                                     {"method": "rk4", "timestep": .001})["result"])
        self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": False})["result"])
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            sample = self.state(states)
            if 0 < self.stamp(sample) < .2 and all(math.isfinite(x) for x in sample["position"]):
                return
        self.fail("reset did not restore finite, advancing dynamics")


if __name__ == "__main__":
    unittest.main(verbosity=2)
