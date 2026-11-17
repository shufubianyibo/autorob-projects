#!/usr/bin/env python3
"""Phase 6 whole-system smoke and instability-recovery checks."""

import time
# 中文导读：验证长任务共存时的响应性，以及数值异常后的 reset 恢复。
import unittest

import test_gateway as gateway


class EndToEndTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self, client, service, args, ident="e2e"):
        client.send(op="call_service", service=service, id=ident, args=args)
        response = client.read(timeout=3)
        self.assertEqual(response["service"], service)
        self.assertEqual(response["id"], ident)
        return response

    def test_trial_and_checkpoint_remain_responsive_for_both_arms(self):
        for links in ("2", "3"):
            with self.subTest(links=links):
                gateway.GatewayTests.stop(); gateway.GatewayTests.launch(links)
                caller = self.client()
                started = self.service(caller, "/ik_trial/start",
                                       {"duration": .2, "epsilon": .03,
                                        "success_hold": .02}, "start")
                self.assertTrue(started["result"], started)
                checkpoint = self.service(caller, "/arm_sim/integration_step",
                    {"integrator": "rk4", "dt": .01, "steps": 10,
                     "x0": 0, "xdot0": 0, "function": "1"}, "checkpoint")
                self.assertTrue(checkpoint["result"], checkpoint)
                self.assertEqual(len(checkpoint["values"]["times"]), 11)
                self.assertTrue(self.service(caller, "/ik_trial/stop", {}, "stop")["result"])
                caller.close(); self.clients.remove(caller)

    def test_nonfinite_plant_halts_server_and_reset_recovers(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client()
        self.assertTrue(self.service(caller, "/ik_trial/start",
                                     {"duration": 2}, "start")["result"])
        configured = self.service(caller, "/arm_sim/set_integrator",
                                  {"method": "rk4", "timestep": 1e308}, "huge")
        self.assertTrue(configured["result"])
        time.sleep(.08)
        # The overflowing physics tick must not terminate or wedge service handling.
        query = self.service(caller, "/arm_sim/set_params", {}, "alive")
        self.assertTrue(query["result"])
        self.assertTrue(self.service(caller, "/arm_sim/set_integrator",
                                     {"method": "rk4", "timestep": .001}, "normal")["result"])
        self.assertTrue(self.service(caller, "/arm_sim/reset", {}, "reset")["result"])
        checkpoint = self.service(caller, "/arm_sim/integration_step",
            {"integrator": "midpoint", "dt": .1, "steps": 2,
             "x0": 0, "xdot0": 0, "function": "0"}, "after-reset")
        self.assertTrue(checkpoint["result"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
