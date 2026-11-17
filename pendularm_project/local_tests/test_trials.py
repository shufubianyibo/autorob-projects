#!/usr/bin/env python3
"""Black-box Phase 6 trial lifecycle checks."""

import time
# 中文导读：试验测试关注生命周期和字段清理，不要求某个固定随机目标。
import unittest

import test_gateway as gateway


class TrialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self, client, service, args, ident="trial"):
        client.send(op="call_service", service=service, id=ident, args=args)
        response = client.read(timeout=3)
        self.assertEqual(response["op"], "service_response")
        self.assertEqual(response["service"], service)
        self.assertEqual(response["id"], ident)
        return response

    def observe_status(self):
        observer = self.client()
        observer.send(op="subscribe", topic="/ik_trial/status", type="ik_trial/Status",
                      id="trial-status")
        self.assertEqual(observer.read()["level"], "info")
        return observer

    def status_until(self, observer, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            message = observer.read(timeout=max(.01, deadline - time.monotonic()))
            self.assertEqual(message["topic"], "/ik_trial/status")
            last = message["msg"]
            if predicate(last):
                return last
        self.fail(f"trial status predicate not met; last={last}")

    def assert_status_shape(self, status, joints, in_flight):
        # 停止后 target/error/desired_positions 必须为 null，不能只检查 running。
        self.assertEqual(set(status), {"running", "elapsed", "duration", "targets_reached",
                                      "target", "error", "desired_positions", "action_status"})
        self.assertIs(type(status["running"]), bool)
        self.assertGreaterEqual(status["elapsed"], 0)
        self.assertGreater(status["duration"], 0)
        self.assertGreaterEqual(status["targets_reached"], 0)
        self.assertIn(status["action_status"], ("idle", "active", "reached", "preempted"))
        if in_flight:
            self.assertEqual(set(status["target"]), {"x", "y"} | ({"phi"} if joints == 3 else set()))
        else:
            self.assertIsNone(status["target"])
            self.assertIsNone(status["error"])
            self.assertIsNone(status["desired_positions"])
            self.assertEqual(status["action_status"], "idle")

    def test_start_partial_settings_skip_stop_and_expiry(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client(); observer = self.observe_status()
        self.service(caller, "/arm_sim/pause", {"data": True})
        invalid = self.service(caller, "/ik_trial/start",
                               {"duration": .25, "epsilon": -1, "success_hold": .5})
        self.assertFalse(invalid["result"])
        self.assertEqual(invalid["values"], {"duration": .25, "epsilon": .03,
                                             "success_hold": .5})

        started = self.service(caller, "/ik_trial/start", {})
        self.assertTrue(started["result"], started)
        self.assertEqual(started["values"], invalid["values"])
        first = self.status_until(observer, lambda s: s["running"] and s["action_status"] == "active")
        self.assert_status_shape(first, 2, True)
        first_target = first["target"]
        feedback = self.status_until(observer, lambda s: s["desired_positions"] is not None)
        self.assertEqual(len(feedback["desired_positions"]), 2)
        self.assertGreaterEqual(feedback["error"], 0)

        skipped = self.service(caller, "/ik_trial/skip", {})
        self.assertTrue(skipped["result"], skipped)
        replacement = self.status_until(observer, lambda s: s["running"] and s["target"] != first_target)
        self.assertEqual(replacement["targets_reached"], 0)
        self.assertEqual(replacement["action_status"], "active")

        self.assertTrue(self.service(caller, "/ik_trial/stop", {})["result"])
        stopped = self.status_until(observer, lambda s: not s["running"])
        self.assert_status_shape(stopped, 2, False)
        self.assertFalse(self.service(caller, "/ik_trial/stop", {})["result"])
        self.assertFalse(self.service(caller, "/ik_trial/skip", {})["result"])

        self.assertTrue(self.service(caller, "/ik_trial/start",
                                     {"duration": .12, "success_hold": 1})["result"])
        expired = self.status_until(observer, lambda s: not s["running"], timeout=1)
        self.assertGreaterEqual(expired["elapsed"], .1)
        self.assert_status_shape(expired, 2, False)

    def test_reached_count_restart_and_reset(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client(); observer = self.observe_status()
        self.service(caller, "/arm_sim/set_params", {"gravity": 0})
        self.service(caller, "/arm_sim/reset", {})
        started = self.service(caller, "/ik_trial/start",
                               {"duration": .6, "epsilon": 10, "success_hold": .01})
        self.assertTrue(started["result"])
        reached = self.status_until(observer, lambda s: s["running"] and s["targets_reached"] >= 1)
        self.assertGreaterEqual(reached["targets_reached"], 1)

        self.service(caller, "/arm_sim/pause", {"data": True})
        restarted = self.service(caller, "/ik_trial/start",
                                 {"duration": .4, "epsilon": .001, "success_hold": 1})
        self.assertTrue(restarted["result"])
        fresh = self.status_until(observer, lambda s: s["running"] and
                                  s["targets_reached"] == 0 and s["elapsed"] < .1)
        self.assert_status_shape(fresh, 2, True)

        self.assertTrue(self.service(caller, "/arm_sim/reset", {})["result"])
        reset_status = self.status_until(observer, lambda s: not s["running"])
        self.assert_status_shape(reset_status, 2, False)

    def test_three_link_target_and_feedback_shape(self):
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("3")
        caller = self.client(); observer = self.observe_status()
        self.service(caller, "/arm_sim/pause", {"data": True})
        self.service(caller, "/arm_sim/set_params", {"lengths": [1.5, .8, .4]})
        self.assertTrue(self.service(caller, "/ik_trial/start",
                                     {"duration": 1, "epsilon": .01,
                                      "success_hold": .5})["result"])
        status = self.status_until(observer, lambda s: s["desired_positions"] is not None)
        self.assert_status_shape(status, 3, True)
        self.assertEqual(len(status["desired_positions"]), 3)
        self.assertIs(type(status["target"]["phi"]), float)
        self.assertTrue(self.service(caller, "/ik_trial/stop", {})["result"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
