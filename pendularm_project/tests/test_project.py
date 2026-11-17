#!/usr/bin/env python3
"""Grader-facing checks: connect to the existing runtime; never launch or stop it.

Run after `make run`, without a binary argument. Standard library only; the
complete script has a 25-second budget, below the grader's 30-second limit.
"""
import itertools
import json
import math
import select
import socket
import sys
import time
import unittest

ADDRESS = ("127.0.0.1", 9095)
DEADLINE = None


def remaining():
    left = DEADLINE-time.monotonic() if DEADLINE is not None else 25
    if left <= 0:
        raise TimeoutError("external test script exceeded its 25-second budget")
    return min(left, 2)


class Client:
    def __init__(self):
        self.socket = socket.create_connection(ADDRESS, timeout=remaining())
        self.buffer = b""
        self.ids = itertools.count()

    def close(self):
        self.socket.close()

    def send(self, **message):
        self.socket.settimeout(remaining())
        self.socket.sendall(json.dumps(message, allow_nan=False).encode()+b"\n")

    def read(self):
        deadline = time.monotonic()+remaining()
        while b"\n" not in self.buffer:
            wait = min(remaining(), deadline-time.monotonic())
            if wait <= 0 or not select.select([self.socket], [], [], wait)[0]:
                raise TimeoutError("running server did not return a complete JSON frame")
            data = self.socket.recv(65536)
            if not data:
                raise EOFError("running server closed the test connection")
            self.buffer += data
        line, self.buffer = self.buffer.split(b"\n", 1)
        return json.loads(line)

    def service(self, service, args):
        ident = f"external-{next(self.ids)}"
        self.send(op="call_service", service=service, args=args, id=ident)
        result = self.read()
        if (result.get("op"), result.get("service"), result.get("id")) != (
                "service_response", service, ident):
            raise AssertionError(f"incorrect service response envelope: {result}")
        if not isinstance(result.get("result"), bool) or not isinstance(result.get("status"), str):
            raise AssertionError(f"missing result/status: {result}")
        return result


class ProjectTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.caller = Client()
        cls.addClassCleanup(cls.caller.close)
        cls.original = {}
        for service in ("/arm_sim/set_params", "/arm_sim/set_integrator",
                        "/pid_controller/set_gains", "/pid_controller/enable", "/arm_sim/pause"):
            result = cls.caller.service(service, {})
            if not result["result"]:
                raise AssertionError(f"runtime is not ready: {result}")
            cls.original[service] = result["values"]
        cls.n = len(cls.original["/arm_sim/set_params"]["lengths"])
        if cls.n not in (2, 3):
            raise AssertionError(f"unsupported joint count: {cls.n}")

    @classmethod
    def tearDownClass(cls):
        # Restore configuration via services; ownership of the process stays with
        # the grader. Plant state/goals are reset because tests command the arm.
        cls.caller.service("/arm_sim/pause", {"data": True})
        cls.caller.service("/ik_trial/stop", {})
        cls.caller.service("/ik_action/cancel_goal", {})
        cls.caller.service("/arm_sim/reset", {})
        for service, values in cls.original.items():
            cls.caller.service(service, values)

    def setUp(self):
        self.clients = []
        self.caller.service("/arm_sim/pause", {"data": True})
        self.caller.service("/ik_trial/stop", {})
        self.caller.service("/ik_action/cancel_goal", {})
        self.caller.service("/pid_controller/enable", {"data": False})
        self.ok("/arm_sim/set_params", {"gravity": 9.81, "masses": [1]*self.n, "lengths": [1]*self.n})
        self.ok("/arm_sim/set_integrator", {"method": "rk4", "timestep": .001})
        self.ok("/arm_sim/reset", {})

    def ok(self, service, args):
        result = self.caller.service(service, args)
        self.assertTrue(result["result"], result)
        return result["values"]

    def observe(self, *topics):
        client = Client()
        self.addCleanup(client.close)
        for topic in topics:
            client.send(op="subscribe", topic=topic, type="test", id=topic)
            self.assertEqual(client.read()["level"], "info")
        return client

    @staticmethod
    def fk(q, lengths):
        x = y = heading = 0
        for angle, length in zip(q, lengths):
            heading += angle
            x += length*math.cos(heading)
            y += length*math.sin(heading)
        return x, y, heading

    def test_checkpoint_methods_and_initial_values(self):
        """Checkpoint integrators preserve initial values and use fractional stage times"""
        for method in ("euler", "midpoint", "verlet", "rk4"):
            values = self.ok("/arm_sim/integration_step", {
                "function": "t", "x0": 1.2, "xdot0": -.4, "dt": .1,
                "steps": 10, "integrator": method})
            self.assertEqual(set(values), {"times", "positions", "velocities"})
            for samples in values.values():
                self.assertEqual(len(samples), 11)
            self.assertEqual([values[key][0] for key in ("times", "positions", "velocities")], [0,1.2,-.4])
            for i, t in enumerate(values["times"]):
                self.assertAlmostEqual(t, i*.1, delta=1e-12)
            expected = {"euler": .92, "midpoint": .965, "verlet": .965, "rk4": 1.2-.4+1/6}
            self.assertAlmostEqual(values["positions"][-1], expected[method], delta=1e-12)

    def test_parser_precedence_and_recovery(self):
        """Parser respects unary/power associativity and rejects malformed input without crashing"""
        base = {"x0": 0, "dt": 1, "steps": 1, "integrator": "rk4"}
        for expression, expected in (("2^3^2",512), ("-2^2",4), ("2^-2",.25),
                                     ("8/4/2",1), ("8-4-2",2), ("sin(0)+cos(0)+tan(0)",1),
                                     ("ln(exp(2))+sqrt(4)+abs(-3)",7)):
            values = self.ok("/arm_sim/integration_step", dict(base, function=expression))
            self.assertAlmostEqual(values["positions"][-1], expected/2, delta=1e-10)
            self.assertAlmostEqual(values["velocities"][-1], expected, delta=1e-10)
        for change in ({"function": "1 2"}, {"function": ""}, {"function": "(t"},
                       {"function": "unknown(t)"}, {"function": "t!"}, {"dt": 0},
                       {"steps": 0}, {"integrator": "bad"}):
            result = self.caller.service("/arm_sim/integration_step", dict(base, function="t") | change)
            self.assertFalse(result["result"], result)
            self.assertTrue(result["status"])
        self.ok("/arm_sim/integration_step", dict(base, function="t"))

    def test_partial_parameters_and_gains(self):
        """Invalid fields reject independently while valid parameter and gain updates persist"""
        result = self.caller.service("/arm_sim/set_params", {
            "gravity": -1, "masses": [2]*self.n, "lengths": [0]*self.n})
        self.assertFalse(result["result"])
        self.assertTrue(result["status"])
        self.assertEqual(result["values"], {"gravity":9.81, "masses":[2]*self.n, "lengths":[1]*self.n})
        self.assertEqual(self.ok("/arm_sim/set_params", {}), result["values"])
        self.ok("/pid_controller/set_gains", {"kp":[1]*self.n, "ki":[2]*self.n, "kd":[3]*self.n})
        result = self.caller.service("/pid_controller/set_gains", {
            "kp":[4]*self.n, "ki":[-1]*self.n, "kd":[5]*self.n})
        self.assertFalse(result["result"])
        self.assertTrue(result["status"])
        self.assertEqual(result["values"], {"kp":[4]*self.n, "ki":[2]*self.n, "kd":[5]*self.n})
        self.assertEqual(self.ok("/pid_controller/set_gains", {}), result["values"])

    def test_pause_reset_and_checkpoint_isolation(self):
        """Paused state keeps publishing and checkpoint calls cannot change plant state"""
        states = self.observe("/joint_states")
        first = states.read()["msg"]
        self.assertEqual(first["name"], [f"joint{i+1}" for i in range(self.n)])
        for key in ("position", "velocity", "effort"):
            self.assertEqual(first[key], [0]*self.n)
        self.ok("/arm_sim/integration_step", {"function":"2", "x0":7, "xdot0":3,
                                              "dt":.1, "steps":20, "integrator":"rk4"})
        for _ in range(3):
            self.assertEqual(states.read()["msg"], first)
        self.assertEqual(self.ok("/arm_sim/reset", {}), {"position":[0]*self.n, "velocity":[0]*self.n})

    def test_ik_geometry_and_live_lengths(self):
        """IK round trips unequal live lengths, exact boundaries and rejects unreachable wrists"""
        lengths = [1.3,.7]+([.4] if self.n==3 else [])
        self.ok("/arm_sim/set_params", {"lengths":lengths})
        configurations = ([.3,-.6]+([.7] if self.n==3 else []), [0]*self.n)
        for q in configurations:
            x,y,phi = self.fk(q,lengths)
            args = {"x":x,"y":y}
            if self.n==3:
                args["phi"] = phi
            positions = self.ok("/ik/solve", args)["positions"]
            self.assertEqual(len(positions),self.n)
            sx,sy,heading = self.fk(positions,lengths)
            self.assertAlmostEqual(sx,x,delta=1e-9); self.assertAlmostEqual(sy,y,delta=1e-9)
            if self.n==3:
                self.assertAlmostEqual(math.remainder(heading-phi,2*math.pi),0,delta=1e-9)
        for args in ({"x":sum(lengths)+.1,"y":0}, {"y":0},
                     {"x":sum(lengths),"y":0,"phi":math.pi} if self.n==3 else {"x":.1,"y":0}):
            result = self.caller.service("/ik/solve",args)
            self.assertFalse(result["result"]); self.assertTrue(result["status"])

    def test_action_preemption_and_invalid_goal_preservation(self):
        """Invalid action goals preserve the active goal and valid replacements preempt it once"""
        observer = self.observe("/ik_action/result", "/joint_trajectory")
        x,y,phi = self.fk([.5,-.7]+([.2] if self.n==3 else []),[1]*self.n)
        args = {"x":x,"y":y,"success_hold":1}
        if self.n==3:
            args["phi"] = phi
        first = self.ok("/ik_action/send_goal",args)["goal_id"]
        self.assertEqual(observer.read()["topic"],"/joint_trajectory")
        self.assertFalse(self.caller.service("/ik_action/send_goal",{"x":self.n+1,"y":0})["result"])
        self.assertFalse(self.caller.service("/ik_action/cancel_goal",{"goal_id":"wrong"})["result"])
        replacement = self.ok("/ik_action/send_goal", {"x":self.n,"y":0,"phi":0,"success_hold":1})["goal_id"]
        self.assertNotEqual(first,replacement)
        result = observer.read()
        self.assertEqual(result["topic"],"/ik_action/result")
        self.assertEqual(result["msg"]["goal_id"],first)
        self.assertEqual(result["msg"]["outcome"],"preempted")
        self.assertEqual(observer.read()["topic"],"/joint_trajectory")
        self.ok("/ik_action/cancel_goal",{"goal_id":replacement})
        self.assertEqual(observer.read()["msg"]["goal_id"],replacement)
        self.assertFalse(self.caller.service("/ik_action/cancel_goal",{})["result"])

    def test_trial_expiry_cleanup(self):
        """Trial expires during pause and clears target, error, desired positions and action status"""
        statuses = self.observe("/ik_trial/status")
        self.ok("/ik_trial/start",{"duration":.15,"epsilon":.01,"success_hold":1})
        self.ok("/ik_trial/skip",{})
        while True:
            status = statuses.read()["msg"]
            if not status["running"]:
                break
        self.assertEqual(status["targets_reached"],0)
        for key in ("target","error","desired_positions"):
            self.assertIsNone(status[key])
        self.assertEqual(status["action_status"],"idle")
        self.assertFalse(self.caller.service("/ik_trial/stop",{})["result"])


class Results(unittest.TestResult):
    def addSuccess(self, test):
        super().addSuccess(test)
        print(f"PASS {test.shortDescription() or test.id()}",flush=True)

    def addFailure(self, test, error):
        super().addFailure(test,error)
        print(f"FAIL {test.shortDescription() or test.id()}",flush=True)

    def addError(self, test, error):
        super().addError(test,error)
        print(f"FAIL {test.shortDescription() or test.id()}",flush=True)


def main():
    global DEADLINE
    DEADLINE = time.monotonic()+25
    result = Results()
    unittest.defaultTestLoader.loadTestsFromTestCase(ProjectTests).run(result)
    for test, detail in result.errors+result.failures:
        print(f"\n{test.id()}\n{detail}",file=sys.stderr)
    return 0 if result.wasSuccessful() and result.testsRun else 1


if __name__=="__main__":
    sys.exit(main())
