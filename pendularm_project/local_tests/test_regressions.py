#!/usr/bin/env python3
"""Focused PDF contracts with independent numerical answers and state checks."""
import math
import select
import time
import unittest
import test_gateway as gateway


class RegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def service(self, caller, service, args):
        caller.send(op="call_service", service=service, args=args, id="regression")
        response = caller.read()
        self.assertEqual(response["id"], "regression")
        self.assertEqual(response["service"], service)
        return response

    def observe(self, topic):
        client = self.client()
        client.send(op="subscribe", topic=topic, type="test", id="subscribe")
        self.assertEqual(client.read()["level"], "info")
        return client

    def state_until(self, subscriber, predicate, timeout=2):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            sample = subscriber.read(timeout=max(.01, deadline-time.monotonic()))["msg"]
            if predicate(sample):
                return sample
        self.fail("expected runtime state was not observed before deadline")

    @staticmethod
    def acceleration(q, v):
        # Independent two-link unit-rod closed forms, g=9.81 and zero torque.
        c, s = math.cos(q[1]), math.sin(q[1])
        a, b, d = 5/3+c, 1/3+c/2, 1/3
        h = -s/2
        r0 = -h*(2*v[0]*v[1]+v[1]**2)-9.81*(1.5*math.cos(q[0])+.5*math.cos(q[0]+q[1]))
        r1 = h*v[0]**2-9.81*.5*math.cos(q[0]+q[1])
        det = a*d-b*b
        return [(d*r0-b*r1)/det, (a*r1-b*r0)/det]

    @classmethod
    def expected_step(cls, method, h):
        # First tick from reset, independently implementing the PDF formulas.
        q, v = [0., 0.], [0., 0.]
        a0 = cls.acceleration(q, v)
        if method == "euler":
            return q, [x*h for x in a0]
        if method == "midpoint":
            amid = cls.acceleration(q, [x*h/2 for x in a0])
            return [x*h*h/2 for x in a0], [x*h for x in amid]
        if method == "verlet":
            qp = [x*h*h/2 for x in a0]
            a1 = cls.acceleration(qp, [x*h for x in a0])
            return qp, [(x+y)*h/2 for x,y in zip(a0,a1)]
        k2q = [x*h/2 for x in a0]
        k2v = cls.acceleration(q, k2q)
        k3q = [x*h/2 for x in k2v]
        k3v = cls.acceleration([x*h/2 for x in k2q], k3q)
        k4q = [x*h for x in k3v]
        k4v = cls.acceleration([x*h for x in k3q], k4q)
        return ([(2*x+2*y+z)*h/6 for x,y,z in zip(k2q,k3q,k4q)],
                [(w+2*x+2*y+z)*h/6 for w,x,y,z in zip(a0,k2v,k3v,k4v)])

    def test_live_integrator_selection_is_used_for_actual_physics(self):
        """Live method selection changes actual plant steps, not only the response echo."""
        for method in ("euler", "midpoint", "verlet", "rk4"):
            with self.subTest(method=method):
                gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
                caller = self.client()
                self.assertTrue(self.service(caller, "/arm_sim/pause", {"data": True})["result"])
                self.assertTrue(self.service(caller, "/arm_sim/set_integrator",
                                             {"method": method, "timestep": .2})["result"])
                self.service(caller, "/arm_sim/reset", {})
                states = self.observe("/joint_states")
                self.service(caller, "/arm_sim/pause", {"data": False})
                deadline = time.monotonic()+2
                sample = None
                while time.monotonic()<deadline:
                    state = states.read()["msg"]
                    stamp = state["header"]["stamp"]
                    elapsed = stamp["sec"]+stamp["nanosec"]*1e-9
                    if elapsed>0:
                        sample = state
                        self.assertAlmostEqual(elapsed, .2, delta=1e-9,
                                               msg="first physics snapshot was missed")
                        break
                self.assertIsNotNone(sample)
                expected_q, expected_v = self.expected_step(method, .2)
                for actual, expected in zip(sample["position"]+sample["velocity"], expected_q+expected_v):
                    self.assertAlmostEqual(actual, expected, delta=1e-9)

    def test_set_integrator_partial_invalid_update_preserves_valid_field(self):
        """Invalid integrator fields reject independently and empty queries preserve state."""
        caller = self.client()
        self.service(caller, "/arm_sim/pause", {"data": True})
        self.service(caller, "/arm_sim/set_integrator", {"method": "rk4", "timestep": .001})
        response = self.service(caller, "/arm_sim/set_integrator", {"method": "bad", "timestep": .002})
        self.assertFalse(response["result"]); self.assertTrue(response["status"])
        self.assertEqual(response["values"], {"method": "rk4", "timestep": .002})
        response = self.service(caller, "/arm_sim/set_integrator", {"method": "verlet", "timestep": 0})
        self.assertFalse(response["result"]); self.assertTrue(response["status"])
        expected = {"method": "verlet", "timestep": .002}
        self.assertEqual(response["values"], expected)
        self.assertEqual(self.service(caller, "/arm_sim/set_integrator", {})["values"], expected)

    def test_pause_freezes_integral_and_resume_counts_only_simulation_dt(self):
        """Pause freezes PID integral; resume adds simulation dt rather than paused wall time."""
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client()
        self.service(caller, "/arm_sim/pause", {"data": True})
        self.service(caller, "/arm_sim/set_params", {"gravity": 0, "masses": [1000,1000]})
        self.service(caller, "/arm_sim/reset", {})
        self.service(caller, "/pid_controller/set_gains", {"kp": [0,0], "ki": [2,2], "kd": [0,0]})
        caller.send(op="publish", topic="/joint_trajectory", msg={"points": [{"positions": [1,-1]}]})
        caller.barrier()
        self.service(caller, "/pid_controller/enable", {"data": True})
        states = self.observe("/joint_states")
        self.service(caller, "/arm_sim/pause", {"data": False})
        self.state_until(states, lambda state: state["header"]["stamp"]["sec"]+
                         state["header"]["stamp"]["nanosec"]*1e-9>=.03)
        self.service(caller, "/arm_sim/pause", {"data": True})
        # Discard pre-pause backlog; subsequent publications must all be frozen.
        time.sleep(.02)
        while states.buf or select.select([states.sock], [], [], .002)[0]:
            states.read()
        frozen = [states.read()["msg"] for _ in range(8)]
        for sample in frozen[1:]:
            self.assertEqual(sample, frozen[0])
        before = frozen[-1]
        self.service(caller, "/arm_sim/pause", {"data": False})
        after = self.state_until(states, lambda state:
                                 state["header"]["stamp"]!=before["header"]["stamp"])
        def seconds(state):
            stamp = state["header"]["stamp"]
            return stamp["sec"]+stamp["nanosec"]*1e-9
        delta = seconds(after)-seconds(before)
        for joint, sign in enumerate((1,-1)):
            self.assertAlmostEqual(after["effort"][joint]-before["effort"][joint],
                                   2*sign*delta, delta=1e-4)

    def test_trajectory_commanded_velocity_is_used_and_omission_resets_it(self):
        """Trajectory velocity drives the D term and omitted velocities clear the old command."""
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client()
        self.service(caller, "/arm_sim/pause", {"data": True})
        self.service(caller, "/arm_sim/set_params", {"gravity": 0, "masses": [1000,1000]})
        self.service(caller, "/arm_sim/reset", {})
        self.service(caller, "/pid_controller/set_gains", {"kp": [0,0], "ki": [0,0], "kd": [2,3]})
        caller.send(op="publish", topic="/joint_trajectory", msg={
            "points": [{"positions": [9,-9], "velocities": [.4,-.7]}]})
        caller.barrier()
        self.service(caller, "/pid_controller/enable", {"data": True})
        states = self.observe("/joint_states")
        self.service(caller, "/arm_sim/pause", {"data": False})
        sample = self.state_until(states, lambda state: max(abs(x) for x in state["effort"])>.1)
        self.assertAlmostEqual(sample["effort"][0], .8, delta=.01)
        self.assertAlmostEqual(sample["effort"][1], -2.1, delta=.01)
        caller.send(op="publish", topic="/joint_trajectory", msg={"points": [{"positions": [9,-9]}]})
        caller.barrier()
        deadline = time.monotonic()+1
        while time.monotonic()<deadline:
            sample = states.read()["msg"]
            if max(abs(x) for x in sample["effort"])<.01:
                break
        else:
            self.fail("omitting velocities retained the previous nonzero velocity command")

    def test_action_feedback_reports_measured_cartesian_distance(self):
        """Action feedback reports Cartesian distance and commanded positions, not joint error."""
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("2")
        caller = self.client()
        self.service(caller, "/arm_sim/pause", {"data": True})
        self.service(caller, "/arm_sim/reset", {})
        feedback = self.observe("/ik_action/feedback")
        goal = self.service(caller, "/ik_action/send_goal",
                            {"x": .4, "y": .6, "epsilon": .01, "success_hold": .1})
        self.assertTrue(goal["result"])
        sample = feedback.read()["msg"]
        self.assertEqual(sample["goal_id"], goal["values"]["goal_id"])
        self.assertEqual(sample["target"], {"x": .4, "y": .6})
        self.assertAlmostEqual(sample["distance_remaining"], math.hypot(2-.4, .6), delta=1e-12)
        self.assertEqual(sample["elapsed"], 0)
        q1,q2 = sample["positions"]
        self.assertAlmostEqual(math.cos(q1)+math.cos(q1+q2), .4, delta=1e-10)
        self.assertAlmostEqual(math.sin(q1)+math.sin(q1+q2), .6, delta=1e-10)
        self.service(caller, "/ik_action/cancel_goal", {})

    def test_trial_ignores_duplicate_reached_result_from_skipped_goal(self):
        """Trial ignores stale reached results after skip and clears fields on stop."""
        gateway.GatewayTests.stop(); gateway.GatewayTests.launch("3")
        caller = self.client()
        self.service(caller, "/arm_sim/pause", {"data": True})
        feedback = self.observe("/ik_action/feedback")
        statuses = self.observe("/ik_trial/status")
        self.assertTrue(self.service(caller, "/ik_trial/start", {"duration": 2, "success_hold": 1})["result"])
        old = feedback.read()["msg"]
        self.assertTrue(self.service(caller, "/ik_trial/skip", {})["result"])
        # Simulate late/duplicate transport events; the previous ID must be inert.
        for _ in range(2):
            caller.send(op="publish", topic="/ik_action/result", msg={
                "goal_id": old["goal_id"], "outcome": "reached",
                "target": old["target"], "final_distance": 0})
        caller.barrier()
        deadline = time.monotonic()+1
        latest = None
        while time.monotonic()<deadline:
            latest = statuses.read()["msg"]
            if latest["elapsed"]>=.15:
                break
        self.assertIsNotNone(latest)
        self.assertEqual(latest["targets_reached"], 0)
        self.assertEqual(latest["action_status"], "active")
        self.assertTrue(self.service(caller, "/ik_trial/stop", {})["result"])
        stopped = self.state_until(statuses, lambda state: not state["running"])
        self.assertIsNone(stopped["target"])
        self.assertIsNone(stopped["error"])
        self.assertIsNone(stopped["desired_positions"])
        self.assertEqual(stopped["action_status"], "idle")


if __name__ == "__main__":
    unittest.main(verbosity=2)
