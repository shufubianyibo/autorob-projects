"""MBot protocol tests; owns a mock robot and dedicated course runtime."""
import base64
from contextlib import redirect_stdout
import importlib.util
import io
import json
import math
from pathlib import Path
import random
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("mbot_bridge", ROOT / "scripts/mbot_bridge.py")
bridge = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = bridge
spec.loader.exec_module(bridge)


def map_data(width=12, height=12):
    return {"width": width, "height": height, "num_cells": width*height,
            "meters_per_cell": 0.25, "origin_x": -1, "origin_y": -1,
            "cells": base64.b64encode(bytes([255])*(width*height)).decode()}


class ConversionTests(unittest.TestCase):
    def test_signed_row_major_and_unknown(self):
        data = map_data(3, 2)
        data["cells"] = base64.b64encode(bytes([128, 255, 0, 1, 127, 254])).decode()
        grid = bridge.Grid.decode(data, 0)
        self.assertEqual(grid.message()["data"], [0, 0, 100, 100, 100, 0])
        self.assertEqual(grid.cell(-0.375, -0.625), (2, 1))
        for point in [(-0.25, -1), (-1, -0.5), (-0.875, -0.625)]:
            with self.assertRaises(ValueError):
                grid.cell(*point)

    def test_invalid_maps(self):
        for patch in ({"num_cells": 3}, {"width": True}, {"height": 1.5},
                      {"cells": "@@@"}, {"cells": "AA=="},
                      {"meters_per_cell": 0}, {"origin_x": math.nan}):
            with self.subTest(patch=patch), self.assertRaises((ValueError, TypeError)):
                bridge.Grid.decode({**map_data(), **patch}, 0.2)

    def test_inflation_matches_brute_force(self):
        rng = random.Random(41)
        for _ in range(50):
            w, h = rng.randint(2, 12), rng.randint(2, 12)
            data = map_data(w, h)
            raw = [0 if rng.random() < 0.15 else 255 for _ in range(w*h)]
            data["cells"] = base64.b64encode(bytes(raw)).decode()
            radius = rng.uniform(0.01, 0.6)
            grid = bridge.Grid.decode(data, radius)
            obstacles = [(i % w, i // w) for i, v in enumerate(raw) if v == 0]
            for y in range(h):
                for x in range(w):
                    distance = min(((x-ox)**2+(y-oy)**2 for ox, oy in obstacles), default=math.inf)
                    boundary = min(x+0.5, y+0.5, w-x-0.5, h-y-0.5)*0.25
                    expected = distance > (radius/0.25+math.sqrt(2))**2 and boundary > radius+0.125
                    self.assertEqual(grid.free[y*w+x], expected)

    def test_path_validation_and_headings(self):
        grid = bridge.Grid.decode(map_data(), 0)
        pose = {"x": -0.125, "y": -0.125, "theta": 1.2}
        goal = (0.125, 0.125)
        points = [bridge.stamped(-0.125, -0.125), bridge.stamped(0.125, -0.125),
                  bridge.stamped(0.125, 0.125)]
        planned = {"header": {"frame_id": "map"}, "poses": points}
        path = bridge.controller_path(grid, planned, pose, goal)
        self.assertEqual(path["path_length"], 3)
        self.assertEqual([p["theta"] for p in path["path"]], [0, math.pi/2, math.pi/2])
        for bad in ([], [points[0], points[-1]], list(reversed(points)),
                    [bridge.stamped(-0.1, -0.1), *points[1:]]):
            with self.assertRaises(ValueError):
                bridge.controller_path(grid, {**planned, "poses": bad}, pose, goal)

    def test_diagnostics_distinguish_raw_cells_and_clearance(self):
        data = map_data()
        raw = bytearray(base64.b64decode(data["cells"]))
        raw[4*12+4] = 0
        raw[8*12+8] = 25
        data["cells"] = base64.b64encode(raw).decode()
        grid = bridge.Grid.decode(data, 0.2)
        pose = {"x": -0.125, "y": -0.125, "theta": 0}
        report = bridge.map_diagnostics(data, grid, pose, (1.125, 1.125))
        start = report["endpoints"]["start"]
        self.assertEqual(start["raw_state"], "free")
        self.assertFalse(start["free_after_clearance"])
        self.assertEqual(start["nearest_blocked_cell"]["state"], "unknown")
        self.assertAlmostEqual(start["nearest_blocked_cell"]["center_distance_m"], math.sqrt(2)*0.25)
        self.assertEqual(report["endpoints"]["goal"]["raw_signed_value"], 25)
        self.assertEqual(report["endpoints"]["goal"]["raw_state"], "occupied")
        self.assertEqual(report["map"]["raw_free_cells"], 142)
        with self.assertRaisesRegex(ValueError, r"start pose .*--diagnose"):
            bridge.validate_endpoint(grid, "start pose", pose["x"], pose["y"])
        outside = bridge.map_diagnostics(data, grid, pose, (2, 0))
        self.assertEqual(outside["endpoints"]["goal"]["status"], "waypoint outside map")

    def test_diagnose_only_reads_robot(self):
        class ReadOnlyRobot:
            def request(self, channel, dtype):
                if (channel, dtype) != ("SLAM_MAP", "occupancy_grid_t"):
                    raise AssertionError("unexpected request")
                return map_data()
            def pose(self):
                return {"x": -0.125, "y": -0.125, "theta": 0}
        output = io.StringIO()
        with redirect_stdout(output):
            bridge.diagnose(SimpleNamespace(robot_radius=0.2, goal=(0.625, 0.625)), ReadOnlyRobot())
        report = json.loads(output.getvalue())
        self.assertEqual(report["endpoints"]["goal"]["status"], "valid")
        self.assertAlmostEqual(report["clearance"]["required_blocked_center_distance_m"],
                               0.2+math.sqrt(2)*0.25)
        self.assertTrue(report["endpoints"]["start"]["actual_disk_fits"])

    def test_reported_mbot_start_overlaps_default_disk(self):
        # Reproduce the geometry in the user's report without a robot connection.
        data = map_data(20, 20)
        data.update(meters_per_cell=0.02500000037252903,
                    origin_x=-10+340*0.02500000037252903,
                    origin_y=-10+350*0.02500000037252903)
        raw = bytearray(base64.b64decode(data["cells"]))
        raw[9*20+4] = 100  # original map cell (344,359)
        data["cells"] = base64.b64encode(raw).decode()
        grid = bridge.Grid.decode(data, 0.2)
        pose = {"x": -1.2339210510253906, "y": -0.8625386357307434, "theta": 0}
        start = bridge.map_diagnostics(data, grid, pose)["endpoints"]["start"]
        self.assertEqual(start["raw_state"], "free")
        self.assertFalse(start["free_after_clearance"])
        surface = start["nearest_blocked_surface_from_actual_point"]
        self.assertEqual(surface["state"], "occupied")
        self.assertAlmostEqual(surface["distance_m"], 0.1969741693139646)
        self.assertLess(start["actual_point_clearance_m"], 0.2)

    def test_actual_clearance_distinguishes_grid_margin(self):
        data = map_data(20, 20)
        data["meters_per_cell"] = 0.025
        raw = bytearray(base64.b64decode(data["cells"]))
        raw[3*20+3] = 0
        data["cells"] = base64.b64encode(raw).decode()
        grid = bridge.Grid.decode(data, 0.2)
        pose = {"x": -0.7375, "y": -0.7625, "theta": 0}
        start = bridge.map_diagnostics(data, grid, pose)["endpoints"]["start"]
        self.assertGreater(start["actual_point_clearance_m"], 0.2)
        self.assertFalse(start["free_after_clearance"])


class NavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from websockets.sync.server import serve
        cls.serve = staticmethod(serve)
        # Never attach to or terminate another runtime.
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("127.0.0.1", 9095))
        cls.runtime = subprocess.Popen([str(ROOT / "build/bin/autorob_runtime")],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        for _ in range(100):
            if cls.runtime.poll() is not None:
                raise RuntimeError(cls.runtime.stderr.read().decode())
            try:
                with socket.create_connection(("127.0.0.1", 9095), timeout=0.1):
                    return
            except OSError:
                time.sleep(0.02)
        cls.runtime.terminate()
        cls.runtime.wait(timeout=5)
        raise RuntimeError("test runtime did not start")

    @classmethod
    def tearDownClass(cls):
        cls.runtime.terminate()
        cls.runtime.wait(timeout=5)
        cls.runtime.stderr.close()

    def setUp(self):
        output = redirect_stdout(io.StringIO())
        output.__enter__()
        self.addCleanup(output.__exit__, None, None, None)
        self.messages = []
        self.map = map_data()
        self.error_channel = None
        self.mismatch = False
        self.hang = False
        self.move_before_send = False
        self.arrive = True
        self.pose_calls = 0
        self.sent = False
        self.goal = (0.625, 0.625)
        def handler(ws):
            message = json.loads(ws.recv())
            self.messages.append(message)
            if message["type"] == "publish":
                if message["channel"] == "CONTROLLER_PATH":
                    self.sent = True
                return
            if self.hang:
                time.sleep(0.4)
                return
            channel = message["channel"]
            if channel == self.error_channel:
                ws.send(json.dumps({"type": "error", "data": f"Data on channel {channel} is old."}))
                return
            if channel == "SLAM_MAP":
                data = self.map
            else:
                self.pose_calls += 1
                moved = (self.sent and self.arrive) or (self.move_before_send and self.pose_calls >= 2)
                x, y = self.goal if moved else (-0.125, -0.125)
                data = {"utime": 0, "x": x, "y": y, "theta": 0}
            ws.send(json.dumps({"type": "response", "channel": "WRONG" if self.mismatch else channel,
                                "dtype": message["dtype"], "data": data}))
        self.server = self.serve(handler, "127.0.0.1", 0)
        self.server_thread = threading.Thread(target=self.server.serve_forever)
        self.server_thread.start()
        self.robot = bridge.MBot("127.0.0.1", self.server.socket.getsockname()[1], 2)
        self.args = SimpleNamespace(goal=self.goal, robot_radius=0.2, execute=True,
            planner_host="127.0.0.1", planner_port=9095, timeout=3,
            navigation_timeout=3, poll_interval=0.01, goal_tolerance=0.05)

    def tearDown(self):
        self.server.shutdown()
        self.server_thread.join(timeout=3)

    def publications(self, channel):
        return [m for m in self.messages if m["type"] == "publish" and m["channel"] == channel]

    def test_real_planner_to_websocket_path_and_monitor(self):
        bridge.navigate(self.args, self.robot)
        publications = self.publications("CONTROLLER_PATH")
        self.assertEqual(len(publications), 1)
        path = publications[0]
        self.assertEqual(path["dtype"], "path2D_t")
        self.assertEqual(path["data"]["path_length"], len(path["data"]["path"]))
        self.assertEqual(path["data"]["path_length"], 7)
        self.assertGreaterEqual(self.pose_calls, 3)
        self.assertTrue(all(m["as_bytes"] is False for m in self.messages if m["type"] == "request"))

    def test_plan_only_never_publishes(self):
        self.args.execute = False
        bridge.navigate(self.args, self.robot)
        self.assertFalse(self.publications("CONTROLLER_PATH"))

    def test_exploration_uses_real_cpp_planner_without_publishing(self):
        sys.path.insert(0, str(ROOT / 'scripts'))
        import mbot_explore
        raw = [127 if x in (0,11) or y in (0,11) else 0 if x >= 9 else 255
               for y in range(12) for x in range(12)]
        self.map['cells'] = base64.b64encode(bytes(raw)).decode()
        original = self.robot.request
        def timestamped(channel, dtype):
            return {**original(channel,dtype), 'utime': time.time_ns()//1000}
        self.robot.request = timestamped
        options = SimpleNamespace(robot_radius=0.2, sensor_range=1.5,
            stale_timeout=10, max_duration=10, max_cycles=10, completion_scans=3,
            poll_interval=0.01, scan_wait=0.01, strategy='gain', execute=False,
            planner_host='127.0.0.1', planner_port=9095, timeout=3,
            step_distance=0.5, segment_timeout=2, goal_tolerance=0.03)
        events = []
        self.assertEqual(mbot_explore.run(options,self.robot,events.append),0)
        self.assertEqual(events[-1]['status'],'plan_only')
        self.assertTrue(any(e['event']=='path' for e in events))
        self.assertFalse(self.publications('CONTROLLER_PATH'))

    def test_unreachable_plan_never_publishes(self):
        raw = [0 if i % 12 == 5 else 255 for i in range(144)]
        self.map["cells"] = base64.b64encode(bytes(raw)).decode()
        self.args.robot_radius = 0.01
        self.args.goal = (1.125, 0.625)
        with self.assertRaisesRegex(ValueError, "goal is unreachable"):
            bridge.navigate(self.args, self.robot)
        self.assertFalse(self.publications("CONTROLLER_PATH"))

    def test_stale_map_and_pose_abort(self):
        for channel in ("SLAM_MAP", "SLAM_POSE"):
            self.error_channel = channel
            with self.assertRaisesRegex(ValueError, "is old"):
                bridge.navigate(self.args, self.robot)
        self.assertFalse(self.publications("CONTROLLER_PATH"))

    def test_mismatched_response_rejected(self):
        self.mismatch = True
        with self.assertRaisesRegex(ValueError, "mismatched"):
            self.robot.pose()

    def test_read_timeout_aborts(self):
        self.hang = True
        self.robot.timeout = 0.1
        with self.assertRaises(TimeoutError):
            bridge.navigate(self.args, self.robot)
        self.assertFalse(self.publications("CONTROLLER_PATH"))

    def test_moved_start_aborts(self):
        self.move_before_send = True
        with self.assertRaisesRegex(ValueError, "moved during planning"):
            bridge.navigate(self.args, self.robot)
        self.assertFalse(self.publications("CONTROLLER_PATH"))

    def test_navigation_timeout_sends_stop(self):
        self.arrive = False
        self.args.navigation_timeout = 0.15
        with self.assertRaisesRegex(TimeoutError, "navigation timed out"):
            bridge.navigate(self.args, self.robot)
        self.assertEqual(self.publications("MBOT_VEL_CMD")[0]["data"], {"vx": 0, "vy": 0, "wz": 0})

    def test_monitoring_error_sends_stop(self):
        original = self.robot.pose
        calls = 0
        def pose():
            nonlocal calls
            calls += 1
            if calls == 3:
                raise ValueError("pose lost")
            return original()
        self.robot.pose = pose
        with self.assertRaisesRegex(ValueError, "pose lost"):
            bridge.navigate(self.args, self.robot)
        self.assertEqual(len(self.publications("MBOT_VEL_CMD")), 1)

    def test_interrupt_after_send_sends_stop(self):
        original = self.robot.publish
        def publish(channel, dtype, data):
            original(channel, dtype, data)
            if channel == "CONTROLLER_PATH":
                raise KeyboardInterrupt()
        self.robot.publish = publish
        with self.assertRaises(KeyboardInterrupt):
            bridge.navigate(self.args, self.robot)
        self.assertEqual(len(self.publications("MBOT_VEL_CMD")), 1)


class LauncherTests(unittest.TestCase):
    def test_container_entrypoint_starts_and_cleans_runtime(self):
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("127.0.0.1", 9095))
        result = subprocess.run(["bash", "scripts/run_mbot_container.bash", "--help"],
                                cwd=ROOT, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--host", result.stdout)
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("127.0.0.1", 9095))


if __name__ == "__main__":
    unittest.main()
