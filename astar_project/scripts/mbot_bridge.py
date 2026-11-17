#!/usr/bin/env python3
"""MBot WebSocket adapter for the existing AutoRob TCP/JSON planner."""
import argparse
import base64
import json
import math
import signal
import socket
import sys
import time
from contextlib import contextmanager
from dataclasses import dataclass


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return value


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return result


def port(value):
    result = int(value)
    if not 1 <= result <= 65535:
        raise argparse.ArgumentTypeError("port must be between 1 and 65535")
    return result


@dataclass
class Grid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    free: list

    @classmethod
    def decode(cls, data, radius):
        width, height = data["width"], data["height"]
        if any(type(n) is not int or n <= 0 for n in (width, height)):
            raise ValueError("invalid map dimensions")
        count = width * height
        if count > 4_000_000 or type(data["num_cells"]) is not int or data["num_cells"] != count:
            raise ValueError("invalid or oversized map cell count")
        resolution = finite(data["meters_per_cell"])
        if resolution <= 0 or finite(radius) < 0:
            raise ValueError("invalid resolution or robot radius")
        raw = base64.b64decode(data["cells"], validate=True)
        if len(raw) != count:
            raise ValueError("decoded map size does not match dimensions")
        # Signed int8: 128..255 are negative/free; zero is unknown/blocked.
        free = [value >= 128 for value in raw]
        grid = cls(width, height, resolution, finite(data["origin_x"]),
                   finite(data["origin_y"]), free)
        grid.inflate(radius)
        return grid

    def inflate(self, radius):
        # Conservatively expand every blocked square by a disk footprint.
        # A separable squared Euclidean distance transform keeps this O(cells).
        if radius == 0:
            return
        def edt(values):
            sites, edges = [], []
            for q, value in enumerate(values):
                if math.isinf(value):
                    continue
                edge = -math.inf
                while sites:
                    p = sites[-1]
                    edge = ((value + q*q) - (values[p] + p*p)) / (2*(q-p))
                    if edge > edges[-1]:
                        break
                    sites.pop()
                    edges.pop()
                if not sites:
                    edge = -math.inf
                sites.append(q)
                edges.append(edge)
            if not sites:
                return [math.inf] * len(values)
            result, k = [], 0
            for q in range(len(values)):
                while k + 1 < len(sites) and edges[k+1] < q:
                    k += 1
                result.append((q-sites[k])**2 + values[sites[k]])
            return result
        distances = []
        for y in range(self.height):
            distances.extend(edt([math.inf if x else 0 for x in
                                  self.free[y*self.width:(y+1)*self.width]]))
        # Include both cells' half-diagonals so even a pose away from its
        # start-cell center has clearance, as do center-to-center segments.
        limit = (radius/self.resolution + math.sqrt(2))**2
        for x in range(self.width):
            column = edt([distances[y*self.width+x] for y in range(self.height)])
            for y, distance in enumerate(column):
                boundary = min(x+0.5, y+0.5, self.width-x-0.5, self.height-y-0.5)
                self.free[y*self.width+x] = (distance > limit and
                    boundary*self.resolution > radius + self.resolution/2)

    def cell(self, x, y):
        x, y = finite(x), finite(y)
        if not (self.origin_x <= x < self.origin_x+self.width*self.resolution and
                self.origin_y <= y < self.origin_y+self.height*self.resolution):
            raise ValueError("waypoint outside map")
        col = math.floor((x-self.origin_x)/self.resolution)
        row = math.floor((y-self.origin_y)/self.resolution)
        if not (0 <= col < self.width and 0 <= row < self.height):
            raise ValueError("waypoint outside map")
        if not self.free[row*self.width+col]:
            raise ValueError("waypoint is blocked or lacks footprint clearance")
        return col, row

    def message(self):
        return {"header": {"frame_id": "map"}, "info": {
            "width": self.width, "height": self.height, "resolution": self.resolution,
            "origin": {"position": {"x": self.origin_x, "y": self.origin_y, "z": 0},
                       "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}},
            "data": [0 if free else 100 for free in self.free]}


class MBot:
    def __init__(self, host, port=5005, timeout=5):
        if not host or any(c in host for c in "/?#@"):
            raise ValueError("host must be an IP address or domain name, without a URL scheme")
        self.host = f"[{host}]" if ":" in host and not host.startswith("[") else host
        self.port, self.timeout = port, timeout

    @contextmanager
    def connection(self):
        # Optional dependency: ordinary C++ builds and course tests stay offline.
        from websockets.sync.client import connect
        with connect(f"ws://{self.host}:{self.port}", open_timeout=self.timeout,
                     close_timeout=1, max_size=64*1024*1024, proxy=None) as ws:
            yield ws

    def request(self, channel, dtype):
        with self.connection() as ws:
            ws.send(json.dumps({"type": "request", "channel": channel,
                                "dtype": dtype, "as_bytes": False}))
            raw = ws.recv(timeout=self.timeout)
            if not isinstance(raw, str):
                raise ValueError("MBot response must be a JSON text frame")
            response = json.loads(raw)
            if not isinstance(response, dict):
                raise ValueError("invalid MBot response")
            if response.get("type") == "error":
                raise ValueError(f"MBot: {response.get('data')}")
            if (response.get("type"), response.get("channel"), response.get("dtype")) != (
                    "response", channel, dtype) or not isinstance(response.get("data"), dict):
                raise ValueError("mismatched MBot response")
            return response["data"]

    def pose(self):
        data = self.request("SLAM_POSE", "pose2D_t")
        return {key: finite(data[key]) for key in ("x", "y", "theta")}

    def publish(self, channel, dtype, data):
        with self.connection() as ws:
            ws.send(json.dumps({"type": "publish", "channel": channel,
                                "dtype": dtype, "data": data}, allow_nan=False))

    def stop(self):
        self.publish("MBOT_VEL_CMD", "twist2D_t", {"vx": 0, "vy": 0, "wz": 0})


def stamped(x, y):
    return {"header": {"frame_id": "map"}, "pose": {
        "position": {"x": x, "y": y, "z": 0},
        "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}}


def map_diagnostics(data, grid, pose, goal=None):
    """Explain endpoint rejection using raw occupancy and inflated clearance."""
    raw = base64.b64decode(data["cells"], validate=True)
    report = {"map": {"width": grid.width, "height": grid.height,
        "resolution_m": grid.resolution, "origin": [grid.origin_x, grid.origin_y],
        "bounds_max_exclusive": [grid.origin_x+grid.width*grid.resolution,
                                 grid.origin_y+grid.height*grid.resolution],
        "raw_free_cells": sum(v >= 128 for v in raw), "unknown_cells": raw.count(0),
        "occupied_cells": sum(0 < v < 128 for v in raw),
        "free_cells_after_clearance": sum(grid.free)}, "pose": pose, "endpoints": {}}
    endpoints = [("start", pose["x"], pose["y"])]
    if goal is not None:
        endpoints.append(("goal", finite(goal[0]), finite(goal[1])))
    for name, x, y in endpoints:
        col = math.floor((x-grid.origin_x)/grid.resolution)
        row = math.floor((y-grid.origin_y)/grid.resolution)
        result = {"world_m": [x, y], "cell": [col, row]}
        try:
            grid.cell(x, y)
            result["status"] = "valid"
        except ValueError as error:
            result["status"] = str(error)
        if 0 <= col < grid.width and 0 <= row < grid.height:
            value = raw[row*grid.width+col]
            result["raw_signed_value"] = value if value < 128 else value-256
            result["raw_state"] = "free" if value >= 128 else "unknown" if value == 0 else "occupied"
            result["free_after_clearance"] = bool(grid.free[row*grid.width+col])
            nearest = None
            nearest_surface = None
            for index, occupancy in enumerate(raw):
                if occupancy >= 128:
                    continue
                ox, oy = index % grid.width, index // grid.width
                distance = math.hypot(col-ox, row-oy)*grid.resolution
                if nearest is None or distance < nearest["center_distance_m"]:
                    nearest = {"cell": [ox, oy], "center_distance_m": distance,
                               "state": "unknown" if occupancy == 0 else "occupied"}
                # Actual point-to-occupied-square clearance, rather than the
                # distance between two cell centers used by grid inflation.
                left = grid.origin_x+ox*grid.resolution
                bottom = grid.origin_y+oy*grid.resolution
                dx = max(left-x, 0, x-(left+grid.resolution))
                dy = max(bottom-y, 0, y-(bottom+grid.resolution))
                surface_distance = math.hypot(dx, dy)
                if nearest_surface is None or surface_distance < nearest_surface["distance_m"]:
                    nearest_surface = {"cell": [ox, oy], "distance_m": surface_distance,
                                       "state": "unknown" if occupancy == 0 else "occupied"}
            result["nearest_blocked_cell"] = nearest
            result["nearest_blocked_surface_from_actual_point"] = nearest_surface
            result["boundary_center_distance_m"] = min(
                col+0.5, row+0.5, grid.width-col-0.5, grid.height-row-0.5)*grid.resolution
            boundary_clearance = min(x-grid.origin_x, y-grid.origin_y,
                grid.origin_x+grid.width*grid.resolution-x,
                grid.origin_y+grid.height*grid.resolution-y)
            result["actual_point_clearance_m"] = min(boundary_clearance,
                nearest_surface["distance_m"] if nearest_surface else math.inf)
            # Informational geometric bound only; never auto-shrink a footprint.
            result["grid_radius_upper_bound_m_exclusive"] = max(0, min(
                nearest["center_distance_m"]-math.sqrt(2)*grid.resolution if nearest else math.inf,
                result["boundary_center_distance_m"]-grid.resolution/2))
        report["endpoints"][name] = result
    return report


def diagnose(args, robot):
    data = robot.request("SLAM_MAP", "occupancy_grid_t")
    grid = Grid.decode(data, args.robot_radius)
    report = map_diagnostics(data, grid, robot.pose(), args.goal)
    report["clearance"] = {
        "robot_radius_m": args.robot_radius,
        "required_blocked_center_distance_m": args.robot_radius+math.sqrt(2)*grid.resolution,
        "required_boundary_center_distance_m": args.robot_radius+grid.resolution/2}
    for endpoint in report["endpoints"].values():
        if "actual_point_clearance_m" in endpoint:
            endpoint["actual_disk_fits"] = endpoint["actual_point_clearance_m"] > args.robot_radius
    print(json.dumps(report, indent=2, allow_nan=False))


def validate_endpoint(grid, name, x, y):
    try:
        return grid.cell(x, y)
    except ValueError as error:
        raise ValueError(f"{name} ({x:.6g}, {y:.6g}): {error}; "
                         "use --diagnose to inspect raw occupancy and clearance") from error


def plan(grid, pose, goal, host, port, timeout):
    # One dedicated planner connection per navigation. The runtime should be
    # reserved for this client so another map publisher cannot replace /map.
    with socket.create_connection((host, port), timeout=timeout) as sock:
        with sock.makefile("rwb") as stream:
            def send(message):
                stream.write((json.dumps(message, allow_nan=False)+"\n").encode())
                stream.flush()
            def receive(expected, request_id):
                deadline = time.monotonic() + timeout
                while True:
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("planner timed out")
                    sock.settimeout(remaining)
                    line = stream.readline(64*1024*1024+1)
                    if not line or len(line) > 64*1024*1024:
                        raise ValueError("planner disconnected or sent oversized response")
                    message = json.loads(line)
                    if message.get("op") == "status" and message.get("level") == "error":
                        raise ValueError(message.get("msg", "planner error"))
                    if message.get("op") == expected and message.get("id") == request_id:
                        return message
            send({"op": "advertise", "topic": "/map", "type": "nav_msgs/OccupancyGrid"})
            send({"op": "publish", "topic": "/map", "msg": grid.message()})
            send({"op": "call_service", "service": "/plan_path", "id": "mbot-plan",
                  "args": {"start": stamped(pose["x"], pose["y"]),
                           "goal": stamped(*goal), "tolerance": 0}})
            reply = receive("service_response", "mbot-plan")
            if reply.get("result") is not True:
                raise ValueError(f"planning failed: {reply.get('status', '')}")
            return reply["values"]["plan"]


def controller_path(grid, planned, pose, goal):
    if planned["header"]["frame_id"] != "map" or not planned["poses"]:
        raise ValueError("empty path or incorrect coordinate frame")
    points, cells = [], []
    for item in planned["poses"]:
        if item.get("header", {}).get("frame_id") != "map":
            raise ValueError("incorrect waypoint frame")
        position = item["pose"]["position"]
        x, y = finite(position["x"]), finite(position["y"])
        cell = grid.cell(x, y)
        if cells and abs(cell[0]-cells[-1][0])+abs(cell[1]-cells[-1][1]) != 1:
            raise ValueError("planner returned non-adjacent cells")
        # Require cell centers: with the inflated grid, straight segments
        # between these four-connected points retain footprint clearance.
        if (not math.isclose(x, grid.origin_x+(cell[0]+0.5)*grid.resolution, abs_tol=1e-9,
                             rel_tol=0) or
                not math.isclose(y, grid.origin_y+(cell[1]+0.5)*grid.resolution,
                                 abs_tol=1e-9, rel_tol=0)):
            raise ValueError("planner waypoint is not a cell center")
        cells.append(cell)
        points.append({"x": x, "y": y, "theta": 0})
    if cells[0] != grid.cell(pose["x"], pose["y"]) or cells[-1] != grid.cell(*goal):
        raise ValueError("path endpoints do not match request")
    for current, following in zip(points, points[1:]):
        current["theta"] = math.atan2(following["y"]-current["y"], following["x"]-current["x"])
    points[-1]["theta"] = points[-2]["theta"] if len(points) > 1 else pose["theta"]
    return {"path_length": len(points), "path": points}


def navigate(args, robot):
    grid = Grid.decode(robot.request("SLAM_MAP", "occupancy_grid_t"), args.robot_radius)
    pose = robot.pose()
    goal = (finite(args.goal[0]), finite(args.goal[1]))
    validate_endpoint(grid, "start pose", pose["x"], pose["y"])
    validate_endpoint(grid, "goal", *goal)
    planned = plan(grid, pose, goal, args.planner_host, args.planner_port, args.timeout)
    path = controller_path(grid, planned, pose, goal)
    print(json.dumps(path, allow_nan=False), flush=True)
    if not args.execute:
        return
    # Re-read after planning: never send if the robot moved to another cell.
    latest = robot.pose()
    if grid.cell(latest["x"], latest["y"]) != grid.cell(pose["x"], pose["y"]):
        raise ValueError("robot moved during planning; plan again")
    try:
        robot.publish("CONTROLLER_PATH", "path2D_t", path)
        print("Path sent (no acknowledgment); monitoring SLAM_POSE.", file=sys.stderr)
        deadline = time.monotonic()+args.navigation_timeout
        target = path["path"][-1]
        while time.monotonic() < deadline:
            latest = robot.pose()
            if math.hypot(latest["x"]-target["x"], latest["y"]-target["y"]) <= args.goal_tolerance:
                print("Goal cell center reached.", file=sys.stderr)
                return
            time.sleep(min(args.poll_interval, max(0, deadline-time.monotonic())))
        raise TimeoutError("navigation timed out")
    except BaseException:
        try:
            robot.stop()
        except Exception as error:
            print(f"Stop send failed: {error}", file=sys.stderr)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="MBot IP address or domain name")
    parser.add_argument("--port", type=port, default=5005)
    parser.add_argument("--planner-host", default="127.0.0.1")
    parser.add_argument("--planner-port", type=port, default=9095)
    parser.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"))
    parser.add_argument("--execute", action="store_true", help="send the planned path and monitor")
    parser.add_argument("--diagnose", action="store_true",
                        help="read map and pose and report endpoint clearance; no planning or publishing")
    parser.add_argument("--stop", action="store_true", help="send zero velocity and exit")
    parser.add_argument("--timeout", type=positive, default=5, help="I/O timeout in seconds")
    parser.add_argument("--navigation-timeout", type=positive, default=120)
    parser.add_argument("--poll-interval", type=positive, default=0.25)
    parser.add_argument("--goal-tolerance", type=positive, default=0.05)
    parser.add_argument("--robot-radius", type=positive, default=0.20,
                        help="measured enclosing footprint radius plus clearance in meters "
                             "(default: 0.20; not a measured MBot dimension)")
    args = parser.parse_args()
    if args.stop and (args.goal or args.execute or args.diagnose):
        parser.error("--stop cannot be combined with --goal, --execute or --diagnose")
    if args.diagnose and args.execute:
        parser.error("--diagnose cannot be combined with --execute")
    if not args.stop and not args.diagnose and not args.goal:
        parser.error("provide --goal X Y, --diagnose or --stop")
    def interrupted(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    try:
        robot = MBot(args.host, args.port, args.timeout)
        if args.stop:
            robot.stop()
            print("Zero velocity sent (no acknowledgment).", file=sys.stderr)
        elif args.diagnose:
            diagnose(args, robot)
        else:
            navigate(args, robot)
        return 0
    except KeyboardInterrupt:
        print("Navigation interrupted.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"MBot navigation failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
