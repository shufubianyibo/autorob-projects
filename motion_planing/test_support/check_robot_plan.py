"""Independent full-state path/edge/FK checks; stdlib only, no Rust math calls."""
import json
import math
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "target/debug/examples/robot_plan"
SEEDS = (0, 1, 2, 3, 7, 42, 99, 18446744073709551615)


def multiply(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def identity():
    return [[float(r == c) for c in range(4)] for r in range(4)]


def matrix(flat):
    return [[flat[4 * c + r] for c in range(4)] for r in range(4)]


def rotation(axis, angle):
    length = math.hypot(*axis)
    x, y, z = (v / length for v in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[c+x*x*t, x*y*t-z*s, x*z*t+y*s, 0],
            [y*x*t+z*s, c+y*y*t, y*z*t-x*s, 0],
            [z*x*t-y*s, z*y*t+x*s, c+z*z*t, 0], [0, 0, 0, 1]]


def fk(data, state):
    base = rotation([0, 1, 0], state[2])
    base[0][3], base[2][3] = state[:2]
    assert base[1][3] == 0 and all(base[r][c] == 0 for r, c in ((0, 1), (1, 0), (1, 2), (2, 1)))
    transforms = [None] * len(data["links"])
    transforms[data["root"]] = multiply(base, matrix(data["base_from_model"]))
    parent_joints = {j["child"]: (i, j) for i, j in enumerate(data["joints"])}
    positions = dict(zip(data["movable"], state[3:]))
    for link in data["traversal"]:
        if link == data["root"]:
            continue
        index, joint = parent_joints[link]
        value = positions.get(index, 0)
        motion = identity()
        if joint["kind"] in ("Revolute", "Continuous"):
            motion = rotation(joint["axis"], value)
        elif joint["kind"] == "Prismatic":
            for r in range(3):
                motion[r][3] = value * joint["axis"][r]
        transforms[link] = multiply(multiply(transforms[joint["parent"]], matrix(joint["origin"])), motion)
    return transforms


def hit(data, state):
    assert len(state) == len(data["ranges"]) == 3 + len(data["movable"])
    assert all(math.isfinite(v) and lo <= v <= hi for v, (lo, hi) in zip(state, data["ranges"]))
    frames = fk(data, state)
    minimum = math.inf
    for link in data["traversal"]:
        bounds = data["links"][link]["bounds"]
        if bounds is None:
            continue
        m = frames[link]
        for sphere in data["obstacles"]:
            delta = [sphere["center"][r] - m[r][3] for r in range(3)]
            local = [sum(m[r][c] * delta[r] for r in range(3)) for c in range(3)]
            closest = [max(lo, min(hi, value)) for lo, value, hi in zip(bounds["min"], local, bounds["max"])]
            world_point = [m[r][3] + sum(m[r][c] * closest[c] for c in range(3)) for r in range(3)]
            clearance = math.dist(world_point, sphere["center"]) - sphere["radius"]
            minimum = min(minimum, clearance)
            if clearance <= 0:
                return link, clearance
    return None, minimum


def interpolate(a, b, t):
    return a if t == 0 else b if t == 1 else [x + t * (y - x) for x, y in zip(a, b)]


def check_edge(data, a, b, resolution):
    distance = math.dist(a, b)
    assert distance <= data["step"] + 1e-12 <= 1 + 1e-12
    n = max(1, math.ceil(distance / resolution))
    clearance = math.inf
    for i in range(n + 1):
        state = interpolate(a, b, i / n)
        # Roundoff in independent interpolation may be one ulp outside a limit.
        state = [max(lo, min(hi, value)) for value, (lo, hi) in zip(state, data["ranges"])]
        collision, margin = hit(data, state)
        assert collision is None, (data["scene"], data["seed"], state, collision, margin)
        clearance = min(clearance, margin)
    return distance, clearance


def validate(data):
    assert data["version"] == 1 and data["planner"]["status"] == "Solved"
    path = data["motion_plan"]
    assert path and path[0] == data["current"] and all(value == 0 for value in path[-1])
    assert data["planner"]["work"] == sum(t["work"] for t in data["ticks"])
    assert all(0 < t["work"] <= data["tick_budget"] for t in data["ticks"])
    assert data["planner"]["work"] <= data["max_work"]
    trees = data["planner"]["trees"]
    assert sum(len(t["nodes"]) for t in trees) <= data["max_nodes"]
    for tree, root, endpoint in zip(trees, ("Start", "Goal"), (path[0], path[-1])):
        assert tree["root"] == root and tree["nodes"][0] == {"point": endpoint, "parent": None}
        for index, node in enumerate(tree["nodes"]):
            assert hit(data, node["point"])[0] is None
            if index:
                parent = node["parent"]
                assert 0 <= parent < index
                check_edge(data, tree["nodes"][parent]["point"], node["point"], data["edge_resolution"])
    maximum_step, minimum_clearance = 0, math.inf
    for a, b in zip(path, path[1:]):
        assert a != b
        step, clearance = check_edge(data, a, b, 0.005)
        maximum_step, minimum_clearance = max(maximum_step, step), min(minimum_clearance, clearance)
    # Independently check the displayed FK matrices as well as reconstructed ones.
    for expected, actual in zip(fk(data, data["current"]), data["transforms"]):
        assert all(abs(expected[r][c] - actual[4*c+r]) < 1e-11 for r in range(4) for c in range(4))
    if data["scene"] == "arm":
        assert path[0][3] == path[-1][3] == 0
        assert max(q[3] for q in path) > 0.3
        assert hit(data, [-1, 0, 0, 0])[0] == 1  # Base-only passage is blocked.
    else:
        assert len(path[0]) == 6 and all(any(q[d] != 0 for q in path) for d in range(6))
    return maximum_step, minimum_clearance


def main():
    if not EXE.is_file():
        raise SystemExit("Run make build first.")
    with tempfile.TemporaryDirectory(prefix="robot-plan-check-") as directory:
        path = Path(directory) / "plan.json"
        baseline = None
        for scene in ("arm", "mixed"):
            maximum_work = maximum_step = 0
            clearance = math.inf
            for seed in SEEDS:
                subprocess.run([EXE, "--export", str(seed), scene, path], capture_output=True, check=True, timeout=20)
                data = json.loads(path.read_text())
                assert data["seed"] == str(seed)
                step, margin = validate(data)
                maximum_work = max(maximum_work, data["planner"]["work"])
                maximum_step, clearance = max(maximum_step, step), min(clearance, margin)
                if scene == "arm" and seed == 42:
                    baseline = data
            print(f"PASS {scene}: 8 seeds; max_work={maximum_work}; max_step={maximum_step:.12f}; min_sampled_clearance={clearance:.6g}", flush=True)
        subprocess.run([EXE, "--export", "42", "arm", path], capture_output=True, check=True, timeout=20)
        assert json.loads(path.read_text()) == baseline
        for args in (("--export", "bad", "arm", str(path)), ("--export", "42", "unknown", str(path)), ("--serve", "not-a-port"), ()):
            result = subprocess.run([EXE, *args], capture_output=True, text=True, timeout=5)
            assert result.returncode != 0 and result.stderr and not result.stdout
        print("PASS 16 exported robot plans, dense independent path checks, replay and CLI errors.")


if __name__ == "__main__":
    main()
