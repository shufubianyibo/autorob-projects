"""Independent exported-trace checks. Run after `make build`; standard library only."""

import json
import math
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "target/debug/examples/rrt2d"
SEEDS = (0, 1, 2, 3, 7, 42, 99, 18446744073709551615)


def check_edge(a, b, world, step):
    assert all(math.isfinite(v) for v in (*a, *b))
    for point in (a, b):
        assert all(lo <= value <= hi for lo, value, hi in zip(world["min"], point, world["max"]))
    distance = math.dist(a, b)
    assert distance <= step + 1e-12
    # Independent unscaled closest-point calculation, not Rust's scaled implementation.
    dx, dz = b[0] - a[0], b[1] - a[1]
    denominator = dx * dx + dz * dz
    for disk in world["disks"]:
        cx, cz = disk["center"]
        t = 0 if denominator == 0 else max(0, min(1, ((cx - a[0]) * dx + (cz - a[1]) * dz) / denominator))
        nearest = (a[0] + t * dx, a[1] + t * dz)
        assert math.dist(nearest, disk["center"]) > disk["radius"]
    return distance


def validate(data):
    assert data["version"] == 1
    assert data["frames"][0]["work"] == 0
    assert data["frames"][0]["counts"] == [1, 1]
    assert sum(frame["work"] for frame in data["frames"]) == data["stats"]["work"]
    assert data["stats"]["work"] <= data["max_work"]
    assert sum(len(tree["nodes"]) for tree in data["trees"]) <= data["max_nodes"]
    previous = [1, 1]
    for frame in data["frames"]:
        assert 0 <= frame["work"] <= data["tick_budget"]
        assert all(a <= b for a, b in zip(previous, frame["counts"]))
        previous = frame["counts"]
    for i, (tree, endpoint) in enumerate(zip(data["trees"], (data["start"], data["goal"]))):
        assert tree["root"] == ("Start", "Goal")[i]
        nodes = tree["nodes"]
        assert len(nodes) == previous[i]
        assert nodes[0] == {"point": endpoint, "parent": None}
        for index, node in enumerate(nodes):
            parent = node["parent"]
            if index:
                assert 0 <= parent < index
                check_edge(nodes[parent]["point"], node["point"], data["world"], data["step"])
            else:
                check_edge(endpoint, endpoint, data["world"], data["step"])
    status = data["frames"][-1]["status"]
    if data["scene"] == "blocked":
        assert status == "Exhausted(Work)" and data["path"] is None
        assert data["stats"]["work"] == data["max_work"]
        return 0.0
    assert status == "Solved"
    path = data["path"]
    assert path[0] == data["start"] and path[-1] == data["goal"]
    steps = []
    for a, b in zip(path, path[1:]):
        assert a != b
        steps.append(check_edge(a, b, data["world"], data["step"]))
    return max(steps, default=0)


def main():
    if not EXE.is_file():
        raise SystemExit("Build examples with `make build` first.")
    with tempfile.TemporaryDirectory(prefix="rrt2d-check-") as directory:
        directory = Path(directory)
        baseline = None
        for scene in ("empty", "detour", "narrow", "blocked"):
            maximum_step = maximum_work = 0
            for seed in SEEDS:
                output = directory / f"{scene}-{seed}.html"
                result = subprocess.run([EXE, str(seed), scene, output], capture_output=True, text=True, timeout=10, check=True)
                assert f"scene={scene}" in result.stdout
                data = json.loads(output.with_suffix(".json").read_text())
                assert data["seed"] == str(seed)  # Full u64 precision preserved for JS.
                assert "/*TRACE_DATA*/null" not in output.read_text()
                maximum_step = max(maximum_step, validate(data))
                maximum_work = max(maximum_work, data["stats"]["work"])
                if scene == "detour" and seed == 42:
                    baseline = data
            print(f"PASS {scene}: {len(SEEDS)} seeds; max_work={maximum_work}; max_step={maximum_step:.12f}")
        replay = directory / "replay.html"
        subprocess.run([EXE, "42", "detour", replay], capture_output=True, check=True, timeout=10)
        assert json.loads(replay.with_suffix(".json").read_text()) == baseline
        for args in (("bad",), ("-1",), ("42", "unknown"), ("42", "empty", str(directory / "bad.txt")), ("42", "empty", str(directory / "bad.html"), "extra")):
            result = subprocess.run([EXE, *args], capture_output=True, text=True, timeout=5)
            assert result.returncode != 0 and result.stderr and not result.stdout
        print("PASS deterministic trace replay and 5 invalid CLI cases; 32 scene/seed runs validated.")


if __name__ == "__main__":
    main()
