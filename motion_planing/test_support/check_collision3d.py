"""Independent FK and world-space closest-point checks for the Rust pose gallery."""
import json
import math
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "target/debug/examples/collision3d"


def multiply(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def translated(origin, rotation, point):
    return [origin[r] + sum(rotation[r][c] * point[c] for c in range(3)) for r in range(3)]


def expected_frames(x, angle, extension):
    # Independently derived analytic fixture transforms, not a traversal of the
    # Rust-exported joint origins/axes or calls into its math library.
    identity = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    c, s = math.cos(angle), math.sin(angle)
    ry = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    c, s = math.cos(0.35), math.sin(0.35)
    rz = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    arm_rotation = multiply(ry, rz)
    upper = [x, 0.55, 0]
    forearm = translated(upper, ry, [1.2, 0, 0])
    tool = translated(forearm, arm_rotation, [0.9 + extension, 0, 0])
    return [(identity, [x, 0, 0]), (ry, upper), (arm_rotation, forearm),
            (arm_rotation, tool), (identity, [x - 0.5, 0.25, 0])]


def reference_hit(expected, data):
    for link in data["traversal"]:
        bounds = data["links"][link]["bounds"]
        if bounds is None:
            continue
        rotation, origin = expected[link]
        for sphere in data["obstacles"]:
            offset = [a - b for a, b in zip(sphere["center"], origin)]
            local = [sum(rotation[r][c] * offset[r] for r in range(3)) for c in range(3)]
            closest_local = [max(lo, min(hi, v)) for lo, v, hi in zip(bounds["min"], local, bounds["max"])]
            # Compare the closest point in WORLD coordinates; Rust compares in link frame.
            closest_world = translated(origin, rotation, closest_local)
            distance = math.dist(sphere["center"], closest_world)
            assert abs(distance - sphere["radius"]) > 1e-11, "fixture is too near the tolerance boundary"
            if distance <= sphere["radius"]:
                return link
    return None


def validate(data):
    assert data["version"] == 1
    assert len(data["frames"]) == 9 * 13 * 5 == 585
    assert len(data["links"]) == 5 and data["movable"] == [0, 1, 2]
    hits = set()
    free = 0
    for ix, x in enumerate(data["xs"]):
        for ia, angle in enumerate(data["angles"]):
            for ie, extension in enumerate(data["extensions"]):
                frame = data["frames"][(ix * 13 + ia) * 5 + ie]
                assert frame["positions"] == [angle, 0.35, extension]
                assert frame["base"][12:15] == [x, 0, 0]
                expected = expected_frames(x, angle, extension)
                for matrix, (rotation, origin) in zip(frame["transforms"], expected):
                    assert len(matrix) == 16 and all(math.isfinite(v) for v in matrix)
                    assert matrix[3::4] == [0, 0, 0, 1]
                    for r in range(3):
                        assert abs(matrix[12 + r] - origin[r]) < 1e-12
                        for c in range(3):
                            assert abs(matrix[4 * c + r] - rotation[r][c]) < 1e-12
                expected_hit = reference_hit(expected, data)
                assert frame["collision"] == expected_hit, (ix, ia, ie, frame["collision"], expected_hit)
                if expected_hit is None:
                    free += 1
                else:
                    hits.add(expected_hit)
    assert free > 0 and hits
    home = data["frames"][(4 * 13 + 6) * 5]
    clear = data["frames"][(4 * 13 + 12) * 5]
    assert data["links"][home["collision"]]["name"] == "forearm"
    assert clear["collision"] is None
    print(f"PASS: 585 poses / 2925 FK transforms; {free} clear, {585-free} colliding; hit links={sorted(hits)}")


def main():
    if not EXE.is_file():
        raise SystemExit("Run make build first.")
    with tempfile.TemporaryDirectory(prefix="collision3d-check-") as directory:
        output = Path(directory) / "collision.html"
        result = subprocess.run([EXE, output], text=True, capture_output=True, check=True, timeout=15)
        assert "poses=585" in result.stdout
        assert "/*COLLISION_DATA*/null" not in output.read_text()
        first = output.with_suffix(".json").read_text()
        validate(json.loads(first))
        subprocess.run([EXE, output], capture_output=True, check=True, timeout=15)
        assert first == output.with_suffix(".json").read_text()
        for args in ((str(Path(directory) / "bad.txt"),), (str(output), "extra")):
            result = subprocess.run([EXE, *args], capture_output=True, text=True, timeout=5)
            assert result.returncode != 0 and result.stderr and not result.stdout
        print("PASS: deterministic gallery regeneration and invalid CLI arguments.")


if __name__ == "__main__":
    main()
