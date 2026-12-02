"""Exercise the LOCAL live-view protocol; not a course service/action test."""
import http.client
import json
from pathlib import Path
import select
import subprocess

ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "target/debug/examples/robot_plan"


def main():
    if not EXE.is_file():
        raise SystemExit("Run make build first.")
    process = subprocess.Popen([EXE, "--serve", "0", "arm"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        assert select.select([process.stdout], [], [], 5)[0], "server did not start"
        line = process.stdout.readline().strip()
        if not line.startswith("LISTENING http://127.0.0.1:"):
            detail = process.stderr.read() if process.poll() is not None else line
            raise RuntimeError(f"Local server failed to start: {detail}")
        port = int(line.rsplit(":", 1)[1])

        def call(route, body="", method="POST", expected=200):
            connection = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            try:
                connection.request(method, route, body=body if method == "POST" else None)
                response = connection.getresponse()
                raw = response.read().decode()
                assert response.status == expected, (route, response.status, raw)
                return raw if route == "/" else json.loads(raw)
            finally:
                connection.close()

        assert "Plan home (m)" in call("/", method="GET")
        initial = call("/state", method="GET")
        assert initial["planner"] is None and initial["motion_plan"] is None
        call("/previous", expected=409)
        started = call("/plan", "42")
        assert started["planner"]["status"] == "Running" and started["motion_plan"] is None
        call("/plan", "7", expected=409)
        moved = call("/pose", "0,0,0,0")
        assert moved["current"] == [0, 0, 0, 0]
        assert moved["planner"]["trees"][0]["nodes"][0]["point"] == initial["current"]
        state = moved
        while state["planner"]["status"] == "Running":
            previous = state["planner"]["work"]
            state = call("/tick")
            assert 0 < state["planner"]["work"] - previous <= 128
        assert state["planner"]["status"] == "Solved"
        path = state["motion_plan"]
        assert path[0] == initial["current"] and state["current"] == [0, 0, 0, 0]
        for _ in range(len(path) + 2):
            state = call("/next")
            assert state["current"] == path[state["traversal_index"]]
            assert state["collision"] is None
        assert state["traversal_index"] == len(path) - 1 and state["current"] == [0, 0, 0, 0]
        for _ in range(len(path) + 2):
            state = call("/previous")
            assert state["current"] == path[state["traversal_index"]]
        assert state["traversal_index"] == 0
        collision = call("/pose", "-1,0,0,0")
        assert collision["collision"] == 1
        call("/plan", "42", expected=400)
        assert call("/state", method="GET")["motion_plan"] == path  # Rejected request cannot replace a plan.
        for body in ("nan,0,0,0", "99,0,0,0", "0,0,0"):
            call("/pose", body, expected=400)
        call("/plan", "not-a-seed", expected=400)
        call("/does-not-exist", method="GET", expected=404)
        call("/initial")
        state = call("/plan", "7")
        assert state["planner"]["status"] == "Running" and state["motion_plan"] is None and state["traversal_index"] == 0
        print("PASS local live viewer: request/busy/snapshot, bounded ticks, full n/b traversal/clamping, collision feedback, stale-plan reset, invalid requests and recovery.")
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
