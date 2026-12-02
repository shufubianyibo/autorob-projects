#!/usr/bin/env bash
# Own only the two processes started here; never attach to/kill another runtime.
set -euo pipefail
cd "$(dirname "$0")/.."
PYTHON="${PYTHON:-python3}"
make build
"$PYTHON" - <<'PY'
import socket
probes=[]
try:
    for port in (9095,8001):
        s=socket.socket();probes.append(s)
        s.bind(('127.0.0.1',port))
finally:
    for s in probes:s.close()
PY
runtime_pid=''
viewer_pid=''
cleanup() {
    trap - EXIT INT TERM
    if [[ -n "$viewer_pid" ]]; then kill "$viewer_pid" 2>/dev/null || true; wait "$viewer_pid" 2>/dev/null || true; fi
    if [[ -n "$runtime_pid" ]]; then kill "$runtime_pid" 2>/dev/null || true; wait "$runtime_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
./main & runtime_pid=$!
"$PYTHON" scripts/viewer.py & viewer_pid=$!
echo 'RX200 viewer: http://127.0.0.1:8001/ — connect using the robot host and rosbridge port.'
echo 'No simulated servo or FSM is started. Ctrl-C closes this viewer and runtime.'
while kill -0 "$runtime_pid" 2>/dev/null && kill -0 "$viewer_pid" 2>/dev/null; do sleep 1; done
exit 1
