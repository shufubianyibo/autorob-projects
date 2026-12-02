#!/usr/bin/env bash
set -euo pipefail
./build/bin/autorob_runtime &
runtime_pid=$!
client_pid=
cleanup() {
    if [[ -n "$client_pid" ]]; then
        kill -TERM "$client_pid" 2>/dev/null || true
        wait "$client_pid" 2>/dev/null || true
    fi
    kill -TERM "$runtime_pid" 2>/dev/null || true
    wait "$runtime_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
python3 - "$runtime_pid" <<'PY'
import os
import socket
import sys
import time
for _ in range(100):
    os.kill(int(sys.argv[1]), 0)
    try:
        with socket.create_connection(('127.0.0.1', 9095), timeout=0.1):
            break
    except OSError:
        time.sleep(0.05)
else:
    sys.exit('Planner did not become ready')
PY
client_script=scripts/mbot_bridge.py
if [[ "${1:-}" == "explore" ]]; then
    client_script=scripts/mbot_explore.py
    shift
fi
python3 "$client_script" "$@" &
client_pid=$!
status=0
wait "$client_pid" || status=$?
client_pid=
exit "$status"
