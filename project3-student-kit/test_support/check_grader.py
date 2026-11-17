#!/usr/bin/env python3
"""Reproduce grader discovery: one server, every tests/* script, 30 s each."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from test_phase1 import Client, ROOT


def main():
    (ROOT/'build').mkdir(exist_ok=True)
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(('127.0.0.1', 9095))
    with (ROOT/'build/grader-test-results.log').open('w') as log:
        process = subprocess.Popen(['make', '--no-print-directory', 'run'], cwd=ROOT,
                                   start_new_session=True, stdout=log, stderr=log)
        try:
            deadline = time.monotonic()+10
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError('runtime exited during startup')
                try:
                    client = Client()
                    break
                except OSError:
                    time.sleep(.02)
            else:
                raise RuntimeError('runtime startup timed out')
            try:
                client.call('set_param', {'name': 'grader-lifecycle-sentinel', 'value': 'retained'})
                paths = sorted((ROOT/'tests').glob('test_*'))
                assert len(paths) == 5 and all(p.suffix == '.py' for p in paths)
                failed = False
                # Reverse repeat validates scripts against dirty persistent state.
                for order, files in [('first', paths), ('repeat', list(reversed(paths)))]:
                    for path in files:
                        start = time.monotonic()
                        log.write(f'\n=== {order} {path.name} ===\n'); log.flush()
                        try:
                            test = subprocess.run([sys.executable, str(path)], cwd=ROOT,
                                                  stdout=log, stderr=log, timeout=30)
                            good = test.returncode == 0
                        except subprocess.TimeoutExpired:
                            good = False
                        assert process.poll() is None, 'test stopped grader runtime'
                        assert client.call('get_param', {'name': 'grader-lifecycle-sentinel'})['values']['value'] == 'retained'
                        print(('PASS ' if good else 'FAIL ')+f'grader {order} {path.name} ({time.monotonic()-start:.2f} s)', flush=True)
                        failed |= not good
                return int(failed)
            finally:
                client.close()
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


if __name__ == '__main__':
    raise SystemExit(main())
