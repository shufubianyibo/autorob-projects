"""Local lifecycle check. Owns only the runtime it launches; not a grader test."""
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from rosbridge_client import Rosbridge

# Refuse to touch a pre-existing runtime.
try:
    existing = socket.create_connection(('127.0.0.1',9095),timeout=.2)
except ConnectionRefusedError:
    pass
else:
    existing.close()
    raise SystemExit('Port 9095 is occupied; leave the existing runtime alone.')
for iteration in range(2):
    start = time.monotonic()
    proc = subprocess.Popen(['make','run'], start_new_session=True)
    try:
        while True:
            if proc.poll() is not None: raise RuntimeError('runtime exited before startup')
            try:
                with Rosbridge() as r:
                    absent = r.call_service('/param_server/get_param',{'name':'robot_description'})
                    assert absent['result'] is False and absent['values']=={'value':None,'version':0}
                    no_robot = r.call_service('/ik/robot_jacobian', {'endeffector_frame':'anything','joint_state':{'name':[],'position':[]}})
                    assert no_robot['result'] is False and no_robot['status'] and no_robot['values']['description_version']==0
                    for service in ['/ik/solve_robot_step','/ik/solve_robot']:
                        reply = r.call_service(service,{})
                        assert reply['result'] is False and reply['status'] and reply['values']['description_version']==0
                    assert r.call_service('/param_server/set_param',{'name':'robot_description','value':'invalid XML is stored'})['result']
                break
            except ConnectionRefusedError:
                if time.monotonic()-start > 10: raise
                time.sleep(.02)
        print(f'PASS startup {iteration+1}: {time.monotonic()-start:.3f}s; empty description',flush=True)
        if iteration == 0:
            subprocess.run(['make','test'],check=True)
    finally:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)
    time.sleep(.1)
print('PASS shutdown and immediate restart',flush=True)
