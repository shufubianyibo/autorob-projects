#!/usr/bin/env python3
"""One PASS/FAIL line per case; diagnostics in build/test-results/*.log."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback
sys.dont_write_bytecode = True
from course_cases import CASES, ROOT


def stop_group(pid):
    try: os.killpg(pid, signal.SIGTERM)
    except ProcessLookupError: return
    time.sleep(0.1)
    try: os.killpg(pid, signal.SIGKILL)
    except ProcessLookupError: pass


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=CASES,help=argparse.SUPPRESS)
    parser.add_argument('--filter',default='',help='run case IDs containing this substring')
    parser.add_argument('--skip-build',action='store_true')
    parser.add_argument('--runtime',help='test an alternate compiled runtime (for mutation checks)')
    parser.add_argument('--list',action='store_true')
    args=parser.parse_args()
    if args.case:
        try: CASES[args.case][2]()
        except BaseException:
            traceback.print_exc(); return 1
        return 0
    selected=[(key,value) for key,value in CASES.items() if args.filter in key]
    if args.list:
        for key,(name,_,_) in selected: print(f'{key}: {name}')
        return 0
    if not selected:
        print('FAIL Test selection: no matching case'); return 1
    logs=ROOT/'build/test-results'; logs.mkdir(parents=True,exist_ok=True)
    results=[]
    def report(key,name,ok,elapsed):
        results.append({'id':key,'name':name,'passed':ok,'seconds':elapsed})
        print(('PASS ' if ok else 'FAIL ')+name,flush=True)
    if not args.skip_build:
        before=time.monotonic()
        with (logs/'build.log').open('w') as log:
            try:
                built=subprocess.run(['make','--no-print-directory','build'],cwd=ROOT,stdout=log,
                                     stderr=subprocess.STDOUT,timeout=120).returncode==0
            except subprocess.TimeoutExpired: built=False
        report('build','Build: offline noninteractive make build',built,time.monotonic()-before)
        if not built:
            (logs/'results.json').write_text(json.dumps(results,indent=2)+'\n'); return 1
    # Fail safely, once, before running cases if networking is restricted or the
    # port belongs to another runtime. Never call a preexisting service.
    import socket
    probe=socket.socket(); probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    try: probe.bind(('127.0.0.1',9095))
    except OSError:
        (logs/'environment.log').write_text(traceback.format_exc())
        report('environment','Environment: loopback port 9095 is available',False,0)
        (logs/'results.json').write_text(json.dumps(results,indent=2)+'\n'); return 1
    finally: probe.close()
    for key,(name,timeout,_) in selected:
        owner=logs/(key+'.owner'); owner.write_text('')
        env=dict(os.environ,AUTOROB_TEST_OWNER=str(owner),PYTHONDONTWRITEBYTECODE='1')
        if args.runtime: env['AUTOROB_RUNTIME']=str(Path(args.runtime).resolve())
        before=time.monotonic()
        with (logs/(key+'.log')).open('w') as log:
            child=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--case',key],
                  cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                try: ok=child.wait(timeout=timeout)==0
                except subprocess.TimeoutExpired:
                    log.write(f'\nCase exceeded {timeout} seconds\n'); ok=False
                    stop_group(child.pid); child.wait()
            finally:
                # Runtime has its own process group; the worker records it before
                # any network work. Reclaim it even if the worker crashes/hangs.
                owned=owner.read_text().strip()
                if owned: stop_group(int(owned))
                if child.poll() is None: stop_group(child.pid); child.wait()
                owner.unlink(missing_ok=True)
        report(key,name,ok,time.monotonic()-before)
    (logs/'results.json').write_text(json.dumps(results,indent=2)+'\n')
    return int(any(not r['passed'] for r in results))


if __name__=='__main__':
    sys.exit(main())
