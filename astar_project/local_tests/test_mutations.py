#!/usr/bin/env python3
"""Compile representative bugs only in a temporary copy; require tests to catch them."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
sys.dont_write_bytecode=True
from run_tests import ROOT, stop_group

MUTATIONS = [
 ('occupancy 50 accepted as free','src/map.cpp','occupancy < 50','occupancy <= 50','occupancy_50'),
 ('unknown occupancy accepted as free','src/map.cpp','occupancy >= 0 && occupancy < 50','occupancy < 50','occupancy_-1'),
 ('successful path publication omitted','src/astar_node.cpp','if (reply.result && !hub.stopping()) hub.publish','if (false) hub.publish','singleton'),
 ('g-score relaxation comparison reversed','src/astar_node.cpp','cost[current] + 1 >= cost[neighbor]','cost[current] + 1 <= cost[neighbor]','directions'),
 ('cell corners instead of centers','src/astar_node.cpp','+ 0.5) * map.resolution','+ 0.0) * map.resolution','centers'),
 ('reversed path reconstruction','src/astar_node.cpp','std::reverse(cells.begin(), cells.end());','/* deliberately omitted reverse */','directions'),
 ('left movement wraps across rows','src/astar_node.cpp','if (current % map.width > 0)','if (current > 0)','row_wrap'),
 ('heap chooses larger right child','include/autorob/min_heap.hpp','values_[right] < values_[left]','values_[right] > values_[left]','heap_sort_right_child_minimum'),
 ('occupancy data length unchecked','src/map.cpp','data->array()->size() != grid.width * grid.height','false','invalid_long_data'),
 ('decimal upper world bounds omitted','src/astar_node.cpp',
  'if (*x->number() < map.origin_x || *x->number() >= max_x ||\n        *y->number() < map.origin_y || *y->number() >= max_y) return false;',
  '/* deliberately omitted world rectangle check */','decimal_bounds'),
]


def main():
    logs=ROOT/'build/mutation-results'; logs.mkdir(parents=True,exist_ok=True)
    results=[]
    with tempfile.TemporaryDirectory(prefix='autorob-mutations-') as folder:
        dst=Path(folder)
        shutil.copy2(ROOT/'Makefile',dst/'Makefile')
        for name in ('src','include','scripts'): shutil.copytree(ROOT/name,dst/name)
        originals={file:(dst/file).read_text() for _,file,_,_,_ in MUTATIONS}
        def build(log, changed=None):
            # Some make/filesystem combinations compare mtimes at whole-second resolution. Force the
            # edited dependency newer for both mutation and restoration builds.
            args=['make'] + (['-W',changed] if changed else []) + ['build']
            return subprocess.run(args,cwd=dst,stdout=log,stderr=subprocess.STDOUT,timeout=120).returncode==0
        def check(key,label,log):
            owner=logs/(label+'.owner'); owner.write_text('')
            env=dict(os.environ,AUTOROB_TEST_OWNER=str(owner),AUTOROB_RUNTIME=str(dst/'build/bin/autorob_runtime'))
            child=subprocess.Popen([sys.executable,str(ROOT/'local_tests/run_tests.py'),'--case',key],
                      cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                try: return child.wait(timeout=25)==0
                except subprocess.TimeoutExpired: stop_group(child.pid); child.wait(); return False
            finally:
                pid=owner.read_text().strip()
                if pid: stop_group(int(pid))
                owner.unlink(missing_ok=True)
        with (logs/'baseline-build.log').open('w') as log:
            if not build(log):
                print('FAIL Mutation controls: unmodified scratch build'); return 1
        for i,(name,file,old,new,key) in enumerate(MUTATIONS):
            with (logs/f'{i:02d}.log').open('w') as log:
                # Baseline must pass the exact same test: infrastructure failures
                # cannot be counted as detecting a mutation.
                baseline=check(key,f'{i}-baseline',log)
                original=originals[file]
                assert old in original, f'mutation target missing: {name}'
                try:
                    (dst/file).write_text(original.replace(old,new))
                    compiled=build(log,file)
                    detected=compiled and not check(key,f'{i}-mutant',log)
                finally:
                    (dst/file).write_text(original)
                    restored=build(log,file)
                ok=baseline and compiled and detected and restored
                results.append({'mutation':name,'test':key,'baseline_passed':baseline,
                                'compiled':compiled,'detected':detected,'passed':ok})
                print(('PASS ' if ok else 'FAIL ')+'Mutation caught: '+name,flush=True)
    (logs/'results.json').write_text(json.dumps(results,indent=2)+'\n')
    return int(any(not r['passed'] for r in results))


if __name__=='__main__': sys.exit(main())
