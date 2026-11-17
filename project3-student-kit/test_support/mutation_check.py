#!/usr/bin/env python3
"""Optional real mutation checks in disposable copies; never edits working source."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CASES = [
    # 中文导读：每个条目只改一处行为，并指定应当失败的回归测试；工作区源码不会被改坏。
    ('default axis changed from X to Z', 'src/robot.cpp', 'joint.axis=vector(node.child("axis").attribute("xyz"),{1,0,0});', 'joint.axis=vector(node.child("axis").attribute("xyz"),{0,0,1});', 'test_contract.ContractTests.test_missing_axis_means_positive_x_not_z'),
    ('joint rotation composed before origin', 'src/transforms.cpp', 'rotation_product(q,axis_rotation(joint.axis,position))', 'rotation_product(axis_rotation(joint.axis,position),q)', 'test_phase5.Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp'),
    ('prismatic axis incorrectly normalized', 'src/transforms.cpp', 'joint.axis[c]*position;', 'joint.axis[c]*position/std::hypot(joint.axis[0],joint.axis[1],joint.axis[2]);', 'test_phase5.Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp'),
    ('world parent child multiplication reversed', 'src/robot_world_state_publisher.cpp', 'multiply(world,edge.local)', 'multiply(edge.local,world)', 'test_phase5.Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp'),
]


def run(command, root):
    return subprocess.run(command, cwd=root, env=dict(os.environ, PYTHONPATH=str(root/'test_support')),
                          text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=180)


def main():
    (ROOT/'build').mkdir(exist_ok=True)
    with (ROOT/'build/mutation-results.log').open('w') as log:
        baseline = run(['make', '--no-print-directory', 'build'], ROOT)
        log.write(baseline.stdout)
        if baseline.returncode:
            print('FAIL mutation baseline build'); return 1
        tests = list(dict.fromkeys(c[4] for c in CASES))
        baseline = run(['python3', '-m', 'unittest', *tests], ROOT)
        log.write(baseline.stdout)
        if baseline.returncode:
            print('FAIL mutation baseline tests'); return 1
        print('PASS mutation baseline tests', flush=True)
        failed = False
        for name, filename, before, after, test in CASES:
            with tempfile.TemporaryDirectory(prefix='project3-mutation-') as directory:
                root = Path(directory)
                for entry in ('src','include','third_party','test_support','robots'):
                    shutil.copytree(ROOT/entry, root/entry, ignore=shutil.ignore_patterns('__pycache__'))
                shutil.copy2(ROOT/'Makefile', root/'Makefile')
                source = root/filename
                content = source.read_text()
                if content.count(before) != 1:
                    print('FAIL mutation fixture no longer matches: '+name, flush=True)
                    failed = True; continue
                source.write_text(content.replace(before, after))
                build = run(['make', '--no-print-directory', 'build'], root)
                log.write('\n=== '+name+' ===\n'+build.stdout)
                if build.returncode:
                    print('FAIL mutation did not compile: '+name, flush=True)
                    failed = True; continue
                outcome = run(['python3', '-m', 'unittest', test], root)
                log.write(outcome.stdout); log.flush()
                # A failed assertion detects the bug; infrastructure errors do not count.
                killed = outcome.returncode != 0 and 'FAIL:' in outcome.stdout and 'ERROR:' not in outcome.stdout
                # 测出 mutant 要靠断言失败；编译失败、端口占用、连接异常不算检出算法 bug。
                print(('PASS ' if killed else 'FAIL ')+'mutation detected: '+name, flush=True)
                failed |= not killed
        return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
