#!/usr/bin/env python3
"""独立 C++ 练习，不启动 TCP 服务，不修改正式 src/include。"""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
BUILD=HERE/'build'

def build(fixed=False,student=False):
    BUILD.mkdir(exist_ok=True)
    compiler=shlex.split(os.environ.get('CXX','c++'))
    flags=['-std=c++20','-O0','-Wall','-Wextra','-Wpedantic',
           '-I'+str(ROOT/'include'),'-I'+str(ROOT/'third_party/pugixml'),'-I'+str(HERE)]
    sources=[ROOT/'src/json.cpp',ROOT/'src/robot.cpp',ROOT/'src/transforms.cpp',
             ROOT/'third_party/pugixml/pugixml.cpp']
    sources+=sorted((HERE/('solutions/fixed' if fixed else 'exercises')).glob('*.cpp'))
    sources+=[HERE/('student_tests.cpp' if student else 'solutions/reference_tests.cpp')]
    objects=[]
    for source in sources:
        obj=BUILD/(source.relative_to(ROOT).as_posix().replace('/','__')+'.o')
        deps=[source,HERE/'lab.hpp',*list((ROOT/'include').glob('*.hpp'))]
        if not obj.exists() or max(p.stat().st_mtime for p in deps)>obj.stat().st_mtime:
            subprocess.run([*compiler,*flags,'-c',str(source),'-o',str(obj)],check=True)
        objects.append(obj)
    exe=BUILD/('fixed' if fixed else 'student' if student else 'exercise')
    subprocess.run([*compiler,*map(str,objects),'-o',str(exe)],check=True)
    return exe

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['check','student','verify'])
    parser.add_argument('problem',nargs='?',type=int,choices=range(1,7))
    args=parser.parse_args()
    if args.command=='student':
        if args.problem: parser.error('student runs all tests you wrote; no problem argument')
        return subprocess.run([str(build(student=True))]).returncode
    if args.command=='check':
        if not args.problem: parser.error('check needs a problem number 1..6')
        return subprocess.run([str(build()),str(args.problem)]).returncode
    if args.problem: parser.error('verify takes no problem argument')
    # 作者用验证：正确答案应全过，未修复题目应因断言失败而非编译失败被检出。
    baseline=build(fixed=True)
    if subprocess.run([str(baseline)]).returncode:
        return 1
    broken=build()
    for problem in range(1,7):
        result=subprocess.run([str(broken),str(problem)],text=True,capture_output=True)
        if result.returncode!=1 or 'ASSERT ' not in result.stdout:
            print(f'FAIL: problem {problem} not detected by assertions')
            print(result.stdout,result.stderr)
            return 1
    print('PASS author verification: correct solution 17/17; all six original exercises detected')
    return 0

if __name__=='__main__':
    try:
        raise SystemExit(main())
    except subprocess.CalledProcessError as error:
        print('BUILD ERROR (not an assertion detecting a bug)',file=sys.stderr)
        raise SystemExit(error.returncode)
