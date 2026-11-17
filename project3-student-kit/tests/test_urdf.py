#!/usr/bin/env python3
"""External TCP tests: the grader must already have started make run."""
from pathlib import Path
# 中文导读：检查 URDF 合法性、默认值及重载；具体断言在 test_support/test_phase2.py。
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'test_support'))
from external import run

if __name__ == '__main__':
    raise SystemExit(run([('test_phase2', 'Phase2Tests', ['test_00_reject_before_first_load'])]))
