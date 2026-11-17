#!/usr/bin/env python3
"""External TCP tests: the grader must already have started make run."""
from pathlib import Path
# 中文导读：零配置和动态关节 FK；重点是 origin*motion、轴处理和状态完整替换。
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'test_support'))
from external import run

if __name__ == '__main__':
    raise SystemExit(run([('test_phase3', 'Phase3Tests', ['test_00_no_tf_before_valid_robot']), ('test_phase5', 'Phase5Tests', [])]))
