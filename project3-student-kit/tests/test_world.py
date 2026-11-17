#!/usr/bin/env python3
"""External TCP tests: the grader must already have started make run."""
from pathlib import Path
# 中文导读：世界矩阵按 parent_world*local 累计；检查全局位姿、重载和持续发布。
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'test_support'))
from external import run

if __name__ == '__main__':
    raise SystemExit(run([('test_phase4', 'Phase4Tests', ['test_00_no_output_then_external_tf_stamp_and_replacement']), ('test_phase6', 'Phase6Tests', [])]))
