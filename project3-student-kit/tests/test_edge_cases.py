#!/usr/bin/env python3
"""External TCP tests: the grader must already have started make run."""
from pathlib import Path
# 中文导读：手算小反例配合大消息/长链；数值断言失败才能证明检测出目标变异。
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'test_support'))
from external import run

if __name__ == '__main__':
    raise SystemExit(run([('test_contract', 'ContractTests', []), ('test_phase7', 'Phase7Tests', [])]))
