#!/usr/bin/env python3
"""External TCP tests: the grader must already have started make run."""
from pathlib import Path
# 中文导读：参数往返、独立版本、缺失参数和非法 name；只连接评分器已启动的服务。
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'test_support'))
from external import run

if __name__ == '__main__':
    raise SystemExit(run([('external', 'Parameters', [])]))
