#!/usr/bin/env python3
"""Required make-test entry point; lifecycle checks stay outside test_* discovery."""
from pathlib import Path
# 中文导读：make test 的本地总入口；实际测试生命周期和断言在 test_support 中。
import sys

# Helpers import run_tests.Results. Put the implementation directory first so
# those imports resolve to the implementation rather than this entry point.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'test_support'))
from run_tests import main

if __name__ == '__main__':
    raise SystemExit(main())
