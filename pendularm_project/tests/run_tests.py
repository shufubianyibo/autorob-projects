#!/usr/bin/env python3
"""Required make test entry point; use the runtime already started by make run."""
import sys

from test_project import main


if __name__ == "__main__":
    sys.exit(main())
