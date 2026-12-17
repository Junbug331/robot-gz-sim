#!/usr/bin/env python3
"""Legacy entry point forwarding to the v2 challenging dynamic warehouse suite."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

_TESTS_DIR = Path(__file__).resolve().parents[1] / "scripts" / "tests"
if str(_TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(_TESTS_DIR))

from test_challenging_warehouse_v2 import ChallengingWarehouseV2Tests  # noqa: E402,F401

if __name__ == "__main__":
    unittest.main()
