#!/usr/bin/env python3
"""Structural guard keeping core production C++ policy/plugin/bridge files <= 1000 lines."""
from __future__ import annotations

import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MAX_PROD_CPP_LINES = 1000


class TestCppFileSizeBudget(unittest.TestCase):
    def test_production_cpp_files_within_line_budget(self) -> None:
        roots = [
            REPO_ROOT / "policy" / "include",
            REPO_ROOT / "plugins",
            REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "src",
            REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "include",
        ]
        oversized: list[str] = []
        for root in roots:
            if not root.is_dir():
                continue
            for path in sorted(root.rglob("*")):
                if path.suffix not in (".h", ".hpp", ".cpp"):
                    continue
                if "tests" in path.parts or "test" in path.parts:
                    continue
                lines = len(path.read_text(encoding="utf-8").splitlines())
                if lines > MAX_PROD_CPP_LINES:
                    oversized.append(f"{path.relative_to(REPO_ROOT)}: {lines} lines")
        self.assertEqual(
            oversized,
            [],
            f"Production C++ file(s) exceed {MAX_PROD_CPP_LINES} lines: {oversized}",
        )


if __name__ == "__main__":
    unittest.main()
