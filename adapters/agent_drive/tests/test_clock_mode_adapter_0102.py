#!/usr/bin/env python3
"""Adapter contract tests for fast-forward CLI flags and 2027-01-02 opt-in realism presets."""
from __future__ import annotations

import pathlib
import unittest

ADAPTER_DIR = pathlib.Path(__file__).resolve().parents[1]


class ClockModeAnd0102PresetAdapterTests(unittest.TestCase):
    def test_args_and_staging_wire_clock_flags_and_0102_presets(self) -> None:
        args_txt = (ADAPTER_DIR / "scripts" / "lib" / "args.sh").read_text(encoding="utf-8")
        for token in (
            "--clock-mode",
            "--sim-speed",
            "--max-proven-speed",
            "--wait-for-unpause",
            "lifter_rig_0102",
            "smart_cart_0102",
        ):
            self.assertIn(token, args_txt)

        staging_txt = (ADAPTER_DIR / "scripts" / "lib" / "staging.sh").read_text(encoding="utf-8")
        for token in ("--clock-mode", "--sim-speed", "--max-proven-speed", "--wait-for-unpause"):
            self.assertIn(token, staging_txt)

        fleet_txt = (ADAPTER_DIR / "scripts" / "run_gazebo_fleet.sh").read_text(encoding="utf-8")
        self.assertIn("--time-base", fleet_txt)
        self.assertIn("lifter_rig_0102", fleet_txt)
        self.assertIn("smart_cart_0102", fleet_txt)


if __name__ == "__main__":
    unittest.main()
