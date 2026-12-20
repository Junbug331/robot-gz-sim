#!/usr/bin/env python3
"""Contract test for lifter_amr dual-clock 50 Hz VESC timing preset plumbing."""

from __future__ import annotations

import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
REALISM_YAML = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml"
XACRO_PATH = REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro"


class LifterAsyncWheelClockPresetTest(unittest.TestCase):
    def test_realism_presets_enable_lifter_dual_50hz_vesc_clock(self) -> None:
        data = yaml.safe_load(REALISM_YAML.read_text(encoding="utf-8"))
        self.assertEqual(
            data["presets"]["standard"]["robot_overrides"]["lifter_amr"]["wheel_async_dual_clock_hz"],
            "50.0",
        )
        self.assertEqual(
            data["presets"]["high"]["robot_overrides"]["lifter_amr"]["wheel_async_dual_clock_hz"],
            "50.0",
        )
        self.assertNotIn("wheel_async_dual_clock_hz", data["presets"]["standard"]["robot_overrides"]["trolley_cart"])
        self.assertEqual(data["presets"]["ideal"]["robot_overrides"], {})

    def test_lifter_xacro_wires_async_clock_and_zeros_on_zero_slip(self) -> None:
        xacro = XACRO_PATH.read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="wheel_async_dual_clock_hz" default="0.0"/>', xacro)
        self.assertIn("<wheel_async_dual_clock_hz>${0.0 if zs else float('$(arg wheel_async_dual_clock_hz)')}</wheel_async_dual_clock_hz>", xacro)
        self.assertIn("<wheel_async_right_phase_s>$(arg wheel_async_right_phase_s)</wheel_async_right_phase_s>", xacro)
        self.assertIn("<wheel_async_clock_drift_ppm>$(arg wheel_async_clock_drift_ppm)</wheel_async_clock_drift_ppm>", xacro)


if __name__ == "__main__":
    unittest.main()
