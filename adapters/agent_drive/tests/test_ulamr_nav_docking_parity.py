#!/usr/bin/env python3
"""Parity contract for staged ulamr_a600_vesc nav_params.rgr and nav_params.docking (FIDELITY A-NAV-2)."""
from __future__ import annotations

import pathlib
import unittest
import yaml


REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
STAGED_MAIN_YAML = REPO_ROOT / "adapters" / "agent_drive" / "config" / "ulamr_a600_vesc" / "main.yaml"

# Exact nav_params.rgr and nav_params.docking from agent_drive config/ULAMR-A600-VESC/main.yaml (rig .93).
EXPECTED_RGR = {
    "max_v": 1.5,
    "max_w": 0.6,
    "accel": 0.51,
    "min_v": 0.03,
    "k_rotate": 1.5,
    "k_heading": 2,
    "deadband": 0.05,
    "pos_thresh": 0.08,
    "intermediate_pos_thresh": 0.1,
    "intermediate_skip_settle": True,
    "skip_rotate_dist": 0.05,
    "w_accel": 0.4,
    "k_drive": 2,
    "decel_offset": 0.4,
    "collinear_skip_enabled": True,
    "collinear_max_turn_deg": 5,
    "collinear_max_perp_m": 0.1,
    "corner_blend_enabled": True,
    "corner_blend_radius_m": 0.3,
    "corner_blend_max_v": 0.7,
    "corner_blend_max_w": 0.6,
    "corner_blend_max_angle_deg": 90,
}

EXPECTED_DOCKING = {
    "base_speed": 0.1,
    "heading_k": 1,
    "cross_k": 1,
    "pos_thresh": 0.05,
    "heading_deadband": 0.03,
    "cross_deadband": 0.02,
    "predock_distance": 0.5,
    "line_threshold": 0.05,
    "backward_line_threshold": 0.06,
    "backward_pos_thresh": 0.0,
    "settle_rgr_pos_thresh": 0.02,
    "arrival_heading_deg": 3,
}


class TestUlamrNavDockingParity(unittest.TestCase):
    def test_nav_params_rgr_and_docking_match_rig_main_yaml(self) -> None:
        cfg = yaml.safe_load(STAGED_MAIN_YAML.read_text(encoding="utf-8"))
        nav = cfg.get("nav_params")
        self.assertIsInstance(nav, dict, "nav_params block missing in staged ulamr_a600_vesc/main.yaml")

        rgr = nav.get("rgr")
        self.assertIsInstance(rgr, dict, "nav_params.rgr missing")
        for key, expected in EXPECTED_RGR.items():
            self.assertIn(key, rgr, f"nav_params.rgr.{key} missing")
            if isinstance(expected, float):
                self.assertAlmostEqual(float(rgr[key]), expected, places=6, msg=f"nav_params.rgr.{key}")
            else:
                self.assertEqual(rgr[key], expected, f"nav_params.rgr.{key}")

        docking = nav.get("docking")
        self.assertIsInstance(docking, dict, "nav_params.docking missing")
        for key, expected in EXPECTED_DOCKING.items():
            self.assertIn(key, docking, f"nav_params.docking.{key} missing")
            if isinstance(expected, float):
                self.assertAlmostEqual(float(docking[key]), expected, places=6, msg=f"nav_params.docking.{key}")
            else:
                self.assertEqual(docking[key], expected, f"nav_params.docking.{key}")


if __name__ == "__main__":
    unittest.main()
