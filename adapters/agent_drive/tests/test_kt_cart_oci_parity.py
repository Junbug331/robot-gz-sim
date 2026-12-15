#!/usr/bin/env python3
"""Parity tests for adapters/agent_drive/config/kt_cart_oci (SURGE outline, CP turn disk, follower cam)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import unittest
import yaml


ADAPTER_ROOT = Path(__file__).resolve().parents[1]

EXPECTED_SURGE_NODES_GATES = (
    "drift_safeguard_hold",
    "localization_hold",
    "slam_health_gate",
    "surge_outline_check",
    "surge_turn_guard",
    "surge_direct_window",
    "surge_free_place",
    "surge_topo_attach_limit",
    "queue_replace_mission",
    "motor_enable_admission",
    "surge_watchdog_abort",
    "surge_dock_check",
    "surge_start_inflation_check",
)


class TestKtCartOciParity(unittest.TestCase):
    def test_kt_cart_oci_profile_parity(self) -> None:
        cfg_dir = ADAPTER_ROOT / "config" / "kt_cart_oci"
        main_yaml = (cfg_dir / "main.yaml").read_text(encoding="utf-8")
        main_doc = yaml.safe_load(main_yaml)
        self.assertIn("nav_planner: surge", main_yaml)
        self.assertIn("surge_drive: true", main_yaml)
        self.assertIn("[[0.30, 0.23], [-0.30, 0.23], [-0.30, -0.23], [0.30, -0.23]]", main_yaml)
        self.assertNotIn("surge_robot_radius_m", main_yaml)
        self.assertIs(main_doc.get("drift_reloc_enabled"), False)
        gates = main_doc.get("surge_nodes_gates")
        self.assertIsInstance(gates, dict)
        for key in EXPECTED_SURGE_NODES_GATES:
            self.assertIs(gates.get(key), False, msg=f"surge_nodes_gates.{key} must match KT-Cart-OCI (false)")

        surge_yaml = (cfg_dir / "surge_planner_2d_pointcloud.yaml").read_text(encoding="utf-8")
        self.assertIn("x_min: -0.30", surge_yaml)
        self.assertIn("x_max: 0.43", surge_yaml)
        self.assertIn("y_min: -0.23", surge_yaml)
        self.assertIn("y_max: 0.23", surge_yaml)
        self.assertIn("field_margin: -2", surge_yaml)

        cp = json.loads((cfg_dir / "collision_prevention.json").read_text(encoding="utf-8"))
        normal = next(fs for fs in cp["field_sets"] if fs["id"] == "normal")
        rot1 = next(c for c in normal["cases"] if c["id"] == "rotate_1")
        prot = next(f for f in rot1["fields"] if f["id"] == "protective")
        self.assertTrue(math.isclose(prot["circle"]["radius_m"], 0.51, abs_tol=1e-6))

        cam4 = json.loads((cfg_dir / "camera4_calibration.json").read_text(encoding="utf-8"))
        self.assertEqual(cam4["lens"]["model"], "fisheye")
        self.assertEqual(len(cam4["mount"]["b_T_c"]), 16)

        fidelity = (ADAPTER_ROOT / "robots" / "kt_cart_oci" / "FIDELITY.md").read_text(encoding="utf-8")
        self.assertIn("| A-NAV-1 |", fidelity)
        self.assertNotIn("Gazebo `rgr` vs real `surge`", fidelity)


if __name__ == "__main__":
    unittest.main()
