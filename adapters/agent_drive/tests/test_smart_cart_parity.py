#!/usr/bin/env python3
"""Parity tests for adapters/agent_drive/config/smart_cart (SURGE outline, CP turn disk, follower cam)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import yaml


ADAPTER_ROOT = Path(__file__).resolve().parents[1]
SIM_ROOT = ADAPTER_ROOT.parents[1]
sys.path.insert(0, str(ADAPTER_ROOT / "scripts"))
import stage_robot_profile as stager  # noqa: E402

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


class TestSmartCartParity(unittest.TestCase):
    def test_smart_cart_profile_parity(self) -> None:
        cfg_dir = ADAPTER_ROOT / "config" / "smart_cart"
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
            self.assertIs(gates.get(key), False, msg=f"surge_nodes_gates.{key} must match Smart-Cart (false)")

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

        fidelity = (ADAPTER_ROOT / "robots" / "smart_cart" / "FIDELITY.md").read_text(encoding="utf-8")
        self.assertIn("| A-NAV-1 |", fidelity)
        self.assertNotIn("Gazebo `rgr` vs real `surge`", fidelity)

    def test_smart_cart_source_profile_transition_fallback(self) -> None:
        robot_cfg = yaml.safe_load((ADAPTER_ROOT / "robots" / "smart_cart.robot.yaml").read_text(encoding="utf-8"))
        self.assertEqual(robot_cfg["source_profile"], "config/Smart-Cart")
        self.assertIn("config/KT-Cart-OCI", robot_cfg.get("source_profile_fallbacks", []))

        with tempfile.TemporaryDirectory(prefix="smart_cart_transition_") as tmp:
            root = Path(tmp)
            # 1. Primary path config/Smart-Cart only.
            primary_repo = root / "ad_primary"
            (primary_repo / "config" / "Smart-Cart").mkdir(parents=True)
            self.assertEqual(
                stager.resolve_source_profile_dir(primary_repo, robot_cfg),
                primary_repo / "config" / "Smart-Cart",
            )

            # 2. Legacy transition fallback config/KT-Cart-OCI only.
            legacy_repo = root / "ad_legacy"
            (legacy_repo / "config" / "KT-Cart-OCI").mkdir(parents=True)
            self.assertEqual(
                stager.resolve_source_profile_dir(legacy_repo, robot_cfg),
                legacy_repo / "config" / "KT-Cart-OCI",
            )

            # 3. Both present -> config/Smart-Cart is preferred over config/KT-Cart-OCI.
            both_repo = root / "ad_both"
            (both_repo / "config" / "Smart-Cart").mkdir(parents=True)
            (both_repo / "config" / "KT-Cart-OCI").mkdir(parents=True)
            self.assertEqual(
                stager.resolve_source_profile_dir(both_repo, robot_cfg),
                both_repo / "config" / "Smart-Cart",
            )

            # 4. Neither present -> None.
            empty_repo = root / "ad_empty"
            empty_repo.mkdir()
            self.assertIsNone(stager.resolve_source_profile_dir(empty_repo, robot_cfg))

            # 5. CLI staging works with both primary and fallback --agent-drive-root values.
            for label, repo in (("primary", primary_repo), ("legacy", legacy_repo)):
                out_dir = root / f"staged_{label}"
                rc = stager.main([
                    "--gazebo-dir", str(ADAPTER_ROOT),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "smart_cart",
                    "--robot", "smart_cart",
                    "--out-dir", str(out_dir),
                    "--agent-drive-root", str(repo),
                ])
                self.assertEqual(rc, 0)
                staged_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                self.assertEqual(staged_main["robot"]["name"], "smart_cart")
                self.assertEqual(staged_main["robot"]["description"], "smart_cart")


if __name__ == "__main__":
    unittest.main()
