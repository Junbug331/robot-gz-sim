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
        fp = main_doc.get("robot_footprint")
        verts = fp.get("vertices") if isinstance(fp, dict) else fp
        self.assertEqual(
            verts,
            [[0.38, 0.23], [-0.375, 0.23], [-0.375, -0.23], [0.38, -0.23], [0.43, -0.09], [0.43, 0.09]],
        )
        self.assertNotIn("surge_robot_radius_m", main_yaml)
        self.assertIs(main_doc.get("drift_reloc_enabled"), False)
        gates = main_doc.get("surge_nodes_gates")
        self.assertIsInstance(gates, dict)
        for key in EXPECTED_SURGE_NODES_GATES:
            self.assertIs(gates.get(key), False, msg=f"surge_nodes_gates.{key} must match Smart-Cart (false)")
        self.assertAlmostEqual(float(main_doc.get("weight_odom_theta", 0.0)), 0.1, places=6)
        self.assertAlmostEqual(float(main_doc.get("weight_odom_translation", 0.0)), 0.01, places=6)
        self.assertEqual(main_doc.get("filter_mode"), "eskf")
        self.assertEqual(main_doc.get("eskf_q_mode"), "odom_prop")
        self.assertEqual(main_doc.get("fuse_guard_mode"), "dead_imu")
        self.assertAlmostEqual(float(main_doc.get("tracking_loss_dead_reckon_m", 0.0)), 4.0, places=6)
        self.assertEqual((main_doc.get("vision_startup") or {}).get("ir_exposure"), 60)

        surge_yaml = (cfg_dir / "surge_planner_2d_pointcloud.yaml").read_text(encoding="utf-8")
        self.assertIn("x_min: -0.375", surge_yaml)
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

    def test_smart_cart_source_profile_resolution(self) -> None:
        robot_cfg = yaml.safe_load((ADAPTER_ROOT / "robots" / "smart_cart.robot.yaml").read_text(encoding="utf-8"))
        self.assertEqual(robot_cfg["source_profile"], "config/Smart-Cart")
        self.assertNotIn("source_profile_fallbacks", robot_cfg)

        with tempfile.TemporaryDirectory(prefix="smart_cart_profile_") as tmp:
            root = Path(tmp)
            # 1. config/Smart-Cart present -> resolved.
            primary_repo = root / "ad_primary"
            (primary_repo / "config" / "Smart-Cart").mkdir(parents=True)
            self.assertEqual(
                stager.resolve_source_profile_dir(primary_repo, robot_cfg),
                primary_repo / "config" / "Smart-Cart",
            )

            # 2. Absent -> None.
            empty_repo = root / "ad_empty"
            empty_repo.mkdir()
            self.assertIsNone(stager.resolve_source_profile_dir(empty_repo, robot_cfg))

            # 3. CLI staging works with --agent-drive-root pointing at config/Smart-Cart.
            out_dir = root / "staged_primary"
            rc = stager.main([
                "--gazebo-dir", str(ADAPTER_ROOT),
                "--sim-dir", str(SIM_ROOT),
                "--profile", "smart_cart",
                "--robot", "smart_cart",
                "--out-dir", str(out_dir),
                "--agent-drive-root", str(primary_repo),
            ])
            self.assertEqual(rc, 0)
            staged_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_main["robot"]["name"], "smart_cart")
            self.assertEqual(staged_main["robot"]["description"], "smart_cart")

    def test_smart_cart_fidelity_register_records_a_dyn_4(self) -> None:
        text = (ADAPTER_ROOT / "robots" / "smart_cart" / "FIDELITY.md").read_text(encoding="utf-8")
        line = next((ln for ln in text.splitlines() if ln.startswith("| A-DYN-4 |")), None)
        self.assertIsNotNone(line, "smart_cart/FIDELITY.md missing A-DYN-4 row")
        cols = [c.strip() for c in line.strip().strip("|").split("|")]
        self.assertEqual(len(cols), 8)
        status_first = cols[6].split()[0]
        self.assertIn(status_first, ("SAME", "GAP", "INTENDED", "UNKNOWN"))
        self.assertEqual(cols[7].split()[0], "ROBOT")
        self.assertIn("map_364_r1", text)
        self.assertIn("spin_115628", text)
        self.assertIn("1.309x", text)

    def test_smart_cart_all_slots_pin_surge_r2r_obstacles(self) -> None:
        expected_rgr = {
            "max_v": 1.5,
            "max_w": 1.0,
            "accel": 1.0,
            "w_accel": 0.4,
            "k_drive": 2.0,
            "decel_offset": 0.4,
            "k_rotate": 1.5,
            "k_heading": 2.0,
            "deadband": 0.05,
            "pos_thresh": 0.08,
        }
        expected_dock = {
            "pos_thresh": 0.02,
            "arrival_heading_deg": 1.0,
            "base_speed": 0.05,
            "settle_rgr_pos_thresh": 0.005,
            "departure_sideways_m": 0.05,
            "line_threshold": 0.08,
            "heading_k": 2.0,
            "cross_k": 8.0,
            "heading_deadband": 0.0087,
            "cross_deadband": 0.005,
        }
        for profile in ("smart_cart", "smart_cart2", "smart_cart3"):
            with self.subTest(profile=profile):
                main_doc = yaml.safe_load((ADAPTER_ROOT / "config" / profile / "main.yaml").read_text(encoding="utf-8"))
                r2r = main_doc.get("surge_r2r_obstacles")
                self.assertIsInstance(r2r, dict, f"{profile}/main.yaml missing surge_r2r_obstacles block")
                self.assertIs(r2r.get("enabled"), True)
                self.assertEqual(r2r.get("lidar_fields_deg"), [[-82.0, 83.0]])
                rgr = (main_doc.get("nav_params") or {}).get("rgr") or {}
                dock = (main_doc.get("nav_params") or {}).get("docking") or {}
                for k, v in expected_rgr.items():
                    self.assertAlmostEqual(float(rgr[k]), v, places=6, msg=f"{profile} rgr.{k}")
                for k, v in expected_dock.items():
                    self.assertAlmostEqual(float(dock[k]), v, places=6, msg=f"{profile} docking.{k}")
                self.assertEqual(dock.get("predock_stop_rule"), "settle_both_directions", msg=f"{profile} docking.predock_stop_rule")

    def test_smart_cart_all_slots_zero_extrinsics_diff_against_trolley_urdf(self) -> None:
        import xml.etree.ElementTree as ET

        overlays = yaml.safe_load((ADAPTER_ROOT / "profile_overlays.yaml").read_text(encoding="utf-8"))
        sc_set = (overlays["mixins"]["smart_cart_common"]["main_yaml"]["set"])
        self.assertNotIn(
            "sensor_extrinsics.b_T_l0",
            sc_set,
            "smart_cart_common must inherit b_T_l0 directly from real config/Smart-Cart with zero overlay",
        )

        # Parse lidar_0_joint and camera_0 macro arguments directly from trolley_cart.urdf.xacro.
        xacro_text = (SIM_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        root = ET.fromstring(xacro_text)
        l0_joint = root.find("./joint[@name='lidar_0_joint']/origin")
        self.assertIsNotNone(l0_joint)
        urdf_l0_xyz = [float(v) for v in l0_joint.attrib["xyz"].split()]
        urdf_l0_yaw = float(l0_joint.attrib["rpy"].split()[2])

        cam0_elem = next(
            e for e in root.iter()
            if e.tag.endswith("fisheye_camera") and e.attrib.get("name") == "camera_0"
        )
        urdf_c0_xyz = [float(v) for v in cam0_elem.attrib["xyz"].split()]
        urdf_c0_rpy = [float(v) for v in cam0_elem.attrib["rpy"].split()]

        def _rpy_rot(r: float, p: float, y: float) -> list[list[float]]:
            cr, sr = math.cos(r), math.sin(r)
            cp, sp = math.cos(p), math.sin(p)
            cy, sy = math.cos(y), math.sin(y)
            return [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ]

        def _mm(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
            return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

        # camera_0_optical_joint in fisheye_camera.urdf.xacro: rpy=(-pi/2, 0, -pi/2).
        r_link_opt = _rpy_rot(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        r_urdf_opt = _mm(_rpy_rot(*urdf_c0_rpy), r_link_opt)

        for profile in ("smart_cart", "smart_cart2", "smart_cart3"):
            with self.subTest(profile=profile):
                cfg_dir = ADAPTER_ROOT / "config" / profile
                main_doc = yaml.safe_load((cfg_dir / "main.yaml").read_text(encoding="utf-8"))
                b_t_l0 = [float(v) for v in main_doc["sensor_extrinsics"]["b_T_l0"]]
                prof_l0_yaw = math.atan2(b_t_l0[4], b_t_l0[0])
                self.assertAlmostEqual(b_t_l0[3], urdf_l0_xyz[0], delta=1e-6)
                self.assertAlmostEqual(b_t_l0[7], urdf_l0_xyz[1], delta=1e-6)
                self.assertAlmostEqual(prof_l0_yaw, urdf_l0_yaw, delta=1e-6)
                self.assertEqual(int(main_doc["vision"]["fusion"]["lag_extra_ms"]), 26)

                cam0_doc = json.loads((cfg_dir / "camera0_calibration.json").read_text(encoding="utf-8"))
                b_t_c = [float(v) for v in cam0_doc["mount"]["b_T_c"]]
                self.assertAlmostEqual(b_t_c[3], urdf_c0_xyz[0], delta=1e-6)
                self.assertAlmostEqual(b_t_c[7], urdf_c0_xyz[1], delta=1e-6)
                self.assertAlmostEqual(b_t_c[11], urdf_c0_xyz[2], delta=1e-6)
                r_prof_opt = [b_t_c[0:3], b_t_c[4:7], b_t_c[8:11]]
                max_rot_diff = max(
                    abs(r_urdf_opt[i][j] - r_prof_opt[i][j])
                    for i in range(3) for j in range(3)
                )
                self.assertLess(max_rot_diff, 2e-6, f"{profile} camera_0 rotation drift {max_rot_diff}")


if __name__ == "__main__":
    unittest.main()
