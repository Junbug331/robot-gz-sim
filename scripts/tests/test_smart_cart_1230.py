#!/usr/bin/env python3
"""Contract and parity tests for Batch 2 (2026-12-30):
  - BodyDisturbancePlugin & body_disturbance_ctl.py
  - Changed-map warehouse world pair
  - SIM-CART-CAM0-PHYSICAL-PLACE (physical aperture, clip_near=0.05, profile/URDF parity)
  - smart_cart_1230 opt-in realism preset & camera_0_tilt_error_deg
  - Smart-Cart 12-30 worlds (close_pass_reentry, demo_crowd_dark, fast_runner_*)
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]


class Batch2SmartCartAndSlam1230Tests(unittest.TestCase):
    def test_smart_cart_1230_preset_opt_in_and_baselines_untouched(self) -> None:
        presets_path = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml"
        doc = yaml.safe_load(presets_path.read_text(encoding="utf-8"))
        presets = doc["presets"]
        self.assertIn("smart_cart_1230", presets)
        sc = presets["smart_cart_1230"]["robot_overrides"]["trolley_cart"]
        self.assertAlmostEqual(float(sc["lidar_floor_tilt_rad"]), 0.1279, places=4)
        self.assertAlmostEqual(float(sc["lidar_floor_hit_prob"]), 0.57, places=2)
        self.assertAlmostEqual(float(sc["lidar_floor_intensity"]), 18.0, places=1)
        self.assertAlmostEqual(float(sc["camera1_rate_min_hz"]), 6.0, places=1)
        self.assertAlmostEqual(float(sc["camera1_rate_max_hz"]), 19.0, places=1)
        self.assertAlmostEqual(float(sc["camera1_extra_latency_min_s"]), 0.020, places=3)
        self.assertAlmostEqual(float(sc["camera1_extra_latency_max_s"]), 0.050, places=3)
        self.assertIn("camera4_awb_drift_1230.yaml", sc["camera_4_ae_awb_config"])
        # Named November even-spacing baseline (15.3 Hz exact, clean standard LiDAR/IMU, fixed 4600K)
        self.assertIn("smart_cart_nov_15hz", presets)
        nov = presets["smart_cart_nov_15hz"]["robot_overrides"]["trolley_cart"]
        self.assertAlmostEqual(float(nov["camera1_rate_min_hz"]), 15.3, places=2)
        self.assertAlmostEqual(float(nov["camera1_rate_max_hz"]), 15.3, places=2)
        self.assertNotIn("lidar_floor_tilt_rad", nov)
        self.assertIn("camera4_fixed_4600k_1230.yaml", nov["camera_4_ae_awb_config"])
        # Existing standard baseline must NOT contain floor tilt or camera throttling
        std_tc = presets["standard"]["robot_overrides"].get("trolley_cart") or {}
        self.assertNotIn("lidar_floor_tilt_rad", std_tc)
        self.assertNotIn("camera1_rate_min_hz", std_tc)

    def test_camera0_physical_place_consistent_across_urdf_model_robots_and_overlay(self) -> None:
        expected_xyz = [0.409627, 0.050000, 0.168602]
        xacro = (REPO_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('name="camera_0_mount_xyz" default="0.409627 0.050000 0.168602"', xacro)
        self.assertIn('clip_near="0.05"', xacro)
        self.assertIn("libBodyDisturbancePlugin.so", xacro)

        myaml = yaml.safe_load((REPO_ROOT / "models" / "trolley_cart" / "model.yaml").read_text(encoding="utf-8"))
        for a, b in zip(myaml["sensors"]["camera_0"]["mount_xyz_m"], expected_xyz):
            self.assertAlmostEqual(float(a), b, places=6)

        for rname in ("smart_cart.robot.yaml", "kt_cart.robot.yaml"):
            ry = yaml.safe_load((REPO_ROOT / "adapters" / "agent_drive" / "robots" / rname).read_text(encoding="utf-8"))
            for a, b in zip(ry["sensors"]["camera_0"]["mount_xyz_m"], expected_xyz):
                self.assertAlmostEqual(float(a), b, places=6)

        for cname in ("smart_cart", "smart_cart2", "smart_cart3"):
            cal = json.loads((REPO_ROOT / "adapters" / "agent_drive" / "config" / cname / "camera0_calibration.json").read_text(encoding="utf-8"))
            b_t_c = cal["mount"]["b_T_c"]
            self.assertAlmostEqual(b_t_c[3], expected_xyz[0], places=6)
            self.assertAlmostEqual(b_t_c[7], expected_xyz[1], places=6)
            self.assertAlmostEqual(b_t_c[11], expected_xyz[2], places=6)

    def test_body_disturbance_plugin_attached_on_three_mobile_robots_and_cli_dry_run(self) -> None:
        for rel in (
            "models/trolley_cart/trolley_cart.urdf.xacro",
            "models/lifter_amr/lifter_amr.urdf.xacro",
            "models/generic_diff_drive/generic_diff_drive.urdf.xacro",
        ):
            txt = (REPO_ROOT / rel).read_text(encoding="utf-8")
            self.assertIn("libBodyDisturbancePlugin.so", txt, rel)
            self.assertIn("${fleet_disturbance_topic}", txt, rel)

        ctl = REPO_ROOT / "scripts" / "runtime" / "body_disturbance_ctl.py"
        for argv, want in [
            (["--dry-run", "shove-disp", "--dx", "0", "--dy", "0.25", "--duration", "1.0"], "shove_disp 0.0000 0.2500 0.0000 1.0000 body"),
            (["--dry-run", "lean", "--roll-deg", "5.0", "--hold", "2.0", "--ramp", "0.5"], "lean 5.0000 0.0000 2.0000 0.5000"),
            (["--dry-run", "clear"], "clear"),
        ]:
            out = subprocess.check_output([sys.executable, str(ctl), *argv], text=True)
            self.assertIn(want, out)

    def test_changed_map_and_smart_cart_1230_worlds_valid_xml_and_metadata(self) -> None:
        for stem in ("warehouse_map_baseline_1230", "warehouse_map_changed_1230"):
            sdf = REPO_ROOT / "worlds" / "warehouse" / f"{stem}.sdf"
            meta = REPO_ROOT / "worlds" / "warehouse" / f"{stem}_meta.json"
            self.assertTrue(sdf.is_file(), sdf)
            self.assertTrue(meta.is_file(), meta)
            ET.fromstring(sdf.read_text(encoding="utf-8"))
            mdoc = json.loads(meta.read_text(encoding="utf-8"))
            self.assertIn("ASSUMED", mdoc["provenance"])

        sc_worlds = [
            ("smart_cart_1230_close_pass_reentry", True),
            ("smart_cart_1230_coworker_flank_right", True),
            ("smart_cart_1230_coworker_flank_left", True),
            ("smart_cart_1230_demo_crowd_dark", False),
            ("smart_cart_1230_fast_runner_straight", False),
            ("smart_cart_1230_fast_runner_diag45", False),
            ("smart_cart_1230_fast_runner_sideways", False),
        ]
        for stem, expected_pass_mark in sc_worlds:
            sdf = REPO_ROOT / "worlds" / "human_interaction" / f"{stem}.sdf"
            route = REPO_ROOT / "worlds" / "human_interaction" / f"{stem}_route.json"
            self.assertTrue(sdf.is_file(), sdf)
            self.assertTrue(route.is_file(), route)
            root = ET.fromstring(sdf.read_text(encoding="utf-8"))
            self.assertIsNotNone(root.find(".//plugin[@name='gazebo_sim::WalkingPersonPlugin']"))
            rdoc = json.loads(route.read_text(encoding="utf-8"))
            self.assertEqual(bool(rdoc["pass_mark"]), expected_pass_mark, stem)

    def test_coworker_flank_left_and_right_are_exact_y_mirrors(self) -> None:
        r_root = ET.fromstring((REPO_ROOT / "worlds" / "human_interaction" / "smart_cart_1230_coworker_flank_right.sdf").read_text(encoding="utf-8"))
        l_root = ET.fromstring((REPO_ROOT / "worlds" / "human_interaction" / "smart_cart_1230_coworker_flank_left.sdf").read_text(encoding="utf-8"))

        # All 25 aisle wall collisions mirror y -> -y exactly, same x and box sizes
        r_walls = r_root.findall(".//model[@name='aisle_walls']//collision")
        l_walls = l_root.findall(".//model[@name='aisle_walls']//collision")
        self.assertEqual(len(r_walls), 25)
        self.assertEqual(len(l_walls), 25)
        for rw, lw in zip(r_walls, l_walls):
            rp = [float(v) for v in rw.findtext("pose").split()]
            lp = [float(v) for v in lw.findtext("pose").split()]
            self.assertAlmostEqual(rp[0], lp[0], places=5)
            self.assertAlmostEqual(rp[1], -lp[1], places=5)
            self.assertEqual(rw.findtext("geometry/box/size"), lw.findtext("geometry/box/size"))

        # Sun direction mirrors dy -> -dy
        r_sun = [float(v) for v in r_root.findtext(".//light[@name='sun']/direction").split()]
        l_sun = [float(v) for v in l_root.findtext(".//light[@name='sun']/direction").split()]
        self.assertAlmostEqual(r_sun[0], l_sun[0], places=5)
        self.assertAlmostEqual(r_sun[1], -l_sun[1], places=5)

        # Walking worker 20 waypoints mirror (x, y, yaw) -> (x, -y, -yaw), preserving exact path_m departure 29.88 s & swing +-0.80 m
        r_wps = [[float(v) for v in w.text.split()] for w in r_root.findall(".//model[@name='walking_worker']//waypoint")]
        l_wps = [[float(v) for v in w.text.split()] for w in l_root.findall(".//model[@name='walking_worker']//waypoint")]
        self.assertEqual(len(r_wps), 20)
        self.assertEqual(len(l_wps), 20)
        self.assertAlmostEqual(r_wps[0][3], 29.88, places=4)
        self.assertAlmostEqual(max(w[1] for w in r_wps), 0.79794, places=4)
        self.assertAlmostEqual(min(w[1] for w in l_wps), -0.79794, places=4)
        for rw, lw in zip(r_wps, l_wps):
            self.assertAlmostEqual(rw[0], lw[0], places=5)
            self.assertAlmostEqual(rw[1], -lw[1], places=5)
            self.assertAlmostEqual(rw[2], -lw[2], places=5)
            self.assertAlmostEqual(rw[3], lw[3], places=4)
            self.assertAlmostEqual(rw[4], lw[4], places=6)

        # Standing coworker stays at exact (8.3, 0.0) in both worlds with symmetric +-0.11 m legs
        for root in (r_root, l_root):
            bp = [float(v) for v in root.findtext(".//model[@name='bystander_inside']/pose").split()]
            self.assertAlmostEqual(bp[0], 8.3, places=4)
            self.assertAlmostEqual(bp[1], 0.0, places=4)

    def test_awb_1230_yaml_profiles_exist(self) -> None:
        for fname in ("camera4_awb_drift_1230.yaml", "camera4_fixed_4600k_1230.yaml"):
            p = REPO_ROOT / "models" / "trolley_cart" / fname
            self.assertTrue(p.is_file(), p)
            txt = p.read_text(encoding="utf-8")
            self.assertIn("awb_gray_world_weight:", txt)


if __name__ == "__main__":
    unittest.main()
