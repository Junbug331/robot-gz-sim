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
        self.assertAlmostEqual(float(sc["lidar_period_jitter_std_s"]), 0.00080, places=6)
        self.assertAlmostEqual(float(sc["imu_gyro_bias_rw_std"]), 0.000020, places=7)
        self.assertAlmostEqual(float(sc["imu_gyro_bias_rw_bound_rad_s"]), 0.00020, places=6)
        self.assertAlmostEqual(float(sc["imu_delivery_jitter_std_s"]), 0.00075, places=6)
        self.assertAlmostEqual(float(sc["imu_vib_accel_per_mps"]), 1.54, places=3)
        self.assertEqual(sc["imu_vib_accel_axis_scale"], "0.55,0.41,1.00")
        self.assertAlmostEqual(float(sc["imu_vib_accel_ar1_rho"]), -0.40, places=3)
        self.assertAlmostEqual(float(sc["imu_vib_gyro_per_mps"]), 0.047, places=4)
        self.assertEqual(sc["imu_vib_gyro_axis_scale"], "0.81,1.00,0.22")
        self.assertAlmostEqual(float(sc["imu_vib_gyro_ar1_rho"]), 0.17, places=3)
        self.assertAlmostEqual(float(sc["camera_0_ir_background_gain"]), 0.20, places=3)
        self.assertAlmostEqual(float(sc["camera_0_ir_coaxial_led_falloff_power"]), 4.0, places=2)
        self.assertAlmostEqual(float(sc["camera_0_ir_glare_bloom_strength"]), 0.45, places=3)
        self.assertAlmostEqual(float(sc["camera_0_ir_glare_bloom_radius_px"]), 48.0, places=1)
        self.assertEqual(int(sc["camera_0_ir_glare_bloom_threshold"]), 160)
        self.assertAlmostEqual(float(sc["camera0_extra_latency_min_s"]), 0.012, places=4)
        self.assertAlmostEqual(float(sc["camera0_extra_latency_max_s"]), 0.020, places=4)
        self.assertAlmostEqual(float(sc["camera1_rate_min_hz"]), 6.0, places=1)
        self.assertAlmostEqual(float(sc["camera1_rate_max_hz"]), 19.0, places=1)
        self.assertAlmostEqual(float(sc["camera1_extra_latency_min_s"]), 0.020, places=3)
        self.assertAlmostEqual(float(sc["camera1_extra_latency_max_s"]), 0.050, places=3)
        self.assertAlmostEqual(float(sc["effective_wheelbase_scale"]), 0.975, places=4)
        self.assertAlmostEqual(float(sc["cmd_delay_s"]), 0.045, places=4)
        self.assertAlmostEqual(float(sc["vel_filter_tau_s"]), 0.018, places=4)
        self.assertAlmostEqual(float(sc["drive_wheel_mu1"]), 0.42, places=3)
        self.assertAlmostEqual(float(sc["drive_wheel_mu2"]), 0.45, places=3)
        self.assertIn("camera4_awb_drift_1230.yaml", sc["camera_4_ae_awb_config"])
        # Named November even-spacing baseline (15.3 Hz exact, clean standard LiDAR/IMU, fixed 4600K)
        self.assertIn("smart_cart_nov_15hz", presets)
        nov = presets["smart_cart_nov_15hz"]["robot_overrides"]["trolley_cart"]
        self.assertAlmostEqual(float(nov["camera1_rate_min_hz"]), 15.3, places=2)
        self.assertAlmostEqual(float(nov["camera1_rate_max_hz"]), 15.3, places=2)
        self.assertNotIn("lidar_floor_tilt_rad", nov)
        self.assertNotIn("camera_0_ir_glare_bloom_strength", nov)
        self.assertNotIn("effective_wheelbase_scale", nov)
        self.assertIn("camera4_fixed_4600k_1230.yaml", nov["camera_4_ae_awb_config"])
        # Existing standard baseline must NOT contain 12-30 overrides
        std_tc = presets["standard"]["robot_overrides"].get("trolley_cart") or {}
        self.assertNotIn("lidar_floor_tilt_rad", std_tc)
        self.assertNotIn("lidar_glass_specular_r0_m", std_tc)
        self.assertNotIn("lidar_glass_specular_r0_m", sc)
        self.assertNotIn("camera1_rate_min_hz", std_tc)
        self.assertNotIn("camera_0_ir_background_gain", std_tc)
        self.assertNotIn("camera_0_ir_glare_bloom_strength", std_tc)
        self.assertNotIn("effective_wheelbase_scale", std_tc)
        self.assertNotIn("cmd_delay_s", std_tc)
        # Opt-in smart_cart_1231 preset carries measured KumKang 2F glass specular reflection
        self.assertIn("smart_cart_1231", presets)
        sc31 = presets["smart_cart_1231"]["robot_overrides"]["trolley_cart"]
        self.assertAlmostEqual(float(sc31["lidar_glass_specular_r0_m"]), 1.30, places=3)
        self.assertAlmostEqual(float(sc31["lidar_glass_specular_sigma_deg"]), 17.0, places=2)
        self.assertAlmostEqual(float(sc31["lidar_glass_specular_threshold_std"]), 0.20, places=4)
        self.assertAlmostEqual(float(sc31["lidar_glass_specular_thru_dropout"]), 0.80, places=3)
        self.assertAlmostEqual(float(sc31["lidar_glass_specular_peak_intensity"]), 185.0, places=1)
        self.assertAlmostEqual(float(sc31["camera_0_clip_near_m"]), 0.25, places=3)
        self.assertAlmostEqual(float(sc31["cmd_delay_s"]), 0.055, places=4)
        self.assertAlmostEqual(float(sc31["effective_wheelbase_scale"]), 1.058, places=4)

    def test_smart_cart_1230_launch_wiring_forwards_imu_camera0_and_demo_floor_params(self) -> None:
        import contextlib
        import importlib.util
        import tempfile
        import types

        launch_py = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "generic_diff_drive_sim.launch.py"
        models_dir = REPO_ROOT / "models"

        class _FakeNode:
            def __init__(self, **kwargs):
                self.executable = kwargs.get("executable")
                self.parameters = kwargs.get("parameters", [])

        class _FakeAction:
            def __init__(self, *args, **kwargs):
                self.args = args
                self.kwargs = kwargs

        class _FakeLC:
            def __init__(self, name: str):
                self.name = name

            def perform(self, context: dict[str, str]) -> str:
                return str(context.get(self.name, ""))

        stub_names = (
            "ament_index_python",
            "ament_index_python.packages",
            "launch",
            "launch.actions",
            "launch.event_handlers",
            "launch.events",
            "launch.launch_description_sources",
            "launch.substitutions",
            "launch_ros",
            "launch_ros.actions",
            "launch_ros.parameter_descriptions",
        )
        saved = {n: sys.modules.get(n) for n in stub_names}
        try:
            for n in stub_names:
                mod = types.ModuleType(n)
                if n == "launch_ros.actions":
                    mod.Node = _FakeNode  # type: ignore[attr-defined]
                elif n == "launch.substitutions":
                    mod.LaunchConfiguration = _FakeLC  # type: ignore[attr-defined]
                    mod.Command = _FakeAction  # type: ignore[attr-defined]
                else:
                    mod.__getattr__ = lambda _a: _FakeAction  # type: ignore[method-assign]
                sys.modules[n] = mod

            spec = importlib.util.spec_from_file_location("launch_sc1230_test_mod", launch_py)
            assert spec and spec.loader
            lmod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(lmod)
            lmod.MODELS_ROOT = str(models_dir)

            with tempfile.TemporaryDirectory(prefix="sc1230_launch_") as td:
                world = Path(td) / "world.sdf"
                world.write_text(
                    '<sdf version="1.9"><world name="default">'
                    '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                    "</world></sdf>\n",
                    encoding="utf-8",
                )
                body_vis = Path(td) / "body_visual.xacro"
                body_vis.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"/>\n', encoding="utf-8")

                def _ctx(realism: str) -> dict[str, str]:
                    return {
                        "world": str(world), "headless": "true", "robot": "trolley_cart", "sim_seed": "42",
                        "transport_mode": "gzs1", "sim_backend": "cli", "enable_sim_clock": "false",
                        "enable_depth": "false", "enable_cameras": "true", "camera_width": "1920",
                        "camera_height": "1080", "camera_fps": "30", "publish_odom_tf": "true",
                        "enable_wt901_imu": "true", "d455_depth_width": "848", "d455_depth_height": "480",
                        "d455_depth_fps": "30", "d455_color_width": "848", "d455_color_height": "480",
                        "d455_color_fps": "30", "depth_source": "analytic", "enable_lidar_1": "auto",
                        "enable_arm": "auto", "enable_gripper": "auto", "imu_latency_s": "auto",
                        "watchdog_ms": "auto", "lidar_noise_std_m": "auto", "lidar_scan_z_m": "auto",
                        "slices_per_rev": "20", "zero_slip": "false", "use_slip_map": "false",
                        "slip_map_uri": "", "unsafe_disable_watchdog_for_red_test": "false",
                        "bind_host": "127.0.0.1", "spawn_x": "auto", "spawn_y": "auto",
                        "spawn_z": "auto", "spawn_yaw": "auto", "initial_lift_height_m": "auto",
                        "body_visual_xacro": str(body_vis), "rig93_calibrated_lidar_mounts": "false",
                        "realism": realism,
                    }

                def _xacro_toks(actions: list) -> list[str]:
                    rsp = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
                    return [str(t) for t in rsp.parameters[0]["robot_description"].args[0].args[0] if str(t).strip()]

                def _bridge_p(actions: list) -> dict:
                    return [a for a in actions if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0].parameters[0]

                act_sc = lmod._build_robot_nodes(_ctx("smart_cart_1230"))
                toks_sc = _xacro_toks(act_sc)
                bp_sc = _bridge_p(act_sc)

                for exp_tok in (
                    "camera_0_ir_background_gain:=0.20",
                    "camera_0_ir_coaxial_led_falloff_power:=4.0",
                    "camera_0_ir_glare_bloom_strength:=0.45",
                    "camera_0_ir_glare_bloom_radius_px:=48.0",
                    "camera_0_ir_glare_bloom_threshold:=160",
                    "effective_wheelbase_scale:=0.975",
                    "cmd_delay_s:=0.045",
                    "vel_filter_tau_s:=0.018",
                    "drive_wheel_mu1:=0.42",
                    "drive_wheel_mu2:=0.45",
                    "lidar_period_jitter_std_s:=0.00080",
                ):
                    self.assertIn(exp_tok, toks_sc)

                self.assertAlmostEqual(bp_sc["vib_accel_per_mps"], 1.54, places=3)
                self.assertEqual(bp_sc["vib_accel_axis_scale"], [0.55, 0.41, 1.0])
                self.assertAlmostEqual(bp_sc["vib_accel_ar1_rho"], -0.40, places=3)
                self.assertAlmostEqual(bp_sc["vib_gyro_per_mps"], 0.047, places=4)
                self.assertEqual(bp_sc["vib_gyro_axis_scale"], [0.81, 1.0, 0.22])
                self.assertAlmostEqual(bp_sc["vib_gyro_ar1_rho"], 0.17, places=3)
                self.assertAlmostEqual(bp_sc["gyro_bias_rw_std"], 0.000020, places=7)
                self.assertAlmostEqual(bp_sc["delivery_jitter_std_s"], 0.00075, places=6)
                self.assertAlmostEqual(bp_sc["camera0_extra_latency_min_s"], 0.012, places=4)
                self.assertAlmostEqual(bp_sc["camera0_extra_latency_max_s"], 0.020, places=4)

                # Standard preset must NOT leak any smart_cart_1230/1231 xacro args.
                act_std = lmod._build_robot_nodes(_ctx("standard"))
                toks_std = _xacro_toks(act_std)
                for forbidden_key in (
                    "camera_0_ir_background_gain",
                    "camera_0_ir_glare_bloom_strength",
                    "effective_wheelbase_scale",
                    "cmd_delay_s",
                    "vel_filter_tau_s",
                    "drive_wheel_mu1",
                    "lidar_glass_specular_r0_m",
                ):
                    self.assertFalse(any(t.startswith(f"{forbidden_key}:=") for t in toks_std), f"standard leaked {forbidden_key}")
                self.assertFalse(any(t.startswith("lidar_glass_specular_r0_m:=") for t in toks_sc))

                # Opt-in smart_cart_1231 preset forwards measured glass specular, camera_0, and 12-31 drivetrain args.
                act_sc31 = lmod._build_robot_nodes(_ctx("smart_cart_1231"))
                toks_sc31 = _xacro_toks(act_sc31)
                for exp_tok in (
                    "lidar_glass_specular_r0_m:=1.30",
                    "lidar_glass_specular_sigma_deg:=17.0",
                    "lidar_glass_specular_threshold_std:=0.20",
                    "lidar_glass_specular_thru_dropout:=0.80",
                    "lidar_glass_specular_peak_intensity:=185.0",
                    "camera_0_clip_near_m:=0.25",
                    "cmd_delay_s:=0.055",
                    "effective_wheelbase_scale:=1.058",
                ):
                    self.assertIn(exp_tok, toks_sc31)
        finally:
            for n, orig in saved.items():
                if orig is None:
                    sys.modules.pop(n, None)
                else:
                    sys.modules[n] = orig

    def test_camera0_physical_place_consistent_across_urdf_model_robots_and_overlay(self) -> None:
        expected_xyz = [0.409627, 0.050000, 0.168602]
        xacro = (REPO_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('name="camera_0_mount_xyz" default="0.409627 0.050000 0.168602"', xacro)
        self.assertIn('name="camera_0_clip_near_m" default="0.05"', xacro)
        self.assertIn('clip_near="$(arg camera_0_clip_near_m)"', xacro)
        self.assertIn("libBodyDisturbancePlugin.so", xacro)

        myaml = yaml.safe_load((REPO_ROOT / "models" / "trolley_cart" / "model.yaml").read_text(encoding="utf-8"))
        for a, b in zip(myaml["sensors"]["camera_0"]["mount_xyz_m"], expected_xyz):
            self.assertAlmostEqual(float(a), b, places=6)

        adapter_roots = [p for p in sorted((REPO_ROOT / "adapters").iterdir()) if p.is_dir()]
        self.assertTrue(adapter_roots, "missing adapter directory under adapters/")
        adapter_dir = adapter_roots[0]
        for rname in ("smart_cart.robot.yaml", "kt_cart.robot.yaml"):
            ry = yaml.safe_load((adapter_dir / "robots" / rname).read_text(encoding="utf-8"))
            for a, b in zip(ry["sensors"]["camera_0"]["mount_xyz_m"], expected_xyz):
                self.assertAlmostEqual(float(a), b, places=6)

        for cname in ("smart_cart", "smart_cart2", "smart_cart3"):
            cal = json.loads((adapter_dir / "config" / cname / "camera0_calibration.json").read_text(encoding="utf-8"))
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
