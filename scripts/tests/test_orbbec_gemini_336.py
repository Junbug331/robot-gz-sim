#!/usr/bin/env python3
"""Offline unit and contract tests for Orbbec Gemini 336 (G40155-180) simulation and swappable TB3 wrist mount."""
from __future__ import annotations

import math
import os
import struct
import subprocess
import sys
import unittest
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = SIM_ROOT / "models"
COMMON_DIR = MODELS_DIR / "common"
LAUNCH_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import model_loader, sensor_nodes  # noqa: E402


class _FakeNode:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class OrbbecGemini336Tests(unittest.TestCase):
    def test_official_orbbec_mesh_and_apache2_notice_present_and_valid(self) -> None:
        stl_path = COMMON_DIR / "meshes" / "orbbec" / "gemini_336_housing.stl"
        notice_path = COMMON_DIR / "meshes" / "orbbec" / "NOTICE_ORBBEC_SDK_ROS2_APACHE2.txt"
        self.assertTrue(stl_path.is_file(), f"missing {stl_path}")
        self.assertTrue(notice_path.is_file(), f"missing {notice_path}")
        self.assertIn("Apache License, Version 2.0", notice_path.read_text(encoding="utf-8"))

        data = stl_path.read_bytes()
        self.assertGreater(len(data), 84)
        tri_count = struct.unpack_from("<I", data, 80)[0]
        self.assertEqual(len(data), 84 + 50 * tri_count)
        self.assertGreater(tri_count, 1000)

        mn = [math.inf, math.inf, math.inf]
        mx = [-math.inf, -math.inf, -math.inf]
        for i in range(tri_count):
            vals = struct.unpack_from("<12fH", data, 84 + 50 * i)
            for k in range(3):
                for a in range(3):
                    c = vals[3 + 3 * k + a]
                    self.assertTrue(math.isfinite(c))
                    mn[a] = min(mn[a], c)
                    mx[a] = max(mx[a], c)
        ext = [mx[a] - mn[a] for a in range(3)]
        # Gemini 336 datasheet outer dimensions: 30.7 x 90.0 x 25.0 mm (D x W x H).
        self.assertAlmostEqual(ext[0], 0.030, delta=0.002)
        self.assertAlmostEqual(ext[1], 0.0895, delta=0.002)
        self.assertAlmostEqual(ext[2], 0.025, delta=0.001)

    def test_gemini_336_xacro_matches_datasheet_and_orbbec_urdf_extrinsics(self) -> None:
        txt = (COMMON_DIR / "orbbec_gemini_336.urdf.xacro").read_text(encoding="utf-8")
        # Datasheet optical, mechanical, baseline, color, and IMU parameters.
        for token in (
            "depth_hfov_deg:=90.0",
            "cpu_depth_vfov_deg:=65.0",
            "color_hfov_deg:=86.0",
            "depth_min_m:=auto",
            "depth_clip_far_m:=20.0",
            "depth_width:=1280",
            "depth_height:=800",
            "color_width:=1920",
            "color_height:=1080",
            "mass_kg:=0.099",
            "imu_fps:=200",
            'size="0.0307 0.090 0.025"',
            'xyz="0 -0.050 0"',
            'xyz="0.001663 -0.014005 0.000005"',
            'xyz="-0.016948 0.000246 0.000065"',
            'xyz="-0.01587 -0.025 -0.0125"',
            "orbbec/gemini_336_housing.stl",
        ):
            self.assertIn(token, txt, f"missing expected spec token {token!r}")
        # Opt-in sensor defaults must all be false; no mesh collisions.
        for flag in ("enable_color:=false", "enable_depth:=false", "enable_infra1:=false", "enable_infra2:=false", "enable_imu:=false"):
            self.assertIn(flag, txt)
        for chunk in txt.split("<collision")[1:]:
            self.assertNotIn("<mesh", chunk.split("</collision>", 1)[0])

    def test_tb3_models_declare_swappable_orbbec_gemini_336(self) -> None:
        for stem in ("tb3_pi_omx", "tb3_pi_so101", "tb3_burger_omx"):
            with self.subTest(robot=stem):
                yaml_txt = (MODELS_DIR / stem / "model.yaml").read_text(encoding="utf-8")
                self.assertIn("orbbec_gemini_336", yaml_txt)
                self.assertIn("orbbec/gemini_336_housing.stl", yaml_txt)
                xacro_txt = (MODELS_DIR / stem / f"{stem}.urdf.xacro").read_text(encoding="utf-8")
                self.assertIn("orbbec_gemini_336.urdf.xacro", xacro_txt)
                self.assertIn('<xacro:arg name="wrist_camera_model" default="realsense_d435"/>', xacro_txt)

    def test_launch_normalizer_and_depth_processor_preset_override(self) -> None:
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model(""), "")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("d435"), "realsense_d435")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("realsense_d435"), "realsense_d435")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("gemini_336"), "orbbec_gemini_336")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("GEMINI336"), "orbbec_gemini_336")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("orbbec_gemini_336"), "orbbec_gemini_336")
        with self.assertRaises(RuntimeError):
            sensor_nodes.normalize_wrist_camera_model("unknown_cam")

        # Default model_loader depth-to-color extrinsic for orbbec_gemini_336.
        self.assertEqual(
            model_loader._parse_depth_t_color_from_depth_opt_m({}, "front_depth", "orbbec_gemini_336", "test"),
            [-0.014005, 0.000005, -0.001663],
        )
        # Table 4-6-1 resolution-dependent Minimum-Z Depth (Orbbec Gemini 330 Datasheet V1.4, disparity 128).
        expected_min_z = {
            ("1280", "800"): 0.26,
            ("640", "400"): 0.26,
            ("424", "266"): 0.26,
            ("1280", "720"): 0.26,
            ("848", "480"): 0.18,
            ("640", "360"): 0.14,
            ("480", "270"): 0.11,
            ("424", "240"): 0.10,
            ("640", "480"): 0.17,
            ("848", "100"): 0.18,
        }
        for (w, h), want_m in expected_min_z.items():
            with self.subTest(resolution=f"{w}x{h}"):
                self.assertAlmostEqual(
                    model_loader.resolve_d455_min_depth_m(0.10, w, h, "orbbec_gemini_336", "wrist_d435"),
                    want_m,
                    places=6,
                )
        # Verify xacro auto Min-Z expression matches sensor_registry.yaml for all 10 Table 4-6-1 resolutions.
        xacro_txt = (COMMON_DIR / "orbbec_gemini_336.urdf.xacro").read_text(encoding="utf-8")
        m_expr = __import__("re").search(r'name="_g336_auto_min_m"\s+value="\$\{([^}]+)\}"', xacro_txt)
        self.assertIsNotNone(m_expr, "missing _g336_auto_min_m property in orbbec_gemini_336.urdf.xacro")
        expr_src = m_expr.group(1)
        for (w, h), want_m in expected_min_z.items():
            got_xacro = eval(expr_src, {"__builtins__": {}}, {"_g336_res": f"{w}x{h}"})
            self.assertAlmostEqual(got_xacro, want_m, places=6, msg=f"xacro mismatch at {w}x{h}")
        self.assertAlmostEqual(eval(expr_src, {"__builtins__": {}}, {"_g336_res": "320x240"}), 0.10, places=6)
        # Unlisted resolution falls back to model floor; higher explicit floor is preserved.
        self.assertAlmostEqual(
            model_loader.resolve_d455_min_depth_m(0.10, "320", "240", "orbbec_gemini_336", "wrist_d435"),
            0.10,
            places=6,
        )
        self.assertAlmostEqual(
            model_loader.resolve_d455_min_depth_m(0.30, "848", "480", "orbbec_gemini_336", "wrist_d435"),
            0.30,
            places=6,
        )
        # D455 and D435 behavior stays unchanged.
        self.assertAlmostEqual(model_loader.resolve_d455_min_depth_m(0.32, "640", "480", "realsense_d455"), 0.32, places=6)
        self.assertAlmostEqual(model_loader.resolve_d455_min_depth_m(0.32, "848", "480", "realsense_d455"), 0.35, places=6)
        self.assertAlmostEqual(model_loader.resolve_d455_min_depth_m(0.195, "640", "480", "realsense_d435"), 0.195, places=6)

        # build_depth_and_camera_actions applies Gemini 336 preset to front_depth without mutating kinematics.
        kin = model_loader.load_robot_kinematics("tb3_pi_omx", str(MODELS_DIR))
        derived = {"d455_front": 42, "d455_back": 43}
        base_opts = {
            "wrist_camera_model": "orbbec_gemini_336",
            "f_color": True,
            "f_depth": True,
            "f_aligned": True,
            "f_pc": False,
            "f_infra": True,
            "f_imu": True,
            "b_color": False,
            "b_depth": False,
            "b_aligned": False,
            "b_pc": False,
            "b_infra": False,
            "b_imu": False,
            "d455_depth_w": "1280",
            "d455_depth_h": "800",
            "d455_subpixel_rms_px": 0.06,
            "d455_edge_dropout_prob": 0.0,
            "d455_edge_flying_pixel_prob": 0.0,
            "d455_edge_jump_m": 0.15,
            "d455_edge_noise_std_m": 0.0,
            "d455_glare_dropout_prob": 0.0,
            "d455_far_dropout_prob": 0.0,
            "is_rendered_depth": True,
            "any_robot_camera_stream": False,
        }
        actions = sensor_nodes.build_depth_and_camera_actions(kin, derived, base_opts, use_ros2=False, Node=_FakeNode)
        proc_nodes = [a for a in actions if a.kwargs.get("executable") == "d455_depth_processor_node"]
        self.assertEqual(len(proc_nodes), 1)
        params = proc_nodes[0].kwargs["parameters"][0]
        self.assertAlmostEqual(params["baseline_m"], 0.050, places=6)
        self.assertAlmostEqual(params["min_depth_m"], 0.26, places=6)
        self.assertAlmostEqual(params["max_depth_m"], 20.0, places=6)
        # Verify 848x480 resolves to 0.18 m and 640x480 resolves to 0.17 m in build_depth_and_camera_actions.
        for (dw, dh), want_min in ((("848", "480"), 0.18), (("640", "480"), 0.17), (("424", "240"), 0.10)):
            opts_res = dict(base_opts, d455_depth_w=dw, d455_depth_h=dh)
            act_res = sensor_nodes.build_depth_and_camera_actions(kin, derived, opts_res, use_ros2=False, Node=_FakeNode)
            p_res = [a for a in act_res if a.kwargs.get("executable") == "d455_depth_processor_node"][0].kwargs["parameters"][0]
            self.assertAlmostEqual(p_res["min_depth_m"], want_min, places=6)
        self.assertEqual(params["t_color_from_depth_opt_m"], [-0.014005, 0.000005, -0.001663])
        self.assertAlmostEqual(params["subpixel_rms_px"], 0.06, places=6)
        # IMU bridge must be wired when f_imu=True.
        bridge_nodes = [a for a in actions if a.kwargs.get("executable") == "parameter_bridge"]
        self.assertEqual(len(bridge_nodes), 1)
        self.assertIn("/wrist_d435/imu@sensor_msgs/msg/Imu[gz.msgs.IMU", bridge_nodes[0].kwargs["arguments"])
        # Original kinematics dict must remain untouched (still realsense_d435).
        self.assertEqual(kin["front_depth"]["model"], "realsense_d435")

    def test_cli_wrist_camera_flag_dry_run_and_fail_closed(self) -> None:
        env = dict(os.environ)
        env.pop("BUILDPOOL_SIM_SLOT", None)
        p_ok = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "tb3_pi_omx",
                "--world",
                "calibration_room.sdf",
                "--wrist-camera",
                "gemini_336",
                "--enable-depth",
                "--enable-cameras",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_ok.returncode, 0, p_ok.stderr)
        self.assertIn("wrist_camera_model:=orbbec_gemini_336", p_ok.stdout)

        p_bad = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "tb3_pi_omx",
                "--world",
                "calibration_room.sdf",
                "--wrist-camera",
                "not_a_real_camera",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_bad.returncode, 2)
        self.assertIn("unsupported --wrist-camera", p_bad.stderr)


if __name__ == "__main__":
    unittest.main()
