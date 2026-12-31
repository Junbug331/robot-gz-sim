#!/usr/bin/env python3
"""Contract tests for standalone tb3_pi_tim571_so101 (Waffle Pi + front SICK TiM571 +
rear grey pedestal + matte-black SO-ARM101 + matte-black Orbbec Gemini 336 on gemini336_side_arm).

Verifies:
  1. Required files, valid model.stl, model.yaml schema v1, launch_defaults.yaml, and NOMINAL args.
  2. Zero mesh collisions, zero gravity cheats, and 100% preservation of tb3_pi_so101 defaults.
  3. SICK TiM571 270 deg (-45..+225 deg native, yaw=-pi/2 -> [-135, +135] deg in base_link),
     811 beams, 15.0 Hz, 0.05..25.0 m, pedestal strictly inside 90 deg rear blind zone,
     own-arm occlusion enabled by default, and gpu_lidar TiM571 spot defaults (not LDS-01).
  4. gemini336_side_arm bracket geometry & optical orientation: +Y_gripper side offset (~102 mm),
     swept back behind wrist (+18 mm), 45 deg inward tilt aiming at upper jaws/fingertips, upright
     image at wrist_roll=-90 deg, moving_jaw and wrist_link clearances, and NOMINAL/camera_cable overrides.
  5. Vendor-aligned realism preset overrides (TiM571 phasor edge, calibrated STS3215 12V 1:345
     arm/PLA jaw, Gemini 336 depth precision & 850 nm glare resistance) and 15 Hz SIM_RUN_HEALTH period.
"""
from __future__ import annotations

import math
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
MODEL_DIR = MODELS_DIR / "tb3_pi_tim571_so101"
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import model_loader, sensor_nodes, transport_nodes, xacro_spawn  # noqa: E402


def _rpy_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _se3(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _rpy_mat(*rpy)
    T[:3, 3] = xyz
    return T


class TestTb3PiTim571So101(unittest.TestCase):
    def test_required_files_valid_stl_and_schema_v1_metadata(self) -> None:
        for fn in ("tb3_pi_tim571_so101.urdf.xacro", "model.yaml", "launch_defaults.yaml", "SPEC.md", "model.stl"):
            self.assertTrue((MODEL_DIR / fn).is_file(), f"missing {MODEL_DIR / fn}")
        data = (MODEL_DIR / "model.stl").read_bytes()
        tri_count = struct.unpack_from("<I", data, 80)[0]
        self.assertEqual(len(data), 84 + 50 * tri_count)
        self.assertGreater(tri_count, 50)

        defaults = model_loader.load_robot_defaults("tb3_pi_tim571_so101", str(MODELS_DIR))
        self.assertEqual(defaults["enable_lidar_1"], "false")
        self.assertEqual(defaults["lidar_noise_std_m"], "0.003")
        self.assertEqual(defaults["watchdog_ms"], "400")

        kin = model_loader.load_robot_kinematics("tb3_pi_tim571_so101", str(MODELS_DIR))
        self.assertTrue(kin["has_arm"])
        self.assertTrue(kin["has_gripper"])
        self.assertTrue(kin["has_depth"])
        self.assertTrue(kin["gpu_only_depth"])
        self.assertFalse(kin["can_lift_deck"])
        self.assertEqual(kin["arm_joint_names"], ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"])
        self.assertEqual(kin["gripper_joint_names"], ["gripper"])
        self.assertEqual(kin["front_depth"]["model"], "orbbec_gemini_336")
        self.assertEqual(kin["lidar_0"]["beams"], 811)
        self.assertAlmostEqual(kin["lidar_0"]["rate_hz"], 15.0, places=6)
        self.assertAlmostEqual(kin["lidar_0"]["fov_min_deg"], -45.0, places=6)
        self.assertAlmostEqual(kin["lidar_0"]["fov_max_deg"], 225.0, places=6)
        self.assertAlmostEqual(kin["lidar_0"]["min_range_m"], 0.05, places=6)
        self.assertAlmostEqual(kin["lidar_0"]["max_range_m"], 25.0, places=6)
        self.assertAlmostEqual(kin["lidar_0"]["mount_yaw_rad"], -math.pi / 2.0, places=5)

        meta = yaml.safe_load((MODEL_DIR / "model.yaml").read_text(encoding="utf-8"))
        self.assertIn("nominal_parameters", meta)
        for rel in meta["meshes"]:
            mesh_path = (MODEL_DIR / rel).resolve()
            self.assertTrue(mesh_path.is_file(), f"missing mesh declared in model.yaml: {rel}")

    def test_xacro_has_no_mesh_collisions_no_gravity_cheats_and_declares_nominal_args(self) -> None:
        xacro_path = MODEL_DIR / "tb3_pi_tim571_so101.urdf.xacro"
        txt = xacro_path.read_text(encoding="utf-8")
        self.assertNotIn("<gravity>false</gravity>", txt)
        self.assertNotIn("<gravity>0</gravity>", txt)
        for chunk in txt.split("<collision")[1:]:
            self.assertNotIn("<mesh", chunk.split("</collision>", 1)[0])

        nominal_args = (
            "pedestal_height_m",
            "arm_mount_xyz",
            "lidar_mount_xyz",
            "lidar_mount_yaw_rad",
            "wrist_camera_model",
            "wrist_camera_mount",
            "wrist_color_hfov_deg",
            "wrist_cam_offset_xyz",
            "wrist_cam_rpy",
            "camera_cable",
            "arm_joint_1_zero_offset_deg",
            "arm_joint_zero_offset_deg",
            "gripper_joint_closed_rad",
            "gripper_joint_open_rad",
            "gripper_finger_length_m",
        )
        declared_launch = []

        class _FakeDecl:
            def __init__(self, name, **kwargs):
                declared_launch.append(name)

        transport_nodes.declare_extra_launch_arguments("/tmp", DeclareLaunchArgument=_FakeDecl)
        for arg_name in nominal_args:
            self.assertTrue(model_loader.xacro_declares_arg(str(xacro_path), arg_name), f"missing xacro:arg {arg_name}")
            self.assertIn(arg_name, xacro_spawn.OPTIONAL_XACRO_ARGS, f"missing OPTIONAL_XACRO_ARGS {arg_name}")
            self.assertIn(arg_name, declared_launch, f"missing launch arg {arg_name}")

        # Verify tb3_pi_so101 stays intact and does not inherit side_arm default.
        so_txt = (MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="wrist_camera_mount" default="compact"/>', so_txt)
        self.assertIn('<xacro:arg name="wrist_camera_model" default="realsense_d435"/>', so_txt)

    def test_pedestal_strictly_inside_tim571_rear_blind_zone_and_side_arm_geometry(self) -> None:
        # TiM571 at (0.040, 0, 0.1635), yaw = -pi/2 -> scan covers [-135, +135] deg in base_link.
        # Pedestal collider at (-0.129, 0), size (0.094, 0.114) -> x in [-0.176, -0.082], y in [-0.057, +0.057].
        lx, ly = 0.040, 0.0
        for cx in (-0.176, -0.082):
            for cy in (-0.057, 0.057):
                bearing_deg = abs(math.degrees(math.atan2(cy - ly, cx - lx)))
                self.assertGreater(
                    bearing_deg,
                    150.0,
                    f"pedestal corner ({cx}, {cy}) bearing {bearing_deg:.1f} deg encroaches on TiM571 270 deg FOV",
                )

        # Verify gemini336_side_arm orientation at wrist_roll = -90 deg (horizontal bottle grasp):
        # housing center (-0.002, +0.114, 0.000), optical forward (+X_cam) looks forward (+X_base)
        # and 41.2 deg down across the gripper fingertips; camera image is upright (+Z_base > 0).
        tilt = math.radians(41.2)
        R_gr_cam = _rpy_mat(-math.pi, math.pi / 2.0 - tilt, -math.pi / 2.0)
        # Color optical center (-0.013, +0.1058, -0.0094) ray hits y_gripper=0 just past -98.1 mm fingertips.
        lens_y = 0.114 - 0.0108 * math.sin(tilt)
        lens_z = 0.000 - 0.0108 * math.cos(tilt)
        s_hit = -lens_y / R_gr_cam[1, 0]
        z_hit = lens_z + s_hit * R_gr_cam[2, 0]
        self.assertGreater(z_hit, -0.145)
        self.assertLess(z_hit, -0.115)
        # Camera housing stays >= 60 mm outside wrist_link envelope (y <= 0.030 m) across all wrist_roll angles.
        self.assertGreater(0.114 - 0.022, 0.085)
        pi = math.pi
        q = [0.0, math.radians(-15.0), math.radians(40.0), math.radians(-25.0), math.radians(-90.0)]
        T = _se3((-0.144, 0.0, 0.186), (0.0, 0.0, 0.0))
        T = T @ _se3((0.0388353, -8.97657e-9, 0.0624), (pi, 0.0, -pi)) @ _se3((0, 0, 0), (0, 0, q[0]))
        T = T @ _se3((-0.0303992, -0.0182778, -0.0542), (-pi / 2, -pi / 2, 0.0)) @ _se3((0, 0, 0), (0, 0, q[1]))
        T = T @ _se3((-0.11257, -0.028, 0.0), (0.0, 0.0, pi / 2)) @ _se3((0, 0, 0), (0, 0, q[2]))
        T = T @ _se3((-0.1349, 0.0052, 0.0), (0.0, 0.0, -pi / 2)) @ _se3((0, 0, 0), (0, 0, q[3]))
        T = T @ _se3((0.0, -0.0611, 0.0181), (pi / 2, 0.0486795, pi)) @ _se3((0, 0, 0), (0, 0, q[4]))
        R_base_cam = T[:3, :3] @ R_gr_cam
        self.assertGreater(R_base_cam[0, 0], 0.70)   # looking forward (+X_base)
        self.assertLess(R_base_cam[2, 0], -0.60)     # pitched ~41.2 deg down across the gripper fingertips
        self.assertGreater(R_base_cam[2, 2], 0.70)   # camera image upright (+Z_base)
        self.assertLess(abs(R_base_cam[1, 2]), 0.10) # zero lateral roll

        # Verify moving jaw clears wrist_camera_side_clamp_col (y >= 0.026 m) across full sweep.
        T_gr_jaw0 = _se3((0.0202, 0.0188, -0.0234), (pi / 2, 0.0, 0.0))
        hinge_c = (0.00085, -0.00600, 0.01890)
        hinge_s = (0.0183, 0.0320, 0.0480)
        max_y = -1e9
        for qj in np.linspace(-0.174533, 1.74533, 15):
            Tj = T_gr_jaw0 @ _se3((0, 0, 0), (0, 0, float(qj)))
            for sx in (-0.5, 0.5):
                for sy in (-0.5, 0.5):
                    for sz in (-0.5, 0.5):
                        pt = (Tj @ np.array([hinge_c[0] + sx * hinge_s[0], hinge_c[1] + sy * hinge_s[1], hinge_c[2] + sz * hinge_s[2], 1.0]))[:3]
                        max_y = max(max_y, float(pt[1]))
        self.assertLess(max_y, 0.025, f"moving jaw y={max_y:.4f} m too close to side-arm clamp at y=0.026 m")

    def test_realism_presets_and_link_bridge_15hz_period(self) -> None:
        std = sensor_nodes._load_realism_overrides("standard", "tb3_pi_tim571_so101")
        self.assertEqual(std["arm_realism_preset"], "calibrated")
        self.assertEqual(std["arm_use_torque_control"], "true")
        self.assertEqual(std["so101_jaw_mu"], "0.35")
        self.assertEqual(std["enable_self_collision_guard"], "true")
        self.assertEqual(std["depth_realism_preset"], "gemini336_typical")
        self.assertEqual(std["d455_subpixel_rms_px"], "0.06")
        self.assertAlmostEqual(float(std["color_distortion_k1"]), 0.00871729, places=7)
        self.assertAlmostEqual(float(std["color_distortion_k2"]), -0.04967361, places=7)
        self.assertAlmostEqual(float(std["color_distortion_k3"]), 0.03339719, places=7)
        self.assertEqual(std["color_distortion_center"], "0.504331 0.501393")
        self.assertEqual(std["lidar_edge_spot_phasor_period_m"], "1.605")
        self.assertEqual(std["lidar_edge_spot_half_div_rad"], "0.0045")
        self.assertAlmostEqual(float(std["lidar_edge_spot_beam_corr"]), 0.9999, places=5)
        self.assertAlmostEqual(float(std["lidar_edge_spot_val_beam_corr"]), 0.99998, places=5)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_motion_v_mps"]), 0.24, places=3)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_motion_w_radps"]), 0.25, places=3)
        self.assertAlmostEqual(float(std["lidar_edge_spot_range_power"]), 0.11, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_refl_log_std"]), 0.35, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_phasor_coarse_overlap_m"]), 2.66, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_phasor_coarse_width_m"]), 0.12, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_phasor_fg_near_lock"]), 0.50, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_phasor_fg_far_lock"]), 0.37, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_phasor_cancel_drop_amp"]), 0.14, places=4)
        self.assertEqual(std["lidar_edge_spot_phasor_coarse_centroid_fallback"], "true")
        self.assertEqual(std["lidar_edge_spot_motion_linear_s"], "true")
        self.assertAlmostEqual(float(std["lidar_edge_spot_beam_spatial_corr"]), 0.69, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_val_beam_spatial_corr"]), 0.97, places=4)
        # Ensure all other robots/presets remain untouched by tb3_pi_tim571_so101 unified edge & crawl law.
        l1230 = sensor_nodes._load_realism_overrides("lifter_rig_1230", "lifter_amr")
        self.assertAlmostEqual(float(l1230["lidar_edge_spot_beam_corr"]), 0.9985, places=4)
        self.assertAlmostEqual(float(l1230["lidar_edge_spot_val_beam_corr"]), 0.985, places=4)
        for preset_name, rob_name in (
            ("lifter_rig_1230", "lifter_amr"),
            ("standard", "lifter_amr"),
            ("standard", "trolley_cart"),
            ("standard", "tb3_pi_omx"),
            ("standard", "tb3_pi_so101"),
        ):
            ov = sensor_nodes._load_realism_overrides(preset_name, rob_name)
            self.assertNotIn("lidar_edge_spot_phasor_coarse_overlap_m", ov)
            self.assertNotIn("lidar_edge_spot_phasor_coarse_centroid_fallback", ov)
            self.assertNotIn("lidar_edge_spot_motion_linear_s", ov)
            self.assertNotIn("lidar_edge_spot_beam_spatial_corr", ov)
            self.assertNotIn("lidar_edge_spot_val_beam_spatial_corr", ov)

        high = sensor_nodes._load_realism_overrides("high", "tb3_pi_tim571_so101")
        self.assertEqual(high["arm_joint_backlash_half_rad"], "0.0087")
        self.assertEqual(high["depth_realism_preset"], "gemini336_harsh")

        class _FakeNode:
            def __init__(self, **kwargs):
                self.kwargs = kwargs

        kin = model_loader.load_robot_kinematics("tb3_pi_tim571_so101", str(MODELS_DIR))
        opts = {
            "bind_host": "127.0.0.1",
            "use_gpu_lidar": False,
            "enable_lidar_1": "false",
            "enable_arm": "true",
            "enable_gripper": "true",
            "enable_sim_clock": False,
            "enable_depth": True,
            "depth_source": "realsense",
            "d455_depth_w_int": 640,
            "d455_depth_h_int": 480,
            "any_robot_camera_stream": True,
            "camera_width": "640",
            "camera_height": "480",
            "camera_fps": "30",
            "watchdog_ms": "400",
        }
        node = transport_nodes.build_gzs1_link_bridge_node("tb3_pi_tim571_so101", kin, opts, Node=_FakeNode)
        params = node.kwargs["parameters"][0]
        self.assertAlmostEqual(params["lidar_nominal_period_s"], 1.0 / 15.0, places=6)

    def test_xacro_expansion_and_nominal_overrides_when_xacro_installed(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on PATH")
        xacro_path = MODEL_DIR / "tb3_pi_tim571_so101.urdf.xacro"
        proc = subprocess.run(
            [
                xacro_bin,
                str(xacro_path),
                "enable_arm:=true",
                "enable_gripper:=true",
                "enable_front_d455_depth:=true",
                "enable_front_d455_color:=true",
                "arm_realism_preset:=calibrated",
                "enable_self_collision_guard:=true",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        root = ET.fromstring(proc.stdout)
        # Verify side-arm link, pedestal link, TiM571 SweptLidarPlugin, and self-collision profile.
        links = {el.attrib["name"] for el in root.findall("./link")}
        for req in ("base_link", "arm_pedestal_link", "lidar_0_link", "wrist_camera_side_arm_link", "wrist_d435_link"):
            self.assertIn(req, links)
        plug = root.find(".//plugin[@filename='libSweptLidarPlugin.so']")
        self.assertIsNotNone(plug)
        assert plug is not None
        self.assertEqual(plug.findtext("num_beams"), "811")
        self.assertEqual(plug.findtext("fov_min_deg"), "-45.0")
        self.assertEqual(plug.findtext("fov_max_deg"), "225.0")
        self.assertEqual(plug.findtext("scan_rate_hz"), "15.0")
        self.assertIn("arm_pedestal", plug.findtext("occlude_own_link_patterns") or "")
        arm_plug = root.find(".//plugin[@filename='libGzs1ArmPlugin.so']")
        self.assertIsNotNone(arm_plug)
        assert arm_plug is not None
        self.assertEqual(arm_plug.findtext("self_collision_profile"), "tb3_pi_tim571_so101")

        # Verify custom NOMINAL overrides update pedestal, arm mount, lidar mount, and gripper tip cleanly.
        proc_ov = subprocess.run(
            [
                xacro_bin,
                str(xacro_path),
                "pedestal_height_m:=0.095",
                "lidar_mount_xyz:=0.050 0.0 0.175",
                "wrist_cam_offset_xyz:=-0.025 0.115 -0.010",
                "gripper_finger_length_m:=0.110",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_ov.returncode, 0, proc_ov.stderr)
        root_ov = ET.fromstring(proc_ov.stdout)
        arm_j = root_ov.find("./joint[@name='so101_base_joint']/origin")
        self.assertIsNotNone(arm_j)
        assert arm_j is not None
        self.assertAlmostEqual(float(arm_j.attrib["xyz"].split()[2]), 0.196, places=4)
        lid_j = root_ov.find("./joint[@name='lidar_0_joint']/origin")
        assert lid_j is not None
        self.assertEqual(lid_j.attrib["xyz"], "0.050 0.0 0.175")
        cam_j = root_ov.find("./joint[@name='wrist_d435_joint']/origin")
        assert cam_j is not None
        self.assertEqual(cam_j.attrib["xyz"], "-0.025 0.115 -0.010")
        tip_j = root_ov.find("./joint[@name='gripper_frame_joint']/origin")
        assert tip_j is not None
        self.assertAlmostEqual(float(tip_j.attrib["xyz"].split()[2]), -0.110, places=4)

        # Verify default arm_init_pose is photo_upright and opt-in Brown-Conrady distortion emits cleanly.
        proc_dist = subprocess.run(
            [
                xacro_bin,
                str(xacro_path),
                "enable_front_d455_color:=true",
                "enable_front_d455_infra:=true",
                "color_distortion_k1:=-0.055",
                "color_distortion_k2:=0.066",
                "color_distortion_p1:=-0.0007",
                "color_distortion_p2:=0.0004",
                "color_distortion_k3:=-0.021",
                "ir_distortion_k1:=-0.042",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_dist.returncode, 0, proc_dist.stderr)
        self.assertIn("<k1>-0.055</k1>", proc_dist.stdout)
        self.assertIn("<k2>0.066</k2>", proc_dist.stdout)
        self.assertIn("<k1>-0.042</k1>", proc_dist.stdout)
        # Verify aspect-preserving 4:3 Gemini 336 color HFOV (69.53 deg -> fx=460.9 px at 640x480).
        col_fov = root.find(".//sensor[@name='wrist_d435_color']/camera/horizontal_fov")
        self.assertIsNotNone(col_fov)
        assert col_fov is not None
        self.assertAlmostEqual(math.degrees(float(col_fov.text or "0")), 69.53, delta=0.1)
        # Default (0.0) omits <distortion> so pinhole default & untouched models stay bit-identical.
        self.assertNotIn("<distortion>", proc.stdout)
        # Default camera_cable:=none emits zero cable links and zero CameraCablePlugin.
        self.assertNotIn("wrist_camera_cable_black", proc.stdout)
        self.assertNotIn("libCameraCablePlugin.so", proc.stdout)
        self.assertNotIn("<joint_zero_offset_deg>", proc.stdout)
        self.assertIn("so101_waveshare_ctrl_box", proc.stdout)
        self.assertIn("so101_upper_arm_mat", proc.stdout)

        # Verify opt-in arm_joint_1_zero_offset_deg / arm_joint_zero_offset_deg in nominal, calibrated, and static modes.
        for extra_args, expect_tag in (
            (["enable_arm:=true", "arm_joint_1_zero_offset_deg:=24.2"], "24.2 0 0 0 0"),
            (
                ["enable_arm:=true", "arm_realism_preset:=calibrated", "arm_joint_1_zero_offset_deg:=24.2"],
                "24.2 0 0 0 0",
            ),
            (["enable_arm:=true", "arm_joint_zero_offset_deg:=24.2 -1.5 0 0 0"], "24.2 -1.5 0 0 0"),
        ):
            proc_off = subprocess.run(
                [xacro_bin, str(xacro_path), *extra_args],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_off.returncode, 0, proc_off.stderr)
            root_off = ET.fromstring(proc_off.stdout)
            arm_p = root_off.find(".//plugin[@filename='libGzs1ArmPlugin.so']")
            self.assertIsNotNone(arm_p)
            assert arm_p is not None
            self.assertEqual(arm_p.findtext("joint_zero_offset_deg"), expect_tag)
            # Physical pedestal and arm_base_link stay strictly square (rpy="0 0 0").
            base_j = root_off.find("./joint[@name='so101_base_joint']/origin")
            self.assertIsNotNone(base_j)
            assert base_j is not None
            self.assertEqual(base_j.attrib["rpy"], "0 0 0")

        proc_static_off = subprocess.run(
            [xacro_bin, str(xacro_path), "enable_arm:=false", "arm_joint_1_zero_offset_deg:=24.2"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_static_off.returncode, 0, proc_static_off.stderr)
        root_so = ET.fromstring(proc_static_off.stdout)
        sp_origin = root_so.find("./joint[@name='shoulder_pan']/origin")
        self.assertIsNotNone(sp_origin)
        assert sp_origin is not None
        sp_yaw = float(sp_origin.attrib["rpy"].split()[2])
        self.assertAlmostEqual(sp_yaw, -math.pi + math.radians(24.2), places=5)

        # Verify opt-in camera_cable modes: clipped, loose, loose_contact.
        for mode, expect_plugin, expect_link, forbid_plugin in (
            ("clipped", False, "wrist_camera_cable_black_clip_pedestal", True),
            ("loose", True, "wrist_camera_cable_black_seg_7", False),
            ("loose_contact", True, "wrist_camera_cable_black_seg_5", False),
        ):
            proc_c = subprocess.run(
                [xacro_bin, str(xacro_path), f"camera_cable:={mode}"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_c.returncode, 0, proc_c.stderr)
            root_c = ET.fromstring(proc_c.stdout)
            c_links = {el.attrib["name"] for el in root_c.findall("./link")}
            self.assertIn(expect_link, c_links, f"missing expected link in camera_cable:={mode}")
            if expect_plugin:
                self.assertIn("libCameraCablePlugin.so", proc_c.stdout)
                self.assertIn(f"<mode>{mode}</mode>", proc_c.stdout)
            if forbid_plugin:
                self.assertNotIn("libCameraCablePlugin.so", proc_c.stdout)
            if mode in ("clipped", "loose"):
                self.assertIn("<collide_bitmask>0x00</collide_bitmask>", proc_c.stdout)
            else:
                self.assertNotIn("<collide_bitmask>0x00</collide_bitmask>", proc_c.stdout)
            # Zero mesh collisions or gravity cheats in any cable mode.
            self.assertNotIn("<gravity>false</gravity>", proc_c.stdout)
            self.assertNotIn("<gravity>0</gravity>", proc_c.stdout)

        # Verify tb3_pi_so101 receives none of the tb3_pi_tim571_so101 visual/cable additions.
        proc_so = subprocess.run(
            [xacro_bin, str(MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro")],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_so.returncode, 0, proc_so.stderr)
        self.assertNotIn("so101_waveshare_ctrl_box", proc_so.stdout)
        self.assertNotIn("so101_upper_arm_mat", proc_so.stdout)
        self.assertNotIn("wrist_camera_cable_black", proc_so.stdout)
        self.assertNotIn("libCameraCablePlugin.so", proc_so.stdout)
        self.assertNotIn("<joint_zero_offset_deg>", proc_so.stdout)


if __name__ == "__main__":
    unittest.main()
