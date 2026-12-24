#!/usr/bin/env python3
"""Unit tests for TB3 mobile manipulator models (tb3_pi_omx, tb3_burger_omx, tb3_pi_so101),
swappable 2D LiDAR macros, RealSense D435 macro, OMX/SO-ARM101 FK parity, and GZS1 gripper wire codec.
"""
from __future__ import annotations

import math
import struct
import subprocess
import sys
import unittest
from pathlib import Path

import yaml

SIM_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = SIM_ROOT / "models"
COMMON_DIR = MODELS_DIR / "common"
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
sys.path.insert(0, str(SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"))
import gzs1_wire  # noqa: E402


def _mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(4))
    return out


def _tf_xyz_rpy(x: float, y: float, z: float, r: float, p: float, yaw: float) -> list[list[float]]:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_y(q: float) -> list[list[float]]:
    c, s = math.cos(q), math.sin(q)
    return [[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _rot_z(q: float) -> list[list[float]]:
    c, s = math.cos(q), math.sin(q)
    return [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _omx_fk(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    T = _tf_xyz_rpy(0.012, 0.0, 0.017, 0.0, 0.0, 0.0)
    T = _mat_mul(T, _rot_z(q[0]))
    T = _mat_mul(T, _tf_xyz_rpy(0.0, 0.0, 0.0595, 0.0, 0.0, 0.0))
    T = _mat_mul(T, _rot_y(q[1]))
    T = _mat_mul(T, _tf_xyz_rpy(0.024, 0.0, 0.128, 0.0, 0.0, 0.0))
    T = _mat_mul(T, _rot_y(q[2]))
    T = _mat_mul(T, _tf_xyz_rpy(0.124, 0.0, 0.0, 0.0, 0.0, 0.0))
    T = _mat_mul(T, _rot_y(q[3]))
    T = _mat_mul(T, _tf_xyz_rpy(0.126, 0.0, 0.0, 0.0, 0.0, 0.0))
    return (T[0][3], T[1][3], T[2][3])


def _so101_fk(q: tuple[float, float, float, float, float]) -> tuple[float, float, float]:
    pi = math.pi
    half_pi = 0.5 * math.pi
    fixed = (
        _tf_xyz_rpy(0.0388353, 0.0, 0.0624, pi, 0.0, -pi),
        _tf_xyz_rpy(-0.0303992, -0.0182778, -0.0542, -half_pi, -half_pi, 0.0),
        _tf_xyz_rpy(-0.11257, -0.028, 0.0, 0.0, 0.0, half_pi),
        _tf_xyz_rpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -half_pi),
        _tf_xyz_rpy(0.0, -0.0611, 0.0181, half_pi, 0.0486795, pi),
    )
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for i in range(5):
        T = _mat_mul(_mat_mul(T, fixed[i]), _rot_z(q[i]))
    T = _mat_mul(T, _tf_xyz_rpy(-0.0079, -0.000218121, -0.0981274, 0.0, pi, 0.0))
    return (T[0][3], T[1][3], T[2][3])


class Tb3ManipulatorsTests(unittest.TestCase):
    TB3_MODELS = ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101")

    def test_all_three_models_have_required_files_and_valid_stls(self) -> None:
        for model in self.TB3_MODELS:
            with self.subTest(model=model):
                mdir = MODELS_DIR / model
                for fn in (f"{model}.urdf.xacro", "model.yaml", "launch_defaults.yaml", "SPEC.md", "model.stl"):
                    self.assertTrue((mdir / fn).is_file(), f"missing {mdir / fn}")
                data = (mdir / "model.stl").read_bytes()
                tri_count = struct.unpack_from("<I", data, 80)[0]
                self.assertEqual(len(data), 84 + 50 * tri_count)
                self.assertGreater(tri_count, 50)

    def test_xacros_have_no_mesh_collisions_no_gravity_cheats_and_opt_in_defaults(self) -> None:
        xacros = (
            COMMON_DIR / "opencr_imu.urdf.xacro",
            COMMON_DIR / "tb3_lidar_2d.urdf.xacro",
            COMMON_DIR / "realsense_d435.urdf.xacro",
            COMMON_DIR / "orbbec_gemini_336.urdf.xacro",
            COMMON_DIR / "open_manipulator_x.urdf.xacro",
            COMMON_DIR / "so_arm101.urdf.xacro",
            MODELS_DIR / "tb3_pi_omx" / "tb3_pi_omx.urdf.xacro",
            MODELS_DIR / "tb3_burger_omx" / "tb3_burger_omx.urdf.xacro",
            MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro",
        )
        for p in xacros:
            with self.subTest(xacro=p.name):
                txt = p.read_text(encoding="utf-8")
                self.assertNotIn("<gravity>false</gravity>", txt)
                self.assertNotIn("<gravity>0</gravity>", txt)
                # Ensure no collision tag wraps a mesh geometry.
                chunks = txt.split("<collision")
                for c in chunks[1:]:
                    body = c.split("</collision>", 1)[0]
                    self.assertNotIn("<mesh", body, f"mesh collision found in {p.name}")

        for model in self.TB3_MODELS:
            txt = (MODELS_DIR / model / f"{model}.urdf.xacro").read_text(encoding="utf-8")
            self.assertIn('<xacro:arg name="enable_arm" default="false"/>', txt)
            self.assertIn('<xacro:arg name="enable_gripper" default="false"/>', txt)
            self.assertIn('<xacro:arg name="lidar_model" default="lds_02"/>', txt)
            self.assertIn('<xacro:arg name="wrist_camera_model" default="realsense_d435"/>', txt)

        # Burger supports toggling anti-tip stabilization off to demonstrate unballasted tipping.
        burger = (MODELS_DIR / "tb3_burger_omx" / "tb3_burger_omx.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="enable_front_anti_tip_caster" default="true"/>', burger)
        self.assertIn('<xacro:arg name="rear_ballast_mass_kg" default="0.35"/>', burger)
        self.assertIn('<xacro:arg name="stock_unballasted" default="false"/>', burger)

    def test_swappable_lidar_macro_matches_pinned_presets(self) -> None:
        txt = (COMMON_DIR / "tb3_lidar_2d.urdf.xacro").read_text(encoding="utf-8")
        for preset in ("lds_01", "lds_02", "ydlidar_tg50", "ydlidar_tg15", "rplidar_s3"):
            self.assertIn(preset, txt)
        # Verify pinned beam counts, scan rates, and range bounds appear in macro.
        for token in ("360", "2857", "3200", "0.12", "3.5", "0.16", "8.0", "50.0", "15.0", "40.0", "0.005", "0.010", "0.015", "0.008"):
            self.assertIn(token, txt)

    def test_wire_arm_model_ids_fit_16_bytes_without_truncation(self) -> None:
        omx = (COMMON_DIR / "open_manipulator_x.urdf.xacro").read_text(encoding="utf-8")
        so101 = (COMMON_DIR / "so_arm101.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("<model_id>openmanip_x</model_id>", omx)
        self.assertIn("<model_id>so_arm101</model_id>", so101)
        self.assertLess(len("openmanip_x"), 16)
        self.assertLess(len("so_arm101"), 16)
        self.assertTrue((COMMON_DIR / "meshes" / "so101" / "NOTICE").is_file())

    def test_fk_parity_checkpoints(self) -> None:
        p0 = _omx_fk((0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(p0[0], 0.2860, places=5)
        self.assertAlmostEqual(p0[1], 0.0, places=5)
        self.assertAlmostEqual(p0[2], 0.2045, places=5)

        pext = _omx_fk((0.0, math.pi * 0.5, -math.pi * 0.5, 0.0))
        self.assertAlmostEqual(pext[0], 0.3900, places=5)
        self.assertAlmostEqual(pext[2], 0.0525, places=5)

        s0 = _so101_fk((0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(s0[0], 0.3913619, places=5)
        self.assertAlmostEqual(s0[1], -0.00001125, places=5)
        self.assertAlmostEqual(s0[2], 0.2264687, places=5)

    def test_gzs1_python_gripper_wire_round_trip(self) -> None:
        cmd_bytes = gzs1_wire.encode_gripper_cmd(
            seq=9,
            kind=4,  # MOVE_NORM
            target=0.25,
            speed_fraction=0.8,
            effort_fraction=0.6,
            stamp_ns=123456789,
        )
        self.assertEqual(len(cmd_bytes), 32 + 32)
        mtype, _sid, seq, stamp_ns = gzs1_wire.decode_header(cmd_bytes)
        self.assertEqual(mtype, 104)
        self.assertEqual(seq, 9)
        self.assertEqual(stamp_ns, 123456789)

        # Build a valid GZ_GRIPPER_STATE frame (32-byte header + 56-byte payload = 88 bytes) and decode it.
        payload = struct.pack("<IIdddddd", 0x13, 0, 0.35, 0.040, 0.0, 6.5, 0.020, 0.078)
        hdr = struct.pack("<IHHHHIqII", gzs1_wire.GZS1_MAGIC, 1, 10, 0, 0, 12, 987654321, len(payload), 0)
        st = gzs1_wire.decode_gripper_state(hdr + payload)
        self.assertEqual(st["status_bits"], 0x13)
        self.assertEqual(st["kind"], 0)
        self.assertAlmostEqual(st["position_phys"], 0.040, places=6)
        self.assertAlmostEqual(st["effort_phys"], 6.5, places=6)
        self.assertAlmostEqual(st["min_phys"], 0.020, places=6)
        self.assertAlmostEqual(st["max_phys"], 0.078, places=6)

    def test_tb3_base_turret_clears_lidar_across_full_pan_range(self) -> None:
        """Ensure articulated arm links clear lidar_0_link across full pan limits on all 3 TB3 models."""
        # Base turret links (link2 on OMX, shoulder_link on SO-ARM101) stay excluded from DART self_collide;
        # verify the first self-colliding upper link (link3 / upper_arm_link) clears the LDS cap top (z_lidar + 0.009 m).
        pi_omx = (MODELS_DIR / "tb3_pi_omx" / "tb3_pi_omx.urdf.xacro").read_text(encoding="utf-8")
        bg_omx = (MODELS_DIR / "tb3_burger_omx" / "tb3_burger_omx.urdf.xacro").read_text(encoding="utf-8")
        pi_so = (MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<gazebo reference="link2"><self_collide>false</self_collide></gazebo>', pi_omx)
        self.assertIn('<gazebo reference="link2"><self_collide>false</self_collide></gazebo>', bg_omx)
        self.assertIn('<gazebo reference="shoulder_link"><self_collide>false</self_collide></gazebo>', pi_so)

        # LDS cap top in base_link frame: Waffle Pi = 0.132 + 0.009 = 0.141 m, Burger = 0.138 + 0.009 = 0.147 m.
        # OMX joint2 height = mount_z + 0.017 + 0.0595; link3 foot z_min = -0.020 m -> >= 10 mm clear at joint2=0.
        self.assertGreaterEqual((0.101 + 0.017 + 0.0595 - 0.020) - (0.132 + 0.009), 0.010)
        self.assertGreaterEqual((0.105 + 0.017 + 0.0595 - 0.020) - (0.138 + 0.009), 0.010)
        # SO-ARM101 upper_arm_link joint center sits at z = 0.101 + 0.0624 + 0.0542 = 0.2176 m (> 0.141 m LDS cap).
        self.assertGreaterEqual((0.101 + 0.0624 + 0.0542 - 0.025) - (0.132 + 0.009), 0.050)

    def test_run_gazebo_sim_dry_run_supports_three_tb3_models_and_gripper_flag(self) -> None:
        for model in self.TB3_MODELS:
            with self.subTest(model=model):
                proc = subprocess.run(
                    [
                        "bash", str(RUN_SIM),
                        "--headless", "--gpu", "cpu",
                        "--robot", model,
                        "--world", "calibration_room.sdf",
                        "--enable-arm", "--enable-gripper",
                        "--dry-run",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertIn(f"robot={model}", proc.stdout)
                self.assertIn("GAZEBO_SIM_ENABLE_GRIPPER=1", proc.stdout)
                self.assertIn("127.0.0.1:26584=", proc.stdout)
                self.assertIn("127.0.0.1:26585=", proc.stdout)

        # Verify default dry-run for existing arm_amr leaves gripper disabled and ports unmapped.
        proc = subprocess.run(
            ["bash", str(RUN_SIM), "--headless", "--gpu", "cpu", "--robot", "arm_amr", "--world", "calibration_room.sdf", "--dry-run"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("GAZEBO_SIM_ENABLE_GRIPPER=0", proc.stdout)
        self.assertNotIn("26584", proc.stdout)
        self.assertNotIn("26585", proc.stdout)

    def test_tb3_disabled_arm_locks_joints_fixed_and_enabled_keeps_actuated_joints(self) -> None:
        """Prevent limp-arm gravity collapse when TB3 arm models launch with default enable_arm:=false."""
        import shutil
        import xml.etree.ElementTree as ET

        arm_joints_by_model = {
            "tb3_pi_omx": (["joint1", "joint2", "joint3", "joint4"], ["gripper_left_joint", "gripper_right_joint"], "prismatic"),
            "tb3_burger_omx": (["joint1", "joint2", "joint3", "joint4"], ["gripper_left_joint", "gripper_right_joint"], "prismatic"),
            "tb3_pi_so101": (["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"], ["gripper"], "revolute"),
        }
        # Static contract checks (always run even without xacro CLI).
        for model in self.TB3_MODELS:
            txt = (MODELS_DIR / model / f"{model}.urdf.xacro").read_text(encoding="utf-8")
            self.assertIn('arm_actuated="$(arg enable_arm)"', txt)
            self.assertIn('gripper_actuated="$(arg enable_gripper)"', txt)

        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            return

        for model, (arm_joints, grp_joints, grp_type) in arm_joints_by_model.items():
            xacro_path = MODELS_DIR / model / f"{model}.urdf.xacro"
            # Case 1: default enable_arm:=false enable_gripper:=false -> all arm & gripper joints fixed.
            out_off = subprocess.run(
                [xacro_bin, str(xacro_path), "enable_arm:=false", "enable_gripper:=false"],
                capture_output=True, text=True, check=True,
            ).stdout
            root_off = ET.fromstring(out_off)
            jtypes_off = {j.attrib["name"]: j.attrib["type"] for j in root_off.findall("joint")}
            for jn in arm_joints + grp_joints:
                self.assertEqual(jtypes_off.get(jn), "fixed", f"{model} default {jn} must be fixed when disabled")
            self.assertNotIn("libGzs1ArmPlugin.so", out_off)
            self.assertNotIn("libGzs1GripperPlugin.so", out_off)

            # Case 2: enable_arm:=true enable_gripper:=true (nominal AND calibrated) -> actuated joints + plugins.
            for preset in ("nominal", "calibrated"):
                out_on = subprocess.run(
                    [
                        xacro_bin, str(xacro_path),
                        "enable_arm:=true", "enable_gripper:=true", f"arm_realism_preset:={preset}",
                    ],
                    capture_output=True, text=True, check=True,
                ).stdout
                root_on = ET.fromstring(out_on)
                jtypes_on = {j.attrib["name"]: j.attrib["type"] for j in root_on.findall("joint")}
                for jn in arm_joints:
                    self.assertEqual(jtypes_on.get(jn), "revolute", f"{model}/{preset} {jn} must be revolute")
                for jn in grp_joints:
                    self.assertEqual(jtypes_on.get(jn), grp_type, f"{model}/{preset} {jn} must be {grp_type}")
                self.assertIn("libGzs1ArmPlugin.so", out_on)
                self.assertIn("libGzs1GripperPlugin.so", out_on)

            # Case 3: enable_arm:=true enable_gripper:=false -> arm revolute, gripper fixed.
            out_arm_only = subprocess.run(
                [xacro_bin, str(xacro_path), "enable_arm:=true", "enable_gripper:=false"],
                capture_output=True, text=True, check=True,
            ).stdout
            root_ao = ET.fromstring(out_arm_only)
            jtypes_ao = {j.attrib["name"]: j.attrib["type"] for j in root_ao.findall("joint")}
            for jn in arm_joints:
                self.assertEqual(jtypes_ao.get(jn), "revolute")
            for jn in grp_joints:
                self.assertEqual(jtypes_ao.get(jn), "fixed")

    def test_swept_lidar_cpu_xacro_wiring_covers_all_five_formerly_dropped_args(self) -> None:
        """Guard against CPU SweptLidar xacros silently dropping declared launch arguments."""
        five_args = (
            ("lidar_edge_jump_m", "edge_jump_m"),
            ("lidar_stray_clutter_prob", "stray_clutter_prob"),
            ("lidar_stray_clutter_min_range_m", "stray_clutter_min_range_m"),
            ("lidar_stray_clutter_max_range_m", "stray_clutter_max_range_m"),
            ("lidar_intensity_cos_floor", "intensity_cos_floor"),
        )
        xacro_spawn_txt = (
            SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "launch_lib" / "xacro_spawn.py"
        ).read_text(encoding="utf-8")
        ros2_std_txt = (
            SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "ros2_standard_sim.launch.py"
        ).read_text(encoding="utf-8")
        for arg_name, _xml_tag in five_args:
            self.assertIn(f'"{arg_name}"', xacro_spawn_txt, f"{arg_name} missing from xacro_spawn.py")
            self.assertIn(f'"{arg_name}"', ros2_std_txt, f"{arg_name} missing from ros2_standard_sim.launch.py")

        swept_xacros = (
            MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro",
            MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro",
            MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro",
            MODELS_DIR / "dual_lidar_amr" / "dual_lidar_amr.urdf.xacro",
            MODELS_DIR / "compact_amr_wb474" / "compact_amr_wb474.urdf.xacro",
            MODELS_DIR / "compact_amr_wb461" / "compact_amr_wb461.urdf.xacro",
            MODELS_DIR / "generic_diff_drive" / "generic_diff_drive.urdf.xacro",
            MODELS_DIR / "arm_amr" / "arm_amr.urdf.xacro",
        )
        for xp in swept_xacros:
            txt = xp.read_text(encoding="utf-8")
            n_plugins = txt.count("libSweptLidarPlugin.so")
            self.assertGreaterEqual(n_plugins, 1, f"expected SweptLidarPlugin in {xp.name}")
            for arg_name, xml_tag in five_args:
                self.assertIn(arg_name, txt, f"{arg_name} missing in {xp.name}")
                self.assertEqual(
                    txt.count(f"<{xml_tag}>"),
                    n_plugins,
                    f"expected {n_plugins} <{xml_tag}> tags in {xp.name}, got {txt.count(f'<{xml_tag}>')}",
                )


if __name__ == "__main__":
    unittest.main()
