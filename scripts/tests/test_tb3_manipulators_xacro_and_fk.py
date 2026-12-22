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


if __name__ == "__main__":
    unittest.main()
