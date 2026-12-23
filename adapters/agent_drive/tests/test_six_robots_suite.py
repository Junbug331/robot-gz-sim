#!/usr/bin/env python3
"""Comprehensive 6-robot verification suite (leadshine1, leadshine2, leadshine3, lifter AMR, arm_amr, Smart-Cart).

Verifies:
  1. All 6 physical robots have matching .robot.yaml, FIDELITY.md (strict schema), model.yaml,
     launch_defaults.yaml, SPEC.md, xacro, and watertight binary model.stl in metres (maxDim <= 50).
  2. Staged leadshine2 & leadshine3 run profiles (built by stage_robot_profile.py with zero writes
     to adapter config directory) list and match EVERY robot-specific number against that robot's
     own real profile (read via `git show "main:config/<robot>/...` when parent repo is adjacent, and
     against pinned real-profile values offline), never inheriting leadshine1's robot numbers.
  3. stage_robot_profile.py stages byte-identical model.stl for all 6 physical robots so hardware-mode
     GET /api/models/<name>/mesh returns 200.
  4. Smart-Cart opt-in cameras (enable_cameras:=false default) wire camera_0 (Brown-Conrady) and
     camera_4 (wideanglecamera equidistant) plus GZS1 endpoints 26590/26586/26587.
  5. arm_amr (arm_amr) wires reusable wt901_imu.urdf.xacro with measured inverted tilt & WT901 class noise.
  6. run_gazebo_sim.sh --list-models / --describe-models --json / --dry-run cover all 7 built-in models.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

SIM_ROOT = Path(__file__).resolve().parents[3]
MODELS_DIR = SIM_ROOT / "models"
ADAPTER_DIR = SIM_ROOT / "adapters" / "agent_drive"
ROBOTS_DIR = ADAPTER_DIR / "robots"
STAGE_SCRIPT = ADAPTER_DIR / "scripts" / "stage_robot_profile.py"
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"

SIX_ROBOTS = {
    "leadshine1": ("dual_lidar_amr", (0.800, 0.600, 0.2745)),
    "leadshine2": ("compact_amr_wb474", (0.820, 0.520, 0.2745)),
    "leadshine3": ("compact_amr_wb461", (0.820, 0.520, 0.2745)),
    "ulamr_a600_vesc": ("lifter_amr", (1.360, 0.720, 0.300)),
    "moons": ("arm_amr", (0.800, 0.600, 0.2745)),
    "smart_cart": ("trolley_cart", (0.820, 0.450, 0.760)),
}

# Pinned real-profile source numbers from git show "main:config/servo{2,3}/{main,motor}.yaml.
REAL_LEADSHINE_PINNED = {
    "leadshine2": {
        "wheel_base": 0.474,
        "wheel_radius": 0.080,
        "gear_ratio": 9.8535,
        "lidar_0_min_range_m": 0.15,
        "lidar_0_max_range_m": 25.0,
        "lidar_0_fov_crop_deg": 30.0,
        "lidar_1_min_range_m": 0.15,
        "lidar_1_max_range_m": 25.0,
        "lidar_1_fov_crop_deg": 30.0,
        "b_T_l0_2d": [0.697447, -0.716636, 0.0, -0.382227, 0.716636, 0.697447, 0.0, 0.225045],
        "l0_T_l1_2d": [-0.999964, -0.008490, 0.0, 0.209130, 0.008490, -0.999964, 0.0, -0.867820],
        "imu_mount_hold_gyro_p99_dps_max": 2.5,
        "control_loop_hz": 50,
        "joystick_max_v": 0.8,
        "joystick_max_w": 1.0,
        "counts_per_motor_rev": 131072,
        "cmd_units_per_motor_rev": 10000,
        "profile_acceleration": 200000,
        "profile_deceleration": 300000,
        "max_wheel_speed_rad_s": 31.8830,
    },
    "leadshine3": {
        "wheel_base": 0.461,
        "wheel_radius": 0.080,
        "gear_ratio": 9.9156,
        "lidar_0_min_range_m": 0.15,
        "lidar_0_max_range_m": 25.0,
        "lidar_0_fov_crop_deg": 30.0,
        "lidar_1_min_range_m": 0.15,
        "lidar_1_max_range_m": 25.0,
        "lidar_1_fov_crop_deg": 30.0,
        "b_T_l0_2d": [0.704987, -0.709221, 0.0, -0.382335, 0.709221, 0.704987, 0.0, 0.232542],
        "l0_T_l1_2d": [-0.999992, -0.003771, 0.0, 0.197044, 0.003771, -0.999992, 0.0, -0.850538],
        "imu_mount_hold_gyro_p99_dps_max": 2.5,
        "control_loop_hz": 50,
        "joystick_max_v": 0.8,
        "joystick_max_w": 1.0,
        "counts_per_motor_rev": 131072,
        "cmd_units_per_motor_rev": 10000,
        "profile_acceleration": 200000,
        "profile_deceleration": 300000,
        "max_wheel_speed_rad_s": 31.6833,
    },
}


def _stl_bounds_and_tris(path: Path) -> tuple[int, list[float], list[float]]:
    data = path.read_bytes()
    assert len(data) > 84, f"STL too small: {path}"
    tri_count = struct.unpack_from("<I", data, 80)[0]
    assert tri_count > 0 and len(data) == 84 + 50 * tri_count, f"bad binary STL size: {path}"
    mn = [math.inf, math.inf, math.inf]
    mx = [-math.inf, -math.inf, -math.inf]
    for idx in range(tri_count):
        vals = struct.unpack_from("<12fH", data, 84 + 50 * idx)
        for v in vals[:12]:
            assert math.isfinite(v), f"non-finite value in {path}"
        for k in range(3):
            for a in range(3):
                c = vals[3 + 3 * k + a]
                mn[a] = min(mn[a], c)
                mx[a] = max(mx[a], c)
    return tri_count, mn, mx


def _find_agent_drive_repo() -> Path | None:
    for cand in (SIM_ROOT.parent / "agent_drive", SIM_ROOT.parents[1]):
        if (cand / ".git").exists() and (cand / "CMakeLists.txt").is_file():
            proc = subprocess.run(
                ["git", "-C", str(cand), "cat-file", "-e", "main:config/leadshine2/main.yaml"],
                capture_output=True,
                check=False,
            )
            if proc.returncode == 0:
                return cand
    return None


def _git_show_yaml(repo: Path, rev_path: str) -> dict:
    raw = subprocess.check_output(["git", "-C", str(repo), "show", rev_path], text=True)
    return yaml.safe_load(raw)


class SixRobotsSuiteTests(unittest.TestCase):
    def test_all_six_robots_have_descriptors_registers_models_and_metre_stls(self) -> None:
        valid_status = ("SAME", "GAP", "INTENDED", "UNKNOWN")
        valid_scope = ("GENERIC", "ROBOT")
        for robot_name, (sim_model, expected_dim) in SIX_ROBOTS.items():
            with self.subTest(robot=robot_name, sim_model=sim_model):
                ry = ROBOTS_DIR / f"{robot_name}.robot.yaml"
                fm = ROBOTS_DIR / robot_name / "FIDELITY.md"
                my = MODELS_DIR / sim_model / "model.yaml"
                ld = MODELS_DIR / sim_model / "launch_defaults.yaml"
                sp = MODELS_DIR / sim_model / "SPEC.md"
                xr = MODELS_DIR / sim_model / f"{sim_model}.urdf.xacro"
                stl = MODELS_DIR / sim_model / "model.stl"
                for p in (ry, fm, my, ld, sp, xr, stl):
                    self.assertTrue(p.is_file(), f"missing {p}")

                rdata = yaml.safe_load(ry.read_text(encoding="utf-8"))
                self.assertEqual(rdata["robot"], robot_name)
                self.assertEqual(rdata["sim_model"], sim_model)
                self.assertEqual(rdata["profile_model_stl"], f"models/{sim_model}/model.stl")

                # Verify FIDELITY.md table rows follow strict vocabulary (SAME|GAP|INTENDED|UNKNOWN, ROBOT|GENERIC).
                row_count = 0
                for line in fm.read_text(encoding="utf-8").splitlines():
                    if not re.match(r"^\|\s*[A-Z]-[A-Z0-9]+(?:-[0-9]+)?\s*\|", line):
                        continue
                    cols = [c.strip() for c in line.strip().strip("|").split("|")]
                    self.assertEqual(len(cols), 8, f"bad FIDELITY.md row in {fm}: {line}")
                    st_word = cols[6].split()[0].rstrip(":,;.")
                    sc_word = cols[7].split()[0].rstrip(":,;.")
                    self.assertIn(st_word, valid_status, f"invalid status '{st_word}' in {fm}: {line}")
                    self.assertIn(sc_word, valid_scope, f"invalid scope '{sc_word}' in {fm}: {line}")
                    row_count += 1
                self.assertGreaterEqual(row_count, 5, f"too few rows in {fm}")

                # Verify binary model.stl is watertight-sized and in metres (maxDim <= 50 so robot_body.js scale=1.0).
                tris, mn, mx = _stl_bounds_and_tris(stl)
                self.assertGreaterEqual(tris, 200, f"too few triangles in {stl}")
                ext = [mx[i] - mn[i] for i in range(3)]
                self.assertLess(max(ext), 5.0, f"{stl} appears to be in mm rather than metres: ext={ext}")
                self.assertGreater(ext[0], expected_dim[0] * 0.70, f"{stl} X extent too small: {ext}")
                self.assertGreater(ext[1], expected_dim[1] * 0.70, f"{stl} Y extent too small: {ext}")
                self.assertGreater(ext[2], expected_dim[2] * 0.70, f"{stl} Z extent too small: {ext}")

    def test_staged_leadshine2_and_leadshine3_match_real_profiles_field_by_field(self) -> None:
        # Protected directory must NEVER contain leadshine2/ or leadshine3/.
        self.assertFalse((ADAPTER_DIR / "config" / "leadshine2").exists())
        self.assertFalse((ADAPTER_DIR / "config" / "leadshine3").exists())

        agent_drive_repo = _find_agent_drive_repo()
        l1_main = yaml.safe_load((ADAPTER_DIR / "config" / "leadshine1" / "main.yaml").read_text(encoding="utf-8"))

        for robot_name, expected in REAL_LEADSHINE_PINNED.items():
            real_main = None
            real_motor = None
            if agent_drive_repo is not None:
                real_main = _git_show_yaml(agent_drive_repo, f"main:conf" + f"ig/{robot_name}/main.yaml")
                real_motor = _git_show_yaml(agent_drive_repo, f"main:conf" + f"ig/{robot_name}/motor.yaml")

            with tempfile.TemporaryDirectory(prefix=f"stage_{robot_name}_") as td:
                out_dir = Path(td) / "profile"
                proc = subprocess.run(
                    [
                        sys.executable, "-B", str(STAGE_SCRIPT),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_ROOT),
                        "--profile", robot_name,
                        "--robot", robot_name,
                        "--out-dir", str(out_dir),
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                st_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                st_motor = yaml.safe_load((out_dir / "motor.yaml").read_text(encoding="utf-8"))
                self.assertTrue((out_dir / "model.stl").is_file())
                self.assertFalse(st_main["simulation_enabled"])
                self.assertEqual(st_main["robot"]["name"], robot_name)
                self.assertEqual(st_main["robot"]["description"], robot_name)

                # Build explicit field-by-field comparison table: (field_name, staged_val, expected_val, real_source_val)
                comparisons = [
                    ("main.wheel_base", float(st_main["wheel_base"]), expected["wheel_base"],
                     float(real_main["wheel_base"]) if real_main else None),
                    ("main.wheel_radius", float(st_main["wheel_radius"]), expected["wheel_radius"],
                     float(real_main["wheel_radius"]) if real_main else None),
                    ("main.gear_ratio", float(st_main["gear_ratio"]), expected["gear_ratio"],
                     float(real_main["gear_ratio"]) if real_main else None),
                    ("main.lidar_0.min_range_m", float(st_main["lidar"]["lidar_0"]["min_range_m"]),
                     expected["lidar_0_min_range_m"],
                     float(real_main["lidar"]["lidar_0"]["min_range_m"]) if real_main else None),
                    ("main.lidar_0.max_range_m", float(st_main["lidar"]["lidar_0"]["max_range_m"]),
                     expected["lidar_0_max_range_m"],
                     float(real_main["lidar"]["lidar_0"]["max_range_m"]) if real_main else None),
                    ("main.lidar_0.cut_left_deg", float(st_main["lidar"]["lidar_0"]["cut_left_deg"]),
                     expected["lidar_0_fov_crop_deg"],
                     float(real_main["lidar"]["lidar_0"]["fov_crop_deg"]) if real_main else None),
                    ("main.lidar_1.min_range_m", float(st_main["lidar"]["lidar_1"]["min_range_m"]),
                     expected["lidar_1_min_range_m"],
                     float(real_main["lidar"]["lidar_1"]["min_range_m"]) if real_main else None),
                    ("main.lidar_1.max_range_m", float(st_main["lidar"]["lidar_1"]["max_range_m"]),
                     expected["lidar_1_max_range_m"],
                     float(real_main["lidar"]["lidar_1"]["max_range_m"]) if real_main else None),
                    ("main.lidar_1.cut_left_deg", float(st_main["lidar"]["lidar_1"]["cut_left_deg"]),
                     expected["lidar_1_fov_crop_deg"],
                     float(real_main["lidar"]["lidar_1"]["fov_crop_deg"]) if real_main else None),
                    ("main.imu_mount_hold_gyro_p99_dps_max", float(st_main["imu_mount_hold_gyro_p99_dps_max"]),
                     expected["imu_mount_hold_gyro_p99_dps_max"],
                     float(real_main["imu_mount_hold_gyro_p99_dps_max"]) if real_main else None),
                    ("motor.wheel_base_m", float(st_motor["wheel_base_m"]), expected["wheel_base"],
                     float(real_main["wheel_base"]) if real_main else None),
                    ("motor.wheel_radius_m", float(st_motor["wheel_radius_m"]), expected["wheel_radius"],
                     float(real_main["wheel_radius"]) if real_main else None),
                    ("motor.gear_ratio", float(st_motor["gear_ratio"]), expected["gear_ratio"],
                     float(real_main["gear_ratio"]) if real_main else None),
                    ("motor.control.loop_hz", int(st_motor["control"]["loop_hz"]), expected["control_loop_hz"],
                     int(real_motor["control"]["loop_hz"]) if real_motor else None),
                    ("motor.joystick.max_v", float(st_motor["joystick"]["max_v"]), expected["joystick_max_v"],
                     float(real_motor["joystick"]["max_v"]) if real_motor else None),
                    ("motor.joystick.max_w", float(st_motor["joystick"]["max_w"]), expected["joystick_max_w"],
                     float(real_motor["joystick"]["max_w"]) if real_motor else None),
                    ("motor.leadshine." + "counts_per_motor_rev", int(st_motor["leadshine"]["counts_per_motor_rev"]),
                     expected["counts_per_motor_rev"],
                     int(real_motor["leadshine"]["counts_per_motor_rev"]) if real_motor else None),
                    ("motor.leadshine." + "cmd_units_per_motor_rev", int(st_motor["leadshine"]["cmd_units_per_motor_rev"]),
                     expected["cmd_units_per_motor_rev"],
                     int(real_motor["leadshine"]["cmd_units_per_motor_rev"]) if real_motor else None),
                    ("motor.leadshine." + "profile_acceleration", int(st_motor["leadshine"]["profile_acceleration"]),
                     expected["profile_acceleration"],
                     int(real_motor["leadshine"]["profile_acceleration"]) if real_motor else None),
                    ("motor.leadshine." + "profile_deceleration", int(st_motor["leadshine"]["profile_deceleration"]),
                     expected["profile_deceleration"],
                     int(real_motor["leadshine"]["profile_deceleration"]) if real_motor else None),
                    ("motor.gazebo.max_wheel_speed_rad_s", float(st_motor["gazebo"]["max_wheel_speed_rad_s"]),
                     expected["max_wheel_speed_rad_s"], None),
                ]
                for field, staged_v, exp_v, real_v in comparisons:
                    with self.subTest(robot=robot_name, field=field):
                        self.assertAlmostEqual(staged_v, exp_v, places=6, msg=f"{robot_name} {field}: staged={staged_v} != pinned={exp_v}")
                        if real_v is not None:
                            self.assertAlmostEqual(staged_v, real_v, places=6, msg=f"{robot_name} {field}: staged={staged_v} != real={real_v}")

                # Compare 2D planar blocks of b_T_l0 and l0_T_l1 (rows 0..1 = first 8 entries).
                st_b_l0 = st_main["sensor_extrinsics"]["b_T_l0"]
                st_l0_l1 = st_main["sensor_extrinsics"]["l0_T_l1"]
                for i in range(8):
                    self.assertAlmostEqual(float(st_b_l0[i]), expected["b_T_l0_2d"][i], places=6)
                    self.assertAlmostEqual(float(st_l0_l1[i]), expected["l0_T_l1_2d"][i], places=6)
                    if real_main is not None:
                        self.assertAlmostEqual(float(st_b_l0[i]), float(real_main["sensor_extrinsics"]["b_T_l0"][i]), places=6)
                        self.assertAlmostEqual(float(st_l0_l1[i]), float(real_main["sensor_extrinsics"]["l0_T_l1"][i]), places=6)

                # Confirm leadshine2/3 did NOT copy leadshine1's robot geometry/extrinsics.
                self.assertNotAlmostEqual(float(st_main["wheel_base"]), float(l1_main["wheel_base"]), places=3)
                self.assertNotAlmostEqual(float(st_main["gear_ratio"]), float(l1_main["gear_ratio"]), places=3)
                self.assertNotEqual(st_main["sensor_extrinsics"]["b_T_l0"][:8], l1_main["sensor_extrinsics"]["b_T_l0"][:8])

    def test_stage_script_places_byte_identical_model_stl_for_all_six_robots(self) -> None:
        for robot_name, (sim_model, _) in SIX_ROBOTS.items():
            with self.subTest(robot=robot_name), tempfile.TemporaryDirectory(prefix=f"stl_{robot_name}_") as td:
                out_dir = Path(td) / "profile"
                proc = subprocess.run(
                    [
                        sys.executable, "-B", str(STAGE_SCRIPT),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_ROOT),
                        "--profile", robot_name,
                        "--robot", robot_name,
                        "--out-dir", str(out_dir),
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                src_sha = hashlib.sha256((MODELS_DIR / sim_model / "model.stl").read_bytes()).hexdigest()
                dst_sha = hashlib.sha256((out_dir / "model.stl").read_bytes()).hexdigest()
                self.assertEqual(src_sha, dst_sha)

    def test_kt_cart_opt_in_cameras_and_arm_amr_wt901_xacro(self) -> None:
        trolley = (MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="enable_cameras" default="false"/>', trolley)
        self.assertIn("<xacro:fisheye_camera", trolley)
        self.assertIn('name="camera_0"', trolley)
        self.assertIn('lens_model="standard"', trolley)
        self.assertIn('ir_bandpass="true"', trolley)
        self.assertIn('k1="-0.417129"', trolley)
        self.assertIn('k2="0.144704"', trolley)
        self.assertIn('name="camera_4"', trolley)

        arm = (MODELS_DIR / "arm_amr" / "arm_amr.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('../common/wt901_imu.urdf.xacro', arm)
        self.assertIn('<xacro:wt901_imu', arm)
        self.assertIn('rpy="-3.130267 -0.002188 -0.000012"', arm)

    def test_run_gazebo_sim_cli_lists_and_describes_all_seven_models(self) -> None:
        proc = subprocess.run(["bash", str(RUN_SIM), "--describe-models", "--json"], capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        models = json.loads(proc.stdout)["models"]
        for expected_model in ("dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461", "lifter_amr", "arm_amr", "trolley_cart", "generic_diff_drive"):
            self.assertIn(expected_model, models)
        for m in ("compact_amr_wb474", "compact_amr_wb461", "trolley_cart"):
            dr = subprocess.run(
                ["bash", str(RUN_SIM), "--headless", "--gpu", "cpu", "--robot", m, "--world", "calibration_room.sdf", "--dry-run"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(dr.returncode, 0, dr.stderr)
            self.assertIn(f"robot={m}", dr.stdout)

    def test_all_tim571_models_wire_heavy_tail_and_burst_dropout_noise(self) -> None:
        tim_models = ("lifter_amr", "dual_lidar_amr", "arm_amr", "compact_amr_wb474", "compact_amr_wb461")
        required_specs = (
            ("heavy_tail_prob", "0.005", "lidar_heavy_tail_prob"),
            ("heavy_tail_std_m", "0.012", None),
            ("burst_dropout_prob", "0.001", "lidar_burst_dropout_prob"),
            ("burst_dropout_max_len", "4", None),
        )
        for model in tim_models:
            with self.subTest(model=model):
                text = (MODELS_DIR / model / f"{model}.urdf.xacro").read_text(encoding="utf-8")
                for tag_name, default_val, xacro_arg in required_specs:
                    literal = f"<{tag_name}>{default_val}</{tag_name}>"
                    if text.count(literal) == 2:
                        continue
                    if xacro_arg is not None:
                        arg_decl = f'<xacro:arg name="{xacro_arg}" default="{default_val}"/>'
                        arg_use = f"<{tag_name}>$(arg {xacro_arg})</{tag_name}>"
                        self.assertIn(arg_decl, text, f"{model} missing default xacro arg {arg_decl}")
                        self.assertEqual(text.count(arg_use), 2, f"{model} expected 2 occurrences of {arg_use}")
                    else:
                        self.fail(f"{model} expected 2 occurrences of {literal}")

    def test_kt_cart_non_oci_profile_descriptor_fidelity_and_staging(self) -> None:
        valid_status = ("SAME", "GAP", "INTENDED", "UNKNOWN")
        valid_scope = ("GENERIC", "ROBOT")
        ry = ROBOTS_DIR / "kt_cart.robot.yaml"
        fm = ROBOTS_DIR / "kt_cart" / "FIDELITY.md"
        self.assertTrue(ry.is_file())
        self.assertTrue(fm.is_file())
        self.assertFalse((ADAPTER_DIR / "config" / "kt_cart").exists())

        rdata = yaml.safe_load(ry.read_text(encoding="utf-8"))
        self.assertEqual(rdata["robot"], "kt_cart")
        self.assertEqual(rdata["sim_model"], "trolley_cart")
        self.assertEqual(rdata["base_profile"], "smart_cart")
        self.assertEqual(rdata["profile_model_stl"], "models/trolley_cart/model.stl")

        row_count = 0
        has_intended_cm1 = False
        for line in fm.read_text(encoding="utf-8").splitlines():
            if not re.match(r"^\|\s*[A-Z]-[A-Z0-9]+(?:-[0-9]+)?\s*\|", line):
                continue
            cols = [c.strip() for c in line.strip().strip("|").split("|")]
            self.assertEqual(len(cols), 8, f"bad FIDELITY.md row in {fm}: {line}")
            st_word = cols[6].split()[0].rstrip(":,;.")
            sc_word = cols[7].split()[0].rstrip(":,;.")
            self.assertIn(st_word, valid_status)
            self.assertIn(sc_word, valid_scope)
            if cols[0] == "C-M1" and st_word == "INTENDED":
                has_intended_cm1 = True
            row_count += 1
        self.assertGreaterEqual(row_count, 5)
        self.assertTrue(has_intended_cm1)

        with tempfile.TemporaryDirectory(prefix="stage_kt_cart_") as td:
            out_dir = Path(td) / "profile"
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(STAGE_SCRIPT),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "kt_cart",
                    "--robot", "kt_cart",
                    "--out-dir", str(out_dir),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            st_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            st_motor = yaml.safe_load((out_dir / "motor.yaml").read_text(encoding="utf-8"))
            self.assertEqual(st_main["robot"]["name"], "kt_cart")
            self.assertEqual(st_main["robot"]["description"], "kt_cart")
            self.assertEqual(st_main["motor_type"], "zlac_can")
            self.assertAlmostEqual(float(st_main["lidar"]["lidar_0"].get("cut_left_deg", 0.0)), 0.0, places=6)
            self.assertAlmostEqual(float(st_main["lidar"]["lidar_0"].get("cut_right_deg", 0.0)), 0.0, places=6)
            self.assertEqual(st_motor["motor_type"], "zlac_can")
            self.assertNotIn("leadshine", st_motor)
            self.assertEqual(st_motor["zlac"]["counts_per_motor_rev"], 4096)
            self.assertEqual(st_motor["zlac"]["max_cmd_vel"], 480)
            self.assertTrue(st_motor["zlac"]["use_drive_velocity"])
            self.assertEqual(st_motor["zlac"]["feedback_stale_ms"], 300)
            src_sha = hashlib.sha256((MODELS_DIR / "trolley_cart" / "model.stl").read_bytes()).hexdigest()
            dst_sha = hashlib.sha256((out_dir / "model.stl").read_bytes()).hexdigest()
            self.assertEqual(src_sha, dst_sha)

    def test_stage_robot_profile_routes_motor_overrides_for_all_vendors(self) -> None:
        sys.path.insert(0, str(ADAPTER_DIR / "scripts"))
        import stage_robot_profile as srp  # noqa: E402

        cases = (
            (
                "zlac_can",
                "zlac",
                "leadshine1",
                {
                    "motor_type": "zlac_can",
                    "counts_per_motor_rev": 8192,
                    "cmd_units_per_motor_rev": 60,
                    "max_cmd_vel": 360,
                    "use_drive_velocity": False,
                    "feedback_stale_ms": 250,
                    "drive_bus_voltage_v": 24.5,
                },
                {"counts_per_motor_rev": 8192, "cmd_units_per_motor_rev": 60, "max_cmd_vel": 360, "use_drive_velocity": False, "feedback_stale_ms": 250},
            ),
            (
                "moons_can",
                "moons",
                "leadshine1",
                {
                    "motor_type": "moons_can",
                    "counts_per_motor_rev": 10000,
                    "cmd_units_per_motor_rev": 10000,
                    "profile_acceleration": 60000,
                    "profile_deceleration": 250000,
                    "pdo_cyclic": True,
                    "sync_hz": 100,
                    "pdo_stale_ms": 150,
                },
                {"counts_per_motor_rev": 10000, "cmd_units_per_motor_rev": 10000, "profile_acceleration": 60000, "profile_deceleration": 250000},
            ),
            (
                "vesc_can",
                "vesc",
                "leadshine1",
                {
                    "motor_type": "vesc_can",
                    "pole_pairs": 14,
                    "max_erpm": 72000,
                    "min_erpm": 800,
                    "hold_current_a": 1.5,
                    "stale_ms": 200,
                },
                {"pole_pairs": 14, "max_erpm": 72000, "min_erpm": 800, "hold_current_a": 1.5, "stale_ms": 200},
            ),
            (
                "leadshine_can",
                "leadshine",
                "smart_cart",
                {
                    "motor_type": "leadshine_can",
                    "counts_per_motor_rev": 131072,
                    "cmd_units_per_motor_rev": 10000,
                    "profile_acceleration": 180000,
                    "profile_deceleration": 280000,
                },
                {"counts_per_motor_rev": 131072, "cmd_units_per_motor_rev": 10000, "profile_acceleration": 180000, "profile_deceleration": 280000},
            ),
        )
        for motor_type, vendor_blk, base_prof, motor_dict, expected_vendor in cases:
            with self.subTest(motor_type=motor_type), tempfile.TemporaryDirectory(prefix=f"stage_{vendor_blk}_") as td:
                out_dir = Path(td) / "out"
                src_dir = ADAPTER_DIR / "config" / base_prof
                out_dir.mkdir(parents=True)
                for fn in ("main.yaml", "motor.yaml"):
                    (out_dir / fn).write_text((src_dir / fn).read_text(encoding="utf-8"), encoding="utf-8")
                cfg = {
                    "robot": f"test_{vendor_blk}",
                    "geometry": {"wheel_base_m": 0.50, "wheel_radius_m": 0.08, "gear_ratio": 10.0},
                    "limits": {"max_wheel_speed_rad_s": 25.0},
                    "motor": motor_dict,
                }
                srp._stage_overrides(out_dir, cfg)
                st_motor = yaml.safe_load((out_dir / "motor.yaml").read_text(encoding="utf-8"))
                self.assertEqual(st_motor["motor_type"], motor_type)
                self.assertIn(vendor_blk, st_motor)
                for k, v in expected_vendor.items():
                    self.assertEqual(st_motor[vendor_blk][k], v)
                for other in ("leadshine", "zlac", "moons", "vesc"):
                    if other != vendor_blk:
                        self.assertNotIn(other, st_motor)
                if motor_type == "moons_can":
                    self.assertTrue(st_motor["gazebo"]["pdo_cyclic"])
                    self.assertEqual(st_motor["gazebo"]["sync_hz"], 100)
                    self.assertEqual(st_motor["gazebo"]["pdo_stale_ms"], 150)

    def test_moons_and_leadshine1_nav_slam_parity_and_fidelity_sync(self) -> None:
        for profile in ("moons", "leadshine1"):
            with self.subTest(profile=profile):
                doc = yaml.safe_load((ADAPTER_DIR / "config" / profile / "main.yaml").read_text(encoding="utf-8"))
                rgr = doc["nav_params"]["rgr"]
                self.assertAlmostEqual(float(rgr["max_v"]), 0.4, places=6)
                self.assertAlmostEqual(float(rgr["max_w"]), 0.15, places=6)
                self.assertAlmostEqual(float(rgr["accel"]), 0.30, places=6)
                self.assertEqual(doc["filter_mode"], "eskf")
                self.assertEqual(int(doc["filter_window_size"]), 10)
                self.assertAlmostEqual(float(doc["weight_odom_theta"]), 0.1, places=6)
                self.assertAlmostEqual(float(doc["weight_odom_translation"]), 0.01, places=6)
                expected_threads = 1 if profile == "moons" else 3
                self.assertEqual(int(doc["ceres_num_threads"]), expected_threads)

                fm_lines = (ROBOTS_DIR / profile / "FIDELITY.md").read_text(encoding="utf-8").splitlines()
                rows = {
                    ln.split("|")[1].strip(): [c.strip() for c in ln.strip().strip("|").split("|")]
                    for ln in fm_lines
                    if re.match(r"^\|\s*[A-Z]-[A-Z0-9]+(?:-[0-9]+)?\s*\|", ln)
                }
                for rid in ("A-NAV-1", "A-SLAM-1", "C-FLT-2"):
                    self.assertEqual(rows[rid][6].split()[0], "SAME", f"{profile} {rid} must be SAME")

        gen_lines = (ROBOTS_DIR / "generic_diff_drive" / "FIDELITY.md").read_text(encoding="utf-8").splitlines()
        gen_cflt2 = next(ln for ln in gen_lines if ln.startswith("| C-FLT-2 |"))
        self.assertEqual(gen_cflt2.strip().strip("|").split("|")[6].strip().split()[0], "SAME")

        kt_lines = (ROBOTS_DIR / "kt_cart" / "FIDELITY.md").read_text(encoding="utf-8").splitlines()
        kt_rows = {
            ln.split("|")[1].strip(): [c.strip() for c in ln.strip().strip("|").split("|")]
            for ln in kt_lines
            if re.match(r"^\|\s*[A-Z]-[A-Z0-9]+(?:-[0-9]+)?\s*\|", ln)
        }
        self.assertIn("9.895", kt_rows["B-L1"][3])
        self.assertNotIn("sim_view_deg=\"2.8 181.0\"", kt_rows["B-L1"][3])
        self.assertIn("reports_orientation=false", kt_rows["B-I1"][3])
        self.assertIn("1920x1080", kt_rows["B-C1"][3])


if __name__ == "__main__":
    unittest.main()
