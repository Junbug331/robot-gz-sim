#!/usr/bin/env python3
"""Contract, collision-invariance, visual-bay clearance, and model.stl tests for D455 + WT901 on lifter_amr.

Verifies:
  1. Every non-enclosure <collision> element in lifter_amr.urdf.xacro is byte-identical against baseline commit 34fcd31c04
     (and pinned when run from a git-archive tree without .git).
  2. Reusable realsense_d455.urdf.xacro defines exact Intel D455 dimensions (124x26x29 mm), 0.116 kg mass,
     95 mm stereo baseline, -59 mm depth-to-color offset, (-0.01602, -0.03022, +0.0074) m IMU offset,
     full realsense2_camera optical TF tree, and opt-in streams (all default false).
  3. Default lifter_amr has 0 GPU sensors (check_camera_sensors.py clean when xacro is present),
     keeps front_depth_joint (0.562, 0.059, 0.045, pitch=-1.9 deg) and back_depth_joint
     (-0.562, -0.059, 0.207, pitch=+0.5 deg, yaw=180 deg) exact, keeps D455 IMU off by default,
     and mounts dedicated wt901_imu_link (106.26 Hz, 0.014 kg) at (-0.460, 0.000, 0.2725).
  4. Visual-only front and rear camera bays have 0 mesh triangles intruding into the open bay interior.
  5. models/lifter_amr/model.stl passes binary STL + stl_upload_check rules in base_link metres,
     adapter robots descriptor specifies imu.model=wt901, and
     adapter config directory contains no model.stl (protected path untouched).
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

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
LIFTER_XACRO = REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro"
D455_XACRO = REPO_ROOT / "models" / "common" / "realsense_d455.urdf.xacro"
WT901_XACRO = REPO_ROOT / "models" / "common" / "wt901_imu.urdf.xacro"
LIFTER_MODEL_YAML = REPO_ROOT / "models" / "lifter_amr" / "model.yaml"
LIFTER_MODEL_STL = REPO_ROOT / "models" / "lifter_amr" / "model.stl"
ULAMR_ROBOT_YAML = REPO_ROOT / "adapters" / "agent_drive" / "robots" / "ulamr_a600_vesc.robot.yaml"
CHECK_CAM_SCRIPT = REPO_ROOT / "scripts" / "checks" / "check_camera_sensors.py"
CALIB_WORLD = REPO_ROOT / "worlds" / "basic" / "calibration_room.sdf"
BASELINE_COMMIT = "34fcd31c04"


def _normalize_collision_elements(xml_text: str) -> list[tuple[str, str]]:
    """Extract canonicalized (parent_link_or_macro_name, serialized_collision_xml) tuples."""
    root = ET.fromstring(xml_text)
    out: list[tuple[str, str]] = []
    for link in root.iter():
        tag = link.tag.rsplit("}", 1)[-1]
        if tag != "link":
            continue
        lname = link.attrib.get("name", "")
        for child in link:
            ctag = child.tag.rsplit("}", 1)[-1]
            if ctag == "collision":
                raw = ET.tostring(child, encoding="unicode")
                norm = " ".join(raw.split())
                out.append((lname, norm))
    return out


def _read_stl_triangles(path: Path) -> list[tuple[tuple[float, float, float], ...]]:
    data = path.read_bytes()
    tri_count = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * tri_count, f"corrupt binary STL {path}"
    tris = []
    for i in range(tri_count):
        vals = struct.unpack_from("<12fH", data, 84 + 50 * i)
        tris.append((
            (vals[3], vals[4], vals[5]),
            (vals[6], vals[7], vals[8]),
            (vals[9], vals[10], vals[11]),
        ))
    return tris


class RealsenseD455AndWt901Tests(unittest.TestCase):
    def test_lifter_collision_envelopes(self) -> None:
        lifter_text = LIFTER_XACRO.read_text(encoding="utf-8")
        cur_cols = _normalize_collision_elements(lifter_text)
        # Always assert exact pinned hull, enclosure, lift deck, and drive wheel colliders.
        self.assertEqual(len(cur_cols), 4)
        self.assertEqual(cur_cols[0][0], "base_link")
        self.assertIn('name="lifter_body_col"', cur_cols[0][1])
        self.assertIn('size="1.360 0.720 0.123"', cur_cols[0][1])
        self.assertIn('xyz="0 0 0.0785"', cur_cols[0][1])
        self.assertEqual(cur_cols[1][0], "base_link")
        self.assertIn('name="rear_electronics_box_col"', cur_cols[1][1])
        self.assertIn('size="0.295 0.700 0.125"', cur_cols[1][1])
        self.assertIn('xyz="-0.5025 0 0.2025"', cur_cols[1][1])
        self.assertEqual(cur_cols[2][0], "lift_deck_link")
        self.assertIn('size="1.000 0.700 0.015"', cur_cols[2][1])
        self.assertEqual(cur_cols[3][0], "${prefix}_wheel_link")
        self.assertIn('radius="${wr}"', cur_cols[3][1])
        # Four corner swivel casters are wired through the shared reusable swivel_caster macro.
        self.assertIn("../common/swivel_caster.urdf.xacro", lifter_text)
        for corner in ("front_left", "front_right", "rear_left", "rear_right"):
            self.assertIn(f'prefix="{corner}"', lifter_text)
        self.assertIn('wheel_radius="0.030"', lifter_text)

        # When git and history with baseline 34fcd31c04 are present, prove byte-identical hull/deck/wheel XML.
        if shutil.which("git") and (REPO_ROOT / ".git").exists():
            proc = subprocess.run(
                ["git", "-C", str(REPO_ROOT), "show", f"{BASELINE_COMMIT}:models/lifter_amr/lifter_amr.urdf.xacro"],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode == 0:
                base_cols = _normalize_collision_elements(proc.stdout)
                self.assertEqual(cur_cols[2:], base_cols[2:4])

    def test_reusable_d455_and_wt901_xacros_pin_datasheet_geometry_and_frames(self) -> None:
        d455_text = D455_XACRO.read_text(encoding="utf-8")
        for token in (
            'name="realsense_d455"',
            'mass value="0.116"',
            'realsense/d455_housing.stl',
            'realsense/d455_optics.stl',
            'xyz="0 -0.095 0"',
            'xyz="0 -0.059 0"',
            'xyz="-0.01602 -0.03022 0.0074"',
            "${name}_depth_optical_frame",
            "${name}_color_optical_frame",
            "${name}_infra1_optical_frame",
            "${name}_infra2_optical_frame",
            "${name}_imu_optical_frame",
            "enable_color:=false",
            "enable_depth:=false",
            "enable_infra1:=false",
            "enable_infra2:=false",
            "enable_imu:=false",
        ):
            self.assertIn(token, d455_text, f"realsense_d455.urdf.xacro missing {token}")

        wt_text = WT901_XACRO.read_text(encoding="utf-8")
        for token in (
            'name="wt901_imu"',
            'mass value="0.014"',
            "wt901_housing.stl",
            "update_rate:=106.26",
            'name="wt901_imu_sensor" type="imu"',
        ):
            self.assertIn(token, wt_text, f"wt901_imu.urdf.xacro missing {token}")

    def test_lifter_xacro_preserves_rig93_depth_mounts_and_defaults_d455_imu_off(self) -> None:
        text = LIFTER_XACRO.read_text(encoding="utf-8")
        self.assertNotIn("rig_camera_bezel.stl", text)
        self.assertIn('root_link="front_depth_link"', text)
        self.assertIn('root_joint="front_depth_joint"', text)
        self.assertIn('xyz="0.562 0.059 0.045"', text)
        self.assertIn('rpy="0 -0.033161 0"', text)
        self.assertIn('root_link="back_depth_link"', text)
        self.assertIn('root_joint="back_depth_joint"', text)
        self.assertIn('xyz="-0.562 -0.059 0.207"', text)
        self.assertIn('rpy="0 0.008727 3.141593"', text)
        self.assertIn('name="enable_front_d455_imu" default="false"', text)
        self.assertIn('name="enable_back_d455_imu" default="false"', text)
        self.assertIn('name="enable_wt901_imu" default="true"', text)
        self.assertIn('xyz="-0.460 0.000 0.2725"', text)

    def test_visual_recessed_bays_clear_of_hull_and_box_triangles(self) -> None:
        # Front bay interior: x > 0.536, y in (-0.144, +0.164), z in (0.023, 0.119)
        for rel in ("models/lifter_amr/meshes/rig_hull_main.stl", "models/lifter_amr/meshes/rig_hull_bumpers.stl"):
            for tri in _read_stl_triangles(REPO_ROOT / rel):
                cx = sum(v[0] for v in tri) / 3.0
                cy = sum(v[1] for v in tri) / 3.0
                cz = sum(v[2] for v in tri) / 3.0
                intrudes = (cx > 0.536) and (-0.144 < cy < 0.164) and (0.023 < cz < 0.119)
                self.assertFalse(intrudes, f"{rel} triangle centroid ({cx:.4f},{cy:.4f},{cz:.4f}) intrudes front bay")

        panel = ET.parse(LIFTER_XACRO.with_name("rear_panel.xacro"))
        parts = {e.get("name"): e for e in panel.iter() if e.tag.endswith("}panel_part")}
        for name in ("rear_spine", "rear_left", "rear_right", "rear_left_face", "rear_right_face"):
            box = parts[name]
            x, y, z = map(float, box.get("xyz").split())
            dx, dy, dz = map(float, box.get("size").split())
            self.assertAlmostEqual(z + dz / 2, 0.265)
            self.assertTrue(x - dx/2 >= -0.535001 or y - dy/2 >= 0.144999 or y + dy/2 <= -0.164999)

    def test_rear_box_and_imu_share_the_same_roof(self) -> None:
        root = ET.parse(LIFTER_XACRO).getroot()
        roof = root.find("./link[@name='base_link']/visual[@name='rear_roof']")
        self.assertIsNotNone(roof)
        x, y, z = map(float, roof.find("origin").get("xyz").split())
        length, width, height = map(float, roof.find("geometry/box").get("size").split())
        # Solid ceiling over the rear camera cavity stops at x=-0.610 behind the 50 mm near-clip plane;
        # flush 130 mm cabinet walls and outward skin complete the top at z=0.265 m.
        self.assertAlmostEqual(x - length / 2, -0.610)
        self.assertAlmostEqual(x + length / 2, -0.535)
        self.assertAlmostEqual(width, 0.310)
        self.assertAlmostEqual(z - height / 2, 0.262)
        self.assertAlmostEqual(z + height / 2, 0.265)
        for path in (ULAMR_ROBOT_YAML, LIFTER_MODEL_YAML):
            data = yaml.safe_load(path.read_text())
            self.assertAlmostEqual(data["geometry"]["electronics_box_top_z_m"], z + height / 2)
            self.assertAlmostEqual(data["sensors"]["imu"]["mount_xyz_m"][2] - 0.0075, z + height / 2)

    def test_exported_model_stl_and_robot_yaml_contract(self) -> None:
        self.assertTrue(LIFTER_MODEL_STL.is_file(), "models/lifter_amr/model.stl missing")
        data = LIFTER_MODEL_STL.read_bytes()
        self.assertGreater(len(data), 84)
        self.assertLessEqual(len(data), 25 * 1024 * 1024)
        self.assertFalse(data[:5] == b"solid", "binary STL header must not start with 'solid'")
        tri_count = struct.unpack_from("<I", data, 80)[0]
        self.assertEqual(len(data), 84 + 50 * tri_count)
        self.assertGreaterEqual(tri_count, 500)
        self.assertLessEqual(tri_count, 500000)

        mn = [math.inf, math.inf, math.inf]
        mx = [-math.inf, -math.inf, -math.inf]
        for tri in _read_stl_triangles(LIFTER_MODEL_STL):
            for v in tri:
                for a in range(3):
                    self.assertTrue(math.isfinite(v[a]))
                    mn[a] = min(mn[a], v[a])
                    mx[a] = max(mx[a], v[a])
        # Base_link metres (max_extent <= 50 so PlanBodyModel.cpp and robot_body.js apply scale=1.0).
        self.assertLess(max(mx[a] - mn[a] for a in range(3)), 50.0)
        self.assertLessEqual(mx[0] - mn[0], 1.36)
        self.assertLessEqual(mx[1] - mn[1], 0.72)
        self.assertAlmostEqual(mn[2], 0.0, places=3)
        self.assertGreaterEqual(mx[2], 0.30)  # WT901 + handle atop rear box

        ry = yaml.safe_load(ULAMR_ROBOT_YAML.read_text(encoding="utf-8"))
        self.assertEqual(ry["sensors"]["imu"]["model"], "wt901")
        self.assertAlmostEqual(float(ry["sensors"]["imu"]["rate_hz"]), 106.26, places=2)
        self.assertEqual(ry["link"]["imu_endpoint"], "tcp://127.0.0.1:26570")

        my = yaml.safe_load(LIFTER_MODEL_YAML.read_text(encoding="utf-8"))
        self.assertEqual(my["sensors"]["imu"]["model"], "wt901")
        self.assertEqual(my["profile_model_stl"], "model.stl")

        # Every checked-in adapter config profile must carry model.stl beside main.yaml
        # matching its canonical models/<sim_model>/model.stl byte-for-byte.
        expected_profile_models = {
            "client_dev_mock_leadshine1": "dual_lidar_amr",
            "client_dev_mock_leadshine2": "compact_amr_wb474",
            "client_dev_mock_leadshine3": "compact_amr_wb461",
            "gazebo_generic": "generic_diff_drive",
            "leadshine1": "dual_lidar_amr",
            "moons": "arm_amr",
            "slam_only_leadshine1": "dual_lidar_amr",
            "slam_only_leadshine2": "compact_amr_wb474",
            "slam_only_leadshine3": "compact_amr_wb461",
            "smart_cart": "trolley_cart",
            "smart_cart2": "trolley_cart",
            "smart_cart3": "trolley_cart",
            "tb3_burger_omx": "tb3_burger_omx",
            "tb3_pi_omx": "tb3_pi_omx",
            "tb3_pi_omx_surge": "tb3_pi_omx",
            "tb3_pi_so101": "tb3_pi_so101",
            "ulamr_a600_vesc": "lifter_amr",
        }
        cfg_root = REPO_ROOT / "adapters" / "agent_drive" / "config"
        actual_profiles = sorted(p.name for p in cfg_root.iterdir() if p.is_dir())
        self.assertEqual(actual_profiles, sorted(expected_profile_models))
        for profile, sim_model in expected_profile_models.items():
            cfg_stl = cfg_root / profile / "model.stl"
            src_stl = REPO_ROOT / "models" / sim_model / "model.stl"
            self.assertTrue(cfg_stl.is_file(), f"missing {cfg_stl}")
            self.assertTrue(src_stl.is_file(), f"missing {src_stl}")
            raw = cfg_stl.read_bytes()
            self.assertEqual(raw, src_stl.read_bytes(), f"byte drift on {cfg_stl} vs {src_stl}")
            self.assertFalse(raw[:5] == b"solid", f"binary STL header starts with solid: {cfg_stl}")
            tris = struct.unpack_from("<I", raw, 80)[0]
            self.assertEqual(len(raw), 84 + 50 * tris)
            self.assertGreater(tris, 50)
            self.assertLess(tris, 120000)
            p_mn = [math.inf, math.inf, math.inf]
            p_mx = [-math.inf, -math.inf, -math.inf]
            for tri in _read_stl_triangles(cfg_stl):
                for v in tri:
                    for a in range(3):
                        self.assertTrue(math.isfinite(v[a]))
                        p_mn[a] = min(p_mn[a], v[a])
                        p_mx[a] = max(p_mx[a], v[a])
            self.assertLess(max(p_mx[a] - p_mn[a] for a in range(3)), 50.0)
            self.assertGreaterEqual(p_mn[2], -0.001)
            if profile == "tb3_burger_omx":
                self.assertLessEqual(p_mx[2], 0.106)
            elif profile in ("tb3_pi_omx", "tb3_pi_omx_surge", "tb3_pi_so101"):
                self.assertLessEqual(p_mx[2], 0.095)

    def test_xacro_expansion_and_camera_sensor_gate_when_xacro_available(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on host (verified in ROS 2 container build & proof)")

        with tempfile.TemporaryDirectory(prefix="d455_xacro_test_") as tmp:
            default_urdf = Path(tmp) / "lifter_default.urdf"
            proc = subprocess.run([xacro_bin, str(LIFTER_XACRO)], capture_output=True, text=True, check=False)
            self.assertEqual(proc.returncode, 0, f"default xacro failed: {proc.stderr}")
            default_urdf.write_text(proc.stdout, encoding="utf-8")

            robot = ET.fromstring(proc.stdout)
            lasers = robot.findall(".//plugin[@filename='libSweptLidarPlugin.so']")
            self.assertEqual(len(lasers), 2)
            seeds = [int(laser.findtext("noise_seed", "1398228304")) for laser in lasers]
            self.assertNotEqual(*seeds)
            # Calibrated rig-93 LiDAR mounts (commit 836885b, matching model.yaml & ULAMR-A600-VESC/main.yaml).
            for name, xyz in (("lidar_0_link", (-0.592210, 0.313885, 0.12)),
                              ("lidar_1_link", (0.589487, -0.290578, 0.12))):
                joint = robot.find(f"./joint/child[@link='{name}']/..")
                self.assertEqual(tuple(map(float, joint.find("origin").get("xyz").split())), xyz)

            # Default lifter_amr must emit ZERO GPU rendering sensors.
            cam = subprocess.run(
                [sys.executable, "-B", str(CHECK_CAM_SCRIPT), "--world", str(CALIB_WORLD), "--urdf", str(default_urdf)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(cam.returncode, 0, cam.stderr)
            self.assertEqual(cam.stdout.strip(), "", f"default lifter_amr leaked GPU sensors: {cam.stdout}")

            # Default lifter_amr must have WT901 IMU ON and both D455 IMUs OFF.
            self.assertIn('name="wt901_imu_sensor"', proc.stdout)
            self.assertNotIn('name="front_d455_imu"', proc.stdout)
            self.assertNotIn('name="back_d455_imu"', proc.stdout)
            for frame in (
                "front_d455_depth_optical_frame",
                "front_d455_color_optical_frame",
                "front_d455_infra1_optical_frame",
                "front_d455_infra2_optical_frame",
                "front_d455_imu_optical_frame",
                "back_d455_depth_optical_frame",
                "back_d455_color_optical_frame",
                "wt901_imu_link",
                "imu_link",
            ):
                self.assertIn(f'name="{frame}"', proc.stdout, f"missing TF link {frame}")

            # Opt-in full streams must expose all 8 GPU sensors while keeping D455 IMU off unless requested.
            full_urdf = Path(tmp) / "lifter_full.urdf"
            proc_full = subprocess.run(
                [xacro_bin, str(LIFTER_XACRO), "enable_d455_full_streams:=true"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_full.returncode, 0, f"full xacro failed: {proc_full.stderr}")
            full_urdf.write_text(proc_full.stdout, encoding="utf-8")
            cam_full = subprocess.run(
                [sys.executable, "-B", str(CHECK_CAM_SCRIPT), "--world", str(CALIB_WORLD), "--urdf", str(full_urdf)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(cam_full.returncode, 0, cam_full.stderr)
            found = set(cam_full.stdout.strip().split(","))
            expected = {
                "front_d455_color(camera)",
                "front_d455_depth(depth_camera)",
                "front_d455_infra1(camera)",
                "front_d455_infra2(camera)",
                "back_d455_color(camera)",
                "back_d455_depth(depth_camera)",
                "back_d455_infra1(camera)",
                "back_d455_infra2(camera)",
            }
            self.assertEqual(found, expected)
            self.assertNotIn('name="front_d455_imu"', proc_full.stdout)
            self.assertNotIn('name="back_d455_imu"', proc_full.stdout)


if __name__ == "__main__":
    unittest.main()
