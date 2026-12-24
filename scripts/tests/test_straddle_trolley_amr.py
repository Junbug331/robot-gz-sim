#!/usr/bin/env python3
"""Contract tests for the drivable straddle_trolley_amr model (NVIDIA SimReady CC-BY-4.0)."""
from __future__ import annotations

import json
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = REPO_ROOT / "models" / "straddle_trolley_amr"
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
BRIDGE_SCRIPTS = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"

if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))
if str(BRIDGE_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(BRIDGE_SCRIPTS))

from launch_lib.model_loader import load_robot_defaults, load_robot_kinematics  # noqa: E402
from stop_bound_policy import compute_rig_stop_bound_s  # noqa: E402

ALLOWED_PRIMITIVE_TAGS = frozenset({"box", "cylinder", "sphere"})
URI_PREFIX = "file:///opt/gazebo_sim/models/straddle_trolley_amr/meshes/"


class TestStraddleTrolleyAmr(unittest.TestCase):
    def test_license_spec_model_yaml_and_defaults_load_cleanly(self) -> None:
        lic = MODEL_DIR / "LICENSE.txt"
        self.assertTrue(lic.is_file(), "missing LICENSE.txt")
        self.assertIn("Attribution 4.0 International", lic.read_text(encoding="utf-8"))

        spec = (MODEL_DIR / "SPEC.md").read_text(encoding="utf-8")
        self.assertIn("Wheel odometry drift", spec)
        self.assertIn("UNKNOWN", spec)
        self.assertIn("equipment_robot_trolley_a01", spec)

        defaults = load_robot_defaults("straddle_trolley_amr", str(REPO_ROOT / "models"))
        self.assertEqual(defaults["enable_lidar_1"], "true")
        self.assertFalse(defaults["requires_body_visual_xacro"])

        kin = load_robot_kinematics("straddle_trolley_amr", str(REPO_ROOT / "models"))
        self.assertTrue(kin["can_lift_deck"])
        self.assertFalse(kin["has_arm"])
        self.assertAlmostEqual(kin["wheel_separation_m"], 1.446, places=6)
        self.assertAlmostEqual(kin["wheel_radius_m"], 0.1005, places=6)
        self.assertAlmostEqual(kin["max_wheel_speed_rad_s"], 15.0, places=6)
        self.assertEqual(kin["lift_joint"], "lift_deck_joint")
        self.assertEqual(kin["gz_lift_state_topic"], "/model/straddle_trolley_amr/lift_joint_state")
        self.assertEqual(kin["lidar_0"]["beams"], 811)
        self.assertEqual(kin["lidar_1"]["beams"], 811)

    def test_stop_bound_and_cli_discovery(self) -> None:
        xacro = MODEL_DIR / "straddle_trolley_amr.urdf.xacro"
        world = REPO_ROOT / "worlds" / "basic" / "calibration_room.sdf"
        mdata = yaml.safe_load((MODEL_DIR / "model.yaml").read_text(encoding="utf-8"))
        derived = compute_rig_stop_bound_s(str(xacro), str(world))
        self.assertAlmostEqual(float(mdata["limits"]["max_watchdog_stop_s"]), round(derived, 3), places=6)

        proc = subprocess.run(
            ["bash", str(REPO_ROOT / "scripts" / "run_gazebo_sim.sh"), "--list-robots"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("straddle_trolley_amr", proc.stdout.split())

    def test_meshes_textures_mtl_normals_and_size_budget(self) -> None:
        total_bytes = sum(p.stat().st_size for p in MODEL_DIR.rglob("*") if p.is_file())
        self.assertLessEqual(
            total_bytes,
            30 * 1024 * 1024,
            f"models/straddle_trolley_amr exceeds 30 MB budget ({total_bytes / (1024 * 1024):.2f} MB)",
        )
        manifest = json.loads((MODEL_DIR / "meshes_manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest.get("license"), "CC-BY-4.0")

        objs = sorted((MODEL_DIR / "meshes").glob("*.obj"))
        self.assertGreaterEqual(len(objs), 20)
        for obj in objs:
            text = obj.read_text(encoding="utf-8")
            self.assertIn("\nvn ", text, f"{obj.name} missing vertex normals (vn)")
            self.assertIn("\nvt ", text, f"{obj.name} missing UVs (vt)")
            self.assertIn("\nmtllib tile_", text, f"{obj.name} missing relative mtllib")

        for tile in manifest["used_tiles"]:
            mtl = MODEL_DIR / "meshes" / f"tile_{tile}.mtl"
            jpg = MODEL_DIR / "textures" / f"alb_{tile}.jpg"
            self.assertTrue(mtl.is_file(), f"missing {mtl}")
            self.assertTrue(jpg.is_file(), f"missing {jpg}")
            self.assertIn(f"map_Kd ../textures/alb_{tile}.jpg", mtl.read_text(encoding="utf-8"))

        proc = subprocess.run(
            [
                sys.executable,
                "-B",
                str(CHECKS_DIR / "check_gazebo_sim_meshes.py"),
                "--module-root",
                str(REPO_ROOT),
                "--skip-determinism",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, f"mesh check failed:\n{proc.stdout}\n{proc.stderr}")

    def test_urdf_collisions_are_primitives_and_preserve_open_straddle_bays(self) -> None:
        root = ET.parse(MODEL_DIR / "straddle_trolley_amr.urdf.xacro").getroot()
        col_names = set()
        for col in root.iter("collision"):
            if "name" in col.attrib:
                col_names.add(col.attrib["name"])
            geom = col.find("geometry")
            self.assertIsNotNone(geom)
            tags = [c.tag.rsplit("}", 1)[-1] for c in geom]
            self.assertEqual(len(tags), 1)
            self.assertIn(tags[0], ALLOWED_PRIMITIVE_TAGS, f"disallowed collision tag {tags[0]}")

        for expected in ("center_bridge_col", "left_pontoon_col", "right_pontoon_col", "left_mast_col", "right_mast_col"):
            self.assertIn(expected, col_names, f"missing H-chassis/mast primitive collision {expected}")

        # Verify all 4 corner swivel casters with sphere contact are declared.
        xacro_ns = "{http://www.ros.org/wiki/xacro}"
        casters = {el.attrib["prefix"]: el for el in root.findall(f"{xacro_ns}swivel_caster")}
        self.assertEqual(set(casters.keys()), {"front_left", "front_right", "rear_left", "rear_right"})
        for corner, el in casters.items():
            self.assertEqual(el.attrib.get("contact_shape"), "sphere", f"{corner} must use sphere contact")

        # Verify mesh URIs all stay under straddle_trolley_amr/meshes/
        for mesh_el in root.iter("mesh"):
            fn = mesh_el.attrib.get("filename", "")
            self.assertTrue(fn.startswith("${mesh_root}/"), f"unexpected mesh URI {fn}")
            disk = MODEL_DIR / "meshes" / fn[len("${mesh_root}/") :]
            self.assertTrue(disk.is_file(), f"missing referenced mesh {disk}")


if __name__ == "__main__":
    unittest.main()
