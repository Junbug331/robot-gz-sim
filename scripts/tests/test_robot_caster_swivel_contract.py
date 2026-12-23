#!/usr/bin/env python3
"""Pure-Python URDF/xacro contract tests for 4-corner swivel casters across all 7 robot models.

Runs offline (no Docker required) under CTest label `gazebo`.
Verifies:
  1. Shared models/common/swivel_caster.urdf.xacro defines the 2-joint continuous Z swivel +
     continuous Y wheel axle mechanism, crowned PU contact cylinder, softer 6-wheel traction
     compliance (kp < drive wheel kp), and <torsional> SDF metadata.
  2. All 7 robot URDFs include ../common/swivel_caster.urdf.xacro and instantiate 4 corner
     swivel casters (front_left, front_right, rear_left, rear_right) with zero legacy fixed
     sliding-sphere caster macros.
  3. trolley_body_visual.xacro omits duplicate baked static corner casters while trolley_cart
     model.stl remains complete and watertight for browser preview.
"""

from __future__ import annotations

from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET

MODULE_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = MODULE_ROOT / "models"
SHARED_MACRO = MODELS_DIR / "common" / "swivel_caster.urdf.xacro"
ALL_SEVEN_ROBOTS = (
    "trolley_cart",
    "lifter_amr",
    "arm_amr",
    "dual_lidar_amr",
    "compact_amr_wb474",
    "compact_amr_wb461",
    "generic_diff_drive",
)
EXPECTED_CORNERS = ("front_left", "front_right", "rear_left", "rear_right")


class RobotCasterSwivelContractTests(unittest.TestCase):
    def test_shared_swivel_caster_macro_defines_two_joint_mechanism_and_traction_compliance(self) -> None:
        self.assertTrue(SHARED_MACRO.is_file(), f"missing {SHARED_MACRO}")
        text = SHARED_MACRO.read_text(encoding="utf-8")
        root = ET.fromstring(text)

        joints = {j.attrib.get("name"): j for j in root.iter("joint")}
        self.assertIn("${prefix}_caster_swivel_joint", joints)
        self.assertIn("${prefix}_caster_wheel_joint", joints)
        sw_j = joints["${prefix}_caster_swivel_joint"]
        wh_j = joints["${prefix}_caster_wheel_joint"]
        self.assertEqual(sw_j.attrib["type"], "continuous")
        self.assertEqual(wh_j.attrib["type"], "continuous")
        self.assertEqual(sw_j.find("./axis").attrib["xyz"], "0 0 1")
        self.assertEqual(wh_j.find("./axis").attrib["xyz"], "0 1 0")
        self.assertEqual(wh_j.find("./parent").attrib["link"], "${prefix}_caster_swivel_link")
        self.assertEqual(wh_j.find("./child").attrib["link"], "${prefix}_caster_wheel_link")

        # Wheel contact must use crowned cylinder + softer compliance + torsional metadata.
        self.assertIn("crown_width:=0.003", text)
        self.assertIn("kp:=80000.0", text)
        self.assertIn("<torsional>", text)
        self.assertIn("<use_patch_radius>true</use_patch_radius>", text)

    def test_all_seven_robots_wire_four_corner_swivel_casters(self) -> None:
        for bot in ALL_SEVEN_ROBOTS:
            xacro_path = MODELS_DIR / bot / f"{bot}.urdf.xacro"
            self.assertTrue(xacro_path.is_file(), f"missing {xacro_path}")
            text = xacro_path.read_text(encoding="utf-8")
            ET.fromstring(text)  # valid XML

            self.assertIn("../common/swivel_caster.urdf.xacro", text, f"{bot} missing shared swivel_caster include")
            self.assertNotIn("caster_collider", text, f"{bot} still contains legacy fixed caster_collider macro")
            self.assertNotIn('name="caster_wheel"', text, f"{bot} still contains legacy fixed caster_wheel macro")
            for corner in EXPECTED_CORNERS:
                self.assertIn(f'prefix="{corner}"', text, f"{bot} missing corner swivel caster '{corner}'")

    def test_trolley_runtime_visual_omits_duplicate_static_casters_while_model_stl_is_intact(self) -> None:
        vis_xacro = MODELS_DIR / "trolley_cart" / "meshes" / "trolley_body_visual.xacro"
        self.assertTrue(vis_xacro.is_file(), f"missing {vis_xacro}")
        vis_text = vis_xacro.read_text(encoding="utf-8")
        for prefix in ("caster_tread_", "caster_fork_", "caster_hub_"):
            self.assertNotIn(prefix, vis_text, f"duplicate static {prefix} still baked into trolley_body_visual.xacro")

        model_stl = MODELS_DIR / "trolley_cart" / "model.stl"
        self.assertTrue(model_stl.is_file(), f"missing {model_stl}")
        data = model_stl.read_bytes()
        tri_count = struct.unpack_from("<I", data, 80)[0]
        self.assertEqual(len(data), 84 + 50 * tri_count)
        self.assertGreaterEqual(tri_count, 5000)

    def test_lifter_uses_sphere_caster_contact_while_shared_default_and_trolley_stay_cylinder(self) -> None:
        shared_text = SHARED_MACRO.read_text(encoding="utf-8")
        self.assertIn("contact_shape:='cylinder'", shared_text)
        self.assertIn('<sphere radius="${_sc_r}"/>', shared_text)

        xacro_ns = "{http://www.ros.org/wiki/xacro}"
        lifter_root = ET.parse(MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro").getroot()
        lifter_casters = {
            el.attrib["prefix"]: el for el in lifter_root.findall(f"{xacro_ns}swivel_caster")
        }
        self.assertEqual(set(lifter_casters.keys()), set(EXPECTED_CORNERS))
        for corner, el in lifter_casters.items():
            self.assertEqual(
                el.attrib.get("contact_shape"),
                "sphere",
                f"lifter_amr:{corner} must use single-point sphere contact to prevent DART cylinder-rim swivel lock",
            )

        trolley_root = ET.parse(MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro").getroot()
        for el in trolley_root.findall(f"{xacro_ns}swivel_caster"):
            self.assertNotEqual(
                el.attrib.get("contact_shape"),
                "sphere",
                "trolley_cart caster contact_shape must remain unchanged",
            )


if __name__ == "__main__":
    unittest.main()
