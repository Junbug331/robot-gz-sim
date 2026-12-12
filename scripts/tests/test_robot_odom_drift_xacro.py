#!/usr/bin/env python3
"""Verify differential-drive wheel odometry drift configuration across all built-in robot xacros.

Pure Python stdlib check (no ROS/xacro dependency): inspects every built-in robot model under
sim/robot-gz-sim/models/ and confirms:
  1. All 4 real robots + generic_diff_drive expose xacro drift args (delta_r_left/right,
     effective_wheelbase_scale, slip_noise_lon/yaw_std, slip_bias_lon/yaw_rw_std,
     slip_bias_corr_len_rad, start_stop_lurch_bias_rad).
  2. Default non-zero drift/slip parameters are active when zero_slip=false (no hardcoded 0.0).
  3. zero_slip=true zeroes all drift/slip properties via the zs guard expression.
  4. Every DiffDriveFidelityPlugin XML block passes all drift/slip/bias/lurch tags.
  5. Every real robot SPEC.md documents wheel odometry drift provenance / UNKNOWN status.
"""
from __future__ import annotations

import pathlib
import unittest
import xml.etree.ElementTree as ET

MODELS_DIR = pathlib.Path(__file__).resolve().parents[2] / "models"
REAL_ROBOTS = ("lifter_amr", "trolley_cart", "arm_amr", "dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461")
ALL_ROBOTS = REAL_ROBOTS + ("generic_diff_drive",)
XACRO_NS = "http://www.ros.org/wiki/xacro"

REQUIRED_ARGS = (
    "delta_r_left",
    "delta_r_right",
    "effective_wheelbase_scale",
    "slip_noise_lon_std",
    "slip_noise_yaw_std",
    "slip_bias_lon_rw_std",
    "slip_bias_yaw_rw_std",
    "slip_bias_corr_len_rad",
    "start_stop_lurch_bias_rad",
)

PLUGIN_TAGS = (
    "delta_r_left",
    "delta_r_right",
    "effective_wheelbase_scale",
    "slip_noise_lon_std",
    "slip_noise_yaw_std",
    "slip_bias_lon_rw_std",
    "slip_bias_yaw_rw_std",
    "slip_bias_corr_len_rad",
    "start_stop_lurch_bias_rad",
)


def _parse_xacro(robot: str) -> ET.Element:
    path = MODELS_DIR / robot / f"{robot}.urdf.xacro"
    return ET.parse(path).getroot()


class RobotOdomDriftXacroTests(unittest.TestCase):
    def test_all_robots_define_nonzero_default_drift_args_and_zero_slip_guard(self) -> None:
        for robot in ALL_ROBOTS:
            with self.subTest(robot=robot):
                root = _parse_xacro(robot)
                args = {
                    el.attrib["name"]: el.attrib.get("default", "")
                    for el in root.findall(f"{{{XACRO_NS}}}arg")
                }
                for key in REQUIRED_ARGS:
                    self.assertIn(key, args, f"{robot} missing xacro:arg {key}")

                # Non-zero tire asymmetry, wheelbase scrub, and stochastic slip defaults when zero_slip=false.
                self.assertNotEqual(float(args["delta_r_left"]), 0.0)
                self.assertNotEqual(float(args["delta_r_right"]), 0.0)
                self.assertGreater(float(args["effective_wheelbase_scale"]), 1.0)
                self.assertGreater(float(args["slip_noise_lon_std"]), 0.0)
                self.assertGreater(float(args["slip_noise_yaw_std"]), 0.0)
                self.assertGreater(float(args["slip_bias_corr_len_rad"]), 0.0)

                props = {
                    el.attrib["name"]: el.attrib.get("value", "")
                    for el in root.findall(f"{{{XACRO_NS}}}property")
                }
                for pname in ("dr_l", "dr_r", "slip_lon", "slip_yaw", "bias_lon_rw", "bias_yaw_rw", "lurch_bias"):
                    self.assertIn(pname, props, f"{robot} missing xacro:property {pname}")
                    self.assertIn("0.0 if zs else", props[pname], f"{robot}.{pname} missing zero_slip guard")
                self.assertIn("1.0 if zs else", props["wb_scale"], f"{robot}.wb_scale missing zero_slip guard")

    def test_diff_drive_plugin_wires_all_drift_tags(self) -> None:
        for robot in ALL_ROBOTS:
            with self.subTest(robot=robot):
                root = _parse_xacro(robot)
                plugins = [
                    p for p in root.findall(".//plugin")
                    if p.attrib.get("name") == "gazebo_sim::DiffDriveFidelityPlugin"
                ]
                self.assertEqual(len(plugins), 1, f"{robot} expected exactly 1 DiffDriveFidelityPlugin")
                plugin = plugins[0]
                for tag in PLUGIN_TAGS:
                    el = plugin.find(tag)
                    self.assertIsNotNone(el, f"{robot} DiffDriveFidelityPlugin missing <{tag}>")
                    text = (el.text or "").strip()
                    self.assertTrue(text.startswith("${"), f"{robot} <{tag}> should bind xacro property, got {text!r}")

    def test_rig93_measured_smooth_spin_wheelbase_scale_pinned(self) -> None:
        root = _parse_xacro("lifter_amr")
        args = {
            el.attrib["name"]: el.attrib.get("default", "")
            for el in root.findall(f"{{{XACRO_NS}}}arg")
        }
        # Measured smooth-spin heading drift on rig .93: -0.058% to -0.077% (mean 1.0007).
        self.assertAlmostEqual(float(args["effective_wheelbase_scale"]), 1.0007, places=4)
        self.assertAlmostEqual(float(args["start_stop_lurch_bias_rad"]), 0.0, places=6)

    def test_all_real_robot_specs_document_wheel_odom_drift_evidence(self) -> None:
        for robot in REAL_ROBOTS:
            with self.subTest(robot=robot):
                spec = (MODELS_DIR / robot / "SPEC.md").read_text(encoding="utf-8")
                self.assertIn("Wheel odometry drift", spec)
                self.assertIn("UNKNOWN", spec)

    def test_generic_diff_drive_use_slip_map_zeroes_synthetic_slip_only(self) -> None:
        root = _parse_xacro("generic_diff_drive")
        args = {
            el.attrib["name"]: el.attrib.get("default", "")
            for el in root.findall(f"{{{XACRO_NS}}}arg")
        }
        self.assertEqual(args.get("use_slip_map"), "false")
        props = {
            el.attrib["name"]: el.attrib.get("value", "")
            for el in root.findall(f"{{{XACRO_NS}}}property")
        }
        self.assertIn("use_slip_map", props.get("sm", ""))
        for synthetic in ("wb_scale", "slip_lon", "slip_yaw", "bias_lon_rw", "bias_yaw_rw"):
            self.assertIn("if sm else", props[synthetic], f"{synthetic} must zero when use_slip_map=true")
        for intrinsic in ("dr_l", "dr_r", "enc_ticks", "lurch_bias"):
            self.assertNotIn("sm", props[intrinsic], f"{intrinsic} must stay active when use_slip_map=true")
        plugin_names = {p.attrib.get("name") for p in root.findall(".//plugin")}
        self.assertIn("gz::sim::systems::WheelSlip", plugin_names)
        self.assertIn("gz::sim::systems::LookupWheelSlip", plugin_names)


if __name__ == "__main__":
    unittest.main()
