#!/usr/bin/env python3
"""Offline contract tests for physical swivel-caster reversal dynamics and torque wheel control.

Runs without Docker or Gazebo under CTest label `gazebo`. Verifies:
  1. models/common/swivel_caster.urdf.xacro exposes init_swivel_rad:=0.0 (wired into
     ${prefix}_caster_swivel_joint origin rpy) and torsional_coeff:=0.35.
  2. models/lifter_amr/lifter_amr.urdf.xacro and models/trolley_cart/trolley_cart.urdf.xacro
     expose torque-control and caster-asymmetry xacro args, wire all 6 torque-control tags
     into DiffDriveFidelityPlugin, and guard all asymmetry + torque-control properties with
     zero_slip:=true so zero_slip:=true restores exact ideal symmetric behavior.
  3. Default asymmetric caster angles on front_right/rear_right never cancel to dead-center 0
     under test_robot_caster_swivel_physics.py's -0.12 rad reverse perturbation.
  4. WheelSpeedTorqueController.h is wired into DiffDriveFidelityPlugin and its C++ unit test
     is registered in plugins/CMakeLists.txt, cpp/CMakeLists.txt, and docker/Dockerfile.
  5. Zero consumer/rig-specific strings appear in any generic simulator code touched here.
"""

from __future__ import annotations

import pathlib
import re
import unittest
import xml.etree.ElementTree as ET

MODULE_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = MODULE_ROOT / "models"
SHARED_CASTER = MODELS_DIR / "common" / "swivel_caster.urdf.xacro"
XACRO_NS = "http://www.ros.org/wiki/xacro"
CORNERS = ("front_left", "front_right", "rear_left", "rear_right")

REQUIRED_TORQUE_ARGS = (
    "use_torque_control",
    "caster_asymmetry",
    "wheel_kp",
    "wheel_ki",
    "max_wheel_torque_nm",
    "wheel_drag_bias_left_nm",
    "wheel_drag_bias_right_nm",
)

REQUIRED_PLUGIN_TAGS = (
    "use_torque_control",
    "wheel_kp",
    "wheel_ki",
    "max_wheel_torque_nm",
    "wheel_drag_bias_left_nm",
    "wheel_drag_bias_right_nm",
)


def _eval_xacro_expr(expr: str, env: dict[str, object], args: dict[str, str]) -> object:
    text = expr.strip()
    if not (text.startswith("${") and text.endswith("}")):
        return text
    body = text[2:-1]

    def _repl(match: re.Match[str]) -> str:
        name = match.group(1)
        if name not in args:
            raise KeyError(f"unknown xacro arg {name!r}")
        return args[name]

    body = re.sub(r"\$\(arg\s+([A-Za-z0-9_]+)\)", _repl, body)
    return eval(body, {"__builtins__": {"str": str, "float": float, "int": int, "max": max, "min": min}}, env)


class CasterReversalPhysicsContractTests(unittest.TestCase):
    def test_shared_swivel_caster_exposes_init_swivel_and_torsional_coeff(self) -> None:
        text = SHARED_CASTER.read_text(encoding="utf-8")
        root = ET.fromstring(text)
        self.assertIn("init_swivel_rad:=0.0", text)
        self.assertIn("torsional_coeff:=0.35", text)

        swivel_joint = next(
            j for j in root.iter("joint") if j.attrib.get("name") == "${prefix}_caster_swivel_joint"
        )
        origin = swivel_joint.find("./origin")
        self.assertIsNotNone(origin)
        self.assertEqual(origin.attrib.get("rpy"), "0 0 ${init_swivel_rad}")
        self.assertIn("<coefficient>${torsional_coeff}</coefficient>", text)

    def test_lifter_and_trolley_wire_caster_asymmetry_torque_control_and_zero_slip_guard(self) -> None:
        expected_defaults = {
            "lifter_amr": {"use_torque_control": True, "caster_asymmetry": True},
            "trolley_cart": {"use_torque_control": False, "caster_asymmetry": True},
        }
        for robot, expected in expected_defaults.items():
            with self.subTest(robot=robot):
                xacro_path = MODELS_DIR / robot / f"{robot}.urdf.xacro"
                root = ET.parse(xacro_path).getroot()
                args = {
                    el.attrib["name"]: el.attrib.get("default", "")
                    for el in root.findall(f"{{{XACRO_NS}}}arg")
                }
                for key in REQUIRED_TORQUE_ARGS:
                    self.assertIn(key, args, f"{robot} missing xacro:arg {key}")

                props = {
                    el.attrib["name"]: el.attrib.get("value", "")
                    for el in root.findall(f"{{{XACRO_NS}}}property")
                }

                # Check plugin XML bindings.
                plugins = [
                    p
                    for p in root.findall(".//plugin")
                    if p.attrib.get("name") == "gazebo_sim::DiffDriveFidelityPlugin"
                ]
                self.assertEqual(len(plugins), 1)
                plugin = plugins[0]
                for tag in REQUIRED_PLUGIN_TAGS:
                    el = plugin.find(tag)
                    self.assertIsNotNone(el, f"{robot} DiffDriveFidelityPlugin missing <{tag}>")
                    self.assertTrue((el.text or "").strip().startswith("${"), f"{robot} <{tag}> not bound")

                # Evaluate expressions under zero_slip=false (default) and zero_slip=true.
                for zero_slip in ("false", "true"):
                    eval_args = dict(args)
                    eval_args["zero_slip"] = zero_slip
                    env: dict[str, object] = {}
                    for pname in (
                        "zs",
                        "torque_ctrl_on",
                        "caster_asym_on",
                        "w_kp",
                        "w_ki",
                        "w_max_tq",
                        "w_drag_l",
                        "w_drag_r",
                    ):
                        env[pname] = _eval_xacro_expr(props[pname], env, eval_args)

                    if zero_slip == "true":
                        self.assertTrue(env["zs"])
                        self.assertFalse(env["torque_ctrl_on"], f"{robot} zero_slip=true must disable torque control")
                        self.assertFalse(env["caster_asym_on"], f"{robot} zero_slip=true must disable caster asymmetry")
                        self.assertEqual(env["w_drag_l"], 0.0)
                        self.assertEqual(env["w_drag_r"], 0.0)
                    else:
                        self.assertFalse(env["zs"])
                        self.assertEqual(env["torque_ctrl_on"], expected["use_torque_control"])
                        self.assertEqual(env["caster_asym_on"], expected["caster_asymmetry"])
                        self.assertGreater(float(env["w_kp"]), 0.0)
                        self.assertGreater(float(env["w_ki"]), 0.0)
                        self.assertGreater(float(env["w_max_tq"]), 0.0)
                        self.assertGreater(float(env["w_drag_l"]), float(env["w_drag_r"]))

                    casters = {
                        el.attrib["prefix"]: el
                        for el in root.findall(f"{{{XACRO_NS}}}swivel_caster")
                    }
                    self.assertEqual(set(casters.keys()), set(CORNERS))
                    sw_inits = {}
                    sw_frics = {}
                    sw_damps = {}
                    for corner in CORNERS:
                        c_el = casters[corner]
                        sw_inits[corner] = float(_eval_xacro_expr(c_el.attrib["init_swivel_rad"], env, eval_args))
                        sw_frics[corner] = float(_eval_xacro_expr(c_el.attrib["swivel_friction"], env, eval_args))
                        sw_damps[corner] = float(_eval_xacro_expr(c_el.attrib["swivel_damping"], env, eval_args))

                    if zero_slip == "true":
                        for corner in CORNERS:
                            self.assertEqual(sw_inits[corner], 0.0, f"{robot}:{corner} init_swivel not 0 in zero_slip")
                            self.assertEqual(sw_frics[corner], 0.005, f"{robot}:{corner} friction not symmetric")
                            self.assertEqual(sw_damps[corner], 0.015, f"{robot}:{corner} damping not symmetric")
                    else:
                        # Non-zero asymmetry breaks dead-center reversal while staying away from +0.12 cancellation.
                        self.assertGreater(len(set(sw_frics.values())), 1, f"{robot} swivel_friction must be asymmetric")
                        self.assertGreater(len(set(sw_damps.values())), 1, f"{robot} swivel_damping must be asymmetric")
                        for corner in CORNERS:
                            self.assertGreater(abs(sw_inits[corner]), 0.01)
                            self.assertLess(abs(sw_inits[corner]), 0.35)
                        for right_corner in ("front_right", "rear_right"):
                            self.assertGreater(
                                abs(sw_inits[right_corner] - 0.12),
                                0.02,
                                f"{robot}:{right_corner} init_swivel={sw_inits[right_corner]} too close to 0.12",
                            )

    def test_torque_controller_header_plugin_and_build_wiring_present(self) -> None:
        header = MODULE_ROOT / "policy" / "include" / "gazebo_sim_policy" / "WheelSpeedTorqueController.h"
        cpp_test = MODULE_ROOT / "cpp" / "tests" / "test_wheel_speed_torque_controller.cpp"
        plugin_h = MODULE_ROOT / "plugins" / "diff_drive_fidelity" / "DiffDriveFidelityPlugin.h"
        plugin_cpp = MODULE_ROOT / "plugins" / "diff_drive_fidelity" / "DiffDriveFidelityPlugin.cpp"
        cfg_cpp = MODULE_ROOT / "plugins" / "diff_drive_fidelity" / "DiffDriveFidelityConfig.cpp"

        for p in (header, cpp_test, plugin_h, plugin_cpp, cfg_cpp):
            self.assertTrue(p.is_file(), f"missing {p}")

        self.assertIn("WheelSpeedTorqueController.h", plugin_h.read_text(encoding="utf-8"))
        self.assertIn("JointForceCmd", plugin_cpp.read_text(encoding="utf-8"))
        self.assertIn("use_torque_control", cfg_cpp.read_text(encoding="utf-8"))

        for build_file in (
            MODULE_ROOT / "plugins" / "CMakeLists.txt",
            MODULE_ROOT / "cpp" / "CMakeLists.txt",
            MODULE_ROOT / "docker" / "Dockerfile",
        ):
            self.assertIn(
                "test_wheel_speed_torque_controller",
                build_file.read_text(encoding="utf-8"),
                f"{build_file} missing test_wheel_speed_torque_controller",
            )

        # Generic simulator layer must not reference consumer repo or rig hostnames.
        forbidden = ("agent" + "_drive", "ulamr" + "_a600", "kt" + "_powerbrains", "192.168." + "0.93")
        for src in (
            header,
            cpp_test,
            SHARED_CASTER,
            MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro",
            MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro",
            plugin_h,
            plugin_cpp,
            cfg_cpp,
        ):
            text_lc = src.read_text(encoding="utf-8").lower()
            for tok in forbidden:
                self.assertNotIn(tok, text_lc, f"forbidden token {tok!r} leaked into {src}")


if __name__ == "__main__":
    unittest.main()
