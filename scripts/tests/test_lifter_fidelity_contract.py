#!/usr/bin/env python3
"""Offline contract & unit tests for lifter_amr fidelity upgrades.

Runs without Docker, Gazebo, or ROS builds. Verifies:
  1. models/lifter_amr/lifter_amr.urdf.xacro default and opt-in xacro expansion:
     - Default preserves zero regression (max_wheel_speed_rad_s=40.0, max_wheel_radps=60.088,
       dock_hold_torque_nm=0.0, caster_stray_speckles=false -> 0.0, all 3 fault hooks OFF,
       edge_veiling_prob verbatim $(arg lidar_edge_veiling_prob)).
     - Opt-in hold_at_dock_enabled:=true, dock_hold_torque_nm, hold_at_dock_torque_nm,
       caster_stray_speckles:=true, and explicit lidar_* overrides evaluate cleanly.
  2. plugins/diff_drive_fidelity C++ parameter parsing, clamping, and lock-free fault-hook contracts.
  3. ulamr_a600_vesc/FIDELITY.md records A-DYN-4, A-DYN-5, A-DYN-7, GZ-FIDELITY-CASTER-STRAY-POINTS,
     and C-FLT-2 with valid 8-column schema and honest opt-in/GAP statuses.
  4. scripts/checks/verify_lifter_smallw_creep.py pure analysis functions (schedule builder,
     yaw unwrap, deadband/overshoot/1:1 pulse metrics, CSV/JSONL/ADSR real-recording loaders,
     sim-vs-real comparison, and NaN/empty safety).
  5. Generic simulator files remain client-neutral (zero forbidden tokens).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

MODULE_ROOT = Path(__file__).resolve().parents[2]
LIFTER_XACRO = MODULE_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro"
PLUGIN_DIR = MODULE_ROOT / "plugins" / "diff_drive_fidelity"
CREEP_SCRIPT = MODULE_ROOT / "scripts" / "checks" / "verify_lifter_smallw_creep.py"
XACRO_NS = "http://www.ros.org/wiki/xacro"

sys.path.insert(0, str(MODULE_ROOT / "scripts" / "checks"))
import verify_lifter_smallw_creep as smallw  # noqa: E402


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


def _eval_lifter_properties(overrides: dict[str, str] | None = None) -> tuple[dict[str, str], dict[str, object]]:
    root = ET.parse(LIFTER_XACRO).getroot()
    args = {el.attrib["name"]: el.attrib.get("default", "") for el in root.findall(f"{{{XACRO_NS}}}arg")}
    args.setdefault("robot_ns", "")
    if overrides:
        args.update(overrides)

    props = {el.attrib["name"]: el.attrib.get("value", "") for el in root.findall(f"{{{XACRO_NS}}}property")}
    rns = args["robot_ns"].strip().strip("/")
    env: dict[str, object] = {
        "fleet_has_ns": rns != "",
        "fleet_ns_prefix": ("/" + rns) if rns else "",
    }
    ordered_props = (
        "lidar_std0",
        "zs",
        "hold_dock_on",
        "raw_hold_tq",
        "eff_dock_hold_tq",
        "hold_cmd_topic",
        "caster_speckles_on",
        "eff_edge_stray_prob",
        "eff_grazing_noise_scale_m",
        "eff_grazing_dropout_prob",
        "eff_lone_ghost_rate_per_scan",
        "eff_lidar_0_edge_spot",
        "eff_lidar_1_edge_spot",
    )
    for pname in ordered_props:
        env[pname] = _eval_xacro_expr(props[pname], env, args)
    return args, env


def _extract_cpp_function_body(source: str, signature_prefix: str) -> str:
    idx = source.find(signature_prefix)
    if idx < 0:
        raise AssertionError(f"missing C++ function {signature_prefix!r}")
    brace_start = source.find("{", idx)
    if brace_start < 0:
        raise AssertionError(f"missing opening brace for {signature_prefix!r}")
    depth = 0
    for pos in range(brace_start, len(source)):
        ch = source[pos]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return source[brace_start : pos + 1]
    raise AssertionError(f"unbalanced braces in {signature_prefix!r}")


class LifterXacroContractTests(unittest.TestCase):
    def test_default_xacro_preserves_zero_regression_and_wires_new_tags(self) -> None:
        root = ET.parse(LIFTER_XACRO).getroot()
        args, env = _eval_lifter_properties()

        self.assertAlmostEqual(float(args["max_wheel_radps"]), 58.958, places=3)
        self.assertEqual(args["hold_at_dock_enabled"], "false")
        self.assertEqual(args["hold_at_dock_torque_nm"], "0.0")
        self.assertEqual(args["dock_hold_torque_nm"], "0.0")
        self.assertEqual(args["fault_voltage_sag_v"], "0.0")
        self.assertEqual(args["fault_encoder_dropout"], "false")
        self.assertEqual(args["fault_overtemp_stop"], "false")
        self.assertEqual(args["caster_stray_speckles"], "false")

        self.assertFalse(env["hold_dock_on"])
        self.assertEqual(float(env["eff_dock_hold_tq"]), 0.0)
        self.assertEqual(env["hold_cmd_topic"], "/gazebo_sim/hold_cmd")
        self.assertFalse(env["caster_speckles_on"])
        self.assertEqual(float(env["eff_edge_stray_prob"]), 0.0)
        self.assertEqual(float(env["eff_grazing_noise_scale_m"]), 0.0)
        self.assertEqual(float(env["eff_grazing_dropout_prob"]), 0.0)
        self.assertEqual(float(env["eff_lone_ghost_rate_per_scan"]), 0.0)

        diff_plugins = [
            p for p in root.findall(".//plugin") if p.attrib.get("name") == "gazebo_sim::DiffDriveFidelityPlugin"
        ]
        self.assertEqual(len(diff_plugins), 1)
        dp = diff_plugins[0]
        self.assertAlmostEqual(float(dp.findtext("max_wheel_speed_rad_s", "0")), 40.0, places=6)
        self.assertEqual(dp.findtext("max_wheel_radps"), "$(arg max_wheel_radps)")
        self.assertEqual(dp.findtext("dock_hold_torque_nm"), "${eff_dock_hold_tq}")
        self.assertEqual(dp.findtext("hold_cmd_topic"), "${hold_cmd_topic}")
        self.assertAlmostEqual(float(dp.findtext("hold_current_a", "0")), 5.0, places=6)
        self.assertAlmostEqual(float(dp.findtext("hold_engage_max_speed_rad_s", "0")), 0.43, places=4)
        self.assertEqual(dp.findtext("fault_voltage_sag_v"), "$(arg fault_voltage_sag_v)")
        self.assertEqual(dp.findtext("fault_encoder_dropout"), "$(arg fault_encoder_dropout)")
        self.assertEqual(dp.findtext("fault_overtemp_stop"), "$(arg fault_overtemp_stop)")

        lidar_plugins = [
            p for p in root.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"
        ]
        self.assertEqual(len(lidar_plugins), 2)
        for lp in lidar_plugins:
            self.assertEqual(lp.findtext("edge_veiling_prob"), "$(arg lidar_edge_veiling_prob)")
            self.assertEqual(lp.findtext("edge_stray_prob"), "${eff_edge_stray_prob}")
            self.assertEqual(lp.findtext("grazing_noise_scale_m"), "${eff_grazing_noise_scale_m}")
            self.assertEqual(lp.findtext("grazing_dropout_prob"), "${eff_grazing_dropout_prob}")
            self.assertEqual(lp.findtext("lone_ghost_rate_per_scan"), "${eff_lone_ghost_rate_per_scan}")

    def test_opt_in_xacro_flags_activate_dock_hold_and_caster_speckles(self) -> None:
        _, env_hold = _eval_lifter_properties({"hold_at_dock_enabled": "true", "robot_ns": "bot2"})
        self.assertTrue(env_hold["hold_dock_on"])
        self.assertAlmostEqual(float(env_hold["eff_dock_hold_tq"]), 6.0, places=6)
        self.assertEqual(env_hold["hold_cmd_topic"], "/bot2/hold_cmd")

        _, env_legacy = _eval_lifter_properties({"hold_at_dock_torque_nm": "7.5"})
        self.assertAlmostEqual(float(env_legacy["eff_dock_hold_tq"]), 7.5, places=6)

        _, env_dock_explicit = _eval_lifter_properties({"dock_hold_torque_nm": "9.0"})
        self.assertAlmostEqual(float(env_dock_explicit["eff_dock_hold_tq"]), 9.0, places=6)

        args_sp, env_sp = _eval_lifter_properties({"caster_stray_speckles": "true"})
        self.assertTrue(env_sp["caster_speckles_on"])
        self.assertAlmostEqual(float(env_sp["eff_edge_stray_prob"]), 0.04, places=6)
        self.assertAlmostEqual(float(env_sp["eff_grazing_noise_scale_m"]), 0.003, places=6)
        self.assertAlmostEqual(float(env_sp["eff_grazing_dropout_prob"]), 0.05, places=6)
        self.assertAlmostEqual(float(env_sp["eff_lone_ghost_rate_per_scan"]), 0.08, places=6)
        self.assertAlmostEqual(float(args_sp["lidar_edge_stray_offset_min_m"]), 0.13, places=6)
        self.assertAlmostEqual(float(args_sp["lidar_edge_stray_offset_max_m"]), 0.45, places=6)

        # Explicit lidar_* overrides must win even when caster_stray_speckles=false.
        _, env_ov = _eval_lifter_properties(
            {
                "caster_stray_speckles": "false",
                "lidar_edge_stray_prob": "0.015",
                "lidar_grazing_noise_scale_m": "0.002",
                "lidar_grazing_dropout_prob": "0.05",
                "lidar_lone_ghost_rate_per_scan": "0.12",
            }
        )
        self.assertAlmostEqual(float(env_ov["eff_edge_stray_prob"]), 0.015, places=6)
        self.assertAlmostEqual(float(env_ov["eff_grazing_noise_scale_m"]), 0.002, places=6)
        self.assertAlmostEqual(float(env_ov["eff_grazing_dropout_prob"]), 0.05, places=6)
        self.assertAlmostEqual(float(env_ov["eff_lone_ghost_rate_per_scan"]), 0.12, places=6)

    def test_xacro_cli_expansion_when_installed(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro CLI not installed on host (pure-Python expansion checked above)")

        proc_def = subprocess.run([xacro_bin, str(LIFTER_XACRO)], capture_output=True, text=True, check=False)
        self.assertEqual(proc_def.returncode, 0, proc_def.stderr)
        root_def = ET.fromstring(proc_def.stdout)
        dp_def = next(p for p in root_def.findall(".//plugin") if "DiffDriveFidelityPlugin" in p.attrib.get("name", ""))
        self.assertAlmostEqual(float(dp_def.findtext("max_wheel_radps", "0")), 58.958, places=3)
        self.assertAlmostEqual(float(dp_def.findtext("dock_hold_torque_nm", "-1")), 0.0, places=6)

        proc_opt = subprocess.run(
            [
                xacro_bin,
                str(LIFTER_XACRO),
                "hold_at_dock_enabled:=true",
                "caster_stray_speckles:=true",
                "fault_voltage_sag_v:=42.5",
                "fault_encoder_dropout:=true",
                "fault_overtemp_stop:=true",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_opt.returncode, 0, proc_opt.stderr)
        root_opt = ET.fromstring(proc_opt.stdout)
        dp_opt = next(p for p in root_opt.findall(".//plugin") if "DiffDriveFidelityPlugin" in p.attrib.get("name", ""))
        self.assertAlmostEqual(float(dp_opt.findtext("dock_hold_torque_nm", "0")), 6.0, places=6)
        self.assertAlmostEqual(float(dp_opt.findtext("fault_voltage_sag_v", "0")), 42.5, places=6)
        self.assertEqual(dp_opt.findtext("fault_encoder_dropout"), "true")
        self.assertEqual(dp_opt.findtext("fault_overtemp_stop"), "true")
        lp_opt = [p for p in root_opt.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"]
        self.assertEqual(len(lp_opt), 2)
        for lp in lp_opt:
            self.assertAlmostEqual(float(lp.findtext("edge_stray_prob", "0")), 0.04, places=6)
            self.assertAlmostEqual(float(lp.findtext("lone_ghost_rate_per_scan", "0")), 0.08, places=6)

    def test_lifter_tim571_range_bias_drift_calibrated(self) -> None:
        import yaml

        root = ET.parse(LIFTER_XACRO).getroot()
        args_def = {el.attrib["name"]: el.attrib.get("default", "") for el in root.findall(f"{{{XACRO_NS}}}arg")}
        props = {el.attrib["name"]: el.attrib.get("value", "") for el in root.findall(f"{{{XACRO_NS}}}property")}

        std0_def = _eval_xacro_expr(props["lidar_std0"], {}, args_def)
        bias_def = _eval_xacro_expr(props["lidar_bias_rw"], {"lidar_std0": std0_def}, args_def)
        self.assertAlmostEqual(float(bias_def), 0.000018, places=7)

        args_zero = dict(args_def)
        args_zero["lidar_noise_std_m"] = "0.0"
        std0_zero = _eval_xacro_expr(props["lidar_std0"], {}, args_zero)
        bias_zero = _eval_xacro_expr(props["lidar_bias_rw"], {"lidar_std0": std0_zero}, args_zero)
        self.assertEqual(float(bias_zero), 0.0)

        lidar_plugins = [
            p for p in root.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"
        ]
        self.assertEqual(len(lidar_plugins), 2)
        for lp in lidar_plugins:
            self.assertEqual(lp.findtext("range_bias_rw_std"), "${lidar_bias_rw}")
            self.assertAlmostEqual(float(lp.findtext("range_bias_corr_time_s", "0")), 1200.0, places=3)

        mdata = yaml.safe_load((MODULE_ROOT / "models" / "lifter_amr" / "model.yaml").read_text(encoding="utf-8"))
        for sensor in ("lidar_0", "lidar_1"):
            scfg = mdata["sensors"][sensor]
            self.assertAlmostEqual(float(scfg["range_bias_rw_std"]), 0.000018, places=7)
            self.assertAlmostEqual(float(scfg["range_bias_corr_time_s"]), 1200.0, places=3)

    def test_lifter_finite_spot_edge_per_scanner_switches_default_on(self) -> None:
        root = ET.parse(LIFTER_XACRO).getroot()
        args, env = _eval_lifter_properties()
        self.assertEqual(args["lidar_edge_spot_enabled"], "true")
        self.assertEqual(args["lidar_0_edge_spot_enabled"], "")
        self.assertEqual(args["lidar_1_edge_spot_enabled"], "")
        self.assertEqual(env["eff_lidar_0_edge_spot"], "true")
        self.assertEqual(env["eff_lidar_1_edge_spot"], "true")
        self.assertAlmostEqual(float(args["lidar_edge_spot_half_div_rad"]), 0.0072, places=6)
        self.assertAlmostEqual(float(args["lidar_edge_spot_half_aperture_m"]), 0.0035, places=6)

        lidar_plugins = [
            p for p in root.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"
        ]
        self.assertEqual(len(lidar_plugins), 2)
        for idx, lp in enumerate(lidar_plugins):
            xml_text = ET.tostring(lp, encoding="unicode")
            self.assertIn(f"eff_lidar_{idx}_edge_spot", xml_text)
            self.assertIn("<edge_spot_enabled>true</edge_spot_enabled>", xml_text)
            self.assertIn("<edge_spot_enabled>false</edge_spot_enabled>", xml_text)

        # Global switch disables both scanners.
        _, env_off = _eval_lifter_properties({"lidar_edge_spot_enabled": "false"})
        self.assertEqual(env_off["eff_lidar_0_edge_spot"], "false")
        self.assertEqual(env_off["eff_lidar_1_edge_spot"], "false")

        # Per-scanner override turns on only lidar_0 while global is OFF.
        _, env_l0 = _eval_lifter_properties(
            {"lidar_edge_spot_enabled": "false", "lidar_0_edge_spot_enabled": "true"}
        )
        self.assertEqual(env_l0["eff_lidar_0_edge_spot"], "true")
        self.assertEqual(env_l0["eff_lidar_1_edge_spot"], "false")

        # Per-scanner false overrides default-on global true for lidar_1 only.
        _, env_l1_off = _eval_lifter_properties({"lidar_1_edge_spot_enabled": "false"})
        self.assertEqual(env_l1_off["eff_lidar_0_edge_spot"], "true")
        self.assertEqual(env_l1_off["eff_lidar_1_edge_spot"], "false")

        # Zero-noise ideal mode automatically turns off edge returns on both scanners.
        _, env_zero_noise = _eval_lifter_properties({"lidar_noise_std_m": "0.0"})
        self.assertEqual(env_zero_noise["eff_lidar_0_edge_spot"], "false")
        self.assertEqual(env_zero_noise["eff_lidar_1_edge_spot"], "false")


class DiffDrivePluginContractTests(unittest.TestCase):
    def test_config_and_plugin_support_electrical_ceiling_dock_hold_and_lockfree_faults(self) -> None:
        cfg_h = (PLUGIN_DIR / "DiffDriveFidelityConfig.h").read_text(encoding="utf-8")
        cfg_cpp = (PLUGIN_DIR / "DiffDriveFidelityConfig.cpp").read_text(encoding="utf-8")
        plg_h = (PLUGIN_DIR / "DiffDriveFidelityPlugin.h").read_text(encoding="utf-8")
        plg_cpp = (
            (PLUGIN_DIR / "DiffDriveFidelityPlugin.cpp").read_text(encoding="utf-8")
            + "\n"
            + (PLUGIN_DIR / "DiffDriveFidelityFaults.cpp").read_text(encoding="utf-8")
        )

        # 1. Config defaults OFF / disabled for other robots.
        self.assertRegex(cfg_h, r"double\s+max_wheel_radps\s*=\s*0\.0;")
        self.assertRegex(cfg_h, r"double\s+hold_at_dock_torque_nm\s*=\s*0\.0;")
        self.assertRegex(cfg_h, r"double\s+fault_voltage_sag_v\s*=\s*0\.0;")
        self.assertRegex(cfg_h, r"bool\s+fault_encoder_dropout\s*=\s*false;")
        self.assertRegex(cfg_h, r"bool\s+fault_overtemp_stop\s*=\s*false;")

        # 2. SDF parsing validates finiteness & >= 0.0 for all numeric tags.
        for tag in (
            "max_wheel_radps",
            "dock_hold_torque_nm",
            "hold_at_dock_torque_nm",
            "fault_voltage_sag_v",
            "fault_encoder_dropout",
            "fault_overtemp_stop",
            "fault_voltage_sag_topic",
            "fault_encoder_dropout_topic",
            "fault_overtemp_stop_topic",
        ):
            self.assertIn(f'HasElement("{tag}")', cfg_cpp, f"missing SDF parse for <{tag}>")

        # 3. Three atomic lock-free fault fields in plugin header.
        self.assertRegex(plg_h, r"std::atomic<double>\s+fault_voltage_sag_v_\{0\.0\};")
        self.assertRegex(plg_h, r"std::atomic<bool>\s+fault_encoder_dropout_\{false\};")
        self.assertRegex(plg_h, r"std::atomic<bool>\s+fault_overtemp_stop_\{false\};")

        # 4. Dedicated topic subscriptions + key-value commands on fault_topic.
        for suffix in ('"/voltage_sag_v"', '"/encoder_dropout"', '"/overtemp_stop"'):
            self.assertIn(suffix, plg_cpp, f"missing dedicated fault topic suffix {suffix}")
        for kw in ('"fault_voltage_sag_v"', '"fault_encoder_dropout"', '"fault_overtemp_stop"', '"clear_drive_faults"'):
            self.assertIn(kw, plg_cpp, f"missing key-value command {kw}")

        # 5. Live fault callbacks must be strictly lock-free (zero mutex acquisition).
        for fn_sig in (
            "bool DiffDriveFidelityPlugin::tryHandleLiveDriveFaultPayload",
            "void DiffDriveFidelityPlugin::onFaultVoltageSag",
            "void DiffDriveFidelityPlugin::onFaultEncoderDropout",
            "void DiffDriveFidelityPlugin::onFaultOvertempStop",
        ):
            body = _extract_cpp_function_body(plg_cpp, fn_sig)
            self.assertNotIn("mutex", body, f"{fn_sig} must remain lock-free (no mutex)")
            self.assertNotIn("lock_guard", body, f"{fn_sig} must remain lock-free (no lock_guard)")

        # 6. PreUpdate clamps by max_wheel_radps and clamps torque to 0.0 on fault_overtemp_stop.
        pre_body = _extract_cpp_function_body(plg_cpp, "void DiffDriveFidelityPlugin::PreUpdate")
        self.assertIn("cfg_.max_wheel_radps > 0.0", pre_body)
        self.assertIn("std::clamp(raw_tgt_l, -cfg_.max_wheel_radps, cfg_.max_wheel_radps)", pre_body)
        self.assertIn("std::clamp(raw_tgt_r, -cfg_.max_wheel_radps, cfg_.max_wheel_radps)", pre_body)
        self.assertIn("fault_overtemp_stop_.load(std::memory_order_acquire)", pre_body)
        self.assertIn("JointForceCmd>(left_joint_, {0.0})", pre_body)
        self.assertIn("JointForceCmd>(right_joint_, {0.0})", pre_body)

        # 7. PostUpdate & publishWheelState apply encoder dropout, overtemp bit, and voltage sag override.
        post_body = _extract_cpp_function_body(plg_cpp, "void DiffDriveFidelityPlugin::PostUpdate")
        self.assertIn("fault_encoder_dropout_.load(std::memory_order_acquire)", post_body)
        self.assertIn("fault_overtemp_stop_.load(std::memory_order_acquire)", post_body)
        self.assertIn("kNativeFaultOvertempBit", post_body)

        pub_body = _extract_cpp_function_body(plg_cpp, "void DiffDriveFidelityPlugin::publishWheelState")
        self.assertIn("fault_voltage_sag_v_.load(std::memory_order_acquire)", pub_body)

        reset_body = _extract_cpp_function_body(plg_cpp, "void DiffDriveFidelityPlugin::resetState")
        self.assertIn("fault_voltage_sag_v_.store(cfg_.fault_voltage_sag_v", reset_body)
        self.assertIn("fault_encoder_dropout_.store(cfg_.fault_encoder_dropout", reset_body)
        self.assertIn("fault_overtemp_stop_.store(cfg_.fault_overtemp_stop", reset_body)


class FidelityRegisterHonestyTests(unittest.TestCase):
    def test_lifter_fidelity_register_rows_valid_and_honest(self) -> None:
        matches = list((MODULE_ROOT / "adapters").glob("*/robots/ulamr_a600_vesc/FIDELITY.md"))
        self.assertEqual(len(matches), 1, f"expected 1 lifter FIDELITY.md under adapters/, got {matches}")
        text = matches[0].read_text(encoding="utf-8")

        rows: dict[str, list[str]] = {}
        for line in text.splitlines():
            if not line.startswith("| "):
                continue
            cols = [c.strip() for c in line.strip().strip("|").split("|")]
            if len(cols) == 8 and cols[0] not in ("ID", "---"):
                rows[cols[0]] = cols

        for row_id in ("A-DYN-4", "A-DYN-5", "A-DYN-7", "GZ-FIDELITY-CASTER-STRAY-POINTS", "C-FLT-2"):
            self.assertIn(row_id, rows, f"missing row {row_id} in FIDELITY.md")
            cols = rows[row_id]
            self.assertEqual(len(cols), 8)
            status_word = cols[6].split()[0]
            self.assertIn(status_word, ("SAME", "GAP", "INTENDED", "UNKNOWN"))
            self.assertIn(cols[7].split()[0], ("ROBOT", "GENERIC"))

        # Must honestly keep opt-in / unverified-on-GPU items as GAP (and A-DYN-7 as UNKNOWN).
        self.assertEqual(rows["A-DYN-4"][6].split()[0], "GAP")
        self.assertIn("max_wheel_radps", rows["A-DYN-4"][3])
        self.assertEqual(rows["A-DYN-5"][6].split()[0], "GAP")
        self.assertIn("dock_hold_torque_nm", rows["A-DYN-5"][3])
        self.assertIn("hold_at_dock_enabled", rows["A-DYN-5"][3])
        self.assertEqual(rows["GZ-FIDELITY-CASTER-STRAY-POINTS"][6].split()[0], "GAP")
        self.assertIn("caster_stray_speckles", rows["GZ-FIDELITY-CASTER-STRAY-POINTS"][3])
        self.assertEqual(rows["A-DYN-7"][6].split()[0], "UNKNOWN")
        self.assertIn("verify_lifter_smallw_creep.py", rows["A-DYN-7"][3])

        # Guard against calibration doc drift between FIDELITY.md, lifter_amr.urdf.xacro, and model.yaml.
        import yaml

        mdata = yaml.safe_load((MODULE_ROOT / "models" / "lifter_amr" / "model.yaml").read_text(encoding="utf-8"))
        wb = f"{float(mdata['geometry']['wheel_base_m']):.3f}"
        gr = f"{float(mdata['geometry']['gear_ratio']):.4f}"
        root = ET.parse(LIFTER_XACRO).getroot()
        args = {el.attrib["name"]: el.attrib.get("default", "") for el in root.findall(f"{{{XACRO_NS}}}arg")}
        max_w = f"{float(args['max_wheel_radps']):.3f}"
        self.assertIn(wb, rows["A-GEO-2"][3])
        self.assertIn(gr, rows["A-GEO-2"][2])
        self.assertIn("895", rows["A-DYN-1"][3])
        self.assertIn(max_w, rows["A-DYN-4"][3])
        self.assertIn("0.000018", rows["B-L2"][3])
        self.assertIn("1200.0", rows["B-L2"][3])


class SmallWCreepAnalysisTests(unittest.TestCase):
    def test_schedule_builder_and_yaw_unwrap(self) -> None:
        sched, windows = smallw.build_creep_pulse_schedule()
        self.assertEqual([w["w_cmd_rad_s"] for w in windows], [0.01, 0.014, 0.025, 0.05])
        self.assertTrue(all(abs(v - 0.10) < 1e-9 for v, _ in sched))
        self.assertEqual(windows[0]["pulse_start_s"], 2.0)
        self.assertEqual(windows[0]["pulse_end_s"], 4.0)
        self.assertEqual(windows[0]["settle_end_s"], 6.0)

        wrapped = [3.10, 3.13, -3.13, -3.10]
        unwrapped = smallw.unwrap_yaw_series(wrapped)
        self.assertAlmostEqual(unwrapped[-1] - unwrapped[0], 0.0831853, places=4)

    def test_pulse_metrics_detect_deadband_overshoot_and_clean_tracking(self) -> None:
        dt_s = 0.02
        ts = [i * dt_s for i in range(301)]  # 0..6.0 s; pulse [1.0, 3.0], settle [3.0, 5.0]

        # Case 1: Deadbanded response at w = 0.01 rad/s (0 turn).
        wz_db = [0.0 for _ in ts]
        yaw_db = [0.0 for _ in ts]
        m_db = smallw.measure_small_w_pulse(ts, yaw_db, wz_db, 0.01, 0.10, 1.0, 3.0, 5.0)
        self.assertTrue(m_db.deadband_detected)
        self.assertAlmostEqual(m_db.rate_gain_ratio, 0.0, places=6)
        self.assertTrue(math.isnan(m_db.lag_t50_s))

        # Case 2: Delayed ~2x overshoot at w = 0.025 rad/s (mostly post-pulse swing).
        wz_os: list[float] = []
        yaw_os: list[float] = []
        y_acc = 0.0
        for t in ts:
            if 1.5 <= t <= 3.0:
                wz = 0.025
            elif 3.0 < t <= 4.3:
                wz = 0.048
            else:
                wz = 0.0
            wz_os.append(wz)
            y_acc += wz * dt_s
            yaw_os.append(smallw.wrap_pi(y_acc))
        m_os = smallw.measure_small_w_pulse(ts, yaw_os, wz_os, 0.025, 0.10, 1.0, 3.0, 5.0)
        self.assertFalse(m_os.deadband_detected)
        self.assertGreater(m_os.yaw_overshoot_ratio, 1.8)
        self.assertGreater(m_os.post_pulse_delta_yaw_rad, 0.05)

        # Case 3: Clean 1:1 tracking at w = 0.05 rad/s with ~0.3 s first-order lag.
        wz_ok: list[float] = []
        yaw_ok: list[float] = []
        cur_wz = 0.0
        y_ok = 0.0
        alpha = 1.0 - math.exp(-dt_s / 0.30)
        for t in ts:
            u = 0.05 if (1.0 <= t <= 3.0) else 0.0
            cur_wz += alpha * (u - cur_wz)
            wz_ok.append(cur_wz)
            y_ok += cur_wz * dt_s
            yaw_ok.append(smallw.wrap_pi(y_ok))
        m_ok = smallw.measure_small_w_pulse(ts, yaw_ok, wz_ok, 0.05, 0.10, 1.0, 3.0, 5.0)
        self.assertFalse(m_ok.deadband_detected)
        self.assertAlmostEqual(m_ok.rate_gain_ratio, 1.0, delta=0.05)
        self.assertAlmostEqual(m_ok.yaw_gain_ratio, 1.0, delta=0.05)
        self.assertGreater(m_ok.lag_t50_s, 0.15)
        self.assertLess(m_ok.lag_t50_s, 0.35)

        summary = smallw.summarize_small_w_sweep([m_db, m_os, m_ok])
        self.assertAlmostEqual(summary["deadband_upper_bound_rad_s"], 0.01, places=6)
        self.assertAlmostEqual(summary["responsive_min_w_rad_s"], 0.025, places=6)
        self.assertGreater(summary["max_yaw_overshoot_ratio"], 1.8)

    def test_real_recording_loaders_and_sim_vs_real_comparison(self) -> None:
        with tempfile.TemporaryDirectory(prefix="lifter_smallw_rec_") as tmp:
            tmp_dir = Path(tmp)

            # CSV recording
            csv_path = tmp_dir / "dock.csv"
            csv_lines = ["t_s,v_cmd_mps,w_cmd_rad_s,meas_wz_rad_s"]
            for i in range(40):
                t = i * 0.02
                w = 0.025 if 0.2 <= t <= 0.6 else 0.0
                csv_lines.append(f"{t:.4f},0.10,{w:.4f},{0.9 * w:.5f}")
            csv_path.write_text("\n".join(csv_lines) + "\n", encoding="utf-8")
            rows_csv = smallw.load_real_dock_recording(csv_path)
            self.assertEqual(len(rows_csv), 40)

            # JSONL recording
            jsonl_path = tmp_dir / "dock.jsonl"
            jsonl_path.write_text(
                "\n".join(json.dumps(r) for r in rows_csv) + "\n",
                encoding="utf-8",
            )
            rows_jsonl = smallw.load_real_dock_recording(jsonl_path)
            self.assertEqual(len(rows_jsonl), 40)

            # Synthetic ADSR v1 directory (motor + IMU)
            adsr_dir = tmp_dir / "adsr_rec"
            (adsr_dir / "motor").mkdir(parents=True)
            (adsr_dir / "imu").mkdir(parents=True)
            header = b"ADSR" + b"\x00" * 60
            motor_buf = bytearray(header)
            imu_buf = bytearray(header)
            for i in range(25):
                t_us = 1_000_000 + i * 20_000
                hs_ns = 1_000_000_000 + i * 20_000_000
                w_cmd = 0.025 if 5 <= i <= 15 else 0.0
                m_pay = bytearray(128)
                struct.pack_into("<Qq6d", m_pay, 0, i, t_us, 0.10, w_cmd, 0.10, w_cmd, 0.0, 0.0)
                struct.pack_into("<ddqIH", m_pay, 64, 0.0, 1.9, t_us, 0, 0)
                struct.pack_into("<ddqIH", m_pay, 96, 0.0, 2.1, t_us, 0, 0)
                motor_buf.extend(struct.pack("<IIQqqII", 128, 0, i, hs_ns, hs_ns, 0, 0))
                motor_buf.extend(m_pay)

                i_pay = bytearray(128)
                struct.pack_into("<6d", i_pay, 0, 0.0, 0.0, 9.81, 0.0, 0.0, 0.022 if 5 <= i <= 15 else 0.0)
                imu_buf.extend(struct.pack("<IIQqqII", 128, 0, i, hs_ns, hs_ns, 0, 0))
                imu_buf.extend(i_pay)
            (adsr_dir / "motor" / "000.adsr").write_bytes(bytes(motor_buf))
            (adsr_dir / "imu" / "000.adsr").write_bytes(bytes(imu_buf))
            rows_adsr = smallw.load_real_dock_recording(adsr_dir)
            self.assertEqual(len(rows_adsr), 25)
            # IMU gyro yaw rate (0.022) overrides encoder fallback when imu/*.adsr is present.
            self.assertAlmostEqual(rows_adsr[10]["meas_wz_rad_s"], 0.022, places=6)

            # Sim vs real comparison
            rt = [r["t_s"] for r in rows_csv]
            ry = [r["meas_wz_rad_s"] for r in rows_csv]
            cw = [r["w_cmd_rad_s"] for r in rows_csv]
            # Simulated series with deadband (0.0) vs real 0.9*w
            cmp_dead = smallw.compare_sim_vs_real_series(rt, [0.0] * len(rt), rt, ry, cw, str(csv_path))
            self.assertGreater(cmp_dead.sim_vs_real_wz_rms_rad_s, 0.01)
            self.assertAlmostEqual(cmp_dead.real_deadband_fraction, 0.0, places=6)
            self.assertAlmostEqual(cmp_dead.sim_deadband_fraction, 1.0, places=6)

            # Identical series -> zero RMS & zero yaw error
            cmp_same = smallw.compare_sim_vs_real_series(rt, ry, rt, ry, cw, str(csv_path))
            self.assertAlmostEqual(cmp_same.sim_vs_real_wz_rms_rad_s, 0.0, places=9)
            self.assertAlmostEqual(cmp_same.sim_vs_real_yaw_end_err_rad, 0.0, places=9)

    def test_nan_and_empty_inputs_handled_safely(self) -> None:
        bad_m = smallw.measure_small_w_pulse([0.0, 0.1], [0.0, float("nan")], [0.0, 0.0], 0.01, 0.10, 0.0, 0.1, 0.2)
        self.assertTrue(math.isnan(bad_m.yaw_gain_ratio))
        self.assertFalse(bad_m.deadband_detected)

        bad_cmp = smallw.compare_sim_vs_real_series([], [], [], [], [])
        self.assertEqual(bad_cmp.samples, 0)
        self.assertTrue(math.isnan(bad_cmp.sim_vs_real_wz_rms_rad_s))

    def test_generic_simulator_files_remain_neutral(self) -> None:
        forbidden = (
            "agent" + "_drive",
            "ulamr" + "_a600",
            "kt" + "_powerbrains",
            "192.168." + "0.93",
            "192.168." + "0.85",
        )
        targets = (
            LIFTER_XACRO,
            CREEP_SCRIPT,
            PLUGIN_DIR / "DiffDriveFidelityConfig.h",
            PLUGIN_DIR / "DiffDriveFidelityConfig.cpp",
            PLUGIN_DIR / "DiffDriveFidelityPlugin.h",
            PLUGIN_DIR / "DiffDriveFidelityPlugin.cpp",
        )
        for path in targets:
            text_lc = path.read_text(encoding="utf-8").lower()
            for tok in forbidden:
                self.assertNotIn(tok, text_lc, f"forbidden token {tok!r} leaked into {path}")


if __name__ == "__main__":
    unittest.main()
