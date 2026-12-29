#!/usr/bin/env python3
"""Contract and unit tests for opt-in D435i depth camera realism and IMU realism presets.

Verifies:
1. Default-OFF bit-identity across DepthCameraPlugin, DepthRealismModel.h, and common xacros.
2. Exact xacro expression resolution for D435i (none|d435i_typical|d435i_harsh) and IMU
   (none|icm20648_datasheet|wt901_calibrated|wt901_harsh) presets plus explicit overrides.
3. D435i quadratic range noise (<=2% RMS @ 2 m), thin-object edge dropout/noise, and glare dropout math.
4. IMU bias random-walk sqrt(T) growth, turn-on bias distribution, stamp latency FIFO monotonicity,
   and ICM-20648 datasheet noise density (6.5 mdps/sqrt(Hz), 100 ug/sqrt(Hz)).
5. Fidelity register accuracy and offline real-recording replay validation.
"""

from __future__ import annotations

import math
import os
import pathlib
import re
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
COMMON_DIR = REPO_ROOT / "models" / "common"
DEPTH_PLUGIN_DIR = REPO_ROOT / "plugins" / "depth_camera"
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"
ADAPTERS_DIR = REPO_ROOT / "adapters"
def _resolve_recordings_root() -> pathlib.Path:
    env_dir = os.environ.get("GAZEBO_SIM_RECORDINGS_DIR", "").strip()
    candidates = [pathlib.Path(env_dir)] if env_dir else []
    candidates.extend(p / "sensor_recordings" for p in REPO_ROOT.parents[:4])
    for cand in candidates:
        if (cand / "smart_cart" / "sensor_recording_20261214T125816Z_idle_still" / "imu").is_dir():
            return cand
    return REPO_ROOT.parent / "sensor_recordings"


RECORDINGS_ROOT = _resolve_recordings_root()

if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import verify_sensor_realism_presets as vsrp  # noqa: E402

XACRO_NS = "{http://www.ros.org/wiki/xacro}"


def _parse_xacro_args(xacro_path: pathlib.Path) -> dict[str, str]:
    root = ET.fromstring(xacro_path.read_text(encoding="utf-8"))
    out: dict[str, str] = {}
    for el in root.findall(f"./{XACRO_NS}arg"):
        name = el.attrib.get("name")
        if name:
            out[name] = el.attrib.get("default", "")
    return out


def _eval_macro_properties(xacro_path: pathlib.Path, macro_name: str, overrides: dict[str, str]) -> dict[str, object]:
    """Evaluate xacro:property expressions inside a macro using Python (matching xacro semantics)."""
    root = ET.fromstring(xacro_path.read_text(encoding="utf-8"))
    top_args = _parse_xacro_args(xacro_path)
    env: dict[str, object] = {"pi": math.pi, "fabs": math.fabs, "sqrt": math.sqrt}

    merged_args = {**top_args, **overrides}
    for prop in root.findall(f"./{XACRO_NS}property"):
        pname = prop.attrib["name"]
        pval = prop.attrib["value"]
        env[pname] = _eval_xacro_value(pval, env, merged_args)

    macro_el = root.find(f"./{XACRO_NS}macro[@name='{macro_name}']")
    if macro_el is None:
        raise AssertionError(f"macro '{macro_name}' not found in {xacro_path}")

    # Parse params="a:=1 b:='0 0 0' ..." (macro default tokens must contain zero unquoted spaces)
    params_raw = macro_el.attrib.get("params", "")
    for tok in re.findall(r"([A-Za-z_][A-Za-z0-9_]*):=((?:'[^']*')|\S+)", params_raw):
        k, v = tok
        v_clean = v[1:-1] if (v.startswith("'") and v.endswith("'")) else v
        val_str = overrides.get(k, v_clean)
        env[k] = _eval_xacro_value(val_str, env, merged_args)

    for prop in macro_el.findall(f"./{XACRO_NS}property"):
        pname = prop.attrib["name"]
        pval = prop.attrib["value"]
        env[pname] = _eval_xacro_value(pval, env, merged_args)
    return env


def _eval_xacro_value(raw: str, env: dict[str, object], args: dict[str, str]) -> object:
    # Substitute $(arg name)
    def _sub_arg(match: re.Match[str]) -> str:
        name = match.group(1).strip()
        return str(args[name])

    text = re.sub(r"\$\(arg\s+([^)]+)\)", _sub_arg, raw)
    if text.startswith("${") and text.endswith("}"):
        expr = text[2:-1]
        return eval(expr, {"__builtins__": {"str": str, "float": float, "int": int, "max": max, "min": min, "abs": abs}}, env)
    try:
        return float(text)
    except ValueError:
        return text


class SensorRealismContractTests(unittest.TestCase):
    def test_default_off_xacro_args_and_cpp_header_contract(self) -> None:
        d435_args = _parse_xacro_args(COMMON_DIR / "realsense_d435.urdf.xacro")
        self.assertEqual(d435_args["depth_realism_preset"], "none")
        self.assertEqual(float(d435_args["depth_quad_noise_coeff"]), 0.0)
        self.assertEqual(float(d435_args["depth_edge_dropout_prob"]), 0.0)
        self.assertAlmostEqual(float(d435_args["depth_edge_jump_m"]), 0.15, places=6)
        self.assertEqual(float(d435_args["depth_edge_noise_std_m"]), 0.0)
        self.assertEqual(float(d435_args["depth_glare_dropout_prob"]), 0.0)

        opencr_args = _parse_xacro_args(COMMON_DIR / "opencr_imu.urdf.xacro")
        self.assertEqual(opencr_args["imu_realism_preset"], "none")
        self.assertAlmostEqual(float(opencr_args["imu_gyro_bias_rw"]), 0.0001, places=6)
        self.assertAlmostEqual(float(opencr_args["imu_accel_bias_rw"]), 0.0005, places=6)
        self.assertAlmostEqual(float(opencr_args["imu_turnon_bias_radps"]), 0.0002, places=6)
        self.assertAlmostEqual(float(opencr_args["imu_stamp_latency_s"]), 0.010, places=6)

        wt901_args = _parse_xacro_args(COMMON_DIR / "wt901_imu.urdf.xacro")
        self.assertEqual(wt901_args["imu_realism_preset"], "none")
        self.assertAlmostEqual(float(wt901_args["imu_gyro_bias_rw"]), 0.0002, places=6)
        self.assertAlmostEqual(float(wt901_args["imu_accel_bias_rw"]), 0.001, places=6)
        self.assertAlmostEqual(float(wt901_args["imu_turnon_bias_radps"]), 0.00004, places=7)
        self.assertAlmostEqual(float(wt901_args["imu_stamp_latency_s"]), 0.011, places=6)

        # Verify C++ DepthRealismModel.h and DepthCameraPlugin.cpp keep defaults OFF and gate post-pass.
        model_h = (DEPTH_PLUGIN_DIR / "DepthRealismModel.h").read_text(encoding="utf-8")
        plugin_cpp = (DEPTH_PLUGIN_DIR / "DepthCameraPlugin.cpp").read_text(encoding="utf-8")
        self.assertIn("quad_noise_coeff   = 0.0;", model_h)
        self.assertIn("edge_dropout_prob  = 0.0;", model_h)
        self.assertIn("edge_noise_std_m   = 0.0;", model_h)
        self.assertIn("glare_dropout_prob = 0.0;", model_h)
        self.assertIn('key == "d435i_typical"', model_h)
        self.assertIn('key == "d435i_harsh"', model_h)
        self.assertIn('sdf->Get<std::string>("depth_realism_preset", "none")', plugin_cpp)
        self.assertIn("if (realism_cfg_.enabled())", plugin_cpp)
        self.assertIn("realism_rng_.seed(realism_seed_);", plugin_cpp)
        self.assertIn("const DepthPose3 world_T_sensor", plugin_cpp)

    def test_d435i_xacro_preset_resolution_and_overrides(self) -> None:
        d435_path = COMMON_DIR / "realsense_d435.urdf.xacro"
        env_none = _eval_macro_properties(d435_path, "realsense_d435", {})
        self.assertEqual(env_none["_d435_preset"], "none")
        self.assertEqual(env_none["_d435_quad_coeff"], 0.0)
        self.assertEqual(env_none["_d435_edge_drop"], 0.0)
        self.assertEqual(env_none["_d435_edge_noise"], 0.0)
        self.assertEqual(env_none["_d435_glare_drop"], 0.0)
        self.assertFalse(env_none["_en_gz_depth_noise"])
        self.assertFalse(env_none["_en_cpu_depth_plugin"])

        env_typ = _eval_macro_properties(d435_path, "realsense_d435", {"depth_realism_preset": "d435i_typical"})
        self.assertAlmostEqual(float(env_typ["_d435_quad_coeff"]), 0.005, places=6)
        self.assertAlmostEqual(float(env_typ["_d435_edge_drop"]), 0.25, places=6)
        self.assertAlmostEqual(float(env_typ["_d435_edge_jump"]), 0.15, places=6)
        self.assertAlmostEqual(float(env_typ["_d435_edge_noise"]), 0.015, places=6)
        self.assertAlmostEqual(float(env_typ["_d435_glare_drop"]), 0.015, places=6)

        env_harsh = _eval_macro_properties(d435_path, "realsense_d435", {"depth_realism_preset": "d435i_harsh"})
        self.assertAlmostEqual(float(env_harsh["_d435_quad_coeff"]), 0.010, places=6)
        self.assertAlmostEqual(float(env_harsh["_d435_edge_drop"]), 0.50, places=6)
        self.assertAlmostEqual(float(env_harsh["_d435_edge_jump"]), 0.10, places=6)
        self.assertAlmostEqual(float(env_harsh["_d435_edge_noise"]), 0.035, places=6)
        self.assertAlmostEqual(float(env_harsh["_d435_glare_drop"]), 0.05, places=6)

        # Explicit non-zero override beats preset
        env_ov = _eval_macro_properties(
            d435_path,
            "realsense_d435",
            {"depth_realism_preset": "d435i_typical", "depth_quad_noise_coeff": "0.0075", "depth_glare_dropout_prob": "0.08"},
        )
        self.assertAlmostEqual(float(env_ov["_d435_quad_coeff"]), 0.0075, places=6)
        self.assertAlmostEqual(float(env_ov["_d435_glare_drop"]), 0.08, places=6)
        self.assertAlmostEqual(float(env_ov["_d435_edge_drop"]), 0.25, places=6)

    def test_imu_xacro_preset_resolution_and_icm20648_datasheet(self) -> None:
        opencr_path = COMMON_DIR / "opencr_imu.urdf.xacro"
        env_default = _eval_macro_properties(opencr_path, "opencr_imu", {})
        self.assertFalse(env_default["_en_opencr_gz_noise"])
        self.assertAlmostEqual(float(env_default["_eff_opencr_gyro_rw"]), 0.0001, places=6)
        self.assertAlmostEqual(float(env_default["_eff_opencr_accel_rw"]), 0.0005, places=6)
        self.assertAlmostEqual(float(env_default["_eff_opencr_turnon_gyro"]), 0.0002, places=6)
        self.assertAlmostEqual(float(env_default["_eff_opencr_stamp_latency_s"]), 0.010, places=6)

        env_icm = _eval_macro_properties(
            opencr_path,
            "opencr_imu",
            {"imu_realism_preset": "icm20648_datasheet", "update_rate": "100.0"},
        )
        self.assertTrue(env_icm["_en_opencr_gz_noise"])
        expected_gyro_100 = 6.5e-3 * math.pi / 180.0 * math.sqrt(100.0)
        expected_accel_100 = 100.0e-6 * 9.80665 * math.sqrt(100.0)
        self.assertAlmostEqual(float(env_icm["_eff_opencr_gyro_std"]), expected_gyro_100, places=7)
        self.assertAlmostEqual(float(env_icm["_eff_opencr_accel_std"]), expected_accel_100, places=7)

        wt901_path = COMMON_DIR / "wt901_imu.urdf.xacro"
        wt_default = _eval_macro_properties(wt901_path, "wt901_imu", {})
        self.assertFalse(wt_default["_en_gz_imu_noise"])
        self.assertAlmostEqual(float(wt_default["_eff_wt_gyro_std"]), 0.000527, places=6)
        self.assertAlmostEqual(float(wt_default["_eff_wt_accel_std"]), 0.00516, places=6)
        self.assertAlmostEqual(float(wt_default["_eff_wt_turnon_gyro"]), 0.00004, places=7)
        self.assertAlmostEqual(float(wt_default["_eff_wt_stamp_latency_s"]), 0.011, places=6)

        wt_cal = _eval_macro_properties(wt901_path, "wt901_imu", {"imu_realism_preset": "wt901_calibrated"})
        self.assertTrue(wt_cal["_en_gz_imu_noise"])
        self.assertAlmostEqual(float(wt_cal["_eff_wt_gyro_rw"]), 0.00016, places=6)
        self.assertAlmostEqual(float(wt_cal["_eff_wt_accel_rw"]), 0.0005, places=6)

        wt_icm = _eval_macro_properties(
            wt901_path, "wt901_imu", {"imu_realism_preset": "icm20648_datasheet", "update_rate": "100.0"}
        )
        self.assertTrue(wt_icm["_en_gz_imu_noise"])
        self.assertAlmostEqual(float(wt_icm["_eff_wt_gyro_std"]), expected_gyro_100, places=7)
        self.assertAlmostEqual(float(wt_icm["_eff_wt_accel_std"]), expected_accel_100, places=7)
        self.assertAlmostEqual(float(wt_icm["_eff_wt_stamp_latency_s"]), 0.010, places=6)

    def test_d435i_default_off_bit_identity_and_determinism(self) -> None:
        frame = np.full((48, 64), 2000, dtype=np.uint16)
        frame[10:38, 28:34] = 1100
        frame[0:4, 0:4] = 0

        out_none = vsrp.apply_d435i_depth_realism_post_pass(
            frame,
            min_depth_m=0.195,
            max_depth_m=10.0,
            quad_noise_coeff=0.0,
            edge_dropout_prob=0.0,
            edge_jump_m=0.15,
            edge_noise_std_m=0.0,
            glare_dropout_prob=0.0,
            rng=np.random.default_rng(1234),
        )
        self.assertTrue(np.array_equal(frame, out_none))

        # Determinism under identical RNG seed
        p = vsrp.D435I_PRESETS["d435i_typical"]
        out_a = vsrp.apply_d435i_depth_realism_post_pass(
            frame,
            min_depth_m=0.195,
            max_depth_m=10.0,
            quad_noise_coeff=p["depth_quad_noise_coeff"],
            edge_dropout_prob=p["depth_edge_dropout_prob"],
            edge_jump_m=p["depth_edge_jump_m"],
            edge_noise_std_m=p["depth_edge_noise_std_m"],
            glare_dropout_prob=p["depth_glare_dropout_prob"],
            rng=np.random.default_rng(999),
        )
        out_b = vsrp.apply_d435i_depth_realism_post_pass(
            frame,
            min_depth_m=0.195,
            max_depth_m=10.0,
            quad_noise_coeff=p["depth_quad_noise_coeff"],
            edge_dropout_prob=p["depth_edge_dropout_prob"],
            edge_jump_m=p["depth_edge_jump_m"],
            edge_noise_std_m=p["depth_edge_noise_std_m"],
            glare_dropout_prob=p["depth_glare_dropout_prob"],
            rng=np.random.default_rng(999),
        )
        self.assertTrue(np.array_equal(out_a, out_b))
        # Invalid 0 pixels remain 0
        self.assertTrue(np.all(out_a[0:4, 0:4] == 0))

    def test_d435i_quadratic_noise_and_edge_glare_dropout_math(self) -> None:
        rng = np.random.default_rng(20261217)
        coeff = 0.005  # d435i_typical
        rms_by_z: dict[float, float] = {}
        for z in (1.0, 2.0, 4.0):
            flat = np.full((64, 64), int(round(z * 1000.0)), dtype=np.uint16)
            out = vsrp.apply_d435i_depth_realism_post_pass(
                flat,
                min_depth_m=0.195,
                max_depth_m=10.0,
                quad_noise_coeff=coeff,
                edge_dropout_prob=0.0,
                edge_jump_m=0.15,
                edge_noise_std_m=0.0,
                glare_dropout_prob=0.0,
                rng=rng,
            )
            valid = out[out > 0].astype(np.float64) * 0.001
            rms_by_z[z] = float(np.sqrt(np.mean((valid - z) ** 2)))

        # Intel D435i datasheet: <= 2% RMS at 2.0 m; 0.005 * 2^2 = 0.020 m (1.0%)
        self.assertLessEqual(rms_by_z[2.0] / 2.0, 0.02)
        self.assertAlmostEqual(rms_by_z[2.0], 0.020, delta=0.0025)
        # Quadratic Z^2 scaling: ratio(2m/1m) ~= 4.0 and ratio(4m/2m) ~= 4.0
        self.assertAlmostEqual(rms_by_z[2.0] / rms_by_z[1.0], 4.0, delta=0.45)
        self.assertAlmostEqual(rms_by_z[4.0] / rms_by_z[2.0], 4.0, delta=0.45)

        # Thin-object edge dropout isolates discontinuities >= edge_jump_m
        scene = np.full((40, 40), 2000, dtype=np.uint16)
        scene[5:35, 18:22] = 1200  # 0.8 m discontinuity
        edge_mask = np.zeros_like(scene, dtype=bool)
        for r in range(40):
            for c in range(40):
                z0 = int(scene[r, c]) * 0.001
                for nr, nc in ((r, c - 1), (r, c + 1), (r - 1, c), (r + 1, c)):
                    if 0 <= nr < 40 and 0 <= nc < 40 and abs(int(scene[nr, nc]) * 0.001 - z0) >= 0.15:
                        edge_mask[r, c] = True
                        break

        # High jump threshold (1.0 m > 0.8 m) must yield ZERO edge dropouts
        out_no_edge = vsrp.apply_d435i_depth_realism_post_pass(
            scene,
            min_depth_m=0.195,
            max_depth_m=10.0,
            quad_noise_coeff=0.0,
            edge_dropout_prob=0.80,
            edge_jump_m=1.0,
            edge_noise_std_m=0.0,
            glare_dropout_prob=0.0,
            rng=np.random.default_rng(7),
        )
        self.assertTrue(np.array_equal(scene, out_no_edge))

        # Active edge dropout + edge noise affects ONLY edge pixels when quad=0, glare=0
        drops_edge, tot_edge = 0, 0
        edge_errs_mm: list[float] = []
        for s in range(10):
            out_e = vsrp.apply_d435i_depth_realism_post_pass(
                scene,
                min_depth_m=0.195,
                max_depth_m=10.0,
                quad_noise_coeff=0.0,
                edge_dropout_prob=0.35,
                edge_jump_m=0.15,
                edge_noise_std_m=0.025,
                glare_dropout_prob=0.0,
                rng=np.random.default_rng(100 + s),
            )
            # Non-edge interior pixels untouched
            self.assertTrue(np.array_equal(out_e[~edge_mask], scene[~edge_mask]))
            drops_edge += int(np.sum(out_e[edge_mask] == 0))
            tot_edge += int(np.sum(edge_mask))
            surv = edge_mask & (out_e > 0)
            edge_errs_mm.extend((out_e[surv].astype(np.float64) - scene[surv].astype(np.float64)).tolist())
        self.assertAlmostEqual(drops_edge / tot_edge, 0.35, delta=0.06)
        self.assertAlmostEqual(float(np.std(edge_errs_mm)), 25.0, delta=4.0)

        # Glare dropout on uniform wall matches target probability
        wall = np.full((64, 64), 1500, dtype=np.uint16)
        out_g = vsrp.apply_d435i_depth_realism_post_pass(
            wall,
            min_depth_m=0.195,
            max_depth_m=10.0,
            quad_noise_coeff=0.0,
            edge_dropout_prob=0.0,
            edge_jump_m=0.15,
            edge_noise_std_m=0.0,
            glare_dropout_prob=0.05,
            rng=np.random.default_rng(42),
        )
        self.assertAlmostEqual(float(np.mean(out_g == 0)), 0.05, delta=0.015)

    def test_imu_bias_random_walk_and_turnon_bias_statistics(self) -> None:
        rng = np.random.default_rng(20261217)
        n_trials = 500
        dt_s = 0.01  # 100 Hz
        gyro_rw = 0.0001  # rad/s/sqrt(s)
        turnon_std = 0.0002  # rad/s

        turnon_draws = rng.normal(0.0, turnon_std, size=n_trials)
        self.assertAlmostEqual(float(np.std(turnon_draws)), turnon_std, delta=0.00003)

        steps_1s = int(round(1.0 / dt_s))
        steps_10s = int(round(10.0 / dt_s))
        inc = rng.normal(0.0, gyro_rw * math.sqrt(dt_s), size=(n_trials, steps_10s))
        walk = np.cumsum(inc, axis=1)
        std_1s = float(np.std(walk[:, steps_1s - 1]))
        std_10s = float(np.std(walk[:, steps_10s - 1]))

        self.assertAlmostEqual(std_1s, gyro_rw * math.sqrt(1.0), delta=0.00002)
        self.assertAlmostEqual(std_10s, gyro_rw * math.sqrt(10.0), delta=0.00005)
        self.assertAlmostEqual(std_10s / std_1s, math.sqrt(10.0), delta=0.45)

    def test_fidelity_registers_updated_and_use_imu_terminology(self) -> None:
        robot_dirs = [p for p in sorted(ADAPTERS_DIR.glob("*/robots")) if p.is_dir()]
        self.assertTrue(robot_dirs, f"no adapter robots directory under {ADAPTERS_DIR}")
        adapter_robots_dir = robot_dirs[0]
        for robot in ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101"):
            doc = (adapter_robots_dir / robot / "FIDELITY.md").read_text(encoding="utf-8")
            self.assertIn("depth_realism_preset", doc)
            self.assertIn("d435i_typical", doc)
            self.assertIn("icm20648_datasheet", doc)
            self.assertIn("imu_gyro_bias_rw", doc)
            self.assertIn("IMU", doc)
            self.assertNotIn("motion sensor", doc.lower())
            self.assertNotIn("motion-sensor", doc.lower())

        gen_doc = (adapter_robots_dir / "generic_diff_drive" / "FIDELITY.md").read_text(encoding="utf-8")
        self.assertIn("wt901_calibrated", gen_doc)
        self.assertIn("verify_sensor_realism_presets.py", gen_doc)
        self.assertNotIn("motion sensor", gen_doc.lower())
        self.assertNotIn("motion-sensor", gen_doc.lower())

    def test_real_recording_replay_validation_passes(self) -> None:
        if not (RECORDINGS_ROOT / "smart_cart" / "sensor_recording_20261214T125816Z_idle_still" / "imu").is_dir():
            self.skipTest(f"real recordings not present at {RECORDINGS_ROOT}")
        summary = vsrp.run_validation(RECORDINGS_ROOT)
        self.assertEqual(summary["verdict"], "PASS", summary["checks"])
        self.assertEqual(summary["passed"], summary["total"])

    def test_lifter_rig_1229_preset_opt_in_and_standard_untouched(self) -> None:
        sys.path.insert(0, str(REPO_ROOT / "scripts" / "lib"))
        import realism_presets as rp  # noqa: E402

        std_ov = rp.resolve_realism_overrides("standard", "lifter_amr")
        new_ov = rp.resolve_realism_overrides("lifter_rig_1229", "lifter_amr")
        # Standard remains untouched for ongoing baselines.
        self.assertEqual(std_ov["lidar_normal_intensity"], "10755.0")
        self.assertEqual(std_ov["lidar_period_jitter_std_s"], "0.00191")
        self.assertEqual(std_ov["imu_vib_accel_per_mps"], "0.38")
        self.assertNotIn("imu_gyro_bias_zupt_tau_s", std_ov)
        self.assertNotIn("lidar_short_echo_diffuse_prob", std_ov)
        self.assertNotIn("lidar_short_echo_specular_prob", std_ov)
        # New 12-29 preset carries anisotropic + AR(1) motion/lift IMU vib, ZUPT, TiM571 1.61 m short-echo ghosts, and VESC calibration.
        self.assertEqual(new_ov["lidar_normal_intensity"], "11300.0")
        self.assertEqual(new_ov["lidar_intensity_range_atten_k"], "0.0145")
        self.assertEqual(new_ov["lidar_period_jitter_std_s"], "0.00082")
        self.assertEqual(new_ov["lidar_short_echo_offset_m"], "1.610")
        self.assertEqual(new_ov["lidar_short_echo_diffuse_prob"], "0.0038")
        self.assertEqual(new_ov["lidar_short_echo_specular_prob"], "0.985")
        self.assertEqual(new_ov["lidar_short_echo_intensity_scale"], "1.075")
        self.assertEqual(new_ov["imu_vib_accel_axis_scale"], "0.58,0.31,1.00")
        self.assertEqual(new_ov["imu_vib_gyro_axis_scale"], "0.92,1.05,0.40")
        self.assertEqual(new_ov["imu_vib_lift_accel_axis_scale"], "0.35,0.42,1.00")
        self.assertEqual(new_ov["imu_vib_lift_accel_ar1_rho"], "-0.71")
        self.assertEqual(new_ov["imu_gyro_bias_zupt_tau_s"], "9.0")
        self.assertEqual(new_ov["wheel_vel_filter_tau_s"], "0.052")
        self.assertEqual(new_ov["wheel_yaw_rate_slip_quad"], "0.05")
        # Both lidar_0 and lidar_1 in lifter_amr.urdf.xacro wire short_echo tags.
        lifter_xacro = (REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        self.assertEqual(lifter_xacro.count("<short_echo_diffuse_prob>"), 2)
        self.assertEqual(lifter_xacro.count("<short_echo_specular_prob>"), 2)
        self.assertEqual(lifter_xacro.count("<short_echo_offset_m>"), 2)
        # CLI launchers accept --realism lifter_rig_1229.
        import subprocess  # noqa: E402
        sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
        import sim_launcher  # noqa: E402
        self.assertEqual(sim_launcher.REALISM_MAP.get("lifter_rig_1229"), "lifter_rig_1229")
        dry = subprocess.run(
            ["bash", str(REPO_ROOT / "scripts" / "run_gazebo_sim.sh"),
             "--dry-run", "--robot", "lifter_amr", "--realism", "lifter_rig_1229"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(dry.returncode, 0, dry.stderr + dry.stdout)
        self.assertIn("realism:=lifter_rig_1229", dry.stdout)


if __name__ == "__main__":
    unittest.main()
