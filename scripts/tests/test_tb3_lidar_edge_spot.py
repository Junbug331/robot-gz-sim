#!/usr/bin/env python3
"""Contract tests for TB3 (LDS-01) opt-in finite-spot LiDAR edge model & Smart-Cart (STL-27L) default-OFF parity."""
from __future__ import annotations

import math
import pathlib
import random
import shutil
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

SIM_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = SIM_ROOT / "models"
BRIDGE_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
SCRIPTS_DIR = BRIDGE_DIR / "scripts"
LAUNCH_DIR = BRIDGE_DIR / "launch"

for p in (str(SCRIPTS_DIR), str(LAUNCH_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import gpu_lidar_composer_util as glcu  # noqa: E402
import gpu_lidar_realism as glr  # noqa: E402


TB3_ROBOTS = ("tb3_pi_omx", "tb3_pi_so101", "tb3_burger_omx")


def _expand_xacro(xacro_path: pathlib.Path, *args: str) -> ET.Element:
    xacro_bin = shutil.which("xacro")
    if not xacro_bin:
        raise unittest.SkipTest("xacro binary not available on PATH")
    res = subprocess.run([xacro_bin, str(xacro_path), *args], capture_output=True, text=True, check=True)
    return ET.fromstring(res.stdout)


def _find_swept_lidar_plugin(root: ET.Element) -> ET.Element:
    for plugin in root.iter("plugin"):
        if "SweptLidarPlugin" in plugin.attrib.get("name", ""):
            return plugin
    raise AssertionError("SweptLidarPlugin not found in expanded URDF")


class TestTb3LidarEdgeSpotContract(unittest.TestCase):
    def test_tb3_robots_default_off_and_per_scanner_opt_in(self) -> None:
        for robot in TB3_ROBOTS:
            xacro = MODELS_DIR / robot / f"{robot}.urdf.xacro"
            with self.subTest(robot=robot, mode="default"):
                root = _expand_xacro(xacro)
                plug = _find_swept_lidar_plugin(root)
                self.assertEqual(plug.findtext("edge_spot_enabled"), "false")
                self.assertAlmostEqual(float(plug.findtext("edge_spot_half_div_rad")), 0.0175, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_half_aperture_m")), 0.0040, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_jump_m")), 0.30, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_u_cutoff")), 2.10, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_peak_prob")), 0.175, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_sigma_u")), 1.60, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_temporal_corr")), 0.10, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_val_temporal_corr")), 0.15, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_prob_near")), 0.032, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_walk_min_m")), 0.10, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_walk_max_m")), 0.28, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_refl_log_mean")), 0.75, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_refl_log_std")), 1.95, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_motion_v_mps")), 0.05, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_motion_w_radps")), 0.15, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_stationary_prob_scale")), 1.0, places=6)

            with self.subTest(robot=robot, mode="global_on"):
                root = _expand_xacro(xacro, "lidar_edge_spot_enabled:=true")
                plug = _find_swept_lidar_plugin(root)
                self.assertEqual(plug.findtext("edge_spot_enabled"), "true")

            with self.subTest(robot=robot, mode="per_scanner_on"):
                root = _expand_xacro(xacro, "lidar_0_edge_spot_enabled:=true")
                plug = _find_swept_lidar_plugin(root)
                self.assertEqual(plug.findtext("edge_spot_enabled"), "true")

            with self.subTest(robot=robot, mode="per_scanner_override_off"):
                root = _expand_xacro(xacro, "lidar_edge_spot_enabled:=true", "lidar_0_edge_spot_enabled:=false")
                plug = _find_swept_lidar_plugin(root)
                self.assertEqual(plug.findtext("edge_spot_enabled"), "false")

            with self.subTest(robot=robot, mode="zero_noise_guard"):
                root = _expand_xacro(xacro, "lidar_edge_spot_enabled:=true", "lidar_noise_std_m:=0.0")
                plug = _find_swept_lidar_plugin(root)
                self.assertEqual(plug.findtext("edge_spot_enabled"), "false")

    def test_smart_cart_keeps_finite_spot_edge_off(self) -> None:
        xacro = MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro"
        root = _expand_xacro(xacro)
        plug = _find_swept_lidar_plugin(root)
        val = plug.findtext("edge_spot_enabled")
        self.assertIn(val, (None, "false"))

    def test_lifter_defaults_finite_spot_edge_on_with_off_and_zero_noise_overrides(self) -> None:
        xacro = MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro"
        root_default = _expand_xacro(xacro)
        plugs_default = [p for p in root_default.iter("plugin") if "SweptLidarPlugin" in p.attrib.get("name", "")]
        self.assertEqual(len(plugs_default), 2)
        for p in plugs_default:
            self.assertEqual(p.findtext("edge_spot_enabled"), "true")

        root_off = _expand_xacro(xacro, "lidar_edge_spot_enabled:=false")
        for p in (p for p in root_off.iter("plugin") if "SweptLidarPlugin" in p.attrib.get("name", "")):
            self.assertEqual(p.findtext("edge_spot_enabled"), "false")

        root_zero = _expand_xacro(xacro, "lidar_noise_std_m:=0.0")
        for p in (p for p in root_zero.iter("plugin") if "SweptLidarPlugin" in p.attrib.get("name", "")):
            self.assertEqual(p.findtext("edge_spot_enabled"), "false")

    def test_gpu_composer_uses_lds01_defaults_for_tb3_and_defaults_on_for_lifter(self) -> None:
        from launch_lib import sensor_nodes

        class _FakeLC:
            def __init__(self, name: str):
                self._name = name

            def perform(self, ctx: dict) -> str:
                return str(ctx.get(self._name, ""))

        class _FakeNode:
            def __init__(self, **kwargs):
                self.kwargs = kwargs

        class _FakeExec:
            def __init__(self, cmd, output="screen"):
                self.cmd = list(cmd)

        def _run_build(robot: str, ctx_overrides: dict, *, noise_std_m: float = 0.005) -> list[str]:
            from launch_lib.model_loader import load_robot_kinematics

            kin = load_robot_kinematics(robot, str(MODELS_DIR))
            sensor_opts = {
                "use_gpu_lidar": True,
                "enable_lidar_1": "false",
                "gpu_lidar_sub_sweeps": 10,
                "lidar_noise_std_m": noise_std_m,
                "bind_host": "127.0.0.1",
                "realism_overrides": {},
            }
            xacro_path = str(MODELS_DIR / robot / f"{robot}.urdf.xacro")
            launch_file = str(LAUNCH_DIR / "generic_diff_drive_sim.launch.py")
            acts = sensor_nodes.build_gpu_lidar_actions(
                ctx_overrides, kin, {"lidar_0": 123, "lidar_1": 124}, sensor_opts,
                xacro_path, True, False, launch_file,
                LaunchConfiguration=_FakeLC, Node=_FakeNode, ExecuteProcess=_FakeExec,
                get_package_share_directory=lambda _: str(BRIDGE_DIR),
            )
            execs = [a for a in acts if isinstance(a, _FakeExec)]
            self.assertEqual(len(execs), 1)
            return execs[0].cmd

        def _flag_val(cmd: list[str], flag: str) -> str:
            idx = cmd.index(flag)
            return cmd[idx + 1]

        tb3_off = _run_build("tb3_pi_omx", {})
        self.assertNotIn("--edge-spot-enabled", tb3_off)
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-half-div-rad"), "0.0175")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-peak-prob"), "0.175")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-temporal-corr"), "0.10")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-val-temporal-corr"), "0.15")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-short-prob-near"), "0.032")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-refl-log-mean"), "0.75")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-refl-log-std"), "1.95")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-short-motion-v-mps"), "0.05")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-short-motion-w-radps"), "0.15")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-stationary-prob-scale"), "1.0")

        tb3_on = _run_build("tb3_pi_omx", {"lidar_edge_spot_enabled": "true"})
        self.assertIn("--edge-spot-enabled", tb3_on)

        lifter_default = _run_build("lifter_amr", {})
        self.assertIn("--edge-spot-enabled", lifter_default)
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-half-div-rad"), "0.0072")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-peak-prob"), "0.70")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-temporal-corr"), "0.88")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-val-temporal-corr"), "0.96")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-refl-log-mean"), "-0.8")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-refl-log-std"), "1.2")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-short-motion-v-mps"), "0.0")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-short-motion-w-radps"), "0.0")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-stationary-prob-scale"), "1.0")

        lifter_explicit_off = _run_build("lifter_amr", {"lidar_edge_spot_enabled": "false"})
        self.assertNotIn("--edge-spot-enabled", lifter_explicit_off)

        lifter_zero_noise = _run_build("lifter_amr", {}, noise_std_m=0.0)
        self.assertNotIn("--edge-spot-enabled", lifter_zero_noise)

        cart_default = _run_build("trolley_cart", {})
        self.assertNotIn("--edge-spot-enabled", cart_default)

    def test_lds01_physics_stats_match_real_fit_and_holdout_and_off_is_zero_draw(self) -> None:
        lds01_kw = dict(
            min_range_m=0.12,
            max_range_m=3.5,
            edge_spot_half_div_rad=0.0175,
            edge_spot_half_aperture_m=0.0040,
            edge_spot_jump_m=0.30,
            edge_spot_u_cutoff=2.10,
            edge_spot_peak_prob=0.22,
            edge_spot_sigma_u=1.60,
            edge_spot_temporal_corr=0.15,
            edge_spot_short_prob_near=0.20,
            edge_spot_short_walk_min_m=0.10,
            edge_spot_short_walk_max_m=0.28,
            edge_spot_refl_log_mean=0.75,
            edge_spot_refl_log_std=1.95,
        )
        n = 360
        dtheta = 2.0 * math.pi / n
        base = np.full(n, 2.8, dtype=np.float32)
        objs = [
            (20, 45, 0.70, 1.30),
            (80, 105, 1.00, 1.80),
            (140, 165, 1.25, 2.10),
            (200, 225, 1.55, 2.25),
            (260, 285, 1.80, 2.60),
            (310, 335, 0.85, 1.60),
        ]
        for a, b, rn, rf in objs:
            base[a:b] = rn
            base[b:b + 15] = rf
            base[a - 15:a] = rf

        # OFF must consume zero RNG draws and leave ranges bit-identical
        rng_a = np.random.default_rng(12345)
        rng_b = np.random.default_rng(12345)
        st_off = glr.FiniteSpotEdgeState()
        r_copy = base.copy()
        glr.apply_finite_spot_edge_pass(r_copy, dtheta, st_off, rng_a, edge_spot_enabled=False, **lds01_kw)
        np.testing.assert_array_equal(r_copy, base)
        self.assertEqual(float(rng_a.random()), float(rng_b.random()))

        # ON must match real LDS-01 FIT + HOLD-OUT statistics
        rng = np.random.default_rng(42)
        st = glr.FiniteSpotEdgeState()
        edge_opp = 0
        bet_st1 = 0
        bet_st2 = 0
        sho_tot = 0
        bet_fracs = []
        p11_num = 0
        p11_den = 0
        prev_mod = np.zeros(n, dtype=bool)
        interior_fires = 0

        for t in range(800):
            r = base.copy()
            glr.apply_finite_spot_edge_pass(r, dtheta, st, rng, edge_spot_enabled=True, **lds01_kw)
            mod = np.abs(r - base) > 1e-4
            # Flat interior beams (e.g. indices 25..40 on object 0) must never fire
            interior_fires += int(np.sum(mod[25:40]))
            if t > 0:
                p11_num += int(np.sum(prev_mod & mod))
                p11_den += int(np.sum(prev_mod))
            prev_mod = mod
            for a, b, rn, rf in objs:
                for edge_i, d in ((a, -1), (b - 1, 1)):
                    edge_opp += 1
                    for st_k in (1, 2):
                        j = edge_i + d * st_k
                        if not mod[j]:
                            continue
                        val = float(r[j])
                        if val < rn - 0.05:
                            sho_tot += 1
                        elif rn + 0.05 < val < rf - 0.05:
                            if st_k == 1:
                                bet_st1 += 1
                            else:
                                bet_st2 += 1
                            bet_fracs.append((val - rn) / (rf - rn))

        self.assertEqual(interior_fires, 0)
        bet_pct = 100.0 * (bet_st1 + bet_st2) / edge_opp
        sho_pct = 100.0 * sho_tot / edge_opp
        st1_share = 100.0 * bet_st1 / max(1, bet_st1 + bet_st2)
        p11 = p11_num / max(1, p11_den)
        med_frac = float(np.median(bet_fracs))

        # Bounds calibrated from real LDS-01 FIT (065459Z, 070127Z, 054835_map) & HOLD-OUT (070129)
        self.assertGreaterEqual(bet_pct, 14.0)
        self.assertLessEqual(bet_pct, 24.0)
        self.assertGreaterEqual(st1_share, 80.0)
        self.assertGreaterEqual(sho_pct, 1.0)
        self.assertLessEqual(sho_pct, 4.5)
        self.assertGreaterEqual(p11, 0.15)
        self.assertLessEqual(p11, 0.32)
        self.assertGreaterEqual(med_frac, 0.35)
        self.assertLessEqual(med_frac, 0.55)

    def test_lds01_motion_gating_matches_real_standing_and_moving(self) -> None:
        from gpu_lidar_swept_composer import RollingShutterLidarComposer

        lds01_kw = dict(
            min_range_m=0.12,
            max_range_m=3.5,
            edge_spot_half_div_rad=0.0175,
            edge_spot_half_aperture_m=0.0040,
            edge_spot_jump_m=0.30,
            edge_spot_u_cutoff=2.10,
            edge_spot_peak_prob=0.175,
            edge_spot_sigma_u=1.60,
            edge_spot_temporal_corr=0.10,
            edge_spot_val_temporal_corr=0.15,
            edge_spot_short_prob_near=0.032,
            edge_spot_short_walk_min_m=0.10,
            edge_spot_short_walk_max_m=0.28,
            edge_spot_refl_log_mean=0.75,
            edge_spot_refl_log_std=1.95,
            edge_spot_short_motion_v_mps=0.05,
            edge_spot_short_motion_w_radps=0.15,
            edge_spot_stationary_prob_scale=1.0,
        )
        n = 360
        dtheta = 2.0 * math.pi / n
        base = np.full(n, 2.8, dtype=np.float32)
        objs = [
            (20, 45, 0.70, 1.30),
            (80, 105, 1.00, 1.80),
            (140, 165, 1.25, 2.10),
            (200, 225, 1.55, 2.25),
            (260, 285, 1.80, 2.60),
            (310, 335, 0.85, 1.60),
        ]
        for a, b, rn, rf in objs:
            base[a:b] = rn
            base[b:b + 15] = rf
            base[a - 15:a] = rf

        def _measure_pass(v_mps: float, w_radps: float, n_scans: int = 1000) -> tuple[float, float, int]:
            rng = np.random.default_rng(20261224)
            st = glr.FiniteSpotEdgeState()
            edge_opp = 0
            sho = 0
            bet = 0
            beam_sho = np.zeros((n, n_scans), dtype=np.int32)
            for s in range(n_scans):
                r = base.copy()
                glr.apply_finite_spot_edge_pass(
                    r, dtheta, st, rng, edge_spot_enabled=True,
                    linear_speed_mps=v_mps, angular_speed_radps=w_radps, **lds01_kw
                )
                for a, b, rn, rf in objs:
                    for edge_i, d in ((a, -1), (b - 1, 1)):
                        edge_opp += 1
                        for st_k in (1, 2):
                            j = edge_i + d * st_k
                            if abs(float(r[j]) - float(base[j])) <= 1e-4:
                                continue
                            val = float(r[j])
                            if val < rn - 0.05:
                                sho += 1
                                beam_sho[j, s] = 1
                            elif rn + 0.05 < val < rf - 0.05:
                                bet += 1
            cs = np.cumsum(np.pad(beam_sho, ((0, 0), (1, 0))), axis=1)
            max_in_10 = int((cs[:, 10:] - cs[:, :-10]).max())
            return 100.0 * sho / edge_opp, 100.0 * bet / edge_opp, max_in_10

        # 1000 stationary scans with TB3 LDS-01 defaults (peak=0.175, stationary_scale=1.0, short_near=0.032):
        # rare SHORT (~0.2..0.6% per clean edge = ~0.25..0.35% per middle+far reading),
        # realistic false BETWEEN (~12..19% per clean far-side edge = ~6.5..9% per middle-beam reading),
        # and NO multi-second spells (max SHORT in any 10 scans <= 3).
        sho_rest, bet_rest, max10_rest = _measure_pass(0.0, 0.0, 1000)
        self.assertGreaterEqual(sho_rest, 0.15)
        self.assertLessEqual(sho_rest, 0.65)
        self.assertGreaterEqual(bet_rest, 12.0)
        self.assertLessEqual(bet_rest, 19.0)
        self.assertLessEqual(max10_rest, 3)

        # Stationary and moving rates match when stationary_prob_scale=1.0 (no arbitrary halving at rest).
        sho_lin, bet_lin, _ = _measure_pass(0.15, 0.0, 1000)
        self.assertAlmostEqual(sho_lin, sho_rest, places=6)
        self.assertAlmostEqual(bet_lin, bet_rest, places=6)

        sho_rot, bet_rot, _ = _measure_pass(0.0, 0.40, 1000)
        self.assertAlmostEqual(sho_rot, sho_rest, places=6)
        self.assertAlmostEqual(bet_rot, bet_rest, places=6)

        # Opt-in stationary_prob_scale=0.50 still gates stationary scans cleanly when explicitly requested.
        lds01_kw["edge_spot_stationary_prob_scale"] = 0.50
        _sho_h, bet_half_rest, _ = _measure_pass(0.0, 0.0, 1000)
        _sho_m, bet_half_move, _ = _measure_pass(0.15, 0.0, 1000)
        self.assertGreater(bet_half_move, bet_half_rest * 1.4)
        lds01_kw["edge_spot_stationary_prob_scale"] = 1.0

        # End-to-end RollingShutterLidarComposer pose-delta gating check (opt-in stationary_prob_scale=0.50)
        cfg = glcu.ComposerConfig(
            num_beams=360,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=5.0,
            min_range_m=0.12,
            max_range_m=3.5,
            sub_sweeps_per_rev=1,
            range_noise_std_m=0.0,
            range_noise_per_m=0.0,
            range_bias_rw_std=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            edge_spot_enabled=True,
            edge_spot_half_div_rad=0.0175,
            edge_spot_half_aperture_m=0.0040,
            edge_spot_jump_m=0.30,
            edge_spot_u_cutoff=2.10,
            edge_spot_peak_prob=0.09,
            edge_spot_sigma_u=1.60,
            edge_spot_temporal_corr=0.10,
            edge_spot_val_temporal_corr=0.15,
            edge_spot_short_prob_near=0.14,
            edge_spot_short_walk_min_m=0.10,
            edge_spot_short_walk_max_m=0.28,
            edge_spot_refl_log_mean=0.75,
            edge_spot_refl_log_std=1.95,
            edge_spot_short_motion_v_mps=0.05,
            edge_spot_short_motion_w_radps=0.15,
            edge_spot_stationary_prob_scale=0.50,
            seed=20261224,
        )
        comp = RollingShutterLidarComposer(cfg)
        bet_comp_rest = 0
        rest_opps = 0
        bet_comp_move = 0
        move_opps = 0
        t_ns = 1_000_000_000
        # 250 standing scans
        for k in range(250):
            comp.ingest_pose(t_ns, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            sc = comp.ingest_subscan(t_ns, base, -math.pi, dtheta)
            self.assertIsNotNone(sc)
            r = sc.ranges_m
            for a, b, rn, rf in objs:
                for edge_i, d in ((a, -1), (b - 1, 1)):
                    rest_opps += 1
                    for st_k in (1, 2):
                        val = float(r[edge_i + d * st_k])
                        if rn + 0.05 < val < rf - 0.05:
                            bet_comp_rest += 1
            t_ns += 200_000_000

        # 300 moving scans (x advances at 0.15 m/s)
        x_m = 0.0
        for k in range(300):
            x_m += 0.03
            comp.ingest_pose(t_ns, x_m, 0.0, 0.0, 0.15, 0.0, 0.0)
            sc = comp.ingest_subscan(t_ns, base, -math.pi, dtheta)
            self.assertIsNotNone(sc)
            r = sc.ranges_m
            for a, b, rn, rf in objs:
                for edge_i, d in ((a, -1), (b - 1, 1)):
                    move_opps += 1
                    for st_k in (1, 2):
                        val = float(r[edge_i + d * st_k])
                        if rn + 0.05 < val < rf - 0.05:
                            bet_comp_move += 1
            t_ns += 200_000_000
        rest_bet_pct = 100.0 * bet_comp_rest / rest_opps
        move_bet_pct = 100.0 * bet_comp_move / move_opps
        self.assertGreaterEqual(rest_bet_pct, 2.0)
        self.assertLessEqual(rest_bet_pct, 5.5)
        self.assertGreaterEqual(move_bet_pct, 5.5)
        self.assertLessEqual(move_bet_pct, 10.5)
        self.assertGreater(move_bet_pct, rest_bet_pct * 1.4)

    def test_edge_spot_enabled_suppresses_legacy_preset_veiling_and_stray(self) -> None:
        from gpu_lidar_swept_composer import RollingShutterLidarComposer

        n = 360
        dtheta = 2.0 * math.pi / n
        base = np.full(n, 2.8, dtype=np.float32)
        base[40:60] = 0.80  # two sharp 2.0 m edges at 40 and 59

        # With edge_spot_enabled=False, preset edge_veiling_prob=1.0 & edge_stray_prob=1.0 mutate the edge beams.
        cfg_legacy = glcu.ComposerConfig(
            num_beams=n, fov_min_deg=-180.0, fov_max_deg=180.0, scan_rate_hz=5.0,
            min_range_m=0.12, max_range_m=3.5, sub_sweeps_per_rev=1,
            range_noise_std_m=0.0, range_noise_per_m=0.0, range_bias_rw_std=0.0,
            heavy_tail_prob=0.0, burst_dropout_prob=0.0,
            edge_veiling_prob=1.0, edge_stray_prob=1.0,
            edge_spot_enabled=False,
            seed=77,
        )
        comp_legacy = RollingShutterLidarComposer(cfg_legacy)
        sc_leg = comp_legacy.ingest_subscan(1_000_000_000, base, -math.pi, dtheta)
        self.assertIsNotNone(sc_leg)
        self.assertNotAlmostEqual(float(sc_leg.ranges_m[40]), 0.80, places=3)

        # With edge_spot_enabled=True (even with peak_prob=0.0 so finite-spot itself does not fire),
        # legacy edge_veiling_prob=1.0 and edge_stray_prob=1.0 must be completely suppressed -> zero mutations.
        cfg_mut = glcu.ComposerConfig(
            num_beams=n, fov_min_deg=-180.0, fov_max_deg=180.0, scan_rate_hz=5.0,
            min_range_m=0.12, max_range_m=3.5, sub_sweeps_per_rev=1,
            range_noise_std_m=0.0, range_noise_per_m=0.0, range_bias_rw_std=0.0,
            heavy_tail_prob=0.0, burst_dropout_prob=0.0,
            edge_veiling_prob=1.0, edge_stray_prob=1.0,
            edge_spot_enabled=True, edge_spot_peak_prob=0.0,
            seed=77,
        )
        comp_mut = RollingShutterLidarComposer(cfg_mut)
        sc_mut = comp_mut.ingest_subscan(1_000_000_000, base, -math.pi, dtheta)
        self.assertIsNotNone(sc_mut)
        np.testing.assert_array_equal(sc_mut.ranges_m, base)

        # Also verify CPU SweptLidarPlugin.cpp guards applyEdgeVeilingPass/applyEdgeStrayPass under !edge_spot_enabled.
        plugin_src = (SIM_ROOT / "plugins" / "swept_lidar" / "SweptLidarPlugin.cpp").read_text(encoding="utf-8")
        self.assertIn("if (!noise_cfg_.edge_spot_enabled)", plugin_src)

    def test_lds01_beam_tied_correlation_standing_vs_moving(self) -> None:
        n = 360
        dtheta = 2.0 * math.pi / n
        base = np.full(n, 2.6, dtype=np.float32)
        objs = [
            (25, 36, 0.58, 1.90),
            (110, 122, 0.85, 2.20),
            (200, 212, 1.10, 2.50),
            (290, 302, 0.72, 2.10),
        ]
        for a, b, rn, rf in objs:
            base[a:b] = rn
            base[b:b + 12] = rf
            base[a - 12:a] = rf

        def _tells_mode(ten: np.ndarray, least: int = 6) -> float | None:
            tol = 3.0 * (0.005 + 0.010 * ten)
            near = np.abs(ten[:, None] - ten[None, :]) <= tol[:, None]
            counts = near.sum(axis=1)
            j = int(np.argmax(counts))
            if int(counts[j]) >= least:
                return float(ten[near[j]].mean())
            return None

        def _eval(beam_corr: float, v_mps: float, w_radps: float, n_looks: int = 200) -> tuple[float, float, float]:
            rng = np.random.default_rng(20261224 + int(beam_corr * 100) * 17)
            told6 = 0
            bet_scans = 0
            tot_scans = 0
            c_num = c_a = c_b = 0.0
            for _ in range(n_looks):
                st = glr.FiniteSpotEdgeState()
                scans = []
                z0 = z2 = None
                for s in range(10):
                    r = base + rng.normal(0.0, np.sqrt(0.005**2 + (0.015 * base) ** 2)).astype(np.float32)
                    glr.apply_finite_spot_edge_pass(
                        r, dtheta, st, rng,
                        min_range_m=0.12, max_range_m=3.5,
                        edge_spot_enabled=True,
                        edge_spot_half_div_rad=0.0175,
                        edge_spot_half_aperture_m=0.0040,
                        edge_spot_jump_m=0.30,
                        edge_spot_u_cutoff=2.10,
                        edge_spot_peak_prob=0.175,
                        edge_spot_sigma_u=1.60,
                        edge_spot_temporal_corr=0.10,
                        edge_spot_val_temporal_corr=0.15,
                        edge_spot_beam_corr=beam_corr,
                        edge_spot_short_prob_near=0.032,
                        edge_spot_short_walk_min_m=0.10,
                        edge_spot_short_walk_max_m=0.28,
                        edge_spot_refl_log_mean=0.75,
                        edge_spot_refl_log_std=1.95,
                        edge_spot_short_motion_v_mps=0.05,
                        edge_spot_short_motion_w_radps=0.15,
                        edge_spot_stationary_prob_scale=1.0,
                        linear_speed_mps=v_mps,
                        angular_speed_radps=w_radps,
                    )
                    scans.append(r)
                    if s == 0:
                        z0 = st.z_fire.copy()
                    elif s == 2:
                        z2 = st.z_fire.copy()
                c_num += float(np.dot(z0, z2))
                c_a += float(np.dot(z0, z0))
                c_b += float(np.dot(z2, z2))
                arr = np.stack(scans, axis=0)
                for a, b, rn, rf in objs:
                    for j in (a - 1, b):
                        ten = arr[:, j]
                        tot_scans += 10
                        bet_scans += int(np.sum((ten > rn + 0.09) & (ten < rf - 0.09)))
                        t = _tells_mode(ten, 6)
                        if t is not None and (rn + 0.09 < t < rf - 0.09):
                            told6 += 1
            return told6 / n_looks, 100.0 * bet_scans / tot_scans, c_num / math.sqrt(max(1e-12, c_a * c_b))

        t6_0, bet_0, r2_0 = _eval(0.0, 0.0, 0.0)
        t6_st, bet_st, r2_st = _eval(0.80, 0.0, 0.0)
        _t6_cr, _bet_cr, r2_cr = _eval(0.80, 0.025, 0.0)
        t6_mv, bet_mv, r2_mv = _eval(0.80, 0.20, 0.0)
        t6_tn, _bet_tn, r2_tn = _eval(0.80, 0.0, 0.50)

        self.assertLess(t6_0, 0.04)
        self.assertGreater(t6_st, 0.08)
        self.assertLess(t6_st, 0.35)
        self.assertGreater(t6_st, t6_0 * 8.0 + 0.05)
        self.assertAlmostEqual(r2_st, 0.80, delta=0.05)
        self.assertAlmostEqual(bet_st, bet_0, delta=2.0)
        self.assertGreater(r2_cr, 0.08)
        self.assertLess(r2_cr, 0.55)
        self.assertLess(t6_mv, 0.05)
        self.assertAlmostEqual(r2_mv, 0.0, delta=0.05)
        self.assertAlmostEqual(bet_mv, bet_0, delta=2.0)
        self.assertLess(t6_tn, 0.05)
        self.assertAlmostEqual(r2_tn, 0.0, delta=0.05)

    def test_range_scatter_hump_wiring_and_python_parity(self) -> None:
        # 1. Default OFF in URDF/xacro and launch wiring; opt-in launch arg forwards cleanly.
        for name in ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101"):
            txt = (MODELS_DIR / name / f"{name}.urdf.xacro").read_text(encoding="utf-8")
            self.assertIn('name="lidar_range_scatter_hump_enabled" default="false"', txt)
            self.assertIn('lidar_range_scatter_hump_enabled="$(arg lidar_range_scatter_hump_enabled)"', txt)

        common_txt = (MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("lidar_range_scatter_hump_enabled:=false", common_txt)
        self.assertIn("<range_scatter_hump_enabled>true</range_scatter_hump_enabled>", common_txt)
        self.assertIn('range_noise_stddev="${0.0 if _eff_range_hump_on else _std0}"', common_txt)

        # 2. Python OFF consumes zero RNG draws and keeps buffer bit-identical.
        base = np.full(180, 1.0, dtype=np.float64)
        st_off = glr.RangeScatterHumpState()
        rng_a = np.random.default_rng(1234)
        rng_b = np.random.default_rng(1234)
        out = base.copy()
        glr.apply_range_scatter_hump_pass(out, st_off, rng_a, 0.12, 3.5, enabled=False)
        np.testing.assert_array_equal(out, base)
        self.assertEqual(float(rng_a.random()), float(rng_b.random()))
        self.assertFalse(st_off.initialized)

        # 3. Python ON reproduces quiet 0.5 m, peak 1.0 m hump, ~0.90 neighbour amplitude corr, ~0.00 scan corr.
        def _rob_mad(a: np.ndarray) -> np.ndarray:
            med = np.median(a, axis=0)
            return 1.4826 * np.median(np.abs(a - med), axis=0)

        def _eval_dist(dist_m: float):
            rng = np.random.default_rng(500 + int(dist_m * 1000))
            robs = []
            la, lb = [], []
            for _ in range(10):
                st = glr.RangeScatterHumpState()
                scans = []
                for _ in range(20):
                    arr = np.full(180, dist_m, dtype=np.float64)
                    glr.apply_range_scatter_hump_pass(arr, st, rng, 0.12, 3.5, enabled=True, dt_s=0.2)
                    scans.append(arr)
                mat = np.stack(scans, axis=0)
                rb = _rob_mad(mat)
                robs.append(rb)
                la.append(np.log(rb[:-1] + 0.001))
                lb.append(np.log(rb[1:] + 0.001))
            all_r = np.concatenate(robs) * 1e3
            corr = float(np.corrcoef(np.concatenate(la), np.concatenate(lb))[0, 1])
            return float(np.median(all_r)), float(np.quantile(all_r, 0.90)), corr

        med05, p90_05, _ = _eval_dist(0.50)
        med10, p90_10, corr10 = _eval_dist(1.00)
        med22, _, _ = _eval_dist(2.20)
        self.assertLess(med05, 2.2)
        self.assertLess(p90_05, 5.0)
        self.assertGreater(med10, 26.0)
        self.assertLess(med10, 48.0)
        self.assertGreater(p90_10, 75.0)
        self.assertLess(p90_10, 145.0)
        self.assertGreater(med22, 10.0)
        self.assertLess(med22, 24.0)
        self.assertGreater(corr10, 0.78)
        self.assertLess(corr10, 0.96)


if __name__ == "__main__":
    unittest.main()
