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
                self.assertAlmostEqual(float(plug.findtext("edge_spot_peak_prob")), 0.22, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_sigma_u")), 1.60, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_temporal_corr")), 0.15, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_prob_near")), 0.20, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_walk_min_m")), 0.10, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_short_walk_max_m")), 0.28, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_refl_log_mean")), 0.75, places=6)
                self.assertAlmostEqual(float(plug.findtext("edge_spot_refl_log_std")), 1.95, places=6)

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
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-peak-prob"), "0.22")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-temporal-corr"), "0.15")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-refl-log-mean"), "0.75")
        self.assertEqual(_flag_val(tb3_off, "--edge-spot-refl-log-std"), "1.95")

        tb3_on = _run_build("tb3_pi_omx", {"lidar_edge_spot_enabled": "true"})
        self.assertIn("--edge-spot-enabled", tb3_on)

        lifter_default = _run_build("lifter_amr", {})
        self.assertIn("--edge-spot-enabled", lifter_default)
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-half-div-rad"), "0.0072")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-peak-prob"), "0.70")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-temporal-corr"), "0.88")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-refl-log-mean"), "-0.8")
        self.assertEqual(_flag_val(lifter_default, "--edge-spot-refl-log-std"), "1.2")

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


if __name__ == "__main__":
    unittest.main()
