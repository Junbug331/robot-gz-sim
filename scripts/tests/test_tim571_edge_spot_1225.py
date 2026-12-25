#!/usr/bin/env python3
"""Contract and physics unit tests for opt-in TiM571 motion-coupled edge-spot law (lifter_tim571_edge_1225)."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (
    REPO_ROOT / "scripts" / "lib",
    REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts",
):
    sp = str(_p)
    if sp not in sys.path:
        sys.path.insert(0, sp)

import gpu_lidar_realism as glr  # noqa: E402
import realism_presets as rp  # noqa: E402

REALISM_YAML = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml"
LIFTER_XACRO = REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro"
RUN_SIM_SH = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"
SIM_SH = REPO_ROOT / "sim.sh"


class Tim571EdgeSpot1225Tests(unittest.TestCase):
    def test_existing_presets_unchanged_and_opt_in_preset_values(self) -> None:
        doc = yaml.safe_load(REALISM_YAML.read_text(encoding="utf-8"))
        self.assertIn("lifter_tim571_edge_1225", doc["presets"])

        # Lead GO (2026-12-25): TiM571 motion-coupled edge law is promoted into lifter_amr's
        # standard preset, matching the backwards-compatible lifter_tim571_edge_1225 preset identically.
        std = rp.resolve_realism_overrides("standard", "lifter_amr")
        opt = rp.resolve_realism_overrides("lifter_tim571_edge_1225", "lifter_amr")
        self.assertEqual(std, opt)
        self.assertAlmostEqual(float(std["lidar_edge_spot_peak_prob"]), 0.80, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_sigma_u"]), 0.32, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_temporal_corr"]), 0.50, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_beam_corr"]), 0.995, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_val_beam_corr"]), 0.99998, places=6)
        self.assertAlmostEqual(float(std["lidar_edge_spot_beam_corr_ratio_mid"]), 3.2, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_beam_corr_ratio_width"]), 0.20, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_range_power"]), 0.85, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_refl_log_mean"]), 0.85, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_step_peak_m"]), 1.45, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_step_sigma_m"]), 0.65, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_walk_max_m"]), 0.25, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_motion_v_mps"]), 0.30, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_short_motion_w_radps"]), 0.35, places=4)
        self.assertAlmostEqual(float(std["lidar_edge_spot_stationary_prob_scale"]), 1.0, places=4)

        # ideal/high and every other robot's standard stay untouched to the bit.
        self.assertEqual(rp.resolve_realism_overrides("ideal", "lifter_amr"), {})
        high = rp.resolve_realism_overrides("high", "lifter_amr")
        for key in (
            "lidar_edge_spot_beam_corr",
            "lidar_edge_spot_val_beam_corr",
            "lidar_edge_spot_beam_corr_ratio_mid",
            "lidar_edge_spot_beam_corr_ratio_width",
            "lidar_edge_spot_range_power",
            "lidar_edge_spot_short_step_peak_m",
            "lidar_edge_spot_short_step_sigma_m",
            "lidar_edge_spot_short_motion_v_mps",
            "lidar_edge_spot_short_motion_w_radps",
            "lidar_edge_spot_stationary_prob_scale",
        ):
            self.assertNotIn(key, high)

        for other in ("trolley_cart", "tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101", "arm_amr"):
            other_std = rp.resolve_realism_overrides("standard", other)
            for key in (
                "lidar_edge_spot_beam_corr",
                "lidar_edge_spot_val_beam_corr",
                "lidar_edge_spot_beam_corr_ratio_mid",
                "lidar_edge_spot_beam_corr_ratio_width",
                "lidar_edge_spot_range_power",
                "lidar_edge_spot_short_step_peak_m",
                "lidar_edge_spot_short_step_sigma_m",
                "lidar_edge_spot_short_motion_v_mps",
                "lidar_edge_spot_short_motion_w_radps",
                "lidar_edge_spot_stationary_prob_scale",
            ):
                self.assertNotIn(key, other_std)
            self.assertEqual(
                rp.resolve_realism_overrides("lifter_tim571_edge_1225", other),
                other_std,
            )

    def test_lifter_xacro_keeps_legacy_defaults_and_wires_new_tags(self) -> None:
        src = LIFTER_XACRO.read_text(encoding="utf-8")
        for arg_decl in (
            '<xacro:arg name="lidar_edge_spot_beam_corr" default="0.0"/>',
            '<xacro:arg name="lidar_edge_spot_val_beam_corr" default="-1.0"/>',
            '<xacro:arg name="lidar_edge_spot_beam_corr_ratio_mid" default="0.0"/>',
            '<xacro:arg name="lidar_edge_spot_beam_corr_ratio_width" default="0.20"/>',
            '<xacro:arg name="lidar_edge_spot_range_power" default="2.0"/>',
            '<xacro:arg name="lidar_edge_spot_short_step_peak_m" default="0.0"/>',
            '<xacro:arg name="lidar_edge_spot_short_step_sigma_m" default="0.65"/>',
            '<xacro:arg name="lidar_edge_spot_short_motion_v_mps" default="0.0"/>',
            '<xacro:arg name="lidar_edge_spot_short_motion_w_radps" default="0.0"/>',
            '<xacro:arg name="lidar_edge_spot_stationary_prob_scale" default="1.0"/>',
        ):
            self.assertIn(arg_decl, src)
        for tag in (
            "<edge_spot_beam_corr>$(arg lidar_edge_spot_beam_corr)</edge_spot_beam_corr>",
            "<edge_spot_val_beam_corr>$(arg lidar_edge_spot_val_beam_corr)</edge_spot_val_beam_corr>",
            "<edge_spot_beam_corr_ratio_mid>$(arg lidar_edge_spot_beam_corr_ratio_mid)</edge_spot_beam_corr_ratio_mid>",
            "<edge_spot_beam_corr_ratio_width>$(arg lidar_edge_spot_beam_corr_ratio_width)</edge_spot_beam_corr_ratio_width>",
            "<edge_spot_range_power>$(arg lidar_edge_spot_range_power)</edge_spot_range_power>",
            "<edge_spot_short_step_peak_m>$(arg lidar_edge_spot_short_step_peak_m)</edge_spot_short_step_peak_m>",
            "<edge_spot_short_step_sigma_m>$(arg lidar_edge_spot_short_step_sigma_m)</edge_spot_short_step_sigma_m>",
            "<edge_spot_short_motion_v_mps>$(arg lidar_edge_spot_short_motion_v_mps)</edge_spot_short_motion_v_mps>",
            "<edge_spot_short_motion_w_radps>$(arg lidar_edge_spot_short_motion_w_radps)</edge_spot_short_motion_w_radps>",
            "<edge_spot_stationary_prob_scale>$(arg lidar_edge_spot_stationary_prob_scale)</edge_spot_stationary_prob_scale>",
        ):
            self.assertEqual(src.count(tag), 2, f"Expected both lidar_0 and lidar_1 to emit {tag}")

    def test_gpu_parity_physics_large_step_zero_short_and_rest_stability(self) -> None:
        dtheta = math.pi / 540.0
        base = np.full(400, 6.1, dtype=np.float64)
        for e in range(40):
            base[5 + e * 10 : 5 + e * 10 + 3] = 0.6

        # Legacy defaults (beam_corr=0, range_power=2, step_peak=0) produce SHORT on 5.5 m step and wide step wander.
        st_off = glr.FiniteSpotEdgeState()
        rng_off = np.random.default_rng(1225)
        st_on = glr.FiniteSpotEdgeState()
        rng_on = np.random.default_rng(1225)

        short_off = 0
        short_on = 0
        fracs_off, fracs_on = [], []
        steps_off_mm, steps_on_mm = [], []
        btw_counts_off = np.zeros(40, dtype=int)
        btw_counts_on = np.zeros(40, dtype=int)
        prev_off = None
        prev_on = None
        for _ in range(100):
            o_off = base.copy()
            glr.apply_finite_spot_edge_pass(
                o_off, dtheta, st_off, rng_off, 0.05, 25.0, edge_spot_enabled=True,
                linear_speed_mps=0.0, angular_speed_radps=0.0,
            )
            o_on = base.copy()
            glr.apply_finite_spot_edge_pass(
                o_on, dtheta, st_on, rng_on, 0.05, 25.0, edge_spot_enabled=True,
                edge_spot_peak_prob=0.62, edge_spot_sigma_u=0.55,
                edge_spot_beam_corr=0.995, edge_spot_val_beam_corr=0.99998,
                edge_spot_temporal_corr=0.30, edge_spot_val_temporal_corr=0.30,
                edge_spot_range_power=0.85, edge_spot_refl_log_mean=0.85, edge_spot_refl_log_std=1.40,
                edge_spot_short_prob_near=0.45, edge_spot_short_step_peak_m=1.45,
                edge_spot_short_step_sigma_m=0.65, edge_spot_short_walk_min_m=0.05,
                edge_spot_short_walk_max_m=0.25, edge_spot_short_motion_v_mps=0.30,
                edge_spot_short_motion_w_radps=0.35, edge_spot_stationary_prob_scale=1.0,
                linear_speed_mps=0.0, angular_speed_radps=0.0,
            )
            for e in range(40):
                jb = 5 + e * 10 + 3
                if o_off[jb] < 0.55:
                    short_off += 1
                elif 0.65 < o_off[jb] < 6.0:
                    btw_counts_off[e] += 1
                    fracs_off.append((o_off[jb] - 0.6) / 5.5)
                    if prev_off is not None and 0.65 < prev_off[jb] < 6.0:
                        steps_off_mm.append(1000.0 * abs(o_off[jb] - prev_off[jb]))
                if o_on[jb] < 0.55:
                    short_on += 1
                elif 0.65 < o_on[jb] < 6.0:
                    btw_counts_on[e] += 1
                    fracs_on.append((o_on[jb] - 0.6) / 5.5)
                    if prev_on is not None and 0.65 < prev_on[jb] < 6.0:
                        steps_on_mm.append(1000.0 * abs(o_on[jb] - prev_on[jb]))
            prev_off = o_off
            prev_on = o_on

        self.assertGreater(short_off, 50)
        self.assertEqual(short_on, 0)
        self.assertGreater(float(np.median(fracs_on)), float(np.median(fracs_off)) * 2.0)
        self.assertLess(float(np.median(steps_on_mm)), 8.0)
        # Locked beams at rest (ratio_mid=0 legacy constant rho): ON produces >= 4 beams at duty >= 90%.
        self.assertEqual(int(np.sum(btw_counts_off >= 90)), 0)
        self.assertGreaterEqual(int(np.sum(btw_counts_on >= 90)), 4)

    def test_gpu_parity_contrast_gated_rest_flip_near_flips_and_far_locks(self) -> None:
        dtheta = math.pi / 540.0
        base_hi = np.full(420, 5.6, dtype=np.float64)
        base_lo = np.full(420, 5.5, dtype=np.float64)
        for e in range(40):
            base_hi[5 + e * 10 : 5 + e * 10 + 3] = 0.70  # rf/rn = 8.0 (high contrast -> flips)
            base_lo[5 + e * 10 : 5 + e * 10 + 3] = 2.50  # rf/rn = 2.2 (low contrast -> locks)

        def run_case(base: np.ndarray, rn: float, rf: float) -> tuple[int, int, float]:
            st = glr.FiniteSpotEdgeState()
            rng = np.random.default_rng(20261225)
            duty = np.zeros(40, dtype=int)
            cur = np.zeros(40, dtype=int)
            max_run = np.zeros(40, dtype=int)
            vals: list[list[float]] = [[] for _ in range(40)]
            for _ in range(200):
                out = base.copy()
                glr.apply_finite_spot_edge_pass(
                    out, dtheta, st, rng, 0.05, 25.0, edge_spot_enabled=True,
                    edge_spot_peak_prob=0.80, edge_spot_sigma_u=0.32,
                    edge_spot_beam_corr=0.995, edge_spot_val_beam_corr=0.99998,
                    edge_spot_beam_corr_ratio_mid=3.2, edge_spot_beam_corr_ratio_width=0.20,
                    edge_spot_temporal_corr=0.50, edge_spot_val_temporal_corr=0.30,
                    edge_spot_range_power=0.85, edge_spot_refl_log_mean=0.85, edge_spot_refl_log_std=1.40,
                    edge_spot_short_prob_near=0.45, edge_spot_short_step_peak_m=1.45,
                    edge_spot_short_step_sigma_m=0.65, edge_spot_short_walk_min_m=0.05,
                    edge_spot_short_walk_max_m=0.25, edge_spot_short_motion_v_mps=0.30,
                    edge_spot_short_motion_w_radps=0.35, edge_spot_stationary_prob_scale=1.0,
                    linear_speed_mps=0.0, angular_speed_radps=0.0,
                )
                for e in range(40):
                    v = float(out[5 + e * 10 + 3])
                    if rn + 0.30 < v < rf - 0.50:
                        duty[e] += 1
                        cur[e] += 1
                        vals[e].append(v)
                        if cur[e] > max_run[e]:
                            max_run[e] = cur[e]
                    else:
                        cur[e] = 0
            mads = [
                1.4826 * float(np.median(np.abs(np.array(vs) - np.median(vs)))) * 1000.0
                for vs in vals
                if len(vs) >= 8
            ]
            return int(np.sum(duty >= 180)), int(max_run.max()), float(np.median(mads))

        lock_hi, run_hi, mad_hi = run_case(base_hi, 0.70, 5.60)
        lock_lo, run_lo, mad_lo = run_case(base_lo, 2.50, 5.50)
        self.assertEqual(lock_hi, 0)
        self.assertLess(run_hi, 45)
        self.assertLess(mad_hi, 6.0)
        self.assertGreaterEqual(lock_lo, 2)
        self.assertGreaterEqual(run_lo, 100)
        self.assertLess(mad_lo, 6.0)

    def test_cli_dry_run_accepts_opt_in_preset(self) -> None:
        for cmd in (
            [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "rolltainer/rolltainer_real_rack_rig1224.sdf",
                "--realism", "lifter_tim571_edge_1225", "--dry-run",
            ],
            [
                str(SIM_SH), "up", "--robot", "lifter", "--world", "rolltainer_real_rack_rig1224",
                "--realism", "lifter_tim571_edge_1225", "--gpu", "cpu", "--dry-run",
            ],
        ):
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
            self.assertIn("lifter_tim571_edge_1225", p.stdout)


if __name__ == "__main__":
    unittest.main()
