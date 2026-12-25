#!/usr/bin/env python3
"""Pure-Python unit tests for scripts/checks/gz_rolltainer_gate.py (no Docker required)."""
from __future__ import annotations

import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
CHECKS_DIR = SIM_ROOT / "scripts" / "checks"
BRIDGE_SCRIPTS = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
for _p in (str(CHECKS_DIR), str(BRIDGE_SCRIPTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gz_rolltainer_gate as gate  # noqa: E402
from gzs1_wire import GZS1_MAGIC  # noqa: E402


def _pack_gzs1(mtype: int, sid: int, seq: int, stamp_ns: int, payload: bytes) -> bytes:
    hdr = struct.pack(
        "<IHHHHIqII",
        GZS1_MAGIC,
        1,
        mtype,
        sid,
        0,
        seq,
        stamp_ns,
        len(payload),
        0,
    )
    return hdr + payload


class StreamFreshnessTests(unittest.TestCase):
    def test_healthy_stream_ignores_initial_warmup_gap(self) -> None:
        t0 = 10_000_000_000
        warmup_end = t0 + 2_000_000_000
        # Warmup frame followed by a 600 ms warmup pause before steady 50 Hz stream.
        samples = [(t0, t0, 1)]
        for i in range(100):
            ts = warmup_end + i * 20_000_000
            samples.append((ts, ts, i + 2))
        res = gate.analyze_stream_series(
            "imu",
            26570,
            samples,
            repeat=1,
            warmup_end_ns=warmup_end,
            window_end_ns=samples[-1][0] + 20_000_000,
            min_hz=45.0,
            max_gap_ms=300.0,
        )
        self.assertEqual(res.failures, [])
        self.assertGreater(res.rate_hz, 49.0)
        self.assertLessEqual(res.max_arrival_gap_ms, 25.0)
        self.assertLessEqual(res.max_stamp_gap_ms, 25.0)

    def test_detects_mid_window_gap_over_300ms(self) -> None:
        t0 = 20_000_000_000
        samples = [(t0 + i * 33_000_000, t0 + i * 33_000_000, i + 1) for i in range(40)]
        # Inject a 345 ms stall between frame 15 and frame 16.
        shifted = samples[:16] + [
            (r + 345_000_000, s + 345_000_000, seq) for r, s, seq in samples[16:]
        ]
        res = gate.analyze_stream_series(
            "depth_0",
            26575,
            shifted,
            repeat=2,
            warmup_end_ns=t0,
            window_end_ns=shifted[-1][0] + 33_000_000,
            min_hz=5.0,
            max_gap_ms=300.0,
        )
        classes = [f.fail_class for f in res.failures]
        self.assertIn("STREAM_STALL", classes)
        self.assertGreater(res.max_arrival_gap_ms, 300.0)

    def test_detects_tail_silence_when_stream_dies_mid_window(self) -> None:
        t0 = 30_000_000_000
        samples = [(t0 + i * 20_000_000, t0 + i * 20_000_000, i + 1) for i in range(50)]
        res = gate.analyze_stream_series(
            "lidar_0",
            26560,
            samples,
            repeat=1,
            warmup_end_ns=t0,
            window_end_ns=samples[-1][0] + 450_000_000,
            min_hz=8.0,
            max_gap_ms=300.0,
        )
        self.assertIn("STREAM_STALL", [f.fail_class for f in res.failures])
        self.assertGreater(res.tail_silence_ms, 400.0)

    def test_detects_missing_rate_and_wire_regression(self) -> None:
        t0 = 40_000_000_000
        empty = gate.analyze_stream_series(
            "depth_1", 26576, [], repeat=1, warmup_end_ns=t0, window_end_ns=t0 + 1_000_000_000,
            min_hz=5.0, max_gap_ms=300.0,
        )
        self.assertEqual([f.fail_class for f in empty.failures], ["STREAM_MISSING"])

        slow_bad_seq = [
            (t0 + i * 250_000_000, t0 + i * 250_000_000, 10 if i == 3 else i + 1) for i in range(6)
        ]
        # Force seq regression at i=4 (10 -> 5).
        res = gate.analyze_stream_series(
            "wheel_state", 26550, slow_bad_seq, repeat=1, warmup_end_ns=t0,
            window_end_ns=slow_bad_seq[-1][0] + 50_000_000, min_hz=50.0, max_gap_ms=300.0,
        )
        classes = {f.fail_class for f in res.failures}
        self.assertIn("STREAM_RATE", classes)
        self.assertIn("STREAM_WIRE", classes)

    def test_sim_clock_and_depth_decoders_and_rtf(self) -> None:
        clk_raw = _pack_gzs1(9, 0, 7, 123_456_789, struct.pack("<qII", 5_000_000_000, 0, 0))
        clk = gate.decode_sim_clock(clk_raw)
        self.assertEqual(clk["seq"], 7)
        self.assertEqual(clk["sim_time_ns"], 5_000_000_000)
        self.assertFalse(clk["paused"])

        depth_pixels = struct.pack("<4H", 0, 1200, 0, 0)
        depth_raw = _pack_gzs1(8, 1, 9, 200_000_000, struct.pack("<4I", 2, 2, 1, 0) + depth_pixels)
        depth = gate.decode_depth_frame_meta(depth_raw, expected_sid=1)
        self.assertEqual((depth["width"], depth["height"]), (2, 2))
        self.assertTrue(depth["has_valid_depth"])

        zero_depth = _pack_gzs1(8, 0, 10, 200_000_000, struct.pack("<4I", 2, 2, 1, 0) + b"\x00" * 8)
        self.assertFalse(gate.decode_depth_frame_meta(zero_depth, expected_sid=0)["has_valid_depth"])

        pinhole_payload = struct.pack("<4I4dq", 2, 2, 2, 0, 415.0, 416.0, 320.0, 240.0, 199_000_000) + depth_pixels
        pinhole_raw = _pack_gzs1(8, 1, 11, 200_000_000, pinhole_payload)
        pinhole = gate.decode_depth_frame_meta(pinhole_raw, expected_sid=1)
        self.assertEqual(pinhole["encoding_id"], 2)
        self.assertEqual(pinhole["intrinsics"], (415.0, 416.0, 320.0, 240.0))
        self.assertEqual(pinhole["capture_mono_ns"], 199_000_000)
        self.assertTrue(pinhole["has_valid_depth"])

        bad_nan = _pack_gzs1(
            8, 1, 12, 200_000_000,
            struct.pack("<4I4dq", 2, 2, 2, 0, math.nan, 416.0, 320.0, 240.0, 199_000_000) + depth_pixels,
        )
        with self.assertRaises(ValueError):
            gate.decode_depth_frame_meta(bad_nan, expected_sid=1)

        bad_cap = _pack_gzs1(
            8, 1, 13, 200_000_000,
            struct.pack("<4I4dq", 2, 2, 2, 0, 415.0, 416.0, 320.0, 240.0, 200_000_001) + depth_pixels,
        )
        with self.assertRaises(ValueError):
            gate.decode_depth_frame_meta(bad_cap, expected_sid=1)

        # RTF healthy vs low vs paused.
        t0 = 1_000_000_000
        rows_ok = [(t0 + i * 100_000_000, 5_000_000_000 + i * 98_000_000, False) for i in range(10)]
        rtf_ok, fail_ok = gate.verify_sim_clock_rtf(rows_ok, repeat=1, warmup_end_ns=t0, min_rtf=0.90)
        self.assertEqual(fail_ok, [])
        self.assertAlmostEqual(rtf_ok, 0.98, places=3)

        rows_slow = [(t0 + i * 100_000_000, 5_000_000_000 + i * 50_000_000, False) for i in range(10)]
        rtf_slow, fail_slow = gate.verify_sim_clock_rtf(rows_slow, repeat=1, warmup_end_ns=t0, min_rtf=0.90)
        self.assertAlmostEqual(rtf_slow, 0.50, places=3)
        self.assertEqual([f.fail_class for f in fail_slow], ["RTF_LOW"])

        rows_paused = [(t0, 5_000_000_000, False), (t0 + 100_000_000, 5_000_000_000, True)]
        _, fail_paused = gate.verify_sim_clock_rtf(rows_paused, repeat=1, warmup_end_ns=t0, min_rtf=0.90)
        self.assertEqual([f.fail_class for f in fail_paused], ["RTF_LOW"])


class LiftConsistencyTests(unittest.TestCase):
    @staticmethod
    def _snap(sw_l: int, sw_r: int, p_l: int, p_r: int, *, homing: int = 0, motion: int = 0,
              alarm_active: int = 0, alarm_code: int = 0):
        return (
            {"homing": homing, "motion": motion, "left_switch": sw_l, "right_switch": sw_r},
            {"left_pulses": p_l, "right_pulses": p_r},
            {"alarm_active": alarm_active, "alarm_code": alarm_code},
        )

    def test_valid_bottom_mid_top_positions_pass(self) -> None:
        for args in (
            (2, 2, 0, 0),
            (2, 2, 4, 4),
            (1, 1, 5, 5),
            (1, 1, 6000, 6000),
            (1, 1, 11995, 11995),
            (4, 4, 11996, 11996),
            (4, 4, 12000, 12000),
        ):
            st, pl, al = self._snap(*args)
            self.assertEqual(gate.verify_lift_consistency(st, pl, al, repeat=1), [], f"failed for {args}")

    def test_catches_gz06_boundary_straddle_and_mismatches(self) -> None:
        # Exact GZ-06 bug: mid switch=1 while rounded pulses == 4 (or == 11996).
        for bad_args in (
            (1, 1, 4, 4),
            (1, 1, 11996, 11996),
            (2, 2, 5, 5),
            (4, 4, 11995, 11995),
            (2, 1, 0, 0),
            (1, 1, 500, 501),
            (3, 3, 500, 500),
        ):
            st, pl, al = self._snap(*bad_args)
            fails = gate.verify_lift_consistency(st, pl, al, repeat=1)
            self.assertTrue(any(f.fail_class == "LIFT_CAN" for f in fails), f"expected failure for {bad_args}")

        st_emg, pl_ok, al_ok = self._snap(2, 2, 0, 0, motion=0x10)
        self.assertTrue(gate.verify_lift_consistency(st_emg, pl_ok, al_ok, repeat=1))

        st_ok, pl_ok, al_bad = self._snap(2, 2, 0, 0, alarm_active=1, alarm_code=7)
        self.assertTrue(gate.verify_lift_consistency(st_ok, pl_ok, al_bad, repeat=1))

    def test_can_frame_decoders(self) -> None:
        st = gate.decode_orgo_status(0x587, bytes((0x43, 0x10, 0x27, 0x00, 0xF0, 0x02, 0x01, 0x01)))
        self.assertEqual(st, {"homing": 0xF0, "motion": 2, "left_switch": 1, "right_switch": 1})

        pl_bytes = bytes((0x43, 0x11, 0x27, 0x02)) + struct.pack("<hh", 1234, 1234)
        pl = gate.decode_orgo_pulses(0x587, pl_bytes)
        self.assertEqual(pl, {"left_pulses": 1234, "right_pulses": 1234})

        al = gate.decode_orgo_alarm(0x587, bytes((0x43, 0x10, 0x27, 0x01, 0, 0, 0, 0)))
        self.assertEqual(al, {"alarm_active": 0, "alarm_code": 0})

        with self.assertRaises(ValueError):
            gate.decode_orgo_status(0x607, bytes((0x43, 0x10, 0x27, 0x00, 0, 0, 2, 2)))


class NoiseComparisonTests(unittest.TestCase):
    def test_non_repeating_noise_passes_and_repeating_fails(self) -> None:
        rng1 = random.Random(101)
        rng2 = random.Random(202)
        s1 = [rng1.gauss(0.0, 0.005) for _ in range(120)]
        s2 = [rng2.gauss(0.0, 0.005) for _ in range(120)]
        metrics, fails = gate.compare_noise_series("imu_gyro_z", s1, s2, repeat_a=1, repeat_b=2, deterministic=False)
        self.assertEqual(fails, [])
        self.assertIsNotNone(metrics["pearson_r"])
        self.assertLess(abs(metrics["pearson_r"]), 0.5)

        # Near-identical correlated sequence (r ~ 0.999999 as in GZ-04) must fail.
        s1_copy = [v + 1e-7 for v in s1]
        _, rep_fails = gate.compare_noise_series("imu_gyro_z", s1, s1_copy, repeat_a=1, repeat_b=2, deterministic=False)
        self.assertEqual([f.fail_class for f in rep_fails], ["NOISE_REPEAT"])

        # Constant zero-variance stream also fails non-repeating check.
        const = [9.81] * 80
        _, const_fails = gate.compare_noise_series("imu_accel_z", const, list(const), repeat_a=1, repeat_b=2, deterministic=False)
        self.assertEqual([f.fail_class for f in const_fails], ["NOISE_REPEAT"])

    def test_deterministic_seed_mode(self) -> None:
        rng1 = random.Random(777)
        s1 = [rng1.gauss(0.0, 0.01) for _ in range(80)]
        s1_same = [v for v in s1]
        _, ok_fails = gate.compare_noise_series("lidar0_ranges", s1, s1_same, repeat_a=1, repeat_b=2, deterministic=True)
        self.assertEqual(ok_fails, [])

        rng2 = random.Random(888)
        s2 = [rng2.gauss(0.0, 0.01) for _ in range(80)]
        _, div_fails = gate.compare_noise_series("lidar0_ranges", s1, s2, repeat_a=1, repeat_b=2, deterministic=True)
        self.assertEqual([f.fail_class for f in div_fails], ["SEED_DIVERGE"])

    def test_stationary_room_lidar_residuals_cancel_geometry_and_align_by_seq(self) -> None:
        # 32 fixed beams spanning 1.2..8.0 m static room walls + 0.003 m independent noise.
        room_baseline = [1.2 + (6.8 * i / 31.0) for i in range(32)]
        rng_a = random.Random(101)
        rng_b = random.Random(202)
        scans_a = [(seq, {slot: room_baseline[slot] + rng_a.gauss(0.0, 0.003) for slot in range(32)}) for seq in range(10, 30)]
        scans_b = [(seq, {slot: room_baseline[slot] + rng_b.gauss(0.0, 0.003) for slot in range(32)}) for seq in range(12, 32)]
        res_a = gate.compute_lidar_beam_residuals(scans_a)
        res_b = gate.compute_lidar_beam_residuals(scans_b)
        metrics_ent, fails_ent = gate.compare_noise_series("lidar0_ranges", res_a, res_b, repeat_a=1, repeat_b=2, deterministic=False)
        self.assertEqual(fails_ent, [], f"independent stationary room noise must pass entropy check: {metrics_ent}")

        # Identical noise shifted by 2 scans must still pass deterministic --seed check via seq alignment.
        scans_a_shifted = scans_a[2:]
        res_a_shifted = gate.compute_lidar_beam_residuals(scans_a_shifted)
        _, fails_seed = gate.compare_noise_series("lidar0_ranges", res_a, res_a_shifted, repeat_a=1, repeat_b=2, deterministic=True)
        self.assertEqual(fails_seed, [])

        # Identical un-reseeded noise must fail entropy mode.
        _, fails_rep = gate.compare_noise_series("lidar0_ranges", res_a, list(res_a), repeat_a=1, repeat_b=2, deterministic=False)
        self.assertEqual([f.fail_class for f in fails_rep], ["NOISE_REPEAT"])


class AttributionAndCliTests(unittest.TestCase):
    def test_sim_fail_formatting_and_unknown_class_rejected(self) -> None:
        line = gate.format_sim_fail("STREAM_STALL", 2, "stream=depth_0 max_arrival_gap_ms=412.5")
        self.assertEqual(line, "SIM_FAIL[STREAM_STALL]: repeat=2 stream=depth_0 max_arrival_gap_ms=412.5")
        with self.assertRaises(ValueError):
            gate.format_sim_fail("NOT_A_REAL_CLASS", 1, "x")

    def test_summary_table_pass_and_fail(self) -> None:
        report = {
            "robot": "lifter_amr",
            "world": "rolltainer/rolltainer_real_rack.sdf",
            "hold_s": 10.0,
            "max_gap_ms": 300.0,
            "no_lift": False,
            "repeats": [
                {
                    "repeat": 1,
                    "wall_to_ready_s": 5.2,
                    "rtf": 0.991,
                    "streams": {"imu": {"max_arrival_gap_ms": 18.4}},
                    "lift": {"mode": "stroke"},
                    "failures": [],
                    "passed": True,
                },
                {
                    "repeat": 2,
                    "wall_to_ready_s": 5.8,
                    "rtf": 0.985,
                    "streams": {"depth_0": {"max_arrival_gap_ms": 420.0}},
                    "lift": {"mode": "stroke"},
                    "failures": ["SIM_FAIL[STREAM_STALL]: repeat=2 stream=depth_0"],
                    "passed": False,
                },
            ],
            "cross_run_failures": [],
        }
        table = gate.format_summary_table(report)
        self.assertIn("G6_ROLLTAINER_GATE: FAIL 1/2", table)
        self.assertIn("| 1 | 5.20 | 0.991 | 18.4 | ok | PASS |", table)
        self.assertIn("| 2 | 5.80 | 0.985 | 420.0 | ok | FAIL (1) |", table)

    def test_cli_validation_and_launcher_cmd_builder(self) -> None:
        parser = gate.build_arg_parser()
        for bad_argv in (
            ["--repeats", "0"],
            ["--hold-s", "0"],
            ["--max-gap-ms", "-5"],
            ["--min-rtf", "2.5"],
            ["--robot", "../escape"],
            ["--seed", "0"],
            ["--seed", "-1"],
            ["--seed", "4294967296"],
        ):
            args = parser.parse_args(bad_argv)
            with self.assertRaises(ValueError, msg=f"expected ValueError for {bad_argv}"):
                gate.validate_args(args)

        cmd = gate.build_launcher_cmd(
            robot="lifter_amr",
            world="rolltainer/rolltainer_real_rack.sdf",
            image="gazebo_sim:local",
            gpu="auto",
            enable_lift=True,
            ready_file=Path("/tmp/r"),
            container_log=Path("/tmp/c"),
            run_meta_file=Path("/tmp/m"),
            run_id="gz_g6_unit_1",
            seed=42,
        )
        for flag in (
            "--headless",
            "--realism",
            "standard",
            "--enable-depth",
            "--enable-sim-clock",
            "--can-lift-deck",
            "--expose-ground-truth",
            "--ready-file",
            "--container-log",
            "--run-meta-file",
            "--run-id",
            "--seed",
            "42",
        ):
            self.assertIn(flag, cmd)

    def test_self_test_and_dry_run_cli_without_docker(self) -> None:
        script = str(CHECKS_DIR / "gz_rolltainer_gate.py")
        res_st = subprocess.run([sys.executable, "-OB", script, "--self-test"], text=True, capture_output=True, timeout=20)
        self.assertEqual(res_st.returncode, 0, res_st.stderr)
        self.assertIn("G6_SELF_TEST: PASS", res_st.stdout)

        res_dr = subprocess.run(
            [
                sys.executable, "-B", script,
                "--repeats", "2",
                "--robot", "lifter_amr",
                "--world", "rolltainer/rolltainer_real_rack.sdf",
                "--gpu", "cpu",
                "--dry-run",
            ],
            text=True,
            capture_output=True,
            timeout=20,
        )
        self.assertEqual(res_dr.returncode, 0, res_dr.stderr)
        self.assertIn("G6_DRY_RUN: PASS", res_dr.stdout)
        self.assertIn("GAZEBO_SIM_ORGO_DECK=true", res_dr.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_DEPTH=1", res_dr.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_SIM_CLOCK=1", res_dr.stdout)
        self.assertIn("GAZEBO_SIM_EXPOSE_GT=1", res_dr.stdout)

    def test_robot_profile_resolution_for_all_models_and_non_depth_dry_run(self) -> None:
        lifter = gate.resolve_robot_gate_profile("lifter_amr")
        self.assertTrue(lifter.can_lift_deck)
        self.assertTrue(lifter.has_depth)
        self.assertTrue(lifter.has_lidar_1)
        self.assertEqual(len(lifter.stream_specs), 8)
        self.assertEqual(lifter.target_ports, gate.ALL_TARGET_PORTS)

        cart = gate.resolve_robot_gate_profile("trolley_cart")
        self.assertFalse(cart.can_lift_deck)
        self.assertFalse(cart.has_depth)
        self.assertFalse(cart.has_lidar_1)
        self.assertEqual([s[0] for s in cart.stream_specs], ["sim_clock", "wheel_state", "lidar_0", "imu", "ground_truth"])
        self.assertEqual(cart.target_ports, (26549, 26550, 26551, 26560, 26570, 26595))

        arm_prof = gate.resolve_robot_gate_profile("arm_amr")
        self.assertFalse(arm_prof.can_lift_deck)
        self.assertFalse(arm_prof.has_depth)
        self.assertTrue(arm_prof.has_lidar_1)
        self.assertEqual(len(arm_prof.stream_specs), 6)

        for dual_depth_stem in ("dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461"):
            prof = gate.resolve_robot_gate_profile(dual_depth_stem)
            self.assertFalse(prof.can_lift_deck)
            self.assertTrue(prof.has_depth)
            self.assertTrue(prof.has_lidar_1)
            self.assertEqual(len(prof.stream_specs), 8)

        generic = gate.resolve_robot_gate_profile("generic_diff_drive")
        self.assertFalse(generic.can_lift_deck)
        self.assertFalse(generic.has_depth)
        self.assertFalse(generic.has_lidar_1)
        self.assertEqual(len(generic.stream_specs), 5)

        script = str(CHECKS_DIR / "gz_rolltainer_gate.py")
        res_cart = subprocess.run(
            [
                sys.executable, "-B", script,
                "--repeats", "1",
                "--robot", "trolley_cart",
                "--world", "basic/calibration_room.sdf",
                "--gpu", "cpu",
                "--dry-run",
            ],
            text=True,
            capture_output=True,
            timeout=20,
        )
        self.assertEqual(res_cart.returncode, 0, res_cart.stderr)
        self.assertIn("G6_DRY_RUN: PASS", res_cart.stdout)
        self.assertIn("depth=off lift=off streams=5", res_cart.stdout)

    def test_port_leak_check_detects_active_listener(self) -> None:
        import socket

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", 0))
        port = srv.getsockname()[1]
        srv.listen(1)
        try:
            busy = gate._check_ports_free((port,))
            self.assertEqual(len(busy), 1)
            self.assertEqual(busy[0][0], port)
        finally:
            srv.close()
        self.assertEqual(gate._check_ports_free((port,)), [])

    def test_lift_probe_waits_for_stop_idle_before_down(self) -> None:
        self.assertIn('out["snapshots"]["stopped"]', gate._CAN_PROBE_PY)
        self.assertNotIn("time.sleep(0.35)", gate._CAN_PROBE_PY)



if __name__ == "__main__":
    unittest.main()
