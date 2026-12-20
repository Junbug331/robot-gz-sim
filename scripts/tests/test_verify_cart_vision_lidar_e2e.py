#!/usr/bin/env python3
"""Unit tests for frame-edge pose synchronization and slot wiring in verify_cart_vision_lidar_e2e.py."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
CHECKS_DIR = SIM_ROOT / "scripts" / "checks"
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import verify_cart_vision_lidar_e2e as v  # noqa: E402


class _FakeTurnClock:
    """Synthetic 50 Hz true pose rotating at 0.60 rad/s vs 10 Hz sample-and-hold SLAM pose."""

    def __init__(self) -> None:
        self.t_s = 0.0
        self.wz_rad_s = 0.60
        self.slam_period_s = 0.10
        self.last_slam_frame = 0
        self.last_slam_yaw = 0.0
        self.status_calls = 0

    def advance(self, dt_s: float) -> None:
        self.t_s += dt_s
        new_frame = int(self.t_s / self.slam_period_s)
        if new_frame > self.last_slam_frame:
            self.last_slam_frame = new_frame
            # Exact SLAM pose stamped at the 10 Hz frame instant.
            self.last_slam_yaw = v._wrap_angle(self.wz_rad_s * (new_frame * self.slam_period_s))

    def gt_latest(self) -> dict[str, float]:
        return {
            "x": 0.0,
            "y": 0.0,
            "yaw": v._wrap_angle(self.wz_rad_s * self.t_s),
            "t": self.t_s,
        }

    def get(self, path: str) -> dict[str, object]:
        if path == "/api/pose":
            return {
                "x": 0.0,
                "y": 0.0,
                "theta": self.last_slam_yaw,
                "frame": self.last_slam_frame,
                "session": 1,
                "resets": 0,
            }
        if path == "/api/status":
            self.status_calls += 1
            return {"state": "running", "frame_count": self.last_slam_frame}
        raise AssertionError(f"unexpected GET {path}")

    def post(self, path: str, payload: dict[str, object] | None = None) -> dict[str, object]:
        return {"ok": True}


class VerifyCartVisionLidarSyncTests(unittest.TestCase):
    def test_drive_and_sample_edge_triggers_on_new_frame_and_bounds_turn_skew(self) -> None:
        sim = _FakeTurnClock()
        orig_mono = v.time.monotonic
        orig_sleep = v.time.sleep
        tick_calls: list[float] = []

        def fake_mono() -> float:
            return sim.t_s

        def fake_sleep(dt: float) -> None:
            sim.advance(dt)

        class _FakeGt:
            def latest(self) -> dict[str, float]:
                return sim.gt_latest()

        v.time.monotonic = fake_mono  # type: ignore[assignment]
        v.time.sleep = fake_sleep  # type: ignore[assignment]
        try:
            errs, statuses = v._drive_and_sample(
                sim,  # type: ignore[arg-type]
                _FakeGt(),  # type: ignore[arg-type]
                [(0.0, 0.0, math.pi)],
                tol_m=0.25,
                tol_yaw_rad=0.10,
                leg_timeout_s=20.0,
                on_tick=lambda _gt, _st: tick_calls.append(sim.t_s),
                pose_poll_s=0.01,
                status_poll_s=0.15,
            )
        finally:
            v.time.monotonic = orig_mono  # type: ignore[assignment]
            v.time.sleep = orig_sleep  # type: ignore[assignment]

        yaw_rmse = v._rmse([e[1] for e in errs])
        # ~5.1 s turn at 0.60 rad/s => ~51 distinct 10 Hz SLAM frames (not 510 duplicate 100 Hz polls).
        self.assertGreaterEqual(len(errs), 45)
        self.assertLessEqual(len(errs), 60)
        # Without frame-edge sync, 0.60 rad/s * 0.05 s average skew is ~1.72 deg; with 10 ms edge sync
        # worst-case quantization is <= 0.60 rad/s * 0.01 s = 0.344 deg.
        self.assertLess(yaw_rmse, 0.35)
        # /api/status and on_tick remain at ~0.15 s cadence (~35 calls), never 100 Hz (~510 calls).
        self.assertEqual(len(statuses), sim.status_calls)
        self.assertEqual(len(tick_calls), len(statuses))
        self.assertLess(len(statuses), 50)

    def test_slot_argument_validation_rejects_out_of_range(self) -> None:
        rc = v.main(["--slot", "12"])
        self.assertEqual(rc, 2)


if __name__ == "__main__":
    unittest.main()
