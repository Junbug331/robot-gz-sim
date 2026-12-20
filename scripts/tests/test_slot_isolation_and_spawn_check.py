"""Unit tests for GZ-SLOT-ISOLATION fail-closed slot, spawn-pose, and LiDAR spec checker."""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]
CHECK_SCRIPT = SIM_ROOT / "scripts" / "runtime" / "check_slot_and_spawn.py"


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")


class SlotAndSpawnCheckTests(unittest.TestCase):
    def test_load_expected_lidar_spec_and_clean_pass(self) -> None:
        self.assertTrue(CHECK_SCRIPT.is_file(), f"missing {CHECK_SCRIPT}")
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            ready = tdir / "ready.txt"
            ready.write_text("GAZEBO_SIM_RUNNING: container=c1 slot=1 ports=26650,26660\n", encoding="utf-8")
            tp = tdir / "true_poses.jsonl"
            _write_jsonl(tp, [{"sim_t_s": 0.1, "x": 0.01, "y": -3.99, "yaw": 1.57}])
            lh = tdir / "lidar_headers.jsonl"
            _write_jsonl(
                lh,
                [{"port_idx": 0, "num_beams": 2160, "sim_t_s": 0.1 * i} for i in range(1, 15)],
            )
            res = subprocess.run(
                [
                    sys.executable, "-IB", str(CHECK_SCRIPT),
                    "--robot", "trolley_cart",
                    "--expected-slot", "1",
                    "--ready-file", str(ready),
                    "--true-poses", str(tp),
                    "--spawn-x", "0.0",
                    "--spawn-y", "-4.0",
                    "--lidar-headers", str(lh),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            self.assertIn("SLOT_SPAWN_CHECK: PASS", res.stdout)

    def test_refuses_slot_mismatch_wrong_spawn_and_foreign_lidar(self) -> None:
        self.assertTrue(CHECK_SCRIPT.is_file(), f"missing {CHECK_SCRIPT}")
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            # Replays the exact GZ-SLOT-ISOLATION failure: Gazebo on slot 1,
            # foreign robot on slot 0 at (0,0) with 811 beams at 4.7 Hz.
            ready = tdir / "ready.txt"
            ready.write_text("GAZEBO_SIM_RUNNING: container=c1 slot=1 ports=26650,26660\n", encoding="utf-8")
            tp = tdir / "true_poses.jsonl"
            _write_jsonl(tp, [{"sim_t_s": 0.1, "x": 0.0, "y": 0.0, "yaw": 0.0}])
            lh = tdir / "lidar_headers.jsonl"
            _write_jsonl(
                lh,
                [{"port_idx": 0, "num_beams": 811, "sim_t_s": i / 4.71} for i in range(1, 15)],
            )
            res = subprocess.run(
                [
                    sys.executable, "-IB", str(CHECK_SCRIPT),
                    "--robot", "trolley_cart",
                    "--expected-slot", "0",
                    "--ready-file", str(ready),
                    "--true-poses", str(tp),
                    "--spawn-x", "0.0",
                    "--spawn-y", "-4.0",
                    "--lidar-headers", str(lh),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
            combined = res.stdout + res.stderr
            self.assertIn("SLOT_MISMATCH", combined)
            self.assertIn("SPAWN_POSE", combined)
            self.assertIn("LIDAR_BEAMS", combined)
            self.assertIn("LIDAR_RATE", combined)

    def test_run_gazebo_sim_refuses_slot_conflicting_with_buildpool_lease(self) -> None:
        import os
        env = {k: v for k, v in os.environ.items() if k not in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT")}
        env["BUILDPOOL_SIM_SLOT"] = "1"
        res = subprocess.run(
            ["bash", str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"), "--headless", "--dry-run", "--slot", "0", "--robot", "trolley_cart"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        self.assertIn("conflicts with leased BUILDPOOL_SIM_SLOT", res.stderr)


if __name__ == "__main__":
    unittest.main()
