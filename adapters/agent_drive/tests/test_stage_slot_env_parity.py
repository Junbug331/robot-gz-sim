"""Verify stage_robot_profile.py and stage_slam_only_pair.py honor GAZEBO_SIM_SLOT / BUILDPOOL_SIM_SLOT."""
from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[3]
ADAPTER_DIR = SIM_ROOT / "adapters" / "agent_drive"
STAGE_SINGLE = ADAPTER_DIR / "scripts" / "stage_robot_profile.py"
STAGE_PAIR = ADAPTER_DIR / "scripts" / "stage_slam_only_pair.py"
FIDELITY_MD = ADAPTER_DIR / "FIDELITY.md"


class StageSlotEnvParityTests(unittest.TestCase):
    def test_stage_robot_profile_honors_buildpool_and_gazebo_sim_slot_env(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_bp = Path(tmp) / "bp_s1"
            env = {k: v for k, v in os.environ.items() if k not in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT")}
            env["BUILDPOOL_SIM_SLOT"] = "1"
            res = subprocess.run(
                [
                    sys.executable, "-IB", str(STAGE_SINGLE),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "smart_cart",
                    "--robot", "smart_cart",
                    "--out-dir", str(out_bp),
                ],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            main_txt = (out_bp / "main.yaml").read_text(encoding="utf-8")
            motor_txt = (out_bp / "motor.yaml").read_text(encoding="utf-8")
            self.assertIn("lidar_port: 26660", main_txt)
            self.assertIn("26670", main_txt)
            self.assertIn("26650", motor_txt)
            self.assertIn("26651", motor_txt)

            # Explicit --slot 0 conflicts with leased BUILDPOOL_SIM_SLOT=1 -> REFUSED (exit 2)
            out_conflict = Path(tmp) / "conflict_s0"
            res_conflict = subprocess.run(
                [
                    sys.executable, "-IB", str(STAGE_SINGLE),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "smart_cart",
                    "--robot", "smart_cart",
                    "--slot", "0",
                    "--out-dir", str(out_conflict),
                ],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res_conflict.returncode, 2, res_conflict.stdout + res_conflict.stderr)
            self.assertIn("BUILDPOOL_SIM_SLOT", res_conflict.stderr)

            # Without a pool lease, explicit --slot 0 overrides GAZEBO_SIM_SLOT=1
            env_gz = {k: v for k, v in os.environ.items() if k not in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT")}
            env_gz["GAZEBO_SIM_SLOT"] = "1"
            out_exp = Path(tmp) / "exp_s0"
            res2 = subprocess.run(
                [
                    sys.executable, "-IB", str(STAGE_SINGLE),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "smart_cart",
                    "--robot", "smart_cart",
                    "--slot", "0",
                    "--out-dir", str(out_exp),
                ],
                env=env_gz,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res2.returncode, 0, res2.stdout + res2.stderr)
            self.assertIn("lidar_port: 26560", (out_exp / "main.yaml").read_text(encoding="utf-8"))

    def test_stage_slam_only_pair_honors_buildpool_sim_slot_env(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_bp = Path(tmp) / "pair_s2"
            env = {k: v for k, v in os.environ.items() if k not in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT")}
            env["BUILDPOOL_SIM_SLOT"] = "2"
            res = subprocess.run(
                [
                    sys.executable, "-IB", str(STAGE_PAIR),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--robot", "leadshine1",
                    "--out-dir", str(out_bp),
                ],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            slam_txt = (out_bp / "profile_slam_only" / "main.yaml").read_text(encoding="utf-8")
            mock_txt = (out_bp / "profile_client_dev_mock" / "motor.yaml").read_text(encoding="utf-8")
            self.assertIn("lidar_port: 26760", slam_txt)
            self.assertIn("26750", mock_txt)
            self.assertIn("5756", slam_txt)

    def test_fidelity_register_records_gz_slot_isolation_row(self) -> None:
        txt = FIDELITY_MD.read_text(encoding="utf-8")
        self.assertIn("| GZ-SLOT-ISOLATION |", txt)


if __name__ == "__main__":
    unittest.main()
