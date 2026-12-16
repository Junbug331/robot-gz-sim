#!/usr/bin/env python3
"""Unit tests for the first-class manual 2-terminal agent_drive workflow and config save-back."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TEST_DIR = Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
SIM_DIR = ADAPTER_DIR.parent.parent
SIM_SH = SIM_DIR / "sim.sh"


class ManualWorkflowTests(unittest.TestCase):
    def test_sim_sh_manual_subcommand_dry_run_forwards_all_flags(self) -> None:
        with tempfile.TemporaryDirectory(prefix="manual_ad_root_") as td:
            fake_ad = Path(td) / "ad"
            (fake_ad / "app").mkdir(parents=True)
            (fake_ad / "CMakeLists.txt").write_text("project(agent_drive)\n", encoding="utf-8")
            p = subprocess.run(
                [
                    str(SIM_SH), "manual",
                    "--robot", "lifter", "--world", "pick",
                    "--realism", "realistic", "--gpu", "cpu", "--lidar-backend", "auto",
                    "--agent-drive", str(fake_ad), "--save-config-back", "--headless", "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            self.assertIn("DRY_RUN: PASS", p.stdout)
            self.assertIn("realism=standard", p.stdout)
            self.assertIn("lidar_backend=swept", p.stdout)
            self.assertIn("DRY_RUN_ROBOT: PASS", p.stdout)
            self.assertIn("manual=1", p.stdout)
            self.assertIn("save_config_back=1", p.stdout)
            self.assertIn("DRY_RUN_MANUAL: env_sh=", p.stdout)

    def test_print_manual_hint_banner_and_legacy_modes(self) -> None:
        hint_py = SCRIPTS_DIR / "print_manual_hint.py"
        # 1. Legacy 2-arg mode still works.
        p_leg = subprocess.run(
            [sys.executable, "-B", str(hint_py), "ulamr_a600_vesc", "robot-gz-sim"],
            capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_leg.returncode, 0, p_leg.stderr)
        self.assertIn("agent_drive_web_live", p_leg.stdout)
        self.assertIn("--config-selected", p_leg.stdout)

        # 2. Full --manual-banner prints Terminal 2 Option A/B and Terminal 3 sensor commands (using IMU).
        p_ban = subprocess.run(
            [
                sys.executable, "-B", str(hint_py), "--manual-banner",
                "--robot", "ulamr_a600_vesc", "--profile", "ulamr_a600_vesc",
                "--world", "rolltainer_pick", "--map-file", "maps/rolltainer_pick.pcd",
                "--port", "9090", "--stage-dir", "/tmp/stage_x", "--cont-stage-dir", "/root/workspace/stage_x",
                "--log-dir", "/tmp/logs_x", "--sim-container", "gazebo_sim_123",
                "--dev-container", "agent_drive", "--sim-dir", str(SIM_DIR),
                "--streams", "wheels=LIVE(:26550), LiDAR=LIVE(:26560), IMU=LIVE(:26570)",
                "--save-config-back", "--save-config-dir", "/tmp/saved_cfg",
            ],
            capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_ban.returncode, 0, p_ban.stderr)
        self.assertIn("GAZEBO_MANUAL_READY", p_ban.stdout)
        self.assertIn("Option A (inside existing agent_drive dev container):", p_ban.stdout)
        self.assertIn("Option B (from host shell via docker exec):", p_ban.stdout)
        self.assertIn("source /root/workspace/stage_x/env.sh", p_ban.stdout)
        self.assertIn("docker exec -it agent_drive", p_ban.stdout)
        self.assertIn("sensor unplug imu --container gazebo_sim_123", p_ban.stdout)
        self.assertIn("sensor replug lidar_0 --container gazebo_sim_123", p_ban.stdout)
        self.assertIn("sensor unplug depth_0 --container gazebo_sim_123", p_ban.stdout)
        self.assertIn("sensor unplug wheels --container gazebo_sim_123", p_ban.stdout)
        self.assertNotIn("motion sensor", p_ban.stdout.lower())

    def test_manual_env_sh_and_config_save_back_helpers(self) -> None:
        with tempfile.TemporaryDirectory(prefix="manual_saveback_") as td:
            root = Path(td)
            run_dir = root / "run"
            prof_dir = run_dir / "profile"
            dst_dir = root / "saved_profile"
            prof_dir.mkdir(parents=True)
            (prof_dir / "main.yaml").write_text("robot:\n  description: ulamr_a600_vesc\n", encoding="utf-8")
            (prof_dir / "collision_prevention.json").write_text('{"enabled": true}\n', encoding="utf-8")
            (run_dir / "gazebo.meta").write_text("container=gazebo_sim_test_1\ncontainer_id=abcdef012345\n", encoding="utf-8")

            cmd = (
                f'set -euo pipefail; '
                f'source "{SCRIPTS_DIR}/gazebo_robot_helpers.sh"; '
                f'source "{SCRIPTS_DIR}/lib/manual_mode.sh"; '
                f'RUN_DIR="{run_dir}"; CONT_RUN_DIR="{run_dir}"; LOG_DIR="{root}/logs"; CONT_LOG_DIR="{root}/logs"; '
                f'MAP_FILE="maps/test.pcd"; WEB_PORT=9095; ROBOT_STEM="ulamr_a600_vesc"; MAP_STEM="test"; '
                f'ENABLE_ARM=0; ARM_INTERLOCK_KEY=ROBOT_MANIPULATOR_OBSERVE_ONLY; '
                f'SAVE_CONFIG_BACK=1; SAVE_CONFIG_DIR="{dst_dir}"; PROFILE_SRC_DIR="{dst_dir}"; '
                f'snapshot_staged_config_checksums; '
                f'write_manual_env_sh; '
                f'echo "# modified" >> "{prof_dir}/main.yaml"; '
                f'save_back_modified_config; '
                f'source "{run_dir}/env.sh"; '
                f'printf "CFG=%s\\nTOOLS=%s\\nPORT=%s\\nCTR=%s\\n" "$AGENT_DRIVE_SIM_CONFIG" "$AGENT_DRIVE_TOOLS_DIR" "$AGENT_DRIVE_SIM_PORT" "$AGENT_DRIVE_SIM_CONTAINER"'
            )
            p = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            self.assertIn(f"CFG={run_dir}/profile/main.yaml", p.stdout)
            self.assertIn(f"TOOLS={run_dir}/tools", p.stdout)
            self.assertIn("PORT=9095", p.stdout)
            self.assertIn("CTR=gazebo_sim_test_1", p.stdout)
            # Only modified main.yaml was saved back; unmodified collision_prevention.json was untouched.
            self.assertTrue((dst_dir / "main.yaml").is_file())
            self.assertIn("# modified", (dst_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertFalse((dst_dir / "collision_prevention.json").exists())


if __name__ == "__main__":
    unittest.main()
