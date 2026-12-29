#!/usr/bin/env python3
"""Adapter dry-run tests for --web-network host|closed (run_gazebo_robot.sh) and D2D fleet wiring (run_gazebo_fleet.sh)."""
from __future__ import annotations

import os
import subprocess
import unittest
from pathlib import Path

ADAPTER_DIR = Path(__file__).resolve().parents[1]
SIM_ROOT = ADAPTER_DIR.parents[1]
RUN_ROBOT = ADAPTER_DIR / "scripts" / "run_gazebo_robot.sh"
RUN_FLEET = ADAPTER_DIR / "scripts" / "run_gazebo_fleet.sh"


def _clean_env() -> dict[str, str]:
    env = os.environ.copy()
    for k in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT", "GAZEBO_SIM_IMAGE"):
        env.pop(k, None)
    return env


class WebNetworkClosedAndFleetAdapterTests(unittest.TestCase):
    def test_slot0_unchanged_host_and_slot1_defaults_closed(self) -> None:
        # Slot 0 default: host network, no --web-relay-port, no NET_ADMIN, no ORGO_DECK
        p0 = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "basic/calibration_room.sdf",
                "--port",
                "9180",
                "--agent-container",
                "ephemeral",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(p0.returncode, 0, p0.stderr + p0.stdout)
        self.assertIn("DRY_RUN_WEB_URL: http://127.0.0.1:9180 (note: web_live binds 0.0.0.0:9180)", p0.stdout)
        self.assertIn("camera_endpoint=tcp://127.0.0.1:26590", p0.stdout)
        self.assertNotIn("camera_advertise_host_slot_ports:=false", p0.stdout)
        self.assertNotIn("GAZEBO_SIM_WEB_PORT", p0.stdout)
        self.assertNotIn("NET_ADMIN", p0.stdout)
        self.assertNotIn("GAZEBO_SIM_ORGO_DECK", p0.stdout)

        # Slot 1 default: closed network, --web-relay-port 9181, unshifted camera_endpoint=26590, no lift/NET_ADMIN
        p1 = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "basic/calibration_room.sdf",
                "--slot",
                "1",
                "--port",
                "9181",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(p1.returncode, 0, p1.stderr + p1.stdout)
        self.assertIn("web_mode=ephemeral", p1.stdout)
        self.assertIn("can_lift_deck=0", p1.stdout)
        self.assertIn("slot=1", p1.stdout)
        self.assertIn("camera_endpoint=tcp://127.0.0.1:26590", p1.stdout)
        self.assertIn("camera_advertise_host_slot_ports:=false", p1.stdout)
        self.assertIn("sim_slot:=1", p1.stdout)
        self.assertIn("DRY_RUN_WEB_URL: http://127.0.0.1:9181 (loopback relay into isolated simulator container)", p1.stdout)
        self.assertIn("GAZEBO_SIM_WEB_PORT=9181", p1.stdout)
        self.assertNotIn("NET_ADMIN", p1.stdout)
        self.assertNotIn("GAZEBO_SIM_ORGO_DECK", p1.stdout)
        self.assertIn("127.0.0.1:26650=", p1.stdout)
        self.assertIn("127.0.0.1:9181=", p1.stdout)

    def test_slot1_explicit_host_option_wins(self) -> None:
        p1h = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "basic/calibration_room.sdf",
                "--slot",
                "1",
                "--port",
                "9182",
                "--web-network",
                "host",
                "--agent-container",
                "ephemeral",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(p1h.returncode, 0, p1h.stderr + p1h.stdout)
        self.assertIn("camera_endpoint=tcp://127.0.0.1:26690", p1h.stdout)
        self.assertNotIn("camera_advertise_host_slot_ports:=false", p1h.stdout)
        self.assertIn("DRY_RUN_WEB_URL: http://127.0.0.1:9182 (note: web_live binds 0.0.0.0:9182)", p1h.stdout)
        self.assertNotIn("GAZEBO_SIM_WEB_PORT", p1h.stdout)

    def test_explicit_closed_refuses_manual_and_non_ephemeral(self) -> None:
        pm = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "basic/calibration_room.sdf",
                "--manual",
                "--web-network",
                "closed",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=20,
        )
        self.assertEqual(pm.returncode, 2)
        self.assertIn("REFUSED: --web-network closed is incompatible with --manual", pm.stderr)

        pc = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "basic/calibration_room.sdf",
                "--agent-container",
                "agent_drive",
                "--web-network",
                "closed",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=20,
        )
        self.assertEqual(pc.returncode, 2)
        self.assertIn("REFUSED: --web-network closed requires ephemeral", pc.stderr)

        pl = subprocess.run(
            [
                "bash",
                str(RUN_ROBOT),
                "--dry-run",
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "lifter_amr",
                "--world",
                "basic/calibration_room.sdf",
                "--can-lift-deck",
                "--web-network",
                "host",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=20,
        )
        self.assertEqual(pl.returncode, 2)
        self.assertIn("REFUSED: --web-network host is incompatible with --can-lift-deck", pl.stderr)

    def test_dry_run_fleet_fast_forward_and_d2d_wiring(self) -> None:
        fleet_yaml = SIM_ROOT / "fleets" / "smart_cart_convoy_3_d2d.fleet.yaml"
        proc_fleet = subprocess.run(
            [
                "bash",
                str(RUN_FLEET),
                "--fleet",
                str(fleet_yaml),
                "--sim-only",
                "--gpu",
                "cpu",
                "--clock-mode",
                "fast_forward",
                "--sim-speed",
                "2",
                "--dry-run",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(proc_fleet.returncode, 0, proc_fleet.stderr)
        self.assertIn("DRY_RUN_FLEET: PASS", proc_fleet.stdout)
        self.assertIn("d2d_enabled=1", proc_fleet.stdout)
        self.assertIn("d2d_mode=impaired", proc_fleet.stdout)
        self.assertIn("d2d_ctl_port=19000", proc_fleet.stdout)
        self.assertIn("clock_mode=fast_forward", proc_fleet.stdout)


if __name__ == "__main__":
    unittest.main()
