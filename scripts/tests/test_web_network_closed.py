#!/usr/bin/env python3
"""Dry-run & contract tests for core --web-relay-port / --extra-relay-port without --can-lift-deck."""
from __future__ import annotations

import os
import subprocess
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN_SIM = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"


def _clean_env() -> dict[str, str]:
    env = os.environ.copy()
    for k in ("GAZEBO_SIM_SLOT", "BUILDPOOL_SIM_SLOT", "GAZEBO_SIM_IMAGE"):
        env.pop(k, None)
    return env


class WebNetworkClosedCoreTests(unittest.TestCase):
    def test_relay_ports_work_without_can_lift_deck_and_no_net_admin_or_orgo_deck(self) -> None:
        proc = subprocess.run(
            [
                "bash",
                str(RUN_SIM),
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
                "--web-relay-port",
                "9180",
                "--extra-relay-port",
                "5610",
                "--extra-relay-port",
                "5611",
            ],
            env=_clean_env(),
            capture_output=True,
            text=True,
            timeout=20,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)
        out = proc.stdout
        self.assertIn("GAZEBO_SIM_WEB_PORT=9180", out)
        self.assertRegex(out, r"GAZEBO_SIM_EXTRA_RELAY_PORTS=5610\\?,5611")
        self.assertNotIn("NET_ADMIN", out)
        self.assertNotIn("GAZEBO_SIM_ORGO_DECK", out)
        self.assertIn("127.0.0.1:26650=", out)
        self.assertIn("127.0.0.1:9180=", out)
        self.assertIn("127.0.0.1:5710=", out)
        self.assertIn("127.0.0.1:5711=", out)


if __name__ == "__main__":
    unittest.main()
