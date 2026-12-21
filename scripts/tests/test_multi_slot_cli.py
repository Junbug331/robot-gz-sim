#!/usr/bin/env python3
"""Unit tests for multi-slot parallel simulation CLI options (--slot, --cpuset-cpus)."""
from __future__ import annotations

import os
import subprocess
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN_SCRIPT = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"


def _dry_run(extra_args: list[str], env_extra: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ)
    env.pop("GAZEBO_SIM_SLOT", None)
    env.pop("GAZEBO_SIM_CPUSET_CPUS", None)
    if env_extra:
        env.update(env_extra)
    cmd = [
        "bash",
        str(RUN_SCRIPT),
        "--dry-run",
        "--headless",
        "--gpu",
        "cpu",
        "--robot",
        "lifter_amr",
        "--world",
        "basic/calibration_room.sdf",
        *extra_args,
    ]
    return subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=20)


class MultiSlotCliTests(unittest.TestCase):
    def test_default_slot_zero_keeps_standard_ports(self) -> None:
        p = _dry_run(["--enable-sim-clock", "--enable-depth", "--can-lift-deck", "--web-relay-port", "19096"])
        self.assertEqual(p.returncode, 0, msg=p.stderr)
        out = p.stdout
        self.assertIn("DRY_RUN: PASS", out)
        self.assertIn("slot=0", out)
        self.assertIn("cpuset=none", out)
        self.assertIn("127.0.0.1:26550=", out)
        self.assertIn("127.0.0.1:26549=", out)
        self.assertIn("127.0.0.1:26575=", out)
        self.assertIn("127.0.0.1:19096=", out)
        self.assertIn("gazebo_sim_slot=0", out)
        self.assertNotIn("--cpuset-cpus", out)

    def test_slot_2_shifts_sensor_ports_but_keeps_container_uds_and_web_port(self) -> None:
        p = _dry_run([
            "--slot", "2",
            "--cpuset-cpus", "8-15",
            "--enable-sim-clock",
            "--enable-depth",
            "--expose-ground-truth",
            "--can-lift-deck",
            "--web-relay-port", "19296",
        ])
        self.assertEqual(p.returncode, 0, msg=p.stderr)
        out = p.stdout
        self.assertIn("DRY_RUN: PASS", out)
        self.assertIn("slot=2", out)
        self.assertIn("cpuset=8-15", out)
        self.assertIn("gazebo_sim_slot=2", out)
        self.assertIn("--cpuset-cpus 8-15", out)
        # Host ports shifted by +200, mapped to standard container-side UDS socket names
        self.assertRegex(out, r"127\.0\.0\.1:26750=[^ ]+/26550\.sock")
        self.assertRegex(out, r"127\.0\.0\.1:26749=[^ ]+/26549\.sock")
        self.assertRegex(out, r"127\.0\.0\.1:26775=[^ ]+/26575\.sock")
        self.assertRegex(out, r"127\.0\.0\.1:26795=[^ ]+/26595\.sock")
        # Caller-specified web relay port stays unshifted on both sides
        self.assertRegex(out, r"127\.0\.0\.1:19296=[^ ]+/19296\.sock")
        # Standard slot-0 host ports must NOT be bound by slot 2
        self.assertNotIn("127.0.0.1:26550=", out)
        self.assertNotIn("127.0.0.1:26549=", out)
        # Container name includes _s2 suffix
        self.assertRegex(out, r"--name gazebo_sim_[0-9]+_[0-9]+_s2\b")

    def test_distinct_slots_have_disjoint_host_port_sets(self) -> None:
        seen_ports: dict[int, set[str]] = {}
        for slot in range(4):
            p = _dry_run([
                "--slot", str(slot),
                "--enable-sim-clock",
                "--enable-depth",
                "--expose-ground-truth",
                "--can-lift-deck",
                "--web-relay-port", str(19096 + slot * 100),
            ])
            self.assertEqual(p.returncode, 0, msg=p.stderr)
            relay_line = next(ln for ln in p.stdout.splitlines() if ln.startswith("DRY_RUN_HOST_RELAY:"))
            ports = set()
            for tok in relay_line.split():
                if tok.startswith("127.0.0.1:"):
                    ports.add(tok.split("=", 1)[0])
            self.assertTrue(len(ports) >= 10)
            for other_slot, other_ports in seen_ports.items():
                self.assertEqual(ports & other_ports, set(), msg=f"slot {slot} collided with slot {other_slot}")
            seen_ports[slot] = ports

    def test_invalid_slot_and_conflicts_refused(self) -> None:
        for bad in ("-1", "10", "abc"):
            p = _dry_run(["--slot", bad])
            self.assertEqual(p.returncode, 2, msg=f"expected exit 2 for --slot {bad}")
        p_ros2 = _dry_run(["--slot", "1", "--transport", "ros2"])
        self.assertEqual(p_ros2.returncode, 2)
        p_parity = _dry_run(["--slot", "1", "--check-mode", "parity"])
        self.assertEqual(p_parity.returncode, 2)
        p_cpuset = _dry_run(["--cpuset-cpus", "0;rm -rf /"])
        self.assertEqual(p_cpuset.returncode, 2)

    def test_extra_relay_ports_slot_shifted_and_validated(self) -> None:
        p0 = _dry_run([
            "--can-lift-deck",
            "--web-relay-port", "19096",
            "--extra-relay-port", "5610",
            "--extra-relay-port", "5611",
        ])
        self.assertEqual(p0.returncode, 0, msg=p0.stderr)
        self.assertRegex(p0.stdout, r"GAZEBO_SIM_EXTRA_RELAY_PORTS=5610\\?,5611")
        self.assertRegex(p0.stdout, r"127\.0\.0\.1:5610=[^ ]+/5610\.sock")
        self.assertRegex(p0.stdout, r"127\.0\.0\.1:5611=[^ ]+/5611\.sock")

        p2 = _dry_run([
            "--slot", "2",
            "--can-lift-deck",
            "--web-relay-port", "19296",
            "--extra-relay-port", "5610",
            "--extra-relay-port", "5611",
        ])
        self.assertEqual(p2.returncode, 0, msg=p2.stderr)
        self.assertRegex(p2.stdout, r"GAZEBO_SIM_EXTRA_RELAY_PORTS=5610\\?,5611")
        self.assertRegex(p2.stdout, r"127\.0\.0\.1:5810=[^ ]+/5610\.sock")
        self.assertRegex(p2.stdout, r"127\.0\.0\.1:5811=[^ ]+/5611\.sock")
        self.assertNotIn("127.0.0.1:5610=", p2.stdout)

        # Requires --can-lift-deck, rejects invalid/duplicate/web-colliding ports
        for bad_args in (
            ["--extra-relay-port", "5610"],
            ["--can-lift-deck", "--extra-relay-port", "0"],
            ["--can-lift-deck", "--extra-relay-port", "70000"],
            ["--can-lift-deck", "--extra-relay-port", "5610", "--extra-relay-port", "5610"],
            ["--can-lift-deck", "--web-relay-port", "19096", "--extra-relay-port", "19096"],
        ):
            bad = _dry_run(bad_args)
            self.assertEqual(bad.returncode, 2, msg=f"expected exit 2 for {bad_args}: {bad.stdout} {bad.stderr}")


if __name__ == "__main__":
    unittest.main()
