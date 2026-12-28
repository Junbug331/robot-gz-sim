#!/usr/bin/env python3
"""Unit tests for scripts/runtime/drive_fault_switch.py (live motor-drive fault injection CLI)."""

from __future__ import annotations

import io
import json
import subprocess
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

SIM_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM_ROOT / "scripts" / "runtime"))

import drive_fault_switch as dfs  # noqa: E402


def _cp(stdout: str = "", stderr: str = "", rc: int = 0) -> subprocess.CompletedProcess[str]:
    return subprocess.CompletedProcess(args=[], returncode=rc, stdout=stdout, stderr=stderr)


def _make_dump(
    sag_v: float = 0.0,
    enc_drop: bool = False,
    overtemp: bool = False,
    node: str = "/gazebo_sim_link_bridge_node",
) -> str:
    return (
        f"{node}:\n"
        "  ros__parameters:\n"
        f"    fault_voltage_sag_v: {sag_v}\n"
        f"    fault_encoder_dropout: {'true' if enc_drop else 'false'}\n"
        f"    fault_overtemp_stop: {'true' if overtemp else 'false'}\n"
        "    use_sim_time: false\n"
    )


class DriveFaultSwitchTests(unittest.TestCase):
    def test_proc_environ_extraction_and_preamble(self) -> None:
        raw = (
            b"PATH=/usr/bin\x00"
            b"ROS_DOMAIN_ID=77\x00"
            b"ROS_HOME=/tmp/gazebo_ros_42\x00"
            b"RMW_IMPLEMENTATION=rmw_zenoh_cpp\x00"
            b"ZENOH_SESSION_CONFIG_URI=/opt/gazebo_sim/zenoh/session_local.json5\x00"
            b"ZENOH_ROUTER_CONFIG_URI=/opt/gazebo_sim/zenoh/router_local.json5\x00"
            b"ZENOH_CONFIG=/tmp/slot_0/zenoh.json5\x00"
            b"UNRELATED_SECRET=should_not_appear\x00"
        )
        env = dfs.extract_proc_ros_env(raw)
        self.assertEqual(env["ROS_DOMAIN_ID"], "77")
        self.assertEqual(env["ROS_HOME"], "/tmp/gazebo_ros_42")
        self.assertEqual(env["RMW_IMPLEMENTATION"], "rmw_zenoh_cpp")
        self.assertEqual(env["ZENOH_SESSION_CONFIG_URI"], "/opt/gazebo_sim/zenoh/session_local.json5")
        self.assertEqual(env["ZENOH_ROUTER_CONFIG_URI"], "/opt/gazebo_sim/zenoh/router_local.json5")
        self.assertEqual(env["ZENOH_CONFIG"], "/tmp/slot_0/zenoh.json5")
        self.assertNotIn("UNRELATED_SECRET", env)
        self.assertNotIn("PATH", env)

        # Verify shell preamble reads /proc/<pid>/environ and exports ROS_HOME + Zenoh/RMW vars
        self.assertIn("/proc/$_bpid/environ", dfs._ROS_ENV_PREAMBLE)
        self.assertIn("export ROS_HOME=", dfs._ROS_ENV_PREAMBLE)
        self.assertIn("RMW_IMPLEMENTATION=*", dfs._ROS_ENV_PREAMBLE)
        self.assertIn("ZENOH_SESSION_CONFIG_URI=*", dfs._ROS_ENV_PREAMBLE)
        self.assertIn("ZENOH_ROUTER_CONFIG_URI=*", dfs._ROS_ENV_PREAMBLE)
        self.assertIn("ZENOH_CONFIG=*", dfs._ROS_ENV_PREAMBLE)

    def test_strict_validation_rejects_bad_voltage_container_and_states(self) -> None:
        # Voltage sag validation
        self.assertEqual(dfs.validate_voltage_sag_v("0"), 0.0)
        self.assertEqual(dfs.validate_voltage_sag_v("12.5"), 12.5)
        for bad_v in ("-0.01", "-12", "nan", "NaN", "inf", "-inf", "abc", ""):
            with self.assertRaises(dfs.DriveFaultError, msg=f"expected rejection for voltage={bad_v!r}"):
                dfs.validate_voltage_sag_v(bad_v)

        # Container ID validation (reject empty, whitespace, wildcards, shell metacharacters)
        self.assertEqual(dfs.validate_container_id("a1b2c3d4e5f6"), "a1b2c3d4e5f6")
        self.assertEqual(dfs.validate_container_id("gazebo_sim_1234_s0"), "gazebo_sim_1234_s0")
        for bad_c in ("", "   ", "*", "gazebo_*", "sim?", "sim[0]", "sim;rm -rf /", "sim a", "-flag"):
            with self.assertRaises(dfs.DriveFaultError, msg=f"expected rejection for container={bad_c!r}"):
                dfs.validate_container_id(bad_c)

        # CLI rejects negative/NaN voltage and empty container ID with rc=1
        for bad_argv in (
            ["--container", "", "status"],
            ["--container=", "status"],
            ["--container", "   ", "clear-all"],
            ["--container", "sim*", "clear-all"],
            ["--container", "sim_c", "voltage-sag", "-5.0"],
            ["--container", "sim_c", "voltage-sag", "nan"],
            ["--container", "sim_c", "voltage-sag", "inf"],
            ["--container", "sim_c", "encoder-dropout", "maybe"],
            ["--container", "sim_c", "overtemp-stop", "2"],
            ["--container", "sim_c", "encoder-dropout", "off", "--duration", "2.0"],
            ["--container", "sim_c", "--local", "status"],
        ):
            err = io.StringIO()
            with redirect_stderr(err):
                rc = dfs.main(bad_argv, runner=lambda _c: self.fail("runner must not be called on invalid input"))
            self.assertEqual(rc, 1, f"expected rc=1 for {bad_argv}, got {rc}, stderr={err.getvalue()}")

    def test_no_daemon_enforced_and_ros2_lifecycle(self) -> None:
        state: dict[str, object] = {
            "fault_voltage_sag_v": 0.0,
            "fault_encoder_dropout": False,
            "fault_overtemp_stop": False,
        }
        recorded: list[list[str]] = []

        def fake_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            recorded.append(cmd)
            joined = " ".join(cmd)
            if "ros2 node list" in joined:
                return _cp("/gazebo_sim_link_bridge_node\n")
            if "ros2 param dump" in joined:
                return _cp(
                    _make_dump(
                        sag_v=float(state["fault_voltage_sag_v"]),
                        enc_drop=bool(state["fault_encoder_dropout"]),
                        overtemp=bool(state["fault_overtemp_stop"]),
                    )
                )
            if "ros2 param set" in joined:
                for token_part in joined.split("&&"):
                    if "fault_voltage_sag_v" in token_part:
                        val = token_part.strip().split()[-1].strip("'\"")
                        state["fault_voltage_sag_v"] = float(val)
                    if "fault_encoder_dropout" in token_part:
                        state["fault_encoder_dropout"] = "true" in token_part.split("fault_encoder_dropout", 1)[1]
                    if "fault_overtemp_stop" in token_part:
                        state["fault_overtemp_stop"] = "true" in token_part.split("fault_overtemp_stop", 1)[1]
                return _cp("Set parameter successful\n")
            return _cp("", f"unexpected cmd: {joined}", 1)

        # voltage-sag
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(["voltage-sag", "14.2", "--container", "sim_c", "--json"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertAlmostEqual(json.loads(out.getvalue())["faults"]["fault_voltage_sag_v"], 14.2)

        # encoder-dropout on with --duration (auto-clears after sleep)
        slept: list[float] = []
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                ["--container", "sim_c", "--json", "encoder-dropout", "on", "--duration", "1.5"],
                runner=fake_runner,
                sleep_fn=lambda d: slept.append(d),
            )
        self.assertEqual(rc, 0)
        self.assertEqual(slept, [1.5])
        self.assertFalse(json.loads(out.getvalue())["faults"]["fault_encoder_dropout"])

        # overtemp-stop on with KeyboardInterrupt during --duration still auto-clears
        def interrupt_sleep(_d: float) -> None:
            raise KeyboardInterrupt()

        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                ["--container", "sim_c", "--json", "overtemp-stop", "on", "--duration", "5.0"],
                runner=fake_runner,
                sleep_fn=interrupt_sleep,
            )
        self.assertEqual(rc, 0)
        self.assertFalse(json.loads(out.getvalue())["faults"]["fault_overtemp_stop"])

        # overtemp-stop on
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(["--container", "sim_c", "--json", "overtemp-stop", "on"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertTrue(json.loads(out.getvalue())["faults"]["fault_overtemp_stop"])

        # voltage-clear
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(["--container", "sim_c", "--json", "voltage-clear"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertEqual(json.loads(out.getvalue())["faults"]["fault_voltage_sag_v"], 0.0)

        # clear-all
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(["--container", "sim_c", "--json", "clear-all"], runner=fake_runner)
        self.assertEqual(rc, 0)
        faults = json.loads(out.getvalue())["faults"]
        self.assertEqual(faults["fault_voltage_sag_v"], 0.0)
        self.assertFalse(faults["fault_encoder_dropout"])
        self.assertFalse(faults["fault_overtemp_stop"])

        # Every single ros2 command MUST include --no-daemon and /proc environ preamble
        self.assertGreater(len(recorded), 0)
        for cmd in recorded:
            shell = cmd[-1]
            self.assertIn("ROS_HOME=", shell)
            self.assertIn("/proc/$_bpid/environ", shell)
            for seg in shell.split("&&"):
                if "ros2 " in seg:
                    self.assertIn("--no-daemon", seg, f"missing --no-daemon in: {seg}")

    def test_dry_run_generates_commands_without_invoking_runner(self) -> None:
        def forbid_runner(_cmd: list[str]) -> subprocess.CompletedProcess[str]:
            raise AssertionError("runner must NEVER be called during --dry-run")

        # ROS 2 mode dry-run
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                ["--container", "deadbeef1234", "--dry-run", "--json", "voltage-sag", "9.5", "--duration", "3"],
                runner=forbid_runner,
            )
        self.assertEqual(rc, 0)
        payload = json.loads(out.getvalue())
        self.assertTrue(payload["dry_run"])
        self.assertEqual(payload["container"], "deadbeef1234")
        self.assertEqual(len(payload["commands"]), 2)
        self.assertEqual(payload["commands"][0][:3], ["docker", "exec", "deadbeef1234"])
        self.assertIn("ros2 param set --no-daemon", payload["commands"][0][-1])
        self.assertIn("fault_voltage_sag_v", payload["commands"][0][-1])
        self.assertIn("9.5", payload["commands"][0][-1])
        self.assertIn("0", payload["commands"][1][-1])

        # Gazebo topic fallback mode dry-run (default wheel fault topic + explicit double topic)
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                [
                    "--container", "deadbeef1234", "--mode", "gz", "--robot", "bot_1",
                    "--gz-voltage-sag-topic", "/bot_1/gazebo_sim/fault/voltage_sag_v",
                    "--dry-run", "--json", "voltage-sag", "8.0",
                ],
                runner=forbid_runner,
            )
        self.assertEqual(rc, 0)
        payload_gz = json.loads(out.getvalue())
        self.assertEqual(payload_gz["mode"], "gz")
        self.assertIn("gz topic -t /bot_1/gazebo_sim/fault/voltage_sag_v -m gz.msgs.StringMsg", payload_gz["commands"][0][-1])

        # Gazebo topic mode clear-all
        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                ["--local", "--mode", "gz", "--dry-run", "--json", "clear-all"],
                runner=forbid_runner,
            )
        self.assertEqual(rc, 0)
        payload_clr = json.loads(out.getvalue())
        self.assertEqual(payload_clr["commands"][0][:2], ["bash", "-lc"])
        self.assertIn("clear_drive_faults", payload_clr["commands"][0][-1])

    def test_auto_mode_falls_back_to_gz_topic_when_ros2_param_missing(self) -> None:
        recorded: list[list[str]] = []

        def fake_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            recorded.append(cmd)
            shell = cmd[-1]
            if "ros2 node list" in shell:
                return _cp("/gazebo_sim_link_bridge_node\n")
            if "ros2 param set" in shell:
                return _cp("", "Parameter not found: fault_overtemp_stop", 1)
            if "gz topic" in shell:
                return _cp("")
            return _cp("", "unexpected", 1)

        out = io.StringIO()
        with redirect_stdout(out):
            rc = dfs.main(
                ["--container", "sim_c", "--mode", "auto", "--json", "overtemp-stop", "on", "--duration", "4.0"],
                runner=fake_runner,
            )
        self.assertEqual(rc, 0)
        payload = json.loads(out.getvalue())
        self.assertEqual(payload["mode"], "gz_fallback")
        self.assertTrue(any("fault_overtemp_stop 1" in p for p in payload["published"]))
        self.assertTrue(any("gz topic -t /gazebo_sim/fault/wheel" in c[-1] for c in recorded))

    def test_discover_sim_container(self) -> None:
        with mock.patch.object(dfs.shutil, "which", return_value="/usr/bin/docker"):
            self.assertEqual(
                dfs.discover_sim_container(
                    runner=lambda _c: _cp("robot_stack\trovifylab/robot_stack_dev:latest\nsim_0\tghcr.io/junbug331/gazebo_sim:latest\n")
                ),
                "sim_0",
            )
            with self.assertRaises(dfs.DriveFaultError):
                dfs.discover_sim_container(runner=lambda _c: _cp("robot_stack\trovifylab/robot_stack_dev:latest\n"))
            with self.assertRaises(dfs.DriveFaultError):
                dfs.discover_sim_container(
                    runner=lambda _c: _cp("sim_a\tghcr.io/junbug331/gazebo_sim:a\nsim_b\tghcr.io/junbug331/gazebo_sim:b\n")
                )


if __name__ == "__main__":
    unittest.main()
