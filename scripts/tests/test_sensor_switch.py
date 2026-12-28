#!/usr/bin/env python3
"""Unit tests for scripts/runtime/sensor_switch.py (runtime sensor unplug/replug CLI)."""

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

import sensor_switch as sw  # noqa: E402


def _make_dump(overrides: dict[str, bool] | None = None) -> str:
    vals = {s: False for s in sw.SENSORS}
    if overrides:
        vals.update(overrides)
    lines = ["/gazebo_sim_link_bridge_node:", "  ros__parameters:"]
    for s, v in vals.items():
        lines.append(f"    unplug_{s}: {'true' if v else 'false'}")
    lines.append("    use_sim_time: false")
    return "\n".join(lines) + "\n"


def _cp(stdout: str = "", stderr: str = "", rc: int = 0) -> subprocess.CompletedProcess[str]:
    return subprocess.CompletedProcess(args=[], returncode=rc, stdout=stdout, stderr=stderr)


class SensorSwitchTests(unittest.TestCase):
    def test_aliases_and_dedup(self) -> None:
        self.assertEqual(sw.normalize_sensor("IMU"), "imu")
        self.assertEqual(sw.normalize_sensor("lidar"), "lidar_0")
        self.assertEqual(sw.normalize_sensor("lidar0"), "lidar_0")
        self.assertEqual(sw.normalize_sensor("lidar-1"), "lidar_1")
        self.assertEqual(sw.normalize_sensor("motors"), "wheels")
        self.assertEqual(sw.normalize_sensor("cam0"), "camera_0")
        self.assertEqual(sw.normalize_sensor("depth"), "depth_0")
        self.assertEqual(sw.resolve_sensors(["lidar", "lidar0", "imu"]), ["lidar_0", "imu"])
        self.assertEqual(sw.resolve_sensors([], all_flag=True), list(sw.SENSORS))

        with self.assertRaises(sw.SwitchError):
            sw.normalize_sensor("gps")
        with self.assertRaises(sw.SwitchError):
            sw.resolve_sensors(["imu"], all_flag=True)
        with self.assertRaises(sw.SwitchError):
            sw.resolve_sensors([], all_flag=False)

    def test_parse_param_dump(self) -> None:
        parsed = sw.parse_param_dump(_make_dump({"imu": True, "lidar_0": True}))
        self.assertTrue(parsed["imu"])
        self.assertTrue(parsed["lidar_0"])
        self.assertFalse(parsed["lidar_1"])
        self.assertEqual(set(parsed.keys()), set(sw.SENSORS))

    def test_discover_sim_container(self) -> None:
        with mock.patch.object(sw.shutil, "which", return_value="/usr/bin/docker"):
            self.assertEqual(
                sw.discover_sim_container(
                    runner=lambda _c: _cp("robot_stack\trovifylab/robot_stack_dev:latest\nmy_sim\tghcr.io/junbug331/gazebo_sim:latest\n")
                ),
                "my_sim",
            )
            with self.assertRaises(sw.SwitchError):
                sw.discover_sim_container(runner=lambda _c: _cp("robot_stack\trovifylab/robot_stack_dev:latest\n"))
            with self.assertRaises(sw.SwitchError):
                sw.discover_sim_container(
                    runner=lambda _c: _cp("sim_a\tghcr.io/junbug331/gazebo_sim:a\nsim_b\tghcr.io/junbug331/gazebo_sim:b\n")
                )

    def test_discover_bridge_node_single_and_fleet(self) -> None:
        self.assertEqual(
            sw.discover_bridge_node("sim", robot="robot_1"),
            "/robot_1/gazebo_sim_link_bridge_node",
        )
        self.assertEqual(
            sw.discover_bridge_node(
                "sim",
                runner=lambda _c: _cp("/imu_noise_delay_node\n/gazebo_sim_link_bridge_node\n"),
            ),
            "/gazebo_sim_link_bridge_node",
        )
        with self.assertRaises(sw.SwitchError):
            sw.discover_bridge_node(
                "sim",
                runner=lambda _c: _cp("/r1/gazebo_sim_link_bridge_node\n/r2/gazebo_sim_link_bridge_node\n"),
            )

    def test_cli_unplug_replug_toggle_and_duration(self) -> None:
        state = {s: False for s in sw.SENSORS}
        recorded: list[list[str]] = []

        def fake_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            recorded.append(cmd)
            joined = " ".join(cmd)
            if "ros2 node list" in joined:
                return _cp("/gazebo_sim_link_bridge_node\n")
            if "ros2 param dump" in joined:
                return _cp(_make_dump(state))
            if "ros2 param set" in joined:
                for s in sw.SENSORS:
                    if f"unplug_{s} true" in joined:
                        state[s] = True
                    elif f"unplug_{s} false" in joined:
                        state[s] = False
                return _cp("Set parameter successful\n")
            return _cp("", "unexpected cmd", 1)

        out = io.StringIO()
        with redirect_stdout(out):
            rc = sw.main(["--container", "sim_c", "--json", "unplug", "imu", "lidar0"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertTrue(all("--no-daemon" in " ".join(c) for c in recorded))
        self.assertTrue(all("ROS_HOME=" in " ".join(c) for c in recorded))
        data = json.loads(out.getvalue())
        self.assertEqual(data["unplugged"], ["imu", "lidar_0"])
        self.assertEqual(data["container"], "sim_c")

        out = io.StringIO()
        with redirect_stdout(out):
            rc = sw.main(["--container", "sim_c", "--json", "toggle", "imu"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertEqual(json.loads(out.getvalue())["unplugged"], ["lidar_0"])

        slept: list[float] = []
        out = io.StringIO()
        with redirect_stdout(out):
            rc = sw.main(
                ["--container", "sim_c", "--json", "unplug", "wheels", "--duration", "2.5"],
                runner=fake_runner,
                sleep_fn=lambda d: slept.append(d),
            )
        self.assertEqual(rc, 0)
        self.assertEqual(slept, [2.5])
        self.assertFalse(state["wheels"])

        out = io.StringIO()
        with redirect_stdout(out):
            rc = sw.main(["--container", "sim_c", "--json", "replug", "--all"], runner=fake_runner)
        self.assertEqual(rc, 0)
        self.assertEqual(json.loads(out.getvalue())["unplugged"], [])

    def test_missing_parameters_clear_error(self) -> None:
        err = io.StringIO()
        with redirect_stderr(err):
            rc = sw.main(
                ["--local", "--node", "/gazebo_sim_link_bridge_node", "status"],
                runner=lambda _c: _cp("/gazebo_sim_link_bridge_node:\n  ros__parameters:\n    use_sim_time: false\n"),
            )
        self.assertEqual(rc, 1)
        self.assertIn("does not expose unplug parameters", err.getvalue())


if __name__ == "__main__":
    unittest.main()
