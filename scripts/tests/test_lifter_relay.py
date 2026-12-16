"""Exercise the public single-robot launcher without starting Docker."""
from pathlib import Path
import re
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[2]


def launch(*args, robot="lifter"):
    return subprocess.run(
        [str(ROOT / "sim.sh"), "--sim-only", "--headless", "--robot", robot,
         "--world", "rolltainer/rolltainer_real_rack.sdf", "--gpu", "cpu", "--dry-run", *args],
        text=True, capture_output=True, timeout=20,
    )


class LifterRelay(unittest.TestCase):
    def check_ports(self, args, expected):
        result = launch(*args)
        self.assertEqual(result.returncode, 0, result.stderr)
        relay = next(line for line in result.stdout.splitlines() if line.startswith("DRY_RUN_HOST_RELAY:"))
        ports = re.findall(r"--map 127\.0\.0\.1:(\d+)=\S+/(\d+)\.sock", relay)
        self.assertCountEqual(ports, [(str(p), str(p)) for p in [26550, 26551, 26560, 26561, 26570, *expected]])
        for name, port in (("DEPTH", 26575), ("SIM_CLOCK", 26549)):
            self.assertEqual(f"GAZEBO_SIM_ENABLE_{name}=1" in result.stdout, port in expected)

    def test_optional_streams(self):
        self.check_ports([], [])
        self.check_ports(["--enable-depth"], [26575, 26576])
        self.check_ports(["--enable-sim-clock"], [26549, 26594])
        container_launch = (ROOT / "docker" / "container_launch.sh").read_text(encoding="utf-8")
        self.assertIn("26594.sock=127.0.0.1:26594", container_launch)

    def test_forwarded_launch_arguments(self):
        self.check_ports(["--", "enable_depth:=true", "enable_sim_clock:=true"], [26549, 26594, 26575, 26576])

    def test_local_assets(self):
        result = launch("--local-assets", "--enable-depth", "--enable-sim-clock")
        self.assertEqual(result.returncode, 0, result.stderr)
        for src, dest in (
            ("models", "/opt/gazebo_sim/models"),
            ("worlds", "/opt/gazebo_sim/worlds"),
            ("ros2_ws/src/gazebo_sim_bridge/launch", "/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/launch"),
            ("docker/container_launch.sh", "/usr/local/bin/gazebo_sim_container_launch.sh"),
        ):
            self.assertIn(f"{ROOT}/{src}:{dest}:ro", result.stdout)

    def test_ros_only_cannot_supply_wire_streams(self):
        result = launch("--enable-depth", "--", "transport_mode:=ros2")
        self.assertEqual(result.returncode, 2, result.stdout)
        self.assertIn("require GZS1", result.stderr)
        self.check_ports(["--enable-sim-clock", "--", "transport_mode:=both"], [26549, 26594])

    def test_depth_requires_a_depth_model(self):
        result = launch("--enable-depth", robot="generic_diff_drive")
        self.assertEqual(result.returncode, 2)
        self.assertIn("requires front_depth and back_depth", result.stderr)


if __name__ == "__main__":
    unittest.main()
