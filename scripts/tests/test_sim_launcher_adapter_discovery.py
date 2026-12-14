#!/usr/bin/env python3
"""sim_launcher finds its client adapter by discovery and refuses instead of blocking or colliding.

Runs the real launcher copied into a temporary module tree whose adapters are stubs, so the test names no project.
"""
from __future__ import annotations

import importlib.util
import shutil
import socket
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]
LAUNCHER_SRC = SIM_ROOT / "scripts" / "runtime" / "sim_launcher.py"

STUB_SCRIPT = '#!/usr/bin/env bash\necho "STUB_ADAPTER_RAN {name} $*"\n'


def load_launcher():
    spec = importlib.util.spec_from_file_location("sim_launcher_under_test", LAUNCHER_SRC)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_tree(root: Path, adapter_names: list[str]) -> Path:
    runtime = root / "scripts" / "runtime"
    runtime.mkdir(parents=True)
    shutil.copy(LAUNCHER_SRC, runtime / "sim_launcher.py")
    (root / "models").mkdir()
    (root / "worlds").mkdir()
    for name in adapter_names:
        scripts = root / "adapters" / name / "scripts"
        scripts.mkdir(parents=True)
        for script in ("run_gazebo_robot.sh", "run_gazebo_fleet.sh"):
            (scripts / script).write_text(STUB_SCRIPT.format(name=name))
    return runtime / "sim_launcher.py"


def run_launcher(launcher: Path, *args: str, stdin_null: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, "-B", str(launcher), *args],
        capture_output=True, text=True, timeout=60,
        stdin=subprocess.DEVNULL if stdin_null else None,
    )


class AdapterDiscoveryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp(prefix="sim_launcher_test_"))
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def test_single_adapter_is_discovered_and_launched(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        proc = run_launcher(launcher, "--robot", "r1", "--world", "w1", "--port", "9391")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("STUB_ADAPTER_RAN alpha_client --robot r1 --world worlds/w1 --port 9391", proc.stdout)

    def test_fleet_target_uses_the_discovered_adapter(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        proc = run_launcher(launcher, "--fleet", "f.yaml")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("STUB_ADAPTER_RAN alpha_client --fleet", proc.stdout)

    def test_two_adapters_need_a_choice(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client", "beta_client"])
        refused = run_launcher(launcher, "--robot", "r1", "--world", "w1")
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("several adapters found (alpha_client beta_client)", refused.stderr)
        chosen = run_launcher(launcher, "--robot", "r1", "--world", "w1", "--port", "9392", "--adapter", "beta_client")
        self.assertEqual(chosen.returncode, 0, chosen.stderr)
        self.assertIn("STUB_ADAPTER_RAN beta_client", chosen.stdout)

    def test_unknown_adapter_and_no_adapter_are_refused_by_name(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        unknown = run_launcher(launcher, "--robot", "r1", "--world", "w1", "--adapter", "nope")
        self.assertIn("no adapter 'nope' under adapters/ (found: alpha_client)", unknown.stderr)
        empty = make_tree(self.tmp / "empty", [])
        none_found = run_launcher(empty, "--robot", "r1", "--world", "w1")
        self.assertNotEqual(none_found.returncode, 0)
        self.assertIn("no adapter under adapters/ provides a robot launch script", none_found.stderr)

    def test_no_terminal_refuses_the_menu_instead_of_blocking(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        proc = run_launcher(launcher)
        self.assertEqual(proc.returncode, 2)
        self.assertIn("no terminal for the interactive menu", proc.stderr)

    def test_busy_requested_port_is_refused(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as holder:
            holder.bind(("127.0.0.1", 0))
            holder.listen(1)
            busy = holder.getsockname()[1]
            proc = run_launcher(launcher, "--robot", "r1", "--world", "w1", "--port", str(busy))
        self.assertEqual(proc.returncode, 2)
        self.assertIn(f"web port {busy} is already in use", proc.stderr)

    def test_fleet_refused_when_the_adapter_has_no_fleet_script(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        (self.tmp / "adapters" / "alpha_client" / "scripts" / "run_gazebo_fleet.sh").unlink()
        proc = run_launcher(launcher, "--fleet", "f.yaml")
        self.assertEqual(proc.returncode, 2)
        self.assertIn("adapter 'alpha_client' provides no fleet launch script", proc.stderr)

    def test_robot_profile_comes_only_from_the_selected_adapter(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client", "beta_client"])
        (self.tmp / "models" / "robot_one").mkdir()
        for adapter, profile in (("alpha_client", "alpha_profile"), ("beta_client", "beta_profile")):
            robots = self.tmp / "adapters" / adapter / "robots"
            robots.mkdir()
            (robots / f"{profile}.robot.yaml").write_text("sim_model: robot_one\n")
        for adapter, profile in (("alpha_client", "alpha_profile"), ("beta_client", "beta_profile")):
            proc = run_launcher(launcher, "--robot", "robot_one", "--world", "w1", "--port", "9393", "--adapter", adapter)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"STUB_ADAPTER_RAN {adapter} --robot {profile} ", proc.stdout)
        foreign = run_launcher(launcher, "--robot", "alpha_profile", "--world", "w1", "--port", "9393", "--adapter", "beta_client")
        self.assertEqual(foreign.returncode, 2, foreign.stdout + foreign.stderr)
        self.assertIn("unknown robot 'alpha_profile'", foreign.stderr)
        self.assertNotIn("STUB_ADAPTER_RAN", foreign.stdout)
        self.assertNotIn("--robot beta_profile", foreign.stdout)

    def test_exact_profile_match_preserved_when_multiple_profiles_share_sim_model(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        (self.tmp / "models" / "trolley_cart").mkdir()
        robots = self.tmp / "adapters" / "alpha_client" / "robots"
        robots.mkdir()
        (robots / "alpha_cart.robot.yaml").write_text("sim_model: trolley_cart\n")
        (robots / "alpha_cart_oci.robot.yaml").write_text("sim_model: trolley_cart\n")
        for profile in ("alpha_cart", "alpha_cart_oci"):
            proc = run_launcher(launcher, "--robot", profile, "--world", "w1", "--port", "9394")
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"STUB_ADAPTER_RAN alpha_client --robot {profile} ", proc.stdout)

    def test_listing_robots_with_several_adapters_needs_no_choice(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client", "beta_client"])
        proc = run_launcher(launcher, "--list-robots")
        self.assertEqual(proc.returncode, 0, proc.stderr)

    def test_port_outside_the_tcp_range_is_refused(self) -> None:
        launcher = make_tree(self.tmp, ["alpha_client"])
        for bad in ("0", "-5", "65536", "abc"):
            proc = run_launcher(launcher, "--robot", "r1", "--world", "w1", "--port", bad)
            self.assertEqual(proc.returncode, 2, bad)
            self.assertNotIn("STUB_ADAPTER_RAN", proc.stdout, bad)
            self.assertIn("--port", proc.stderr, bad)

    def test_menu_answers_outside_the_list_select_the_first_entry(self) -> None:
        module = load_launcher()
        self.assertEqual(module.pick_index("2", 3), 1)
        for raw in ("0", "-1", "9", "x", ""):
            self.assertEqual(module.pick_index(raw, 3), 0, raw)

    def test_no_free_port_in_range_is_none_not_the_start_port(self) -> None:
        module = load_launcher()
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as holder:
            holder.bind(("127.0.0.1", 0))
            holder.listen(1)
            busy = holder.getsockname()[1]
            self.assertIsNone(module.find_free_web_port(busy, 1))
        self.assertEqual(module.find_free_web_port(busy, 1), busy)


if __name__ == "__main__":
    unittest.main()
