#!/usr/bin/env python3
"""Pure-Python contract and dry-run tests for least-privilege host joystick passthrough.

Verifies:
  1. docker/docker-compose.yml preserves least-privilege defaults (no privileged: true,
     no /dev:/dev, network_mode: none, cap_drop: [ALL], security_opt: [no-new-privileges:true],
     non-root default user) across all 4 profiles.
  2. docker/docker-compose.joystick.yml layers opt-in /dev/input:ro bind mount + cgroup
     rule `c 13:* rw` + required numeric host input GID without weakening least-privilege defaults, and
     (when `docker` CLI is present) passes `docker compose config` for every profile.
  3. scripts/run_gazebo_sim.sh and discovered adapter launchers preserve least-privilege
     defaults, emit opt-in hotplug flags under --joystick / --joystick-device, and cleanly
     refuse invalid or unsafe device paths with exit code 2.
"""
from __future__ import annotations

import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest
import yaml

SIM_ROOT = Path(__file__).resolve().parents[2]
DOCKER_DIR = SIM_ROOT / "docker"
BASE_COMPOSE = DOCKER_DIR / "docker-compose.yml"
JOYSTICK_COMPOSE = DOCKER_DIR / "docker-compose.joystick.yml"
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
JOYSTICK_HELPER = SIM_ROOT / "scripts" / "runtime" / "joystick_passthrough.sh"

EXPECTED_PROFILES = {
    "gazebo_sim_cpu": "cpu",
    "gazebo_sim_gui_cpu": "gui-cpu",
    "gazebo_sim_nvidia": "nvidia",
    "gazebo_sim_gui_nvidia": "gui-nvidia",
}

VALID_DEVICE_PATHS = (
    "/dev/input/js0",
    "/dev/input/js1",
    "/dev/input/js12",
    "/dev/input/event0",
    "/dev/input/event15",
    "/dev/input/by-id/usb-Gamepad_0-joystick",
    "/dev/input/by-path/pci-0000:00:14.0-usb-0:2:1.0-joystick",
)

INVALID_DEVICE_PATHS = (
    "",
    "js0",
    "input/js0",
    "/dev/sda",
    "/dev/mem",
    "/dev/uinput",
    "/dev/null",
    "/etc/passwd",
    "/dev/bus/usb/001/001",
    "/dev/input/../sda",
    "/dev/input/by-id/../../sda",
    "/dev/input/by-id/..",
    "/dev/input/by-path/.",
    "/dev/input/by-id/foo..bar",
    "/dev/input/js*",
    "/dev/input/mouse0",
    "/dev/input/mice",
    "/dev/input/js",
    "/dev/input/event",
    "/dev/input/js0;id",
    "/dev/input/js0:rwm",
    "/dev/input/js0 extra",
)


def _extract_dry_run_docker_tokens(stdout: str) -> list[str]:
    for line in stdout.splitlines():
        if line.startswith("DRY_RUN_DOCKER_CMD:"):
            raw = line[len("DRY_RUN_DOCKER_CMD:") :].strip()
            return shlex.split(raw)
    raise AssertionError(f"missing DRY_RUN_DOCKER_CMD line in output:\n{stdout}")


def _flag_pairs(tokens: list[str], flag: str) -> list[str]:
    values: list[str] = []
    for idx, tok in enumerate(tokens):
        if tok == flag and idx + 1 < len(tokens):
            values.append(tokens[idx + 1])
    return values


def _assert_least_privilege_docker_tokens(tc: unittest.TestCase, tokens: list[str]) -> None:
    tc.assertIn("--network=none", tokens)
    tc.assertIn("--pull=never", tokens)
    tc.assertIn("ALL", _flag_pairs(tokens, "--cap-drop"))
    tc.assertIn("no-new-privileges:true", _flag_pairs(tokens, "--security-opt"))
    tc.assertTrue(_flag_pairs(tokens, "--user"), f"missing --user in {tokens}")
    tc.assertNotIn("--privileged", tokens)
    tc.assertFalse(any(t.startswith("--privileged=") for t in tokens), f"unexpected --privileged in {tokens}")
    volumes = _flag_pairs(tokens, "-v")
    tc.assertFalse(any(v == "/dev:/dev" or v.startswith("/dev:/dev:") for v in volumes), f"blanket /dev mount in {volumes}")
    tc.assertFalse(any("/dev/uinput" in t for t in tokens), f"unexpected /dev/uinput in {tokens}")


class ComposeJoystickContractTests(unittest.TestCase):
    def test_base_compose_enforces_least_privilege_without_dev_mount(self) -> None:
        self.assertTrue(BASE_COMPOSE.is_file(), f"missing {BASE_COMPOSE}")
        data = yaml.safe_load(BASE_COMPOSE.read_text(encoding="utf-8"))
        services = data.get("services", {})
        self.assertEqual(set(services.keys()), set(EXPECTED_PROFILES.keys()))

        for svc_name, profile in EXPECTED_PROFILES.items():
            svc = services[svc_name]
            with self.subTest(service=svc_name):
                self.assertEqual(svc.get("profiles"), [profile])
                self.assertIs(svc.get("privileged"), False)
                self.assertEqual(svc.get("network_mode"), "none")
                self.assertEqual(svc.get("pull_policy"), "never")
                self.assertIn("ALL", svc.get("cap_drop", []))
                self.assertIn("no-new-privileges:true", svc.get("security_opt", []))
                self.assertNotIn("cap_add", svc)
                self.assertNotIn("device_cgroup_rules", svc)
                self.assertNotIn("group_add", svc)
                user_spec = str(svc.get("user", ""))
                self.assertTrue(user_spec, "user must be explicitly pinned")
                self.assertNotIn(":-0}", user_spec, f"base compose must not default to root user: {user_spec}")
                self.assertNotEqual(user_spec, "0:0")

                volumes = svc.get("volumes", [])
                vol_strs = [v if isinstance(v, str) else f"{v.get('source')}:{v.get('target')}" for v in volumes]
                self.assertFalse(any(s.startswith("/dev:") or s.startswith("/dev/input") for s in vol_strs), vol_strs)
                has_x11 = any("/tmp/.X11-unix" in s for s in vol_strs)
                if "gui" in profile:
                    self.assertTrue(has_x11, f"GUI service {svc_name} missing X11 socket mount")
                else:
                    self.assertFalse(has_x11, f"headless service {svc_name} should not mount X11 socket")

    def test_joystick_compose_overlay_adds_scoped_hotplug_without_weakening_security(self) -> None:
        self.assertTrue(JOYSTICK_COMPOSE.is_file(), f"missing {JOYSTICK_COMPOSE}")
        data = yaml.safe_load(JOYSTICK_COMPOSE.read_text(encoding="utf-8"))
        services = data.get("services", {})
        self.assertEqual(set(services.keys()), set(EXPECTED_PROFILES.keys()))

        for svc_name in EXPECTED_PROFILES:
            svc = services[svc_name]
            with self.subTest(service=svc_name):
                self.assertIs(svc.get("privileged"), False)
                self.assertEqual(svc.get("network_mode"), "none")
                self.assertNotIn("cap_add", svc)
                self.assertIn("c 13:* rw", svc.get("device_cgroup_rules", []))
                group_add = [str(g) for g in svc.get("group_add", [])]
                self.assertTrue(any("GAZEBO_SIM_INPUT_GID:?" in g for g in group_add), group_add)

                volumes = svc.get("volumes", [])
                input_mounts = [
                    v for v in volumes
                    if isinstance(v, dict)
                    and v.get("source") == "/dev/input"
                    and v.get("target") == "/dev/input"
                    and v.get("read_only") is True
                ]
                self.assertEqual(len(input_mounts), 1, f"expected single /dev/input bind mount, got {volumes}")
                self.assertEqual(input_mounts[0].get("type"), "bind")
                self.assertIs(input_mounts[0].get("bind", {}).get("create_host_path"), False)
                self.assertFalse(
                    any(
                        (isinstance(v, str) and (v.startswith("/dev:") or "/dev/uinput" in v))
                        or (isinstance(v, dict) and v.get("source") in ("/dev", "/dev/uinput"))
                        for v in volumes
                    ),
                    f"overlay must never mount /dev or /dev/uinput: {volumes}",
                )

                env = svc.get("environment", {})
                self.assertEqual(str(env.get("GAZEBO_SIM_JOYSTICK_ENABLED")), "1")
                self.assertIn("/dev/input/js0", str(env.get("GAZEBO_SIM_JOYSTICK_DEVICE", "")))

    def test_docker_compose_cli_merges_all_profiles_when_docker_present(self) -> None:
        if shutil.which("docker") is None:
            return
        probe = subprocess.run(["docker", "compose", "version"], capture_output=True, text=True, check=False)
        if probe.returncode != 0:
            return

        env = dict(os.environ, GAZEBO_SIM_UID="1000", GAZEBO_SIM_GID="1000", GAZEBO_SIM_INPUT_GID="994")
        for svc_name, profile in EXPECTED_PROFILES.items():
            with self.subTest(profile=profile):
                base_proc = subprocess.run(
                    ["docker", "compose", "-f", str(BASE_COMPOSE), "--profile", profile, "config"],
                    env=env, capture_output=True, text=True, timeout=20, check=False,
                )
                self.assertEqual(base_proc.returncode, 0, base_proc.stderr)
                base_cfg = yaml.safe_load(base_proc.stdout)["services"][svc_name]
                self.assertNotEqual(base_cfg.get("privileged"), True)
                self.assertEqual(base_cfg.get("network_mode"), "none")
                self.assertIn("ALL", base_cfg.get("cap_drop", []))
                self.assertIn("no-new-privileges:true", base_cfg.get("security_opt", []))
                self.assertNotIn("device_cgroup_rules", base_cfg)

                joy_proc = subprocess.run(
                    [
                        "docker", "compose",
                        "-f", str(BASE_COMPOSE),
                        "-f", str(JOYSTICK_COMPOSE),
                        "--profile", profile,
                        "config",
                    ],
                    env=env, capture_output=True, text=True, timeout=20, check=False,
                )
                self.assertEqual(joy_proc.returncode, 0, joy_proc.stderr)
                joy_cfg = yaml.safe_load(joy_proc.stdout)["services"][svc_name]
                self.assertNotEqual(joy_cfg.get("privileged"), True)
                self.assertEqual(joy_cfg.get("network_mode"), "none")
                self.assertIn("ALL", joy_cfg.get("cap_drop", []))
                self.assertIn("no-new-privileges:true", joy_cfg.get("security_opt", []))
                self.assertIn("c 13:* rw", joy_cfg.get("device_cgroup_rules", []))
                self.assertIn("994", [str(g) for g in joy_cfg.get("group_add", [])])
                sources = {v.get("source") for v in joy_cfg.get("volumes", []) if isinstance(v, dict)}
                self.assertIn("/dev/input", sources)
                self.assertNotIn("/dev", sources)


class LauncherJoystickDryRunTests(unittest.TestCase):
    def _run_sim_dry(self, *extra_args: str, env_overrides: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
        env = dict(os.environ)
        env.pop("GAZEBO_SIM_INPUT_GID", None)
        if env_overrides:
            env.update(env_overrides)
        return subprocess.run(
            [
                "bash", str(RUN_SIM),
                "--dry-run", "--headless", "--gpu", "cpu",
                "--robot", "generic_diff_drive",
                "--world", "basic/calibration_room.sdf",
                *extra_args,
            ],
            env=env, capture_output=True, text=True, timeout=20, check=False,
        )

    def test_run_gazebo_sim_default_has_no_joystick_exposure(self) -> None:
        proc = self._run_sim_dry()
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("joystick=off", proc.stdout)
        tokens = _extract_dry_run_docker_tokens(proc.stdout)
        _assert_least_privilege_docker_tokens(self, tokens)
        self.assertEqual(_flag_pairs(tokens, "--device-cgroup-rule"), [])
        self.assertEqual(_flag_pairs(tokens, "--group-add"), [])
        self.assertFalse(any("/dev/input" in v for v in _flag_pairs(tokens, "-v")), tokens)
        self.assertFalse(any("GAZEBO_SIM_JOYSTICK" in e for e in _flag_pairs(tokens, "-e")), tokens)

    def test_run_gazebo_sim_opt_in_joystick_preserves_least_privilege(self) -> None:
        proc = self._run_sim_dry("--joystick", env_overrides={"GAZEBO_SIM_INPUT_GID": "994"})
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("joystick=on joystick_device=/dev/input/js0", proc.stdout)
        tokens = _extract_dry_run_docker_tokens(proc.stdout)
        _assert_least_privilege_docker_tokens(self, tokens)
        self.assertEqual(_flag_pairs(tokens, "--device-cgroup-rule"), ["c 13:* rw"])
        self.assertIn("/dev/input:/dev/input:ro", _flag_pairs(tokens, "-v"))
        self.assertEqual(_flag_pairs(tokens, "--group-add"), ["994"])
        env_args = _flag_pairs(tokens, "-e")
        self.assertIn("GAZEBO_SIM_JOYSTICK_ENABLED=1", env_args)
        self.assertIn("GAZEBO_SIM_JOYSTICK_DEVICE=/dev/input/js0", env_args)

        # Reject zero/root GID override (must never emit --group-add 0).
        proc_zero = self._run_sim_dry("--joystick", env_overrides={"GAZEBO_SIM_INPUT_GID": "0"})
        self.assertEqual(proc_zero.returncode, 0, proc_zero.stderr)
        tokens_zero = _extract_dry_run_docker_tokens(proc_zero.stdout)
        self.assertNotIn("0", _flag_pairs(tokens_zero, "--group-add"))

    def test_run_gazebo_sim_accepts_all_valid_joystick_device_paths(self) -> None:
        for dev in VALID_DEVICE_PATHS:
            with self.subTest(device=dev):
                proc = self._run_sim_dry("--joystick-device", dev, env_overrides={"GAZEBO_SIM_INPUT_GID": "994"})
                self.assertEqual(proc.returncode, 0, f"expected pass for {dev}: {proc.stderr}")
                self.assertIn(f"joystick=on joystick_device={dev}", proc.stdout)
                tokens = _extract_dry_run_docker_tokens(proc.stdout)
                _assert_least_privilege_docker_tokens(self, tokens)
                self.assertIn("c 13:* rw", _flag_pairs(tokens, "--device-cgroup-rule"))
                self.assertIn("/dev/input:/dev/input:ro", _flag_pairs(tokens, "-v"))
                self.assertIn(f"GAZEBO_SIM_JOYSTICK_DEVICE={dev}", _flag_pairs(tokens, "-e"))

    def test_run_gazebo_sim_refuses_invalid_device_paths_and_missing_value(self) -> None:
        missing = self._run_sim_dry("--joystick-device")
        self.assertEqual(missing.returncode, 2, missing.stdout + missing.stderr)
        self.assertIn("REFUSED:", missing.stderr)

        for bad in INVALID_DEVICE_PATHS:
            with self.subTest(bad_device=bad):
                proc = self._run_sim_dry("--joystick-device", bad)
                self.assertEqual(proc.returncode, 2, f"expected exit 2 for {bad!r}: out={proc.stdout} err={proc.stderr}")
                self.assertIn("REFUSED:", proc.stderr)

    def test_helper_live_host_validation_blocks_symlink_escape_and_warns_unplugged(self) -> None:
        with tempfile.TemporaryDirectory(prefix="joy_helper_test_") as tmp:
            fake_reg = Path(tmp) / "not_a_char_dev"
            fake_reg.write_text("x", encoding="utf-8")

            # Live check on a non-existent valid /dev/input/js9999 warns (hotplug armed) and returns 0.
            unplugged = subprocess.run(
                [
                    "bash", "-euo", "pipefail", "-c",
                    f'source "{JOYSTICK_HELPER}"; validate_joystick_host_state "/dev/input/js9999" 0 "test"',
                ],
                capture_output=True, text=True, timeout=10, check=False,
            )
            if Path("/dev/input").is_dir():
                self.assertEqual(unplugged.returncode, 0, unplugged.stderr)
                self.assertIn("WARN:", unplugged.stderr)
                self.assertIn("c 13:* rw", unplugged.stderr)

            # Live check against a regular file (simulated symlink escape outside /dev/input) refuses with exit 2.
            escaped = subprocess.run(
                [
                    "bash", "-euo", "pipefail", "-c",
                    f'source "{JOYSTICK_HELPER}"; validate_joystick_host_state "{fake_reg}" 0 "test"',
                ],
                capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertEqual(escaped.returncode, 2, escaped.stderr)
            self.assertIn("REFUSED:", escaped.stderr)

    def test_discovered_adapter_launchers_forward_and_refuse_cleanly(self) -> None:
        adapters_dir = SIM_ROOT / "adapters"
        robot_launchers = sorted(adapters_dir.glob("*/scripts/run_gazebo_robot.sh"))
        self.assertTrue(robot_launchers, "expected at least one adapter robot launcher")

        for launcher in robot_launchers:
            with self.subTest(launcher=launcher.relative_to(SIM_ROOT).as_posix()):
                base_cmd = [
                    "bash", str(launcher),
                    "--robot", "generic_diff_drive",
                    "--world", "calibration_room.sdf",
                    "--headless", "--sim-only", "--gpu", "cpu", "--dry-run",
                ]
                proc_off = subprocess.run(base_cmd, capture_output=True, text=True, timeout=20, check=False)
                self.assertEqual(proc_off.returncode, 0, proc_off.stderr)
                self.assertIn("joystick=off", proc_off.stdout)
                tokens_off = _extract_dry_run_docker_tokens(proc_off.stdout)
                _assert_least_privilege_docker_tokens(self, tokens_off)
                self.assertEqual(_flag_pairs(tokens_off, "--device-cgroup-rule"), [])

                proc_on = subprocess.run(
                    [*base_cmd, "--joystick", "--joystick-device", "/dev/input/js1"],
                    env=dict(os.environ, GAZEBO_SIM_INPUT_GID="994"),
                    capture_output=True, text=True, timeout=20, check=False,
                )
                self.assertEqual(proc_on.returncode, 0, proc_on.stderr)
                self.assertIn("joystick=on joystick_device=/dev/input/js1", proc_on.stdout)
                tokens_on = _extract_dry_run_docker_tokens(proc_on.stdout)
                _assert_least_privilege_docker_tokens(self, tokens_on)
                self.assertEqual(_flag_pairs(tokens_on, "--device-cgroup-rule"), ["c 13:* rw"])
                self.assertIn("/dev/input:/dev/input:ro", _flag_pairs(tokens_on, "-v"))
                self.assertIn("GAZEBO_SIM_JOYSTICK_DEVICE=/dev/input/js1", _flag_pairs(tokens_on, "-e"))

                for bad in ("/dev/uinput", "/dev/input/../sda", "/dev/input/js*", ""):
                    proc_bad = subprocess.run(
                        [*base_cmd, "--joystick-device", bad],
                        capture_output=True, text=True, timeout=20, check=False,
                    )
                    self.assertEqual(proc_bad.returncode, 2, f"expected exit 2 for {bad!r}: {proc_bad.stderr}")
                    self.assertIn("REFUSED:", proc_bad.stderr)

        for companion in sorted(adapters_dir.glob("*/scripts/run_orgo_deck.sh")):
            with self.subTest(companion=companion.relative_to(SIM_ROOT).as_posix()):
                proc_bad = subprocess.run(
                    ["bash", str(companion), "--joystick-device", "/dev/uinput"],
                    capture_output=True, text=True, timeout=10, check=False,
                )
                self.assertEqual(proc_bad.returncode, 2, proc_bad.stderr)
                self.assertIn("REFUSED:", proc_bad.stderr)

        for fleet_launcher in sorted(adapters_dir.glob("*/scripts/run_gazebo_fleet.sh")):
            with self.subTest(fleet_launcher=fleet_launcher.relative_to(SIM_ROOT).as_posix()):
                fleets = sorted((SIM_ROOT / "fleets").glob("*.fleet.yaml"))
                if fleets:
                    proc_bad = subprocess.run(
                        ["bash", str(fleet_launcher), "--fleet", str(fleets[0]), "--joystick-device", "/dev/sda", "--dry-run"],
                        capture_output=True, text=True, timeout=10, check=False,
                    )
                    self.assertEqual(proc_bad.returncode, 2, proc_bad.stderr)
                    self.assertIn("REFUSED:", proc_bad.stderr)


if __name__ == "__main__":
    unittest.main()
