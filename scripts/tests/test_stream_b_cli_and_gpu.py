#!/usr/bin/env python3
"""Unit tests for Stream B unified CLI subcommands, official Docker GPU modes, and OGRE2 preflight."""

from __future__ import annotations

import io
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

SIM_ROOT = Path(__file__).resolve().parents[2]
SIM_SH = SIM_ROOT / "sim.sh"
RUN_SIM_SH = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
PREFLIGHT_SH = SIM_ROOT / "scripts" / "runtime" / "sim_gpu_preflight.sh"
sys.path.insert(0, str(SIM_ROOT / "scripts" / "runtime"))
import sensor_switch as sw  # noqa: E402


def _write_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _mock_nvsmi_xml() -> str:
    return (
        '<?xml version="1.0" ?>\n'
        '<nvidia_smi_log><attached_gpus>1</attached_gpus>'
        '<gpu id="00000000:01:00.0"><product_name>RTX Test</product_name><processes/></gpu>'
        "</nvidia_smi_log>\n"
    )


class StreamBCliAndGpuTests(unittest.TestCase):
    def test_sim_sh_up_subcommand_realism_aliases_and_lidar_backend(self) -> None:
        cases = (
            ("ideal", "nominal"),
            ("realistic", "standard"),
            ("harsh", "field"),
        )
        for alias, canonical in cases:
            with self.subTest(realism=alias):
                p = subprocess.run(
                    [
                        str(SIM_SH), "up",
                        "--robot", "lifter", "--world", "pick",
                        "--realism", alias, "--gpu", "cpu", "--lidar-backend", "auto", "--dry-run",
                    ],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
                self.assertIn(f"realism={canonical}", p.stdout)
                self.assertIn("lidar_backend=swept", p.stdout)
                self.assertIn("mode=headless", p.stdout)

        # --ros2 flag on `up` selects ROS 2 transport.
        p_ros2 = subprocess.run(
            [str(SIM_SH), "up", "--robot", "generic", "--world", "warehouse", "--ros2", "--gpu", "cpu", "--dry-run"],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_ros2.returncode, 0, p_ros2.stdout + p_ros2.stderr)
        self.assertIn("transport=ros2", p_ros2.stdout)

    def test_sim_sh_list_subcommand_text_and_json(self) -> None:
        p_all = subprocess.run([str(SIM_SH), "list"], capture_output=True, text=True, timeout=15, check=False)
        self.assertEqual(p_all.returncode, 0, p_all.stderr)
        plain = re.sub(r"\x1b\[[0-9;]*m", "", p_all.stdout)
        self.assertIn("Available 3D Robot Models", plain)
        self.assertIn("Available Simulation Worlds", plain)
        self.assertIn("Available Realism Presets", plain)
        self.assertIn("ideal", plain)
        self.assertIn("realistic", plain)
        self.assertIn("harsh", plain)

        p_json = subprocess.run([str(SIM_SH), "list", "all", "--json"], capture_output=True, text=True, timeout=15, check=False)
        self.assertEqual(p_json.returncode, 0, p_json.stderr)
        data = json.loads(p_json.stdout)
        self.assertIn("robots", data)
        self.assertIn("worlds", data)
        self.assertIn("presets", data)
        self.assertGreaterEqual(len(data["robots"]), 7)
        self.assertGreaterEqual(len(data["worlds"]), 10)

    def test_sim_sh_doctor_subcommand_reports_gpu_ogre2_vcan_and_ports(self) -> None:
        p = subprocess.run([str(SIM_SH), "doctor"], capture_output=True, text=True, timeout=25, check=False)
        plain = re.sub(r"\x1b\[[0-9;]*m", "", p.stdout)
        self.assertIn("=== robot-gz-sim Doctor ===", plain)
        self.assertIn("EGL Renderer:", plain)
        self.assertIn("Gazebo OGRE2:", plain)
        self.assertIn("vcan Module:", plain)
        self.assertIn("GZS1 Ports:", plain)
        self.assertNotIn("run './sim.sh down'", plain)
        self.assertFalse(
            any(re.search(r"\./sim\.sh down\s*$", line) for line in plain.splitlines()),
            f"doctor must not recommend bare './sim.sh down':\n{plain}",
        )

    def test_sim_sh_down_dry_run_targets_only_sim_containers(self) -> None:
        with tempfile.TemporaryDirectory(prefix="sim_down_test_") as td:
            bin_dir = Path(td) / "bin"
            bin_dir.mkdir()
            mock_docker = bin_dir / "docker"
            _write_exec(
                mock_docker,
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "ps" ]; then\n'
                '  printf "111111111111\\tgazebo_sim_123_456\\tghcr.io/junbug331/gazebo_sim:latest\\tgazebo_sim_run_id=abc123,gazebo_sim_slot=0\\n"\n'
                '  printf "222222222222\\tuser_dev_box\\tubuntu:24.04\\tapp=dev\\n"\n'
                "  exit 0\n"
                "fi\n"
                "exit 0\n",
            )
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                TMPDIR=td,
                GAZEBO_SIM_SKIP_IMAGE_MODEL_CHECK="1",
            )
            # Bare `sim.sh down` (and `--dry-run` without selector) must refuse and list targeted commands.
            p_bare = subprocess.run([str(SIM_SH), "down", "--dry-run"], env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertNotEqual(p_bare.returncode, 0, p_bare.stdout + p_bare.stderr)
            combined_bare = p_bare.stdout + p_bare.stderr
            self.assertIn("gazebo_sim_123_456", combined_bare)
            self.assertIn("abc123", combined_bare)
            self.assertIn("--run-id abc123", combined_bare)
            self.assertIn("--all-slots --force", combined_bare)
            self.assertNotIn("user_dev_box", combined_bare)

            # `--all-slots` without `--force` must refuse.
            p_noforce = subprocess.run([str(SIM_SH), "down", "--all-slots", "--dry-run"], env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertNotEqual(p_noforce.returncode, 0, p_noforce.stdout + p_noforce.stderr)
            self.assertIn("--force", p_noforce.stdout + p_noforce.stderr)

            # `--all-slots --force --dry-run` succeeds and targets only sim containers.
            p = subprocess.run([str(SIM_SH), "down", "--all-slots", "--force", "--dry-run"], env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            self.assertIn("gazebo_sim_123_456", p.stdout)
            self.assertNotIn("user_dev_box", p.stdout)

            # Scoped `--run-id` and `--slot` selectors target only matching containers.
            p_rid = subprocess.run([str(SIM_SH), "down", "--run-id", "abc123", "--dry-run"], env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p_rid.returncode, 0, p_rid.stdout + p_rid.stderr)
            self.assertIn("gazebo_sim_123_456", p_rid.stdout)
            self.assertNotIn("user_dev_box", p_rid.stdout)

            p_slot = subprocess.run([str(SIM_SH), "down", "--slot", "0", "--dry-run"], env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p_slot.returncode, 0, p_slot.stdout + p_slot.stderr)
            self.assertIn("gazebo_sim_123_456", p_slot.stdout)

    def test_sim_sh_down_strict_multislot_isolation_and_dead_orphan_relays(self) -> None:
        lib_dir = str(SIM_ROOT / "scripts" / "lib")
        if lib_dir not in sys.path:
            sys.path.insert(0, lib_dir)
        import sim_cli_ops  # noqa: E402
        from unittest import mock

        with tempfile.TemporaryDirectory(prefix="sim_down_iso_") as td:
            root = Path(td)
            tmp_dir = root / "tmp"
            proc_dir = root / "proc"
            tmp_dir.mkdir()
            proc_dir.mkdir()

            uds0 = tmp_dir / "gazebo_sim_uds.slot0a"
            xauth0 = tmp_dir / "gazebo_sim_xauth.slot0a"
            uds1 = tmp_dir / "gazebo_sim_uds.slot1b"
            xauth1 = tmp_dir / "gazebo_sim_xauth.slot1b"
            ctrl1 = tmp_dir / "gazebo_sim_control.slot1b"
            uds_dead = tmp_dir / "gazebo_sim_uds.dead99"
            for d in (uds0, xauth0, uds1, xauth1, ctrl1, uds_dead):
                d.mkdir()
            (xauth0 / "xauth.000").write_text("x", encoding="utf-8")
            (xauth1 / "xauth.111").write_text("x", encoding="utf-8")

            def _mk_proc(pid: int, argv: list[str], state: str = "S (sleeping)") -> None:
                pdir = proc_dir / str(pid)
                pdir.mkdir(exist_ok=True)
                (pdir / "cmdline").write_bytes(b"\x00".join(a.encode("utf-8") for a in argv) + b"\x00")
                (pdir / "status").write_text(f"Name:\tproc\nState:\t{state}\n", encoding="utf-8")

            # Live launchers for slot 0 (PID 4001) and slot 1 (PID 4002); PID 99999 is dead (not in proc_dir).
            _mk_proc(4001, ["bash", "run_gazebo_sim.sh", "--slot", "0"])
            _mk_proc(4002, ["bash", "run_gazebo_sim.sh", "--slot", "1"])
            # Relays: 5001 -> slot 0 (live parent), 5002 -> slot 1 (live parent), 5003 -> dead orphan, 5004 -> live unrelated parent
            _mk_proc(5001, ["python3", "-B", "tcp_uds_relay.py", "--mode", "tcp-to-uds", "--parent-pid", "4001", "--ready-file", f"{uds0}/host_relay.ready"])
            _mk_proc(5002, ["python3", "-B", "tcp_uds_relay.py", "--mode", "tcp-to-uds", "--parent-pid", "4002", "--ready-file", f"{uds1}/host_relay.ready"])
            _mk_proc(5003, ["python3", "-B", "tcp_uds_relay.py", "--mode", "tcp-to-uds", "--parent-pid", "99999", "--ready-file", f"{uds_dead}/host_relay.ready"])
            _mk_proc(4009, ["bash", "external_launcher.sh"])
            uds_ext = tmp_dir / "gazebo_sim_uds.extlive"
            uds_ext.mkdir()
            _mk_proc(5004, ["python3", "-B", "tcp_uds_relay.py", "--mode", "tcp-to-uds", "--parent-pid", "4009", "--ready-file", f"{uds_ext}/host_relay.ready"])

            removed_containers: list[str] = []
            killed_pids: list[int] = []

            def fake_run(cmd, *args, **kwargs):
                if cmd[:2] == ["docker", "ps"]:
                    out = (
                        "aaaa00000000\tgazebo_sim_4001_100\tghcr.io/junbug331/gazebo_sim:latest\tgazebo_sim_run_id=slot0a_4001,gazebo_sim_slot=0\n"
                        "bbbb11111111\tgazebo_sim_4002_100_s1\tghcr.io/junbug331/gazebo_sim:latest\tgazebo_sim_run_id=slot1b_4002,gazebo_sim_slot=1\n"
                    )
                    return subprocess.CompletedProcess(cmd, 0, out, "")
                if cmd[:2] == ["docker", "inspect"]:
                    lines = []
                    for cid in cmd:
                        if cid == "aaaa00000000":
                            lines.append(f"aaaa00000000\t{uds0}|/run/gazebo_sim_bridge;{xauth0}/xauth.000|/run/gazebo_sim_xauth;")
                        elif cid == "bbbb11111111":
                            lines.append(f"bbbb11111111\t{uds1}|/run/gazebo_sim_bridge;{xauth1}/xauth.111|/run/gazebo_sim_xauth;")
                    return subprocess.CompletedProcess(cmd, 0, "\n".join(lines) + "\n", "")
                if cmd[:3] == ["docker", "rm", "-f"]:
                    removed_containers.append(cmd[3])
                    return subprocess.CompletedProcess(cmd, 0, "", "")
                return subprocess.CompletedProcess(cmd, 0, "", "")

            with (
                mock.patch.object(sim_cli_ops.shutil, "which", return_value="/usr/bin/docker"),
                mock.patch.object(sim_cli_ops.subprocess, "run", side_effect=fake_run),
                mock.patch.object(sim_cli_ops.os, "kill", side_effect=lambda pid, sig: killed_pids.append(pid)),
                mock.patch.dict(os.environ, {"TMPDIR": str(tmp_dir)}),
            ):
                # Targeted teardown of --slot 0 must leave slot 1 and unrelated live relay 5004 completely untouched.
                rc = sim_cli_ops.run_down(slot=0, proc_root=proc_dir)
                self.assertEqual(rc, 0)
                self.assertEqual(removed_containers, ["aaaa00000000"])
                self.assertIn(5001, killed_pids)
                self.assertIn(5003, killed_pids)
                self.assertNotIn(5002, killed_pids)
                self.assertNotIn(5004, killed_pids)
                self.assertFalse(uds0.exists())
                self.assertFalse(xauth0.exists())
                self.assertFalse(uds_dead.exists())
                self.assertTrue(uds1.exists())
                self.assertTrue(xauth1.exists())
                self.assertTrue(ctrl1.exists())
                self.assertTrue(uds_ext.exists())

                # Even --all-slots --force must not kill relay 5004 whose live parent owns no stopped container.
                removed_containers.clear()
                killed_pids.clear()
                rc_all = sim_cli_ops.run_down(all_slots=True, force=True, proc_root=proc_dir)
                self.assertEqual(rc_all, 0)
                self.assertEqual(sorted(removed_containers), ["aaaa00000000", "bbbb11111111"])
                self.assertIn(5002, killed_pids)
                self.assertNotIn(5004, killed_pids)
                self.assertTrue(uds_ext.exists())

    def test_sim_sh_sensor_wrapper_and_post_subcommand_flags(self) -> None:
        p_help = subprocess.run([str(SIM_SH), "sensor", "--help"], capture_output=True, text=True, timeout=10, check=False)
        self.assertEqual(p_help.returncode, 0, p_help.stderr)
        self.assertIn("unplug", p_help.stdout)
        self.assertIn("replug", p_help.stdout)

        def fake_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            joined = " ".join(cmd)
            if "ros2 node list" in joined:
                return subprocess.CompletedProcess(cmd, 0, "/gazebo_sim_link_bridge_node\n", "")
            if "ros2 param dump" in joined:
                body = "/gazebo_sim_link_bridge_node:\n  ros__parameters:\n" + "".join(
                    f"    unplug_{s}: false\n" for s in sw.SENSORS
                )
                return subprocess.CompletedProcess(cmd, 0, body, "")
            return subprocess.CompletedProcess(cmd, 0, "", "")

        out = io.StringIO()
        with redirect_stdout(out):
            rc = sw.main(["status", "--container", "sim_c", "--json"], runner=fake_runner)
        self.assertEqual(rc, 0)
        parsed = json.loads(out.getvalue())
        self.assertEqual(parsed["container"], "sim_c")
        self.assertEqual(parsed["unplugged"], [])

    def test_official_docker_gpus_all_autodetect_fallback_and_ogre2_probe(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gpu_official_") as td:
            root = Path(td)
            bin_dir = root / "bin"
            bin_dir.mkdir()
            xml_path = root / "nvsmi.xml"
            xml_path.write_text(_mock_nvsmi_xml(), encoding="utf-8")
            egl_json = root / "10_nvidia.json"
            egl_json.write_text('{"file_format_version":"1.0.0"}\n', encoding="utf-8")
            cdi_yaml = root / "nvidia.yaml"
            cdi_yaml.write_text("cdiVersion: 0.6.0\nkind: nvidia.com/gpu\n", encoding="utf-8")
            args_log = root / "docker_run.args"

            _write_exec(
                bin_dir / "nvidia-smi",
                "#!/usr/bin/env bash\n"
                f'if [ "${{1:-}}" = "-q" ] && [ "${{2:-}}" = "-x" ]; then cat "{xml_path}"; exit 0; fi\n'
                'echo "NVIDIA GeForce RTX 3060, 580.196.07"\n',
            )
            # Case 1: Docker has CDI spec (--gpus all) WITHOUT legacy `nvidia` runtime in docker info.
            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "io.containerd.runc.v2 runc "; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then\n'
                f'  printf "%s\\n" "$@" > "{args_log}"\n'
                '  echo "EGL vendor string: NVIDIA"\n'
                '  echo "OpenGL core profile renderer: NVIDIA GeForce RTX 3060/PCIe/SSE2"\n'
                '  echo "OGRE2_PROBE: READY gz=9.0.0 ogre2=libgz-rendering9-ogre2.so"\n'
                "  exit 0\n"
                "fi\n"
                "exit 0\n",
            )
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                SIM_GPU_EGL_VENDOR_JSON=str(egl_json),
                SIM_GPU_CDI_FILES=str(cdi_yaml),
            )
            p_cdi = subprocess.run(
                [str(PREFLIGHT_SH), "--gpu", "nvidia", "--image", "dummy:local", "--check-ogre2", "--print-env"],
                env=env, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_cdi.returncode, 0, p_cdi.stdout + p_cdi.stderr)
            self.assertIn("GPU_DOCKER_MODE=gpus", p_cdi.stdout)
            self.assertIn("OGRE2_READY=1", p_cdi.stdout)
            self.assertIn("GPU_HOST_MODEL=NVIDIA GeForce RTX 3060", p_cdi.stdout)
            self.assertIn("GPU_DRIVER_VERSION=580.196.07", p_cdi.stdout)
            recorded = args_log.read_text(encoding="utf-8").splitlines()
            self.assertIn("--gpus", recorded)
            self.assertIn("all", recorded)

            # Case 2: run_gazebo_sim.sh --gpu auto --lidar-backend auto on GPU host uses --gpus all and gpu_lidar!
            p_sim = subprocess.run(
                [
                    str(RUN_SIM_SH), "--headless", "--gpu", "auto", "--lidar-backend", "auto",
                    "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--image", "dummy:local", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_sim.returncode, 0, p_sim.stdout + p_sim.stderr)
            self.assertIn("docker_gpu_mode=gpus", p_sim.stdout)
            self.assertIn("lidar_backend=gpu_lidar", p_sim.stdout)
            self.assertIn("--gpus all", p_sim.stdout)
            self.assertIn("GAZEBO_SIM_LIDAR_BACKEND=gpu_lidar", p_sim.stdout)

            # Case 3: --gpu-runtime gpus falls back automatically to --runtime=nvidia when --gpus fails.
            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then\n'
                '  for a in "$@"; do\n'
                '    if [ "$a" = "--gpus" ]; then echo "could not select device driver" >&2; exit 125; fi\n'
                "  done\n"
                f'  printf "%s\\n" "$@" > "{args_log}"\n'
                '  echo "OpenGL core profile renderer: NVIDIA GeForce RTX 3060/PCIe/SSE2"\n'
                "  exit 0\n"
                "fi\n"
                "exit 0\n",
            )
            p_fb = subprocess.run(
                [
                    str(PREFLIGHT_SH), "--gpu", "nvidia", "--gpu-runtime", "gpus",
                    "--image", "dummy:local", "--check-container-egl", "--print-env",
                ],
                env=env, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_fb.returncode, 0, p_fb.stdout + p_fb.stderr)
            self.assertIn("GPU_DOCKER_MODE=runtime", p_fb.stdout)
            self.assertIn("--runtime=nvidia", args_log.read_text(encoding="utf-8").splitlines())

    def test_realism_standard_preserves_low_remission_and_fleet_isolates_single_robot_args(self) -> None:
        # --realism standard passes only realism:=standard so realism_presets.yaml is single source of truth.
        p_std = subprocess.run(
            [
                str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "calibration_room.sdf",
                "--realism", "standard", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_std.returncode, 0, p_std.stdout + p_std.stderr)
        self.assertIn("realism:=standard", p_std.stdout)
        self.assertNotIn("imu_vib_accel_per_mps:=0.06", p_std.stdout)
        self.assertNotIn("lidar_low_remission_max_range_m:=4.0", p_std.stdout)
        self.assertNotIn("lidar_heavy_tail_prob:=0.008", p_std.stdout)

        # --realism field/high passes only realism:=field without shadowing per-robot YAML robot_overrides.
        p_fld = subprocess.run(
            [
                str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "calibration_room.sdf",
                "--realism", "field", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_fld.returncode, 0, p_fld.stdout + p_fld.stderr)
        self.assertIn("realism:=field", p_fld.stdout)
        self.assertNotIn("lidar_heavy_tail_prob:=0.008", p_fld.stdout)
        self.assertNotIn("lidar_burst_dropout_prob:=0.004", p_fld.stdout)

        # --fleet mode must never receive single-robot realism/depth_source launch arguments.
        fleet_yaml = SIM_ROOT / "fleet" / "examples" / "two_amrs.fleet.yaml"
        if fleet_yaml.is_file():
            p_fl = subprocess.run(
                [
                    str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                    "--fleet", str(fleet_yaml), "--realism", "field", "--dry-run",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_fl.returncode, 0, p_fl.stdout + p_fl.stderr)
            self.assertNotIn("wheel_state_rate_hz:=", p_fl.stdout)
            self.assertNotIn("lidar_low_remission_max_range_m:=", p_fl.stdout)
            self.assertNotIn("depth_source:=d455", p_fl.stdout)

    def test_ros2_readiness_probe_checks_bridge_and_clock(self) -> None:
        with tempfile.TemporaryDirectory(prefix="ros2_ready_test_") as td:
            root = Path(td)
            bin_dir = root / "bin"
            bin_dir.mkdir()
            exec_log = root / "docker_exec.log"
            ready_file = root / "sim.ready"

            # 1. Mock docker where docker exec probe succeeds on the 2nd check.
            count_file = root / "probe_count"
            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                'case "${1:-}" in\n'
                '  image)\n'
                '    if [[ "$*" == *"protocol_version"* ]]; then echo "1"; fi\n'
                '    exit 0 ;;\n'
                '  run) echo "1234567890abcdef1234567890abcdef"; exit 0 ;;\n'
                '  inspect) echo "true"; exit 0 ;;\n'
                '  exec)\n'
                f'    printf "%s\\n" "$*" >> "{exec_log}"\n'
                f'    c="$(cat "{count_file}" 2>/dev/null || echo 0)"; c=$((c + 1)); echo "$c" > "{count_file}"\n'
                '    if [ "$c" -ge 2 ]; then exit 0; fi\n'
                '    exit 1\n'
                '    ;;\n'
                '  logs|rm|stop) exit 0 ;;\n'
                '  wait) echo "0"; exit 0 ;;\n'
                'esac\n'
                'exit 0\n',
            )
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                TMPDIR=td,
                GAZEBO_SIM_SKIP_IMAGE_MODEL_CHECK="1",
            )
            p_ok = subprocess.run(
                [
                    "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--transport", "ros2",
                    "--robot", "generic_diff_drive", "--world", "calibration_room.sdf",
                    "--timeout-s", "3", "--ready-file", str(ready_file), "--image", "dummy:local",
                ],
                env=env, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_ok.returncode, 0, p_ok.stdout + p_ok.stderr)
            self.assertIn("GAZEBO_SIM_RUNNING:", p_ok.stdout)
            self.assertTrue(ready_file.is_file())
            logged = exec_log.read_text(encoding="utf-8")
            self.assertIn("ros2_standard_adapter_node", logged)
            self.assertIn("gz topic -e -n 1 -t /clock", logged)
            self.assertGreaterEqual(int(count_file.read_text(encoding="utf-8").strip()), 2)

            # 2. Mock docker where readiness probe never becomes ready -> BRIDGE_READY_TIMEOUT.
            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                'case "${1:-}" in\n'
                '  image)\n'
                '    if [[ "$*" == *"protocol_version"* ]]; then echo "1"; fi\n'
                '    exit 0 ;;\n'
                '  run) echo "abcdef1234567890abcdef1234567890"; exit 0 ;;\n'
                '  inspect) echo "true"; exit 0 ;;\n'
                '  exec) exit 1 ;;\n'
                '  logs|rm|stop) exit 0 ;;\n'
                '  wait) echo "0"; exit 0 ;;\n'
                'esac\n'
                'exit 0\n',
            )
            p_fail = subprocess.run(
                [
                    "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--transport", "ros2",
                    "--robot", "generic_diff_drive", "--world", "calibration_room.sdf",
                    "--timeout-s", "1", "--image", "dummy:local",
                ],
                env=env, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertNotEqual(p_fail.returncode, 0)
            self.assertIn("SIM_FAIL[BRIDGE_READY_TIMEOUT]", p_fail.stderr)


if __name__ == "__main__":
    unittest.main()
