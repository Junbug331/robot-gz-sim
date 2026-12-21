#!/usr/bin/env python3
"""Contract tests for standalone core end-user scripts, launchers, Docker/Compose, and docs."""

from __future__ import annotations

import ast
import asyncio
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import time
import unittest

import yaml

SIM_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = SIM_ROOT / "scripts"
DOCKER_DIR = SIM_ROOT / "docker"
EXAMPLES_DIR = SIM_ROOT / "examples"

STANDALONE_CLI_PY = [
    SCRIPTS_DIR / "runtime" / "sim_launcher.py",
    SCRIPTS_DIR / "runtime" / "fleet_ctl.py",
    SCRIPTS_DIR / "runtime" / "tcp_uds_relay.py",
    SCRIPTS_DIR / "runtime" / "gzs1_edge_relay.py",
    SCRIPTS_DIR / "runtime" / "can_lift_auto_raise.py",
    SCRIPTS_DIR / "runtime" / "d2d_link_impair.py",
    SCRIPTS_DIR / "runtime" / "export_occupancy_grid.py",
    SCRIPTS_DIR / "checks" / "gz_rolltainer_gate.py",
    SCRIPTS_DIR / "checks" / "check_camera_sensors.py",
    SCRIPTS_DIR / "checks" / "check_dart_driving_invariance.py",
    SCRIPTS_DIR / "checks" / "check_fleet_config.py",
    SCRIPTS_DIR / "checks" / "check_gazebo_sim_meshes.py",
    SCRIPTS_DIR / "checks" / "check_gpu_processes.py",
    SCRIPTS_DIR / "checks" / "check_loopback_ports.py",
    SCRIPTS_DIR / "checks" / "check_world_primitives.py",
    SCRIPTS_DIR / "checks" / "compare_headless_gui.py",
    SCRIPTS_DIR / "checks" / "measure_relay_latency.py",
    SCRIPTS_DIR / "checks" / "sim_clock_ratio.py",
    SCRIPTS_DIR / "checks" / "zmtp_parity_check.py",
    SCRIPTS_DIR / "checks" / "lifter_transforms.py",
    SCRIPTS_DIR / "checks" / "rack_depth_replay.py",
    SCRIPTS_DIR / "checks" / "rack_stationary.py",
    SCRIPTS_DIR / "checks" / "rack_streams.py",
    SCRIPTS_DIR / "checks" / "rack_timing.py",
    SCRIPTS_DIR / "checks" / "rack_truth.py",
    SCRIPTS_DIR / "generators" / "cp_on_cell_world_gen.py",
    SCRIPTS_DIR / "generators" / "generate_dynamic_warehouse.py",
    SCRIPTS_DIR / "generators" / "generate_slip_map.py",
    SCRIPTS_DIR / "generators" / "generate_world_map.py",
    SCRIPTS_DIR / "generators" / "rolltainer_real_rack_sdf.py",
    SCRIPTS_DIR / "generators" / "simplify_jetty_collisions.py",
    SCRIPTS_DIR / "generators" / "warehouse_world_gen.py",
    SCRIPTS_DIR / "generators" / "worker_follow_world_gen.py",
    EXAMPLES_DIR / "ros2_probe" / "ros2_sample_probe.py",
]

STANDALONE_CLI_SH = [
    SIM_ROOT / "sim.sh",
    SCRIPTS_DIR / "run_gazebo_sim.sh",
    SCRIPTS_DIR / "build_simulator.sh",
    SCRIPTS_DIR / "runtime" / "sim_gpu_preflight.sh",
    SCRIPTS_DIR / "checks" / "verify_gpu_host.sh",
]


def _run(
    cmd: list[str],
    *,
    cwd: str | Path = "/tmp",
    env: dict[str, str] | None = None,
    stdin_devnull: bool = True,
    timeout: float = 20.0,
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        cmd,
        cwd=str(cwd),
        env=env,
        stdin=subprocess.DEVNULL if stdin_devnull else None,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )


def _iter_standalone_files(suffix: str) -> list[Path]:
    out: list[Path] = []
    for root in (SIM_ROOT,):
        for p in sorted(root.rglob(f"*{suffix}")):
            rel = p.relative_to(SIM_ROOT)
            if rel.parts and rel.parts[0] in (".git", "adapters", "build", "build_simulator", "install_simulator"):
                continue
            if any(part.startswith("build") for part in rel.parts[:-1]):
                continue
            if p.is_file():
                out.append(p)
    return out


class UserScriptsCoreContractTests(unittest.TestCase):
    def test_shell_syntax_all_standalone_sh(self) -> None:
        sh_files = [
            p for p in _iter_standalone_files(".sh")
            if p.relative_to(SIM_ROOT).parts[0] in ("sim.sh", "scripts", "docker", "examples")
            or p == SIM_ROOT / "sim.sh"
        ]
        self.assertGreaterEqual(len(sh_files), 13)
        for sh in sh_files:
            with self.subTest(script=str(sh.relative_to(SIM_ROOT))):
                proc = _run(["bash", "-n", str(sh)])
                self.assertEqual(proc.returncode, 0, f"bash -n failed on {sh}: {proc.stderr}")

    def test_python_ast_all_standalone_py(self) -> None:
        py_files = [
            p for p in _iter_standalone_files(".py")
            if p.relative_to(SIM_ROOT).parts[0] in ("scripts", "examples")
        ]
        self.assertGreaterEqual(len(py_files), 50)
        for py in py_files:
            with self.subTest(script=str(py.relative_to(SIM_ROOT))):
                ast.parse(py.read_text(encoding="utf-8"), filename=str(py))

    def test_cli_help_from_tmp_under_isolated_python(self) -> None:
        for py in STANDALONE_CLI_PY:
            with self.subTest(cli=str(py.relative_to(SIM_ROOT))):
                self.assertTrue(py.is_file(), f"missing CLI script {py}")
                proc = _run([sys.executable, "-IB", str(py), "--help"], cwd="/tmp")
                self.assertEqual(proc.returncode, 0, f"--help failed on {py}:\nOUT={proc.stdout}\nERR={proc.stderr}")
                self.assertTrue(proc.stdout.strip(), f"--help produced empty output on {py}")
        for sh in STANDALONE_CLI_SH:
            with self.subTest(cli=str(sh.relative_to(SIM_ROOT))):
                proc = _run(["bash", str(sh), "--help"], cwd="/tmp")
                self.assertEqual(proc.returncode, 0, f"--help failed on {sh}:\nOUT={proc.stdout}\nERR={proc.stderr}")
                self.assertTrue(proc.stdout.strip(), f"--help produced empty output on {sh}")

    def test_sim_sh_pick_alias_resolves_to_rolltainer_pick(self) -> None:
        proc = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "lifter", "--world", "pick", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("rolltainer/rolltainer_pick.sdf", proc.stdout)
        self.assertNotIn("cp_on_long_side_pick.sdf", proc.stdout)

    def test_sim_sh_absolute_world_path_preserved_without_worlds_prefix(self) -> None:
        abs_world = str((SIM_ROOT / "worlds" / "basic" / "calibration_room.sdf").resolve())
        proc = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "generic_diff_drive", "--world", abs_world, "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(f"world={abs_world}", proc.stdout)
        self.assertNotIn("worlds//", proc.stdout)
        self.assertNotIn("worlds//", proc.stderr)

        # External file outside SIM_ROOT/worlds/ also preserved without worlds/ prefix.
        with tempfile.TemporaryDirectory(prefix="ext_world_") as td:
            ext_sdf = Path(td) / "custom_room.sdf"
            ext_sdf.write_text(
                (SIM_ROOT / "worlds" / "basic" / "calibration_room.sdf").read_text(encoding="utf-8"),
                encoding="utf-8",
            )
            proc_ext = _run(
                [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "generic_diff_drive", "--world", str(ext_sdf), "--headless", "--gpu", "cpu", "--dry-run"],
                cwd="/tmp",
            )
            self.assertEqual(proc_ext.returncode, 0, proc_ext.stdout + proc_ext.stderr)
            self.assertIn(f"world={ext_sdf.resolve()}", proc_ext.stdout)
            self.assertNotIn("worlds//", proc_ext.stdout)

        # Non-existent absolute path refuses cleanly with exit 2.
        proc_missing = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "generic_diff_drive", "--world", "/nonexistent/custom_missing.sdf", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(proc_missing.returncode, 2, proc_missing.stdout + proc_missing.stderr)
        self.assertIn("not found", proc_missing.stderr)
        self.assertNotIn("worlds//", proc_missing.stderr)

    def test_sim_sh_non_tty_sim_only_headless_does_not_refuse(self) -> None:
        proc = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
            stdin_devnull=True,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("DRY_RUN: PASS", proc.stdout)
        self.assertNotIn("no terminal for the interactive menu", proc.stderr)

    def test_sim_sh_ambiguous_and_unknown_queries_and_help(self) -> None:
        # Ambiguous --robot compact must refuse with exit 2 listing both candidates.
        amb_robot = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "compact", "--world", "calib", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(amb_robot.returncode, 2, amb_robot.stdout + amb_robot.stderr)
        self.assertIn("compact_amr_wb461", amb_robot.stderr)
        self.assertIn("compact_amr_wb474", amb_robot.stderr)

        # Ambiguous --world rolltainer must refuse with exit 2 listing multiple worlds.
        amb_world = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "lifter", "--world", "rolltainer", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(amb_world.returncode, 2, amb_world.stdout + amb_world.stderr)
        self.assertIn("ambiguous --world", amb_world.stderr)
        self.assertIn("rolltainer_pick.sdf", amb_world.stderr)

        # Unknown --robot refuses upfront with suggestion and --list-robots hint.
        unk_robot = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "liftr", "--world", "calib", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(unk_robot.returncode, 2, unk_robot.stdout + unk_robot.stderr)
        self.assertIn("unknown robot 'liftr'", unk_robot.stderr)
        self.assertIn("Did you mean:", unk_robot.stderr)
        self.assertIn("--list-robots", unk_robot.stderr)

        # Unknown --world refuses upfront with suggestion and --list-worlds hint.
        unk_world = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "lifter", "--world", "calb", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(unk_world.returncode, 2, unk_world.stdout + unk_world.stderr)
        self.assertIn("unknown world 'calb'", unk_world.stderr)
        self.assertIn("Did you mean:", unk_world.stderr)
        self.assertIn("--list-worlds", unk_world.stderr)

        # --help documents --image and forwards --image in --dry-run.
        help_proc = _run([str(SIM_ROOT / "sim.sh"), "--help"], cwd="/tmp")
        self.assertEqual(help_proc.returncode, 0, help_proc.stderr)
        self.assertIn("--image", help_proc.stdout)

        img_proc = _run(
            [str(SIM_ROOT / "sim.sh"), "--sim-only", "--robot", "lifter", "--world", "calib", "--image", "custom/sim:v9", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(img_proc.returncode, 0, img_proc.stdout + img_proc.stderr)
        self.assertIn("custom/sim:v9", img_proc.stdout)

    def test_run_gazebo_sim_list_worlds_and_list_robots_from_tmp(self) -> None:
        run_sim = str(SCRIPTS_DIR / "run_gazebo_sim.sh")
        lw = _run([run_sim, "--list-worlds"], cwd="/tmp")
        self.assertEqual(lw.returncode, 0, lw.stderr)
        lines = [ln.strip() for ln in lw.stdout.splitlines() if ln.strip()]
        self.assertIn("basic/calibration_room.sdf", lines)
        self.assertIn("warehouse/warehouse.sdf", lines)
        self.assertIn("rolltainer/rolltainer_pick.sdf", lines)

        lw_json = _run([run_sim, "--list-worlds", "--json"], cwd="/tmp")
        self.assertEqual(lw_json.returncode, 0, lw_json.stderr)
        data = json.loads(lw_json.stdout)
        self.assertIn("worlds", data)
        rel_paths = [w["rel_path"] for w in data["worlds"]]
        self.assertEqual(rel_paths, lines)

        lr = _run([run_sim, "--list-robots"], cwd="/tmp")
        lm = _run([run_sim, "--list-models"], cwd="/tmp")
        self.assertEqual(lr.returncode, 0, lr.stderr)
        self.assertEqual(lr.stdout, lm.stdout)
        self.assertIn("lifter_amr", lr.stdout.splitlines())

    def test_missing_arg_guards_exit_2_with_message(self) -> None:
        cases = [
            ([str(SCRIPTS_DIR / "run_gazebo_sim.sh"), "--robot"], "REFUSED:"),
            ([str(SCRIPTS_DIR / "run_gazebo_sim.sh"), "--image"], "REFUSED:"),
            ([str(SCRIPTS_DIR / "build_simulator.sh"), "--jobs"], "REFUSED:"),
            ([str(SCRIPTS_DIR / "checks" / "verify_gpu_host.sh"), "--image"], "REFUSED:"),
            ([str(SCRIPTS_DIR / "checks" / "verify_gpu_host.sh"), "--timeout-s"], "REFUSED:"),
        ]
        for cmd, needle in cases:
            with self.subTest(cmd=cmd):
                proc = _run(cmd, cwd="/tmp")
                self.assertEqual(proc.returncode, 2, f"expected rc=2 for {cmd}, got {proc.returncode}: {proc.stderr}")
                self.assertIn(needle, proc.stderr)
                self.assertNotIn("unbound variable", proc.stderr)

    def test_docker_preflight_daemon_missing_image_fallback_and_env(self) -> None:
        run_sim = str(SCRIPTS_DIR / "run_gazebo_sim.sh")
        with tempfile.TemporaryDirectory(prefix="docker_preflight_") as td:
            bin_dir = Path(td) / "bin"
            bin_dir.mkdir()
            mock_docker = bin_dir / "docker"

            # 1) Unreachable daemon fails fast BEFORE GPU preflight with SIM_FAIL[DOCKER_UNAVAILABLE].
            mock_docker.write_text(
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "permission denied trying to connect to /var/run/docker.sock" >&2; exit 1; fi\n'
                "exit 0\n",
                encoding="utf-8",
            )
            mock_docker.chmod(0o755)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")
            env.pop("GAZEBO_SIM_IMAGE", None)
            proc_daemon = _run([run_sim, "--headless", "--gpu", "auto"], cwd="/tmp", env=env)
            self.assertEqual(proc_daemon.returncode, 2, proc_daemon.stdout + proc_daemon.stderr)
            self.assertIn("SIM_FAIL[DOCKER_UNAVAILABLE]", proc_daemon.stderr)
            self.assertIn("permission denied", proc_daemon.stderr)
            self.assertNotIn("protocol_version=''", proc_daemon.stderr)

            # 2) Missing local image fails fast BEFORE GPU preflight with SIM_FAIL[IMAGE_MISSING] and pull/build hints.
            mock_docker.write_text(
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then exit 0; fi\n'
                'if [ "${1:-}" = "image" ] && [ "${2:-}" = "inspect" ]; then echo "No such image" >&2; exit 1; fi\n'
                "exit 0\n",
                encoding="utf-8",
            )
            proc_missing = _run([run_sim, "--headless", "--gpu", "auto"], cwd="/tmp", env=env)
            self.assertEqual(proc_missing.returncode, 2, proc_missing.stdout + proc_missing.stderr)
            self.assertIn("SIM_FAIL[IMAGE_MISSING]", proc_missing.stderr)
            self.assertIn("docker pull rovifylab/gazebo_sim:latest", proc_missing.stderr)
            self.assertIn("scripts/build_simulator.sh", proc_missing.stderr)
            self.assertNotIn("protocol_version=''", proc_missing.stderr)

            # 3) Local rovifylab/gazebo_sim:latest fallback when default gazebo_sim:local is absent.
            mock_docker.write_text(
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then exit 0; fi\n'
                'if [ "${1:-}" = "image" ] && [ "${2:-}" = "inspect" ]; then\n'
                '  last="${@: -1}"\n'
                '  if [ "$last" = "rovifylab/gazebo_sim:latest" ]; then\n'
                '    if [ "${3:-}" = "--format" ]; then echo "999"; else echo "{}"; fi\n'
                "    exit 0\n"
                "  fi\n"
                "  exit 1\n"
                "fi\n"
                "exit 0\n",
                encoding="utf-8",
            )
            proc_fb = _run([run_sim, "--headless", "--gpu", "cpu"], cwd="/tmp", env=env)
            self.assertEqual(proc_fb.returncode, 2, proc_fb.stdout + proc_fb.stderr)
            self.assertIn("using local 'rovifylab/gazebo_sim:latest'", proc_fb.stderr)
            self.assertIn("image 'rovifylab/gazebo_sim:latest' gazebo_sim.protocol_version='999'", proc_fb.stderr)

            # 4) GAZEBO_SIM_IMAGE env var honored in --dry-run.
            env_img = dict(env, GAZEBO_SIM_IMAGE="rovifylab/gazebo_sim:test123")
            proc_env = _run([run_sim, "--headless", "--gpu", "cpu", "--dry-run"], cwd="/tmp", env=env_img)
            self.assertEqual(proc_env.returncode, 0, proc_env.stdout + proc_env.stderr)
            self.assertIn("rovifylab/gazebo_sim:test123", proc_env.stdout)

            # 5) --gui with unset DISPLAY suggests --headless.
            env_nodisp = dict(env)
            env_nodisp.pop("DISPLAY", None)
            proc_gui = _run([run_sim, "--gui", "--gpu", "cpu", "--dry-run"], cwd="/tmp", env=env_nodisp)
            self.assertNotEqual(proc_gui.returncode, 0)
            self.assertIn("--headless", proc_gui.stderr)

    def test_container_launch_and_run_sim_arm_cameras_single_source_of_truth(self) -> None:
        launch_txt = (DOCKER_DIR / "container_launch.sh").read_text(encoding="utf-8")
        self.assertIn('if [ "$ENABLE_ARM" = "1" ]; then', launch_txt)
        self.assertIn('LAUNCH_EXTRA+=("enable_arm:=true")', launch_txt)

        proc = _run(
            [str(SCRIPTS_DIR / "run_gazebo_sim.sh"), "--headless", "--gpu", "cpu", "--robot", "arm_amr", "--enable-arm", "--enable-cameras", "--dry-run"],
            cwd="/tmp",
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        docker_line = next(ln for ln in proc.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn("GAZEBO_SIM_ENABLE_ARM=1", docker_line)
        self.assertIn("GAZEBO_SIM_ENABLE_CAMERAS=1", docker_line)
        self.assertNotIn("enable_arm:=true", docker_line)
        self.assertNotIn("enable_cameras:=true", docker_line)

    def test_fleet_dual_layout_flattened_scripts_dir(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opt_gazebo_sim_") as td:
            root = Path(td) / "gazebo_sim"
            flat_scripts = root / "scripts"
            flat_scripts.mkdir(parents=True)
            for src in (
                SCRIPTS_DIR / "runtime" / "fleet_seed.py",
                SCRIPTS_DIR / "runtime" / "fleet_ctl.py",
                SCRIPTS_DIR / "checks" / "check_fleet_config.py",
            ):
                shutil.copy2(src, flat_scripts / src.name)
            os.symlink(SIM_ROOT / "models", root / "models")
            os.symlink(SIM_ROOT / "worlds", root / "worlds")
            os.symlink(SIM_ROOT / "fleets", root / "fleets")

            fleet_yaml = root / "fleets" / "trolley_cart_convoy_2.fleet.yaml"
            # Both scripts must work under `python3 -IB` from /tmp in flattened /opt/gazebo_sim/scripts layout.
            proc_cfg = _run(
                [sys.executable, "-IB", str(flat_scripts / "check_fleet_config.py"), str(fleet_yaml), "--json"],
                cwd="/tmp",
            )
            self.assertEqual(proc_cfg.returncode, 0, f"check_fleet_config failed in flat layout:\n{proc_cfg.stderr}")
            parsed = json.loads(proc_cfg.stdout)
            self.assertEqual(len(parsed["robots"]), 2)

            proc_ctl_help = _run(
                [sys.executable, "-IB", str(flat_scripts / "fleet_ctl.py"), "--help"],
                cwd="/tmp",
            )
            self.assertEqual(proc_ctl_help.returncode, 0, proc_ctl_help.stderr)
            self.assertIn("--sim-dir", proc_ctl_help.stdout)

            # Exercise fleet_ctl load_fleet_file in flat layout (unknown robot triggers clean exit 2 AFTER fleet validation succeeds!).
            proc_ctl_val = _run(
                [sys.executable, "-IB", str(flat_scripts / "fleet_ctl.py"), "--fleet", str(fleet_yaml), "despawn", "nonexistent_bot"],
                cwd="/tmp",
            )
            self.assertEqual(proc_ctl_val.returncode, 2, proc_ctl_val.stdout + proc_ctl_val.stderr)
            self.assertIn("unknown robot 'nonexistent_bot'", proc_ctl_val.stderr)

    def test_d2d_link_impair_tcp_framing_integrity_zero_dropped_bytes(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR / "runtime"))
        import d2d_link_impair as d2d

        async def _exercise() -> None:
            # Echo server verifying exact byte stream integrity.
            async def echo(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                try:
                    while True:
                        data = await reader.read(65536)
                        if not data:
                            break
                        writer.write(data)
                        await writer.drain()
                finally:
                    writer.close()
                    await writer.wait_closed()

            echo_srv = await asyncio.start_server(echo, "127.0.0.1", 0)
            echo_port = echo_srv.sockets[0].getsockname()[1]

            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.bind(("127.0.0.1", 0))
                proxy_port = s.getsockname()[1]

            model = d2d.LinkImpairmentModel(
                latency_ms=1.0,
                jitter_ms=0.0,
                loss_prob=0.6,
                burst_prob=0.2,
                burst_duration_ms=10.0,
                max_range_m=0.0,
                seed=7,
            )
            tracker = d2d.GroundTruthDistanceTracker(None, None)
            stop = asyncio.Event()
            with tempfile.TemporaryDirectory(prefix="d2d_tcp_") as td:
                ready = os.path.join(td, "ready")
                proxy_task = asyncio.create_task(
                    d2d._run_tcp_proxy(("127.0.0.1", proxy_port), ("127.0.0.1", echo_port), model, tracker, stop, ready)
                )
                try:
                    for _ in range(50):
                        if os.path.isfile(ready):
                            break
                        await asyncio.sleep(0.02)
                    self.assertTrue(os.path.isfile(ready), "d2d TCP proxy did not become ready")

                    reader, writer = await asyncio.open_connection("127.0.0.1", proxy_port)
                    payload = b"".join(f"FRAME-{i:04d}-".encode("ascii") + (bytes([i % 251]) * 1024) for i in range(20))
                    try:
                        async def _send_all() -> None:
                            for off in range(0, len(payload), 1035):
                                writer.write(payload[off : off + 1035])
                                await writer.drain()
                            writer.write_eof()

                        send_task = asyncio.create_task(_send_all())
                        received = await asyncio.wait_for(reader.readexactly(len(payload)), timeout=10.0)
                        await asyncio.wait_for(send_task, timeout=10.0)
                        self.assertEqual(received, payload, "TCP proxy dropped or corrupted bytes!")
                    finally:
                        writer.close()
                        await asyncio.wait_for(writer.wait_closed(), timeout=2.0)
                    self.assertGreater(model.dropped_loss + model.dropped_burst, 0, "expected impairment events to trigger")
                finally:
                    stop.set()
                    await asyncio.wait_for(proxy_task, timeout=5.0)
                    echo_srv.close()
                    await asyncio.wait_for(echo_srv.wait_closed(), timeout=2.0)

        asyncio.run(asyncio.wait_for(_exercise(), timeout=15.0))

        # Malformed --listen exits 2 cleanly without traceback.
        bad = _run([sys.executable, "-IB", str(SCRIPTS_DIR / "runtime" / "d2d_link_impair.py"), "--listen", "not_a_port", "--target", "127.0.0.1:1234"], cwd="/tmp")
        self.assertEqual(bad.returncode, 2, bad.stdout + bad.stderr)
        self.assertNotIn("Traceback", bad.stderr)

    def test_zero_client_adapter_name_references_outside_adapters(self) -> None:
        forbidden = "agent_" + "drive"
        hits: list[str] = []
        skip_dirs = {".git", "adapters", "__pycache__", "build", "build_simulator", "install_simulator"}
        for dirpath, dirnames, filenames in os.walk(SIM_ROOT):
            dirnames[:] = [d for d in dirnames if d not in skip_dirs and not d.startswith("build")]
            for fname in filenames:
                if fname in (".git", "test_module_boundaries.py", "AGENTS.md", "CLAUDE.md", "GEMINI.md"):
                    continue
                fpath = Path(dirpath) / fname
                rel = fpath.relative_to(SIM_ROOT).as_posix()
                try:
                    raw = fpath.read_bytes()
                except OSError:
                    continue
                if b"\x00" in raw:
                    continue
                text = raw.decode("utf-8", errors="ignore")
                for lineno, line in enumerate(text.splitlines(), 1):
                    if forbidden in line:
                        hits.append(f"{rel}:{lineno}: {line.strip()}")
        self.assertEqual(hits, [], "Found forbidden client-specific references outside adapters/:\n" + "\n".join(hits))

    def test_docker_compose_config_and_dockerfile_defaults(self) -> None:
        dockerfile_txt = (DOCKER_DIR / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("ARG ROS_APT_BASE_URL=http://packages.ros.org/ros2/ubuntu", dockerfile_txt)
        self.assertIn("/opt/gazebo_sim/worlds/narrow_passage", dockerfile_txt)
        self.assertIn("/opt/gazebo_sim/worlds/vision_lidar", dockerfile_txt)

        readme_txt = (SIM_ROOT / "README.md").read_text(encoding="utf-8")
        self.assertNotIn("auto-pulled on first run", readme_txt)
        self.assertIn("--pull=never", readme_txt)

        compose_data = yaml.safe_load((DOCKER_DIR / "docker-compose.yml").read_text(encoding="utf-8"))
        self.assertEqual(
            compose_data["x-gazebo-sim-nvidia-env"].get("OGRE_RTT_MODE"),
            "Copy",
        )
        env_block = compose_data["x-gazebo-sim-env"]
        for key in (
            "GAZEBO_SIM_ENABLE_DEPTH",
            "GAZEBO_SIM_DEPTH_MODE",
            "GAZEBO_SIM_ENABLE_SIM_CLOCK",
            "GAZEBO_SIM_ENABLE_ARM",
            "GAZEBO_SIM_ENABLE_GRIPPER",
            "GAZEBO_SIM_ENABLE_CAMERAS",
            "GAZEBO_SIM_LIDAR_BACKEND",
            "GAZEBO_SIM_REALISM",
            "GAZEBO_SIM_ENABLE_BUMPER_CONTACT",
            "GAZEBO_SIM_RMW",
            "GAZEBO_SIM_SEED",
        ):
            self.assertIn(key, env_block)
        self.assertIn("..:/opt/robot-gz-sim:ro", compose_data["x-gazebo-sim-volumes-headless"])
        self.assertIn("..:/opt/robot-gz-sim:ro", compose_data["x-gazebo-sim-volumes-gui"])
        self.assertIn("/tmp/.X11-unix:/tmp/.X11-unix:ro", compose_data["x-gazebo-sim-volumes-gui"])

        if shutil.which("docker") is None:
            return
        ver = _run(["docker", "compose", "version"])
        if ver.returncode != 0:
            return
        base_cfg = _run(["docker", "compose", "-f", str(DOCKER_DIR / "docker-compose.yml"), "config"], cwd=SIM_ROOT)
        self.assertEqual(base_cfg.returncode, 0, base_cfg.stderr)
        joy_env = dict(os.environ, GAZEBO_SIM_UID="1000", GAZEBO_SIM_GID="1000", GAZEBO_SIM_INPUT_GID="994")
        joy_cfg = _run(
            [
                "docker", "compose",
                "-f", str(DOCKER_DIR / "docker-compose.yml"),
                "-f", str(DOCKER_DIR / "docker-compose.joystick.yml"),
                "config",
            ],
            cwd=SIM_ROOT,
            env=joy_env,
        )
        self.assertEqual(joy_cfg.returncode, 0, joy_cfg.stderr)

    def test_permissions_rack_timing_nonce_and_cli_hygiene(self) -> None:
        for cli in STANDALONE_CLI_PY + STANDALONE_CLI_SH + [DOCKER_DIR / "entrypoint.sh"]:
            mode = cli.stat().st_mode
            self.assertTrue(bool(mode & stat.S_IXUSR), f"CLI script missing +x: {cli}")
        for lib in (
            SCRIPTS_DIR / "runtime" / "fleet_seed.py",
            SCRIPTS_DIR / "generators" / "rolltainer_world_gen.py",
            SCRIPTS_DIR / "runtime" / "gui_screenshot.sh",
            SCRIPTS_DIR / "runtime" / "pid_guard.sh",
        ):
            mode = lib.stat().st_mode
            self.assertFalse(bool(mode & stat.S_IXUSR), f"Library/sourced helper should not be +x: {lib}")

        # rack_timing.py without RT_NONCE refuses via argparse cleanly (no raw KeyError).
        env_no_nonce = dict(os.environ)
        env_no_nonce.pop("RT_NONCE", None)
        rt_proc = _run([sys.executable, "-IB", str(SCRIPTS_DIR / "checks" / "rack_timing.py"), "/tmp/nonexistent_rt_dir"], cwd="/tmp", env=env_no_nonce)
        self.assertEqual(rt_proc.returncode, 2, rt_proc.stdout + rt_proc.stderr)
        self.assertIn("RT_NONCE", rt_proc.stderr)
        self.assertNotIn("KeyError", rt_proc.stderr)

        # gzs1_edge_relay.py exposes --enable-cameras and fails closed on SSH tunnel timeout.
        edge_help = _run([sys.executable, "-IB", str(SCRIPTS_DIR / "runtime" / "gzs1_edge_relay.py"), "--help"], cwd="/tmp")
        self.assertEqual(edge_help.returncode, 0, edge_help.stderr)
        self.assertIn("--enable-cameras", edge_help.stdout)

    def test_sim_sh_fleet_sim_only_routes_standalone_without_adapter(self) -> None:
        fleet_rel = "fleets/mixed_warehouse_fleet.fleet.yaml"
        proc = _run(
            [str(SIM_ROOT / "sim.sh"), "--fleet", fleet_rel, "--sim-only", "--headless", "--gpu", "cpu", "--dry-run"],
            cwd=SIM_ROOT,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("Standalone Multi-Robot Fleet Simulator", proc.stdout)
        self.assertIn("DRY_RUN: PASS", proc.stdout)
        self.assertNotIn("DRY_RUN_FLEET:", proc.stdout)

        # Standalone tree with zero adapters/ still runs --fleet --sim-only directly via scripts/run_gazebo_sim.sh.
        with tempfile.TemporaryDirectory(prefix="sim_fleet_standalone_") as td:
            root = Path(td)
            (root / "scripts" / "runtime").mkdir(parents=True)
            (root / "models").mkdir()
            (root / "worlds").mkdir()
            shutil.copy2(SCRIPTS_DIR / "runtime" / "sim_launcher.py", root / "scripts" / "runtime" / "sim_launcher.py")
            stub_sim = root / "scripts" / "run_gazebo_sim.sh"
            stub_sim.write_text('#!/usr/bin/env bash\necho "STUB_SIM_RAN $*"\n', encoding="utf-8")
            stub_sim.chmod(0o755)
            isolated = _run(
                [sys.executable, "-IB", str(root / "scripts" / "runtime" / "sim_launcher.py"),
                 "--fleet", "/tmp/sample.fleet.yaml", "--sim-only", "--headless", "--gpu", "cpu", "--dry-run"],
                cwd="/tmp",
            )
            self.assertEqual(isolated.returncode, 0, isolated.stdout + isolated.stderr)
            self.assertIn("STUB_SIM_RAN --fleet /tmp/sample.fleet.yaml --gpu cpu --headless --dry-run", isolated.stdout)

    def test_d2d_link_impair_tcp_range_exceeded_disconnects_cleanly(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR / "runtime"))
        import d2d_link_impair as d2d

        async def _exercise() -> None:
            server_eof = asyncio.Event()

            async def silent_server(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                try:
                    data = await reader.read(1024)
                    if data == b"":
                        server_eof.set()
                    else:
                        rest = await reader.read(1024)
                        if rest == b"":
                            server_eof.set()
                finally:
                    writer.close()
                    await writer.wait_closed()

            srv = await asyncio.start_server(silent_server, "127.0.0.1", 0)
            srv_port = srv.sockets[0].getsockname()[1]

            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.bind(("127.0.0.1", 0))
                proxy_port = s.getsockname()[1]

            model = d2d.LinkImpairmentModel(
                latency_ms=0.0,
                jitter_ms=0.0,
                loss_prob=0.0,
                burst_prob=0.0,
                burst_duration_ms=0.0,
                max_range_m=5.0,
                seed=1,
            )
            tracker = d2d.GroundTruthDistanceTracker(None, None)
            tracker._pose_a = (0.0, 0.0)
            tracker._pose_b = (20.0, 0.0)
            stop = asyncio.Event()
            with tempfile.TemporaryDirectory(prefix="d2d_range_") as td:
                ready = os.path.join(td, "ready")
                proxy_task = asyncio.create_task(
                    d2d._run_tcp_proxy(("127.0.0.1", proxy_port), ("127.0.0.1", srv_port), model, tracker, stop, ready)
                )
                try:
                    for _ in range(50):
                        if os.path.isfile(ready):
                            break
                        await asyncio.sleep(0.02)
                    self.assertTrue(os.path.isfile(ready), "d2d TCP proxy did not become ready")

                    reader, writer = await asyncio.open_connection("127.0.0.1", proxy_port)
                    try:
                        writer.write(b"hello_over_range")
                        await writer.drain()
                        eof = await asyncio.wait_for(reader.read(1024), timeout=0.5)
                        self.assertEqual(eof, b"", "client did not receive clean EOF on range_exceeded")
                        await asyncio.wait_for(server_eof.wait(), timeout=0.5)
                    finally:
                        writer.close()
                        await asyncio.wait_for(writer.wait_closed(), timeout=1.0)
                    self.assertGreater(model.dropped_range, 0)
                finally:
                    stop.set()
                    await asyncio.wait_for(proxy_task, timeout=3.0)
                    srv.close()
                    await asyncio.wait_for(srv.wait_closed(), timeout=1.0)

        asyncio.run(asyncio.wait_for(_exercise(), timeout=10.0))

    def test_gzs1_edge_relay_sigterm_during_ssh_wait_terminates_ssh_child(self) -> None:
        with tempfile.TemporaryDirectory(prefix="edge_ssh_sigterm_") as td:
            bin_dir = Path(td) / "bin"
            bin_dir.mkdir()
            pid_file = Path(td) / "ssh.pid"
            mock_ssh = bin_dir / "ssh"
            mock_ssh.write_text(
                "#!/usr/bin/env bash\n"
                f'echo "$$" > "{pid_file}"\n'
                "exec sleep 60\n",
                encoding="utf-8",
            )
            mock_ssh.chmod(0o755)

            # Pick an unused port base so clock_sync (+44) stays unbound during startup wait.
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.bind(("127.0.0.1", 0))
                free_port = s.getsockname()[1]
            tunnel_base = max(20000, free_port - 44)

            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")
            proc = subprocess.Popen(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "runtime" / "gzs1_edge_relay.py"),
                    "--ssh-host", "dummy-host",
                    "--ssh-tunnel-base", str(tunnel_base),
                ],
                cwd="/tmp",
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            ssh_pid: int | None = None
            try:
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    if pid_file.is_file() and pid_file.stat().st_size > 0:
                        ssh_pid = int(pid_file.read_text(encoding="utf-8").strip())
                        break
                    self.assertIsNone(proc.poll(), "gzs1_edge_relay exited before spawning mock ssh")
                    time.sleep(0.02)
                self.assertIsNotNone(ssh_pid, "mock ssh was not spawned within 5s")

                proc.send_signal(signal.SIGTERM)
                proc.wait(timeout=3.0)

                # Confirm mock ssh child was terminated and not orphaned.
                dead = False
                for _ in range(30):
                    try:
                        os.kill(ssh_pid, 0)
                    except ProcessLookupError:
                        dead = True
                        break
                    time.sleep(0.05)
                self.assertTrue(dead, f"mock ssh PID {ssh_pid} remained alive after SIGTERM to gzs1_edge_relay.py")
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=2.0)
                if proc.stdout is not None:
                    proc.stdout.close()
                if proc.stderr is not None:
                    proc.stderr.close()
                if ssh_pid is not None:
                    try:
                        os.kill(ssh_pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass

    def test_verify_gpu_host_socket_audit_scopes_to_pid_tree_and_catches_violations(self) -> None:
        import socket as sock_mod

        audit_py = str(SCRIPTS_DIR / "checks" / "socket_audit.py")
        # Spawn a clean "target" child that binds one loopback TCP port, plus an "unrelated"
        # child that binds BOTH a 0.0.0.0 wildcard TCP socket and a 0.0.0.0 UDP socket.
        with tempfile.TemporaryDirectory(prefix="sock_audit_test_") as td:
            before_json = str(Path(td) / "before.json")
            res_b = _run([sys.executable, "-B", audit_py, "snapshot", "--out", before_json], cwd="/tmp")
            self.assertEqual(res_b.returncode, 0, res_b.stderr)

            target_port_file = Path(td) / "target_port.txt"
            target_proc = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    (
                        "import pathlib, socket, sys, time; "
                        "s = socket.socket(socket.AF_INET, socket.SOCK_STREAM); "
                        "s.bind(('127.0.0.1', 0)); s.listen(1); "
                        "pathlib.Path(sys.argv[1]).write_text(str(s.getsockname()[1])); "
                        "time.sleep(30)"
                    ),
                    str(target_port_file),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            noise_proc = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    (
                        "import socket, time; "
                        "st = socket.socket(socket.AF_INET, socket.SOCK_STREAM); "
                        "st.bind(('0.0.0.0', 0)); st.listen(1); "
                        "su = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); "
                        "su.bind(('0.0.0.0', 0)); "
                        "time.sleep(30)"
                    ),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            bad_proc = None
            try:
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline and not target_port_file.is_file():
                    time.sleep(0.02)
                self.assertTrue(target_port_file.is_file(), "target test process did not bind port")
                tport = int(target_port_file.read_text(encoding="utf-8").strip())
                time.sleep(0.1)

                # 1) Target PID passes even while unrelated noise_proc holds wildcard TCP + UDP sockets!
                ok_dur = _run(
                    [
                        sys.executable,
                        "-B",
                        audit_py,
                        "audit-during",
                        "--pids",
                        str(target_proc.pid),
                        "--allowed-ports",
                        str(tport),
                        "--label",
                        "during",
                    ],
                    cwd="/tmp",
                )
                self.assertEqual(ok_dur.returncode, 0, ok_dur.stdout + ok_dur.stderr)
                self.assertIn("wildcard_tcp=0 unexpected_tcp=0 new_udp=0", ok_dur.stdout)

                # 2) Missing expected loopback port fails closed.
                miss_dur = _run(
                    [
                        sys.executable,
                        "-B",
                        audit_py,
                        "audit-during",
                        "--pids",
                        str(target_proc.pid),
                        "--allowed-ports",
                        f"{tport},{tport + 1 if tport < 65000 else tport - 1}",
                        "--label",
                        "during",
                    ],
                    cwd="/tmp",
                )
                self.assertNotEqual(miss_dur.returncode, 0)
                self.assertIn("missing=", miss_dur.stderr)

                # 3) A wildcard TCP + UDP socket INSIDE the audited PID set fails closed.
                bad_dur = _run(
                    [
                        sys.executable,
                        "-B",
                        audit_py,
                        "audit-during",
                        "--pids",
                        f"{target_proc.pid},{noise_proc.pid}",
                        "--allowed-ports",
                        str(tport),
                        "--label",
                        "during",
                    ],
                    cwd="/tmp",
                )
                self.assertNotEqual(bad_dur.returncode, 0)
                self.assertIn("wildcard_tcp=1", bad_dur.stdout)
                self.assertIn("new_udp=1", bad_dur.stdout)

                # 4) Still-running target socket on monitored port is caught by audit-after.
                leak_after = _run(
                    [
                        sys.executable,
                        "-B",
                        audit_py,
                        "audit-after",
                        "--before-global",
                        before_json,
                        "--pids",
                        str(target_proc.pid),
                        "--monitored-ports",
                        str(tport),
                        "--label",
                        "after",
                    ],
                    cwd="/tmp",
                )
                self.assertNotEqual(leak_after.returncode, 0)

                # 5) After target exits, audit-after passes even while unrelated noise_proc still runs!
                target_proc.kill()
                target_proc.wait(timeout=3.0)
                clean_after = _run(
                    [
                        sys.executable,
                        "-B",
                        audit_py,
                        "audit-after",
                        "--before-global",
                        before_json,
                        "--pids",
                        str(target_proc.pid),
                        "--monitored-ports",
                        str(tport),
                        "--label",
                        "after",
                    ],
                    cwd="/tmp",
                )
                self.assertEqual(clean_after.returncode, 0, clean_after.stdout + clean_after.stderr)
                self.assertIn("new_tcp=0", clean_after.stdout)
            finally:
                for p in (target_proc, noise_proc, bad_proc):
                    if p is not None and p.poll() is None:
                        p.kill()
                        p.wait(timeout=2.0)
        _ = sock_mod

    def test_doctor_respects_slot_ports_when_slot0_busy(self) -> None:
        import io
        from contextlib import redirect_stdout
        from unittest import mock

        repo_dir = Path(__file__).resolve().parents[2]
        sys.path.insert(0, str(repo_dir / "scripts" / "lib"))
        try:
            import sim_cli_ops  # type: ignore
        finally:
            sys.path.pop(0)

        checked_port_sets: list[tuple[int, ...]] = []

        def fake_check_ports_free(ports):
            t = tuple(ports)
            checked_port_sets.append(t)
            return [26550] if 26550 in t else []

        with (
            mock.patch.object(sim_cli_ops.shutil, "which", return_value="/usr/bin/docker"),
            mock.patch.object(sim_cli_ops.subprocess, "run", return_value=mock.Mock(returncode=0)),
            mock.patch.object(sim_cli_ops, "_resolve_doctor_image", return_value=("rovifylab/gazebo_sim:test", True)),
            mock.patch.object(sim_cli_ops, "_check_vcan_status", return_value=(True, "loaded")),
            mock.patch.object(sim_cli_ops, "_check_ports_free", side_effect=fake_check_ports_free),
            mock.patch.object(sim_cli_ops, "_probe_gpu_and_ogre2", return_value={"RESOLVED_GPU": "cpu"}),
        ):
            buf0 = io.StringIO()
            with redirect_stdout(buf0):
                rc0 = sim_cli_ops.run_doctor(
                    repo_dir, [{"stem": "trolley_cart"}], [{"stem": "worker_follow"}], [], {}, None,
                    "rovifylab/gazebo_sim:test", 9090, slot=0,
                )
            self.assertEqual(rc0, 1)
            self.assertIn("BUSY (slot 0: 26550)", buf0.getvalue())

            buf1 = io.StringIO()
            with redirect_stdout(buf1):
                rc1 = sim_cli_ops.run_doctor(
                    repo_dir, [{"stem": "trolley_cart"}], [{"stem": "worker_follow"}], [], {}, None,
                    "rovifylab/gazebo_sim:test", 9190, slot=1,
                )
            self.assertEqual(rc1, 0, buf1.getvalue())
            self.assertIn("FREE (slot 1: 26650,26651,26660,26661,26670)", buf1.getvalue())
            self.assertEqual(checked_port_sets[0], sim_cli_ops.CORE_GZS1_PORTS)
            self.assertEqual(checked_port_sets[1], tuple(p + 100 for p in sim_cli_ops.CORE_GZS1_PORTS))

    def test_wheel_cmd_trace_cli_dry_run_and_validation(self) -> None:
        repo_dir = Path(__file__).resolve().parents[2]
        run_sim = str(repo_dir / "scripts" / "run_gazebo_sim.sh")
        with tempfile.TemporaryDirectory() as td:
            trace_file = str(Path(td) / "wheel_trace.jsonl")
            ok = _run(
                [
                    "bash", run_sim, "--dry-run", "--headless", "--robot", "trolley_cart",
                    "--world", "basic/calibration_room.sdf", "--slot", "2",
                    "--wheel-cmd-trace", trace_file, "--allow-image-mismatch",
                ],
                cwd=str(repo_dir),
            )
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
            self.assertIn(f"{trace_file}:/run/wheel_cmd_trace.jsonl:rw", ok.stdout)
            self.assertIn("wheel_cmd_trace_path:=/run/wheel_cmd_trace.jsonl", ok.stdout)
            self.assertIn("sim_slot:=2", ok.stdout)

            # Directory path must be refused.
            bad_dir = _run(
                [
                    "bash", run_sim, "--dry-run", "--headless", "--robot", "trolley_cart",
                    "--world", "basic/calibration_room.sdf", "--wheel-cmd-trace", td,
                    "--allow-image-mismatch",
                ],
                cwd=str(repo_dir),
            )
            self.assertEqual(bad_dir.returncode, 2)
            self.assertIn("must be a file, not a directory", bad_dir.stderr)

            # ROS 2 transport must refuse --wheel-cmd-trace.
            bad_ros2 = _run(
                [
                    "bash", run_sim, "--dry-run", "--headless", "--transport", "ros2",
                    "--robot", "trolley_cart", "--world", "basic/calibration_room.sdf",
                    "--wheel-cmd-trace", trace_file, "--allow-image-mismatch",
                ],
                cwd=str(repo_dir),
            )
            self.assertEqual(bad_ros2.returncode, 2)
            self.assertIn("single-robot GZS1 mode", bad_ros2.stderr)


if __name__ == "__main__":
    unittest.main()
