#!/usr/bin/env python3
"""Unit tests for realism single-source-of-truth, image mismatch guard, and dead-caller cleanup."""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import tempfile
import time
import unittest


SIM_ROOT = Path(__file__).resolve().parents[2]
SIM_SH = SIM_ROOT / "sim.sh"
RUN_SIM_SH = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
CELL_WRAPPER_SH = SIM_ROOT / "scripts" / "runtime" / "run_pool_sim_cell.sh"
DOCKERFILE = SIM_ROOT / "docker" / "Dockerfile"


def _write_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class RealismSingleSourceAndCliTests(unittest.TestCase):
    def test_docker_run_passes_only_realism_arg_without_shadowing_yaml_overrides(self) -> None:
        cases = (
            ("standard", "standard", "realism:=standard"),
            ("realistic", "standard", "realism:=standard"),
            ("field", "field", "realism:=field"),
            ("harsh", "field", "realism:=field"),
            ("high", "field", "realism:=field"),
        )
        forbidden_hardcoded_overrides = (
            "lidar_heavy_tail_prob:=0.008",
            "lidar_burst_dropout_prob:=0.004",
            "lidar_low_remission_max_range_m:=4.0",
            "lidar_grazing_dropout_prob:=0.05",
            "lidar_grazing_dropout_prob:=0.08",
            "lidar_grazing_noise_scale_m:=0.002",
            "lidar_grazing_noise_scale_m:=0.003",
            "lidar_edge_veiling_prob:=0.10",
            "lidar_edge_veiling_prob:=0.15",
            "lidar_beam_angle_jitter_rad:=0.00087",
            "lidar_physical_intensity_scaling:=true",
            "d455_edge_dropout_prob:=0.15",
            "d455_edge_dropout_prob:=0.35",
            "wheel_state_rate_hz:=50.0",
            "enable_battery_discharge:=true",
            "hold_at_dock_torque_nm:=6.0",
            "lidar_scan_rate_hz:=9.90",
        )
        for cli_val, expected_canon, expected_launch_arg in cases:
            with self.subTest(realism=cli_val):
                p = subprocess.run(
                    [
                        "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                        "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf",
                        "--realism", cli_val, "--dry-run",
                    ],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
                self.assertIn(f"realism={expected_canon}", p.stdout)
                docker_line = next(ln for ln in p.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
                self.assertIn(expected_launch_arg, docker_line)
                for bad_tok in forbidden_hardcoded_overrides:
                    self.assertNotIn(bad_tok, docker_line, f"bash shadowed realism_presets.yaml with {bad_tok}")

        # Explicit user launch override after -- must still pass through unchanged.
        p_ov = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf",
                "--realism", "high", "--dry-run", "--", "lidar_heavy_tail_prob:=0.05",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_ov.returncode, 0, msg=p_ov.stdout + p_ov.stderr)
        docker_ov = next(ln for ln in p_ov.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn("realism:=field", docker_ov)
        self.assertIn("lidar_heavy_tail_prob:=0.05", docker_ov)

    def test_sim_launcher_accepts_realism_high(self) -> None:
        p = subprocess.run(
            [
                str(SIM_SH), "up",
                "--robot", "lifter", "--world", "pick",
                "--realism", "high", "--gpu", "cpu", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
        self.assertIn("realism=field", p.stdout)
        self.assertIn("realism:=field", p.stdout)
        self.assertNotIn("realism NOT GIVEN, running nominal (ideal sensors)", p.stderr)

    def test_missing_realism_emits_loud_warning_while_explicit_presets_do_not(self) -> None:
        base_env = {k: v for k, v in os.environ.items() if k != "GAZEBO_SIM_REALISM"}
        p_omitted = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False, env=base_env,
        )
        self.assertEqual(p_omitted.returncode, 0, msg=p_omitted.stdout + p_omitted.stderr)
        self.assertIn("realism NOT GIVEN, running nominal (ideal sensors)", p_omitted.stderr)

        for extra_args in (
            ["--realism", "nominal"],
            ["--realism", "ideal"],
            ["--realism", "standard"],
            ["--", "realism:=standard"],
        ):
            with self.subTest(extra_args=extra_args):
                p_exp = subprocess.run(
                    [
                        "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                        "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf",
                        "--dry-run", *extra_args,
                    ],
                    capture_output=True, text=True, timeout=15, check=False, env=base_env,
                )
                self.assertEqual(p_exp.returncode, 0, msg=p_exp.stdout + p_exp.stderr)
                self.assertNotIn("realism NOT GIVEN, running nominal (ideal sensors)", p_exp.stderr)

    def test_ros2_enable_sim_clock_refused_while_ros2_enable_depth_allowed(self) -> None:
        p_refuse = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--dry-run", "--headless", "--gpu", "cpu",
                "--ros2", "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf",
                "--enable-sim-clock",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_refuse.returncode, 2, msg=p_refuse.stdout + p_refuse.stderr)
        self.assertIn("REFUSED:", p_refuse.stderr)

        p_ok = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--dry-run", "--headless", "--gpu", "cpu",
                "--ros2", "--robot", "lifter_amr", "--world", "basic/calibration_room.sdf",
                "--enable-depth",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_ok.returncode, 0, msg=p_ok.stdout + p_ok.stderr)
        self.assertIn("enable_depth:=true", p_ok.stdout)

    def test_fleet_mode_allows_local_assets_in_dry_run(self) -> None:
        fleet_yaml = SIM_ROOT / "fleets" / "mixed_warehouse_fleet.fleet.yaml"
        p = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--dry-run", "--headless", "--gpu", "cpu",
                "--fleet", str(fleet_yaml), "--local-assets",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
        docker_line = next(ln for ln in p.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn(f"{SIM_ROOT}/models:/opt/gazebo_sim/models:ro", docker_line)
        self.assertIn(f"{SIM_ROOT}/worlds:/opt/gazebo_sim/worlds:ro", docker_line)


class ImageModelExtrinsicsMismatchGuardTests(unittest.TestCase):
    def test_dockerfile_bakes_model_fingerprints_sha256(self) -> None:
        txt = DOCKERFILE.read_text(encoding="utf-8")
        self.assertIn("/opt/gazebo_sim/model_fingerprints.sha256", txt)

    def test_image_model_extrinsics_mismatch_guard_fail_closed_and_overrides(self) -> None:
        robot = "trolley_cart"
        local_model_yaml = SIM_ROOT / "models" / robot / "model.yaml"
        local_xacro = SIM_ROOT / "models" / robot / f"{robot}.urdf.xacro"
        sha_yaml = _sha256_file(local_model_yaml)
        sha_xacro = _sha256_file(local_xacro)
        bad_sha = "0" * 64

        with tempfile.TemporaryDirectory(prefix="img_mismatch_") as td:
            root = Path(td)
            bin_dir = root / "bin"
            bin_dir.mkdir()
            mode_file = root / "probe_mode.txt"

            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                f'mode="$(cat "{mode_file}" 2>/dev/null || echo mismatch)"\n'
                'case "${1:-}" in\n'
                '  info) exit 0 ;;\n'
                '  image)\n'
                '    if [[ "$*" == *"protocol_version"* ]]; then echo "1"; fi\n'
                '    exit 0 ;;\n'
                '  run)\n'
                '    if [[ "$*" == *"--entrypoint sha256sum"* ]]; then\n'
                '      if [ "$mode" = "match" ]; then\n'
                f'        printf "%s  /opt/gazebo_sim/models/{robot}/model.yaml\\n" "{sha_yaml}"\n'
                f'        printf "%s  /opt/gazebo_sim/models/{robot}/{robot}.urdf.xacro\\n" "{sha_xacro}"\n'
                '        exit 0\n'
                '      elif [ "$mode" = "missing" ]; then\n'
                '        echo "sha256sum: /opt/gazebo_sim/models/trolley_cart/model.yaml: No such file or directory" >&2\n'
                '        exit 1\n'
                '      else\n'
                f'        printf "%s  /opt/gazebo_sim/models/{robot}/model.yaml\\n" "{bad_sha}"\n'
                f'        printf "%s  /opt/gazebo_sim/models/{robot}/{robot}.urdf.xacro\\n" "{sha_xacro}"\n'
                '        exit 0\n'
                '      fi\n'
                '    fi\n'
                '    echo "1234567890abcdef1234567890abcdef"\n'
                '    exit 0 ;;\n'
                '  inspect) echo "true"; exit 0 ;;\n'
                '  exec) exit 0 ;;\n'
                '  logs|rm|stop) exit 0 ;;\n'
                '  wait) echo "0"; exit 0 ;;\n'
                'esac\n'
                'exit 0\n',
            )
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}", TMPDIR=td)
            env.pop("GAZEBO_SIM_SKIP_IMAGE_MODEL_CHECK", None)

            base_cmd = [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--transport", "ros2",
                "--robot", robot, "--world", "basic/calibration_room.sdf",
                "--timeout-s", "2", "--image", "dummy:stale",
            ]

            # 1) Mismatch -> fail closed with exit 2 and actionable hints.
            mode_file.write_text("mismatch", encoding="utf-8")
            p_mis = subprocess.run(base_cmd, env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p_mis.returncode, 2, msg=p_mis.stdout + p_mis.stderr)
            self.assertIn("SIM_FAIL[IMAGE_MODEL_MISMATCH]", p_mis.stderr)
            self.assertIn("--local-assets", p_mis.stderr)
            self.assertIn("--allow-image-mismatch", p_mis.stderr)

            # 2) Older image missing file -> fail closed with exit 2.
            mode_file.write_text("missing", encoding="utf-8")
            p_miss = subprocess.run(base_cmd, env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p_miss.returncode, 2, msg=p_miss.stdout + p_miss.stderr)
            self.assertIn("SIM_FAIL[IMAGE_MODEL_MISMATCH]", p_miss.stderr)

            # 3) Matching hashes -> succeeds.
            mode_file.write_text("match", encoding="utf-8")
            p_ok = subprocess.run(base_cmd, env=env, capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(p_ok.returncode, 0, msg=p_ok.stdout + p_ok.stderr)

            # 4) Mismatch + --allow-image-mismatch -> succeeds.
            mode_file.write_text("mismatch", encoding="utf-8")
            p_allow = subprocess.run(
                [*base_cmd, "--allow-image-mismatch"], env=env, capture_output=True, text=True, timeout=15, check=False
            )
            self.assertEqual(p_allow.returncode, 0, msg=p_allow.stdout + p_allow.stderr)

            # 5) Mismatch + --local-assets -> guard skipped, succeeds.
            p_local = subprocess.run(
                [*base_cmd, "--local-assets"], env=env, capture_output=True, text=True, timeout=15, check=False
            )
            self.assertEqual(p_local.returncode, 0, msg=p_local.stdout + p_local.stderr)

    def test_local_assets_mounts_config_dir_so_local_realism_presets_apply(self) -> None:
        proc = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--local-assets",
                "--robot", "trolley_cart", "--world", "basic/calibration_room.sdf", "--dry-run",
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stdout + proc.stderr)
        expected_mount = (
            f"{SIM_ROOT / 'ros2_ws' / 'src' / 'gazebo_sim_bridge' / 'config'}"
            ":/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/config:ro"
        )
        self.assertIn(expected_mount, proc.stdout)


class DeadCallerOwnedCleanupTests(unittest.TestCase):
    def test_run_gazebo_sim_sighup_and_parent_death_clean_only_owned_container(self) -> None:
        owned_cid = "aaaa111122223333aaaa111122223333aaaa111122223333aaaa111122223333"
        sibling_cid = "bbbb444455556666bbbb444455556666bbbb444455556666bbbb444455556666"

        with tempfile.TemporaryDirectory(prefix="dead_caller_sim_") as td:
            root = Path(td)
            bin_dir = root / "bin"
            bin_dir.mkdir()
            rm_log = root / "docker_rm.log"
            ready_file = root / "sim.ready"

            _write_exec(
                bin_dir / "docker",
                "#!/usr/bin/env bash\n"
                'case "${1:-}" in\n'
                '  info) exit 0 ;;\n'
                '  image)\n'
                '    if [[ "$*" == *"protocol_version"* ]]; then echo "1"; fi\n'
                '    exit 0 ;;\n'
                '  run)\n'
                f'    echo "{owned_cid}"\n'
                '    exit 0 ;;\n'
                '  inspect) echo "true"; exit 0 ;;\n'
                '  exec) exit 0 ;;\n'
                '  ps)\n'
                '    if [[ "$*" == *"gazebo_sim_run_id="* ]]; then\n'
                f'      echo "{owned_cid}"\n'
                '    else\n'
                f'      echo "{owned_cid}"\n'
                f'      echo "{sibling_cid}"\n'
                '    fi\n'
                '    exit 0 ;;\n'
                '  rm)\n'
                f'    printf "%s\\n" "$*" >> "{rm_log}"\n'
                '    exit 0 ;;\n'
                '  wait)\n'
                '    exec sleep 30\n'
                '    ;;\n'
                'esac\n'
                'exit 0\n',
            )
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                TMPDIR=td,
                GAZEBO_SIM_SKIP_IMAGE_MODEL_CHECK="1",
            )

            # Subtest A: SIGHUP cleans owned container ONLY and leaves sibling untouched.
            proc_hup = subprocess.Popen(
                [
                    "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--transport", "ros2",
                    "--robot", "generic_diff_drive", "--world", "basic/calibration_room.sdf",
                    "--timeout-s", "3", "--ready-file", str(ready_file), "--image", "dummy:local",
                ],
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                preexec_fn=lambda: signal.signal(signal.SIGHUP, signal.SIG_DFL),
            )
            try:
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline and not ready_file.is_file():
                    self.assertIsNone(proc_hup.poll(), "run_gazebo_sim exited before ready")
                    time.sleep(0.05)
                self.assertTrue(ready_file.is_file(), "ready file not written before SIGHUP")
                proc_hup.send_signal(signal.SIGHUP)
                rc = proc_hup.wait(timeout=8.0)
                self.assertEqual(rc, 129, f"expected 129 on SIGHUP, got {rc}")
            finally:
                if proc_hup.poll() is None:
                    proc_hup.kill()
                    proc_hup.wait(timeout=3.0)
                if proc_hup.stdout:
                    proc_hup.stdout.close()
                if proc_hup.stderr:
                    proc_hup.stderr.close()

            rm_text = rm_log.read_text(encoding="utf-8") if rm_log.is_file() else ""
            self.assertIn(owned_cid, rm_text)
            self.assertNotIn(sibling_cid, rm_text)

            # Subtest B: Parent SIGKILL without --parent-pid triggers automatic owned-ID teardown.
            rm_log.unlink(missing_ok=True)
            ready_b = root / "sim_b.ready"
            sim_pid_file = root / "sim_b.pid"
            parent_script = (
                "import os, pathlib, subprocess, sys, time; "
                "p = subprocess.Popen(sys.argv[2:], stdin=subprocess.DEVNULL, "
                "stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); "
                "pathlib.Path(sys.argv[1]).write_text(str(p.pid), encoding='utf-8'); "
                "time.sleep(30)"
            )
            parent_proc = subprocess.Popen(
                [
                    sys.executable, "-c", parent_script, str(sim_pid_file),
                    "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--transport", "ros2",
                    "--robot", "generic_diff_drive", "--world", "basic/calibration_room.sdf",
                    "--timeout-s", "3", "--ready-file", str(ready_b), "--image", "dummy:local",
                ],
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            sim_pid: int | None = None
            try:
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline and not (ready_b.is_file() and sim_pid_file.is_file()):
                    time.sleep(0.05)
                self.assertTrue(ready_b.is_file(), "ready_b not written")
                sim_pid = int(sim_pid_file.read_text(encoding="utf-8").strip())

                # Kill the caller with SIGKILL (simulating abrupt SSH / harness death).
                parent_proc.kill()
                parent_proc.wait(timeout=3.0)

                # Wait for run_gazebo_sim.sh to detect dead parent and clean up owned container.
                exited = False
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline:
                    try:
                        os.kill(sim_pid, 0)
                    except ProcessLookupError:
                        exited = True
                        break
                    time.sleep(0.05)
                self.assertTrue(exited, f"run_gazebo_sim.sh (pid={sim_pid}) survived dead parent!")
            finally:
                if parent_proc.poll() is None:
                    parent_proc.kill()
                    parent_proc.wait(timeout=2.0)
                if sim_pid is not None:
                    try:
                        os.kill(sim_pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass

            rm_text_b = rm_log.read_text(encoding="utf-8") if rm_log.is_file() else ""
            self.assertIn(owned_cid, rm_text_b)
            self.assertNotIn(sibling_cid, rm_text_b)

    def test_run_pool_sim_cell_parent_death_stops_child_and_heartbeat(self) -> None:
        with tempfile.TemporaryDirectory(prefix="dead_caller_cell_") as td:
            root = Path(td)
            rtf_path = root / "cell.rtf"
            child_pid_file = root / "child.pid"
            env = dict(os.environ, BUILDPOOL_SIM_RTF_FILE=str(rtf_path), BUILDPOOL_SIM_SLOT="0")
            parent_script = (
                "import subprocess, sys, time; "
                "subprocess.Popen(sys.argv[1:], stdin=subprocess.DEVNULL, "
                "stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); "
                "time.sleep(30)"
            )
            child_cmd = f'echo "$$" > "{child_pid_file}"; exec sleep 30'
            parent_proc = subprocess.Popen(
                [
                    sys.executable, "-c", parent_script,
                    "bash", str(CELL_WRAPPER_SH), "--", "bash", "-c", child_cmd,
                ],
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            child_pid: int | None = None
            try:
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline and not (child_pid_file.is_file() and rtf_path.is_file()):
                    time.sleep(0.05)
                self.assertTrue(child_pid_file.is_file(), "child did not start inside run_pool_sim_cell.sh")
                child_pid = int(child_pid_file.read_text(encoding="utf-8").strip())

                parent_proc.kill()
                parent_proc.wait(timeout=3.0)

                dead = False
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline:
                    try:
                        os.kill(child_pid, 0)
                    except ProcessLookupError:
                        dead = True
                        break
                    time.sleep(0.05)
                self.assertTrue(dead, f"wrapped child pid={child_pid} survived parent death!")
                hb_gone = False
                hb_deadline = time.monotonic() + 5.0
                last_pgrep = ""
                while time.monotonic() < hb_deadline:
                    pgrep = subprocess.run(["pgrep", "-f", str(rtf_path)], capture_output=True, text=True, check=False)
                    if pgrep.returncode != 0:
                        hb_gone = True
                        break
                    last_pgrep = pgrep.stdout
                    time.sleep(0.05)
                self.assertTrue(hb_gone, f"leaked heartbeat process: {last_pgrep}")
            finally:
                if parent_proc.poll() is None:
                    parent_proc.kill()
                    parent_proc.wait(timeout=2.0)
                if child_pid is not None:
                    try:
                        os.kill(child_pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass


if __name__ == "__main__":
    unittest.main()
