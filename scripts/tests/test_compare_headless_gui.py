#!/usr/bin/env python3
"""Unit tests for compare_headless_gui.py fail-closed teardown, --run-id handoff, and cwd isolation."""

import os
import signal
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CHECKS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "checks"))
RUNTIME_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "runtime"))
for _p in (CHECKS_DIR, RUNTIME_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import compare_headless_gui  # noqa: E402
import process_guard  # noqa: E402
from zmtp_parity_check import DEFAULT_MIN_RTF  # noqa: E402


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def _write_executable(path: str, content: str) -> None:
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(content)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class CompareHeadlessGuiTeardownTests(unittest.TestCase):
    def test_reclaim_fails_closed_when_docker_ps_fails(self) -> None:
        with tempfile.TemporaryDirectory(prefix="cmp_docker_fail_", dir=_temp_parent()) as scratch:
            bin_dir = os.path.join(scratch, "bin")
            os.makedirs(bin_dir)
            _write_executable(
                os.path.join(bin_dir, "docker"),
                "#!/usr/bin/env bash\necho 'Cannot connect to the Docker daemon' >&2\nexit 1\n",
            )
            meta_path = os.path.join(scratch, "run.meta")
            with open(meta_path, "w", encoding="utf-8") as fh:
                fh.write("run_id=cmp_test_123456\ncontainer_id=abcdef0123456789\n")

            orig_path = os.environ.get("PATH", "")
            with mock.patch.dict(os.environ, {"PATH": f"{bin_dir}:{orig_path}"}):
                leftovers = compare_headless_gui.reclaim_run_artifacts(meta_path)
            self.assertGreater(leftovers, 0, "failed docker ps must never report 0 leftovers")

    def test_reclaim_uses_preassigned_run_id_without_run_meta(self) -> None:
        with tempfile.TemporaryDirectory(prefix="cmp_pre_runid_", dir=_temp_parent()) as scratch:
            bin_dir = os.path.join(scratch, "bin")
            os.makedirs(bin_dir)
            log_file = os.path.join(scratch, "docker_calls.log")
            state_file = os.path.join(scratch, "removed.flag")
            fake_cid = "0123456789abcdef0123456789abcdef"
            _write_executable(
                os.path.join(bin_dir, "docker"),
                "#!/usr/bin/env bash\n"
                f'echo "$*" >> "{log_file}"\n'
                'if [ "${1:-}" = "ps" ]; then\n'
                f'  if [ ! -f "{state_file}" ]; then echo "{fake_cid}"; fi\n'
                "  exit 0\n"
                "fi\n"
                'if [ "${1:-}" = "rm" ]; then\n'
                f'  touch "{state_file}"\n'
                "  exit 0\n"
                "fi\n"
                "exit 0\n",
            )
            missing_meta = os.path.join(scratch, "never_written.meta")
            orig_path = os.environ.get("PATH", "")
            with mock.patch.dict(os.environ, {"PATH": f"{bin_dir}:{orig_path}"}):
                leftovers = compare_headless_gui.reclaim_run_artifacts(
                    missing_meta, fallback_run_id="cmp_preassigned_42", settle_on_abort=False
                )
            self.assertEqual(leftovers, 0)
            with open(log_file, encoding="utf-8") as fh:
                calls = fh.read()
            self.assertIn("label=gazebo_sim_run_id=cmp_preassigned_42", calls)
            self.assertIn(f"rm -f {fake_cid}", calls)

    def test_reclaim_stops_surviving_relay_and_removes_ephemeral_dirs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="cmp_relay_", dir=_temp_parent()) as scratch:
            uds_dir = os.path.join(scratch, "gazebo_sim_uds.abc123")
            os.makedirs(uds_dir)
            fake_relay = os.path.join(scratch, "tcp_uds_relay.py")
            _write_executable(
                fake_relay,
                f"#!{sys.executable}\nimport time\ntime.sleep(30)\n",
            )
            relay_proc = subprocess.Popen([sys.executable, "-B", fake_relay, "--ready-file", f"{uds_dir}/r"])
            try:
                meta_path = os.path.join(scratch, "run.meta")
                with open(meta_path, "w", encoding="utf-8") as fh:
                    fh.write(f"uds_dir={uds_dir}\nhost_relay_pid={relay_proc.pid}\n")
                leftovers = compare_headless_gui.reclaim_run_artifacts(meta_path)
                relay_proc.wait(timeout=3.0)
                self.assertEqual(leftovers, 0)
                self.assertFalse(os.path.exists(uds_dir))
            finally:
                if relay_proc.poll() is None:
                    ended = process_guard.stop_process(relay_proc, name="fake_relay", expect_status=-signal.SIGTERM)
                    self.assertIsNone(ended.failure)

    def test_run_mode_isolates_child_cwd_so_hang_dump_never_pollutes_caller_cwd(self) -> None:
        with tempfile.TemporaryDirectory(prefix="cmp_cwd_", dir=_temp_parent()) as scratch:
            caller_dir = os.path.join(scratch, "caller_cwd")
            os.makedirs(caller_dir)
            bin_dir = os.path.join(scratch, "bin")
            os.makedirs(bin_dir)
            _write_executable(
                os.path.join(bin_dir, "docker"),
                "#!/usr/bin/env bash\nexit 0\n",
            )
            cwd_record = os.path.join(scratch, "child_cwd.txt")
            stub_launcher = os.path.join(scratch, "run_gazebo_sim.sh")
            # Ignore SIGTERM so process_guard.stop_process times out and writes hang_<pid>.txt in child's cwd.
            _write_executable(
                stub_launcher,
                "#!/usr/bin/env bash\n"
                "trap '' TERM\n"
                f'pwd > "{cwd_record}"\n'
                "sleep 30 &\n"
                "wait\n",
            )
            orig_cwd = os.getcwd()
            orig_path = os.environ.get("PATH", "")
            try:
                os.chdir(caller_dir)
                with (
                    mock.patch.dict(os.environ, {"PATH": f"{bin_dir}:{orig_path}"}),
                    mock.patch.object(process_guard, "STOP_WAIT_S", 0.3),
                    mock.patch.object(process_guard, "STACK_DUMP_TIMEOUT_S", 1.0),
                ):
                    rc, metrics, _ = compare_headless_gui._run_mode(
                        stub_launcher,
                        "--headless",
                        "cpu",
                        "calibration_room.sdf",
                        "gazebo_sim:local",
                        DEFAULT_MIN_RTF,
                        5.0,
                        run_timeout_s=0.4,
                    )
            finally:
                os.chdir(orig_cwd)

            self.assertEqual(rc, 2)
            self.assertIsNone(metrics)
            with open(cwd_record, encoding="utf-8") as fh:
                recorded_cwd = fh.read().strip()
            self.assertNotEqual(os.path.realpath(recorded_cwd), os.path.realpath(caller_dir))
            self.assertIn("gazebo_compare_", os.path.basename(recorded_cwd))
            # Ephemeral work_dir (with any hang_<pid>.txt) must have been removed; caller_dir stays empty.
            self.assertFalse(os.path.exists(recorded_cwd))
            self.assertEqual(os.listdir(caller_dir), [])

    def test_launcher_run_id_validation(self) -> None:
        launcher = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "run_gazebo_sim.sh"))
        bad = subprocess.run(
            [launcher, "--dry-run", "--run-id", "bad id/with spaces"],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
        self.assertEqual(bad.returncode, 2)
        self.assertIn("invalid --run-id", bad.stderr)

        good = subprocess.run(
            [launcher, "--dry-run", "--run-id", "cmp_valid_123456"],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
        self.assertEqual(good.returncode, 0, good.stderr)
        self.assertIn("gazebo_sim_run_id=cmp_valid_123456", good.stdout)

    def test_verify_gpu_host_teardown_helpers_fail_closed_and_detect_live_relay(self) -> None:
        verify_sh = os.path.join(CHECKS_DIR, "verify_gpu_host.sh")
        pid_guard_sh = os.path.join(RUNTIME_DIR, "pid_guard.sh")
        with tempfile.TemporaryDirectory(prefix="vgh_helper_", dir=_temp_parent()) as scratch:
            uds_dir = os.path.join(scratch, "gazebo_sim_uds.xyz789")
            os.makedirs(uds_dir)
            fake_relay = os.path.join(scratch, "tcp_uds_relay.py")
            _write_executable(fake_relay, f"#!{sys.executable}\nimport time\ntime.sleep(30)\n")
            bin_dir = os.path.join(scratch, "bin")
            os.makedirs(bin_dir)
            _write_executable(
                os.path.join(bin_dir, "docker"),
                "#!/usr/bin/env bash\necho 'daemon unreachable' >&2\nexit 1\n",
            )
            relay_proc = subprocess.Popen([sys.executable, "-B", fake_relay, "--ready-file", f"{uds_dir}/r"])
            try:
                # Extract list_own_container_ids and count_leftover_relays from verify_gpu_host.sh and exercise both.
                snippet = (
                    f'source "{pid_guard_sh}"\n'
                    f'eval "$(sed -n "/^list_own_container_ids()/,/^}}/p" "{verify_sh}")"\n'
                    f'eval "$(sed -n "/^count_leftover_relays()/,/^}}/p" "{verify_sh}")"\n'
                    f'CONT_ID="abcdef0123456789"\n'
                    f'RUN_ID="gpuverify_test_1"\n'
                    f'RUN_UDS_DIR="{uds_dir}"\n'
                    f'RUN_HOST_RELAY_PID="{relay_proc.pid}"\n'
                    f'RUN_X11_RELAY_PID=""\n'
                    f'if list_own_container_ids; then echo "DOCKER_OK"; else echo "DOCKER_FAIL_CLOSED"; fi\n'
                    f'echo "RELAY_COUNT=$(count_leftover_relays)"\n'
                )
                env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")
                proc = subprocess.run(
                    ["bash", "-euo", "pipefail", "-c", snippet],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertNotIn("command not found", proc.stderr)
                self.assertIn("DOCKER_FAIL_CLOSED", proc.stdout)
                self.assertIn("RELAY_COUNT=1", proc.stdout)
            finally:
                ended = process_guard.stop_process(relay_proc, name="fake_relay", expect_status=-signal.SIGTERM)
                self.assertIsNone(ended.failure)

    def test_leftovers_force_fail_in_void_cannot_run_timeout_and_finally_paths(self) -> None:
        with tempfile.TemporaryDirectory(prefix="cmp_leftovers_", dir=_temp_parent()) as scratch:
            # 1. VOID (3) and CANNOT RUN (2) modes with leftovers must return FAIL (1), not 3 or 2.
            for mode_rc in (3, 2, 0):
                stub = os.path.join(scratch, f"stub_rc_{mode_rc}.sh")
                _write_executable(stub, f"#!/usr/bin/env bash\nexit {mode_rc}\n")
                with mock.patch.object(compare_headless_gui, "reclaim_run_artifacts", return_value=1):
                    got_rc, _, _ = compare_headless_gui._run_mode(
                        stub, "--headless", "cpu", "calibration_room.sdf", "img", DEFAULT_MIN_RTF, 5.0
                    )
                    self.assertEqual(got_rc, 1, f"_run_mode rc={mode_rc} with leftovers must become FAIL (1)")
                    main_rc = compare_headless_gui.main(["--launcher", stub])
                    self.assertEqual(main_rc, 1, f"main() rc={mode_rc} with leftovers must become FAIL (1)")

            # 2. Clean VOID (3) and CANNOT RUN (2) with 0 leftovers preserve their exit codes.
            for mode_rc in (3, 2):
                stub = os.path.join(scratch, f"stub_clean_{mode_rc}.sh")
                _write_executable(stub, f"#!/usr/bin/env bash\nexit {mode_rc}\n")
                with mock.patch.object(compare_headless_gui, "reclaim_run_artifacts", return_value=0):
                    self.assertEqual(compare_headless_gui.main(["--launcher", stub]), mode_rc)

            # 2b. TimeoutExpired with leftovers must return FAIL (1), not CANNOT RUN (2).
            stub_timeout = os.path.join(scratch, "stub_timeout.sh")
            _write_executable(stub_timeout, "#!/usr/bin/env bash\nexit 0\n")

            class _TimeoutProc:
                pid = 999998
                stdout = None
                stderr = None
                returncode = 0

                def __init__(self) -> None:
                    self._calls = 0

                def poll(self) -> int:
                    return 0

                def communicate(self, timeout: float | None = None) -> tuple[str, str]:
                    self._calls += 1
                    if self._calls == 1:
                        raise subprocess.TimeoutExpired(cmd=[stub_timeout], timeout=timeout or 1.0)
                    return "", ""

            with (
                mock.patch.object(compare_headless_gui.subprocess, "Popen", side_effect=lambda *a, **kw: _TimeoutProc()),
                mock.patch.object(compare_headless_gui, "reclaim_run_artifacts", return_value=1),
            ):
                got_rc, _, _ = compare_headless_gui._run_mode(
                    stub_timeout, "--headless", "cpu", "calibration_room.sdf", "img", DEFAULT_MIN_RTF, 5.0
                )
                self.assertEqual(got_rc, 1, "timeout with leftovers must return FAIL (1)")
                self.assertEqual(compare_headless_gui.main(["--launcher", stub_timeout]), 1)

            # 3. Interrupt / exception in finally path: leftovers force LeftoverArtifactsError -> main() FAIL (1);
            #    clean reclaim on KeyboardInterrupt still returns 130.
            stub_ok = os.path.join(scratch, "stub_ok.sh")
            _write_executable(stub_ok, "#!/usr/bin/env bash\nexit 0\n")

            class _InterruptingProc:
                pid = 999999
                stdout = None
                stderr = None
                returncode = 0

                def poll(self) -> int:
                    return 0

                def communicate(self, timeout: float | None = None) -> tuple[str, str]:
                    raise KeyboardInterrupt()

            with (
                mock.patch.object(compare_headless_gui.subprocess, "Popen", return_value=_InterruptingProc()),
                mock.patch.object(compare_headless_gui, "reclaim_run_artifacts", return_value=1),
            ):
                with self.assertRaises(compare_headless_gui.LeftoverArtifactsError):
                    compare_headless_gui._run_mode(
                        stub_ok, "--headless", "cpu", "calibration_room.sdf", "img", DEFAULT_MIN_RTF, 5.0
                    )
                self.assertEqual(compare_headless_gui.main(["--launcher", stub_ok]), 1)

            with (
                mock.patch.object(compare_headless_gui.subprocess, "Popen", return_value=_InterruptingProc()),
                mock.patch.object(compare_headless_gui, "reclaim_run_artifacts", return_value=0),
            ):
                self.assertEqual(compare_headless_gui.main(["--launcher", stub_ok]), 130)

    def test_process_guard_and_checked_mktemp_standalone_contracts(self) -> None:
        with tempfile.TemporaryDirectory(prefix="proc_guard_", dir=_temp_parent()) as scratch:
            # 1. stop_process returns failure on unexpected exit status and None on declared status.
            proc_ok = subprocess.Popen([sys.executable, "-B", "-c", "import time; time.sleep(30)"])
            ended_ok = process_guard.stop_process(proc_ok, name="sleep_ok", expect_status=-signal.SIGTERM)
            self.assertIsNone(ended_ok.failure)
            self.assertFalse(ended_ok.timed_out)

            proc_bad = subprocess.Popen([sys.executable, "-B", "-c", "import sys; sys.exit(7)"])
            proc_bad.wait(timeout=5.0)
            ended_bad = process_guard.stop_process(proc_bad, name="exit7", expect_status=0)
            self.assertIsNotNone(ended_bad.failure)
            self.assertIn("status 7", ended_bad.failure)

            # 2. stop_stray refuses mismatched cmdline (child stays alive) and ends matching cmdline.
            marker = f"stray_marker_{os.getpid()}"
            stray_proc = subprocess.Popen([sys.executable, "-B", "-c", "import time; time.sleep(30)", marker])
            try:
                self.assertIsNone(process_guard.stop_stray(stray_proc.pid, ["wrong_cmd"], name="mismatch", wait_s=0.5))
                self.assertIsNone(stray_proc.poll(), "stop_stray must not signal mismatched cmdline")
                self.assertIsNone(process_guard.stop_stray(stray_proc.pid, [marker], name="match", wait_s=2.0))
                stray_proc.wait(timeout=3.0)
            finally:
                if stray_proc.poll() is None:
                    ended = process_guard.stop_process(stray_proc, name="cleanup", expect_status=-signal.SIGTERM)
                    self.assertIsNone(ended.failure)

            # 3. checked_mktemp.sh allocates under TMPDIR and fails closed on empty/failed mktemp.
            helper = os.path.join(RUNTIME_DIR, "checked_mktemp.sh")
            ok_proc = subprocess.run(
                ["bash", "-euo", "pipefail", "-c",
                 f'source "{helper}"; checked_mktemp -d -p "{scratch}" cmk.XXXXXX; test -d "$CHECKED_MKTEMP_PATH"; echo "$CHECKED_MKTEMP_PATH"'],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(ok_proc.returncode, 0, ok_proc.stderr)
            self.assertTrue(os.path.isdir(ok_proc.stdout.strip()))

            fail_proc = subprocess.run(
                ["bash", "-euo", "pipefail", "-c",
                 f'mktemp() {{ printf ""; }}; source "{helper}"; checked_mktemp -d'],
                capture_output=True, text=True, check=False,
            )
            self.assertNotEqual(fail_proc.returncode, 0)
            self.assertIn("empty path", fail_proc.stderr)


if __name__ == "__main__":
    unittest.main()
