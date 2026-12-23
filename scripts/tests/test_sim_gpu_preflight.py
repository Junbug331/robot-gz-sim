#!/usr/bin/env python3
"""Unit tests for check_gpu_processes.py and sim_gpu_preflight.sh (compute + graphics process audit)."""

import os
import signal
import stat
import subprocess
import sys
import tempfile
import unittest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RUNTIME_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "runtime"))
CHECKS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "checks"))
PREFLIGHT_SH = os.path.join(RUNTIME_DIR, "sim_gpu_preflight.sh")
CHECK_PROCS_PY = os.path.join(CHECKS_DIR, "check_gpu_processes.py")
for _p in (CHECKS_DIR, RUNTIME_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_gpu_processes  # noqa: E402
from process_guard import stop_process  # noqa: E402


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def _wrap_nvidia_smi_xml(processes_block: str) -> str:
    return (
        '<?xml version="1.0" ?>\n'
        '<!DOCTYPE nvidia_smi_log SYSTEM "nvsmi_device_v13.dtd">\n'
        "<nvidia_smi_log>\n"
        "  <attached_gpus>1</attached_gpus>\n"
        '  <gpu id="00000000:01:00.0">\n'
        "    <product_name>Test GPU</product_name>\n"
        f"    {processes_block}\n"
        "  </gpu>\n"
        "</nvidia_smi_log>\n"
    )


def _write_executable(path: str, content: str) -> None:
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(content)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class _ForeignPidHelper:
    """Provide a real live PID owned by a UID != os.getuid() on both non-root hosts and root containers."""

    def __init__(self) -> None:
        self._proc: subprocess.Popen[str] | None = None
        self.pid: int = 0

    def __enter__(self) -> int:
        self_uid = os.getuid()
        if self_uid != 0 and os.path.isdir("/proc/1") and os.stat("/proc/1").st_uid != self_uid:
            self.pid = 1
            return self.pid
        # Running as root (e.g. inside container): spawn a tiny nobody-owned sleep child.
        self._proc = subprocess.Popen(
            [sys.executable, "-B", "-c", "import time; time.sleep(30)"],
            user=65534,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        self.pid = self._proc.pid
        return self.pid

    def __exit__(self, *_exc) -> None:
        if self._proc is not None:
            ended = stop_process(self._proc, name="foreign_uid_sleep", expect_status=-signal.SIGTERM)
            if ended.failure:
                raise AssertionError(f"foreign UID helper failed teardown: {ended.failure}")


def _make_mock_bin_dir(
    scratch: str,
    xml_body: str,
    xml_rc: int = 0,
    query_gpu_out: str = "Test GPU, 580.196.07",
) -> str:
    bin_dir = os.path.join(scratch, "bin")
    os.makedirs(bin_dir, exist_ok=True)
    xml_path = os.path.join(scratch, "nvsmi.xml")
    with open(xml_path, "w", encoding="utf-8") as fh:
        fh.write(xml_body)
    mock_nvsmi = (
        "#!/usr/bin/env bash\n"
        'if [ "${1:-}" = "-q" ] && [ "${2:-}" = "-x" ]; then\n'
        f'  cat "{xml_path}"\n'
        f"  exit {xml_rc}\n"
        "fi\n"
        f'echo "{query_gpu_out}"\n'
        "exit 0\n"
    )
    mock_docker = (
        "#!/usr/bin/env bash\n"
        'if [ "${1:-}" = "info" ]; then\n'
        '  echo "nvidia runc "\n'
        "  exit 0\n"
        "fi\n"
        "exit 0\n"
    )
    _write_executable(os.path.join(bin_dir, "nvidia-smi"), mock_nvsmi)
    _write_executable(os.path.join(bin_dir, "docker"), mock_docker)
    return bin_dir


class SimGpuPreflightTests(unittest.TestCase):
    def test_empty_gpu_passes_without_failure_or_foreign_report(self) -> None:
        self_uid = os.getuid()
        for empty_block in ("<processes/>", "<processes>\n\t\t</processes>"):
            xml_text = _wrap_nvidia_smi_xml(empty_block)
            rc, msg = check_gpu_processes.audit_nvidia_smi_xml(xml_text, self_uid)
            self.assertEqual(rc, 0, f"empty processes must PASS, got rc={rc} msg={msg}")
            self.assertIn("self_processes=0", msg)

        with tempfile.TemporaryDirectory(prefix="gpu_empty_", dir=_temp_parent()) as scratch:
            bin_dir = _make_mock_bin_dir(scratch, _wrap_nvidia_smi_xml("<processes>\n\t\t</processes>"))
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")

            proc_check = subprocess.run(
                [sys.executable, "-B", CHECK_PROCS_PY],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_check.returncode, 0, proc_check.stderr)

            # End-to-end sim_gpu_preflight.sh: must NOT fail Check 1b or report foreign/query failure.
            egl_exists = os.path.isfile("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
            proc_auto = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "auto"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_auto.returncode, 0, proc_auto.stderr)
            self.assertNotIn("foreign", (proc_auto.stdout + proc_auto.stderr).lower())
            self.assertNotIn("gpu_process_query_failed", proc_auto.stdout)
            self.assertNotIn("gpu_busy_or_unreadable_process", proc_auto.stdout)
            if egl_exists:
                self.assertIn("mode=nvidia", proc_auto.stdout)
            else:
                self.assertIn("reason=missing_egl_vendor_json", proc_auto.stdout)

    def test_refuses_foreign_graphics_only_process(self) -> None:
        with _ForeignPidHelper() as foreign_pid:
            xml_text = _wrap_nvidia_smi_xml(
                "<processes>"
                "<process_info>"
                f"<pid>{foreign_pid}</pid>"
                "<type>G</type>"
                "<process_name>/usr/bin/Xorg</process_name>"
                "<used_memory>240 MiB</used_memory>"
                "</process_info>"
                "</processes>"
            )
            rc, msg = check_gpu_processes.audit_nvidia_smi_xml(xml_text, os.getuid())
            self.assertEqual(rc, 1, f"foreign graphics-only process must be REFUSED, got rc={rc} msg={msg}")
            self.assertIn("type=G", msg)
            self.assertIn(f"pid={foreign_pid}", msg)

            with tempfile.TemporaryDirectory(prefix="gpu_foreign_g_", dir=_temp_parent()) as scratch:
                bin_dir = _make_mock_bin_dir(scratch, xml_text)
                env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")

                proc_nv = subprocess.run(
                    [PREFLIGHT_SH, "--gpu", "nvidia"],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc_nv.returncode, 1)
                self.assertIn("REFUSED", proc_nv.stderr)
                self.assertIn("type=G", proc_nv.stderr)

                proc_auto = subprocess.run(
                    [PREFLIGHT_SH, "--gpu", "auto"],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc_auto.returncode, 0, proc_auto.stderr)
                self.assertIn("reason=gpu_busy_or_unreadable_process", proc_auto.stdout)

    def test_allows_same_uid_graphics_process_and_refuses_foreign_compute(self) -> None:
        self_xml = _wrap_nvidia_smi_xml(
            "<processes>"
            "<process_info>"
            f"<pid>{os.getpid()}</pid>"
            "<type>G</type>"
            "<process_name>/usr/bin/gnome-shell</process_name>"
            "<used_memory>180 MiB</used_memory>"
            "</process_info>"
            "</processes>"
        )
        rc, msg = check_gpu_processes.audit_nvidia_smi_xml(self_xml, os.getuid())
        self.assertEqual(rc, 0, msg)
        self.assertIn("self_processes=1", msg)

        with _ForeignPidHelper() as foreign_pid:
            compute_xml = _wrap_nvidia_smi_xml(
                "<processes>"
                "<process_info>"
                f"<pid>{foreign_pid}</pid>"
                "<type>C</type>"
                "<process_name>python3</process_name>"
                "<used_memory>4096 MiB</used_memory>"
                "</process_info>"
                "</processes>"
            )
            rc_c, msg_c = check_gpu_processes.audit_nvidia_smi_xml(compute_xml, os.getuid())
            self.assertEqual(rc_c, 1)
            self.assertIn("type=C", msg_c)

    def test_refuses_failed_query_na_pid_unreadable_proc_and_malformed_xml(self) -> None:
        self_uid = os.getuid()
        na_pid_xml = _wrap_nvidia_smi_xml(
            "<processes><process_info><pid>N/A</pid><type>G</type>"
            "<process_name>hidden</process_name><used_memory>N/A</used_memory></process_info></processes>"
        )
        rc_na, msg_na = check_gpu_processes.audit_nvidia_smi_xml(na_pid_xml, self_uid)
        self.assertEqual(rc_na, 1)
        self.assertIn("unreadable_pid", msg_na)

        unreadable_proc_xml = _wrap_nvidia_smi_xml(
            "<processes><process_info><pid>999999999</pid><type>G</type>"
            "<process_name>ghost</process_name><used_memory>10 MiB</used_memory></process_info></processes>"
        )
        rc_ghost, msg_ghost = check_gpu_processes.audit_nvidia_smi_xml(unreadable_proc_xml, self_uid)
        self.assertEqual(rc_ghost, 1)
        self.assertIn("uid=unreadable", msg_ghost)

        for bad_xml in (
            "<nvidia_smi_log><gpu><processes>N/A</processes></gpu></nvidia_smi_log>",
            "<nvidia_smi_log><gpu></gpu></nvidia_smi_log>",
            "<nvidia_smi_log><gpu><processes>",
            "",
        ):
            rc_bad, _ = check_gpu_processes.audit_nvidia_smi_xml(bad_xml, self_uid)
            self.assertEqual(rc_bad, 2, f"expected query failure rc=2 for {bad_xml!r}")

        with tempfile.TemporaryDirectory(prefix="gpu_fail_q_", dir=_temp_parent()) as scratch:
            bin_dir = _make_mock_bin_dir(scratch, "NVML error", xml_rc=1)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")
            proc_nv = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_nv.returncode, 1)
            self.assertIn("REFUSED: GPU process query", proc_nv.stderr)

            proc_auto = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "auto"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_auto.returncode, 0, proc_auto.stderr)
            self.assertIn("reason=gpu_process_query_failed", proc_auto.stdout)

    def test_uses_nvidia_runtime_and_names_refusal_causes(self) -> None:
        run_sim_sh = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "run_gazebo_sim.sh"))
        with tempfile.TemporaryDirectory(prefix="gpu_runtime_", dir=_temp_parent()) as scratch:
            bin_dir = _make_mock_bin_dir(scratch, _wrap_nvidia_smi_xml("<processes/>"))
            args_log = os.path.join(scratch, "docker_run.args")
            egl_json = os.path.join(scratch, "10_nvidia.json")
            cdi_yaml = os.path.join(scratch, "nvidia.yaml")
            nctk_toml = os.path.join(scratch, "config.toml")
            missing_sock = os.path.join(scratch, "missing-persistenced.sock")
            with open(egl_json, "w", encoding="utf-8") as fh:
                fh.write('{"file_format_version":"1.0.0"}\n')
            with open(cdi_yaml, "w", encoding="utf-8") as fh:
                fh.write(f"mounts:\n  - hostPath: {missing_sock}\n")
            with open(nctk_toml, "w", encoding="utf-8") as fh:
                fh.write('mode = "auto"\n')

            mock_docker_ok = (
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi; if [ "${1:-}" = "image" ]; then echo 1; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then\n'
                f'  printf "%s\\n" "$@" > "{args_log}"\n'
                '  echo "EGL vendor string: NVIDIA"\n'
                '  echo "OpenGL core profile renderer: NVIDIA GeForce RTX 4060/PCIe/SSE2"\n'
                "  exit 0\n"
                "fi\n"
                "exit 0\n"
            )
            _write_executable(os.path.join(bin_dir, "docker"), mock_docker_ok)
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                TMPDIR=scratch,
                SIM_GPU_EGL_VENDOR_JSON=egl_json,
                SIM_GPU_PERSISTENCED_SOCKET=missing_sock,
                SIM_GPU_CDI_FILES=cdi_yaml,
                SIM_GPU_NCTK_CONFIG=nctk_toml,
            )

            # 1) Preflight EGL probe uses --runtime=nvidia (no --gpus*), keeps hardening flags, reports toolkit mode.
            proc_egl = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia", "--image", "dummy:local", "--check-container-egl"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_egl.returncode, 0, proc_egl.stderr)
            self.assertIn("toolkit_mode=auto", proc_egl.stdout)
            with open(args_log, "r", encoding="utf-8") as fh:
                docker_args = fh.read().splitlines()
            self.assertIn("--runtime=nvidia", docker_args)
            self.assertFalse(any(a.startswith("--gpus") for a in docker_args), docker_args)
            for flag in ("--network=none", "--pull=never", "--cap-drop", "ALL", "--security-opt", "no-new-privileges:true"):
                self.assertIn(flag, docker_args)

            # 2) Preflight refusal prints one named cause line BEFORE docker's error text.
            cdi_err = (
                "docker: Error response from daemon: OCI runtime create failed: error during container init: "
                f"failed to fulfil mount request: open {missing_sock}: no such file or directory"
            )
            mock_docker_cdi_fail = (
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi; if [ "${1:-}" = "image" ]; then echo 1; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then\n'
                f'  echo "{cdi_err}" >&2\n'
                "  exit 127\n"
                "fi\n"
                "exit 0\n"
            )
            _write_executable(os.path.join(bin_dir, "docker"), mock_docker_cdi_fail)
            proc_refused = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia", "--image", "dummy:local", "--check-container-egl"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_refused.returncode, 1)
            lines = proc_refused.stderr.splitlines()
            ref_idx = [i for i, ln in enumerate(lines) if "[sim_gpu_preflight] REFUSED:" in ln]
            err_idx = [i for i, ln in enumerate(lines) if "[sim_gpu_preflight] DOCKER_ERROR:" in ln]
            self.assertEqual(len(ref_idx), 1, proc_refused.stderr)
            self.assertEqual(len(err_idx), 1, proc_refused.stderr)
            self.assertLess(ref_idx[0], err_idx[0], proc_refused.stderr)
            self.assertIn(missing_sock, lines[ref_idx[0]])
            self.assertIn(cdi_yaml, lines[ref_idx[0]])
            self.assertIn("stale CDI", lines[ref_idx[0]])
            self.assertIn("mode=auto", lines[ref_idx[0]])
            self.assertIn("failed to fulfil mount request", lines[err_idx[0]])

            # 3) run_gazebo_sim.sh container-start refusal preserves docker's exit status (127),
            #    prints named cause BEFORE docker's error, uses --runtime=nvidia, and leaves zero tmp dirs.
            call_count_file = os.path.join(scratch, "docker_calls")
            mock_docker_run_fail = (
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi; if [ "${1:-}" = "image" ]; then echo 1; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then\n'
                f'  n=0; [ -f "{call_count_file}" ] && n="$(cat "{call_count_file}")"\n'
                f'  n=$((n + 1)); echo "$n" > "{call_count_file}"\n'
                '  if [ "$n" -eq 1 ]; then\n'
                '    echo "EGL vendor string: NVIDIA"\n'
                '    echo "OpenGL core profile renderer: NVIDIA GeForce RTX 4060/PCIe/SSE2"\n'
                "    exit 0\n"
                "  fi\n"
                f'  printf "%s\\n" "$@" > "{args_log}"\n'
                f'  echo "{cdi_err}" >&2\n'
                "  exit 127\n"
                "fi\n"
                "exit 0\n"
            )
            _write_executable(os.path.join(bin_dir, "docker"), mock_docker_run_fail)
            proc_sim_refused = subprocess.run(
                [run_sim_sh, "--headless", "--gpu", "nvidia", "--image", "dummy:local", "--allow-image-mismatch"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_sim_refused.returncode, 127, proc_sim_refused.stderr)
            with open(args_log, "r", encoding="utf-8") as fh:
                sim_docker_args = fh.read().splitlines()
            self.assertIn("--runtime=nvidia", sim_docker_args)
            self.assertFalse(any(a.startswith("--gpus") for a in sim_docker_args), sim_docker_args)
            sim_lines = proc_sim_refused.stderr.splitlines()
            s_ref = [i for i, ln in enumerate(sim_lines) if "[run_gazebo_sim] REFUSED:" in ln]
            s_fat = [i for i, ln in enumerate(sim_lines) if "[run_gazebo_sim] FATAL:" in ln]
            self.assertEqual(len(s_ref), 1, proc_sim_refused.stderr)
            self.assertEqual(len(s_fat), 1, proc_sim_refused.stderr)
            self.assertLess(s_ref[0], s_fat[0], proc_sim_refused.stderr)
            self.assertIn(missing_sock, sim_lines[s_ref[0]])
            self.assertIn(cdi_yaml, sim_lines[s_ref[0]])
            self.assertIn("stale CDI", sim_lines[s_ref[0]])
            self.assertIn("failed to fulfil mount request", sim_lines[s_fat[0]])
            self.assertEqual([e for e in os.listdir(scratch) if e.startswith("gazebo_sim_")], [])

            # 4) --diagnose-error combined with --gpu or --check-container-egl refuses with exit 2.
            proc_combo = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia", "--diagnose-error", "boom"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_combo.returncode, 2)
            self.assertIn("REFUSED:", proc_combo.stderr)

            # 5) Unextractable mount error does NOT misblame persistenced/CDI even when host socket is absent.
            proc_unparsed = subprocess.run(
                [PREFLIGHT_SH, "--diagnose-error",
                 "OCI runtime create failed: mount src=/foo, flags=0: no such file or directory"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_unparsed.returncode, 0)
            self.assertNotIn("persistenced", proc_unparsed.stdout.lower())
            self.assertNotIn("stale CDI", proc_unparsed.stdout)

            # 6) Missing libnvidia-ml.so.1 is reported as missing library, not NVML mismatch / reboot.
            proc_libml = subprocess.run(
                [PREFLIGHT_SH, "--diagnose-error",
                 "nvidia-container-runtime-hook: libnvidia-ml.so.1: cannot open shared object file: No such file or directory"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_libml.returncode, 0)
            self.assertIn("libnvidia-ml.so.1", proc_libml.stdout)
            self.assertNotIn("mismatch", proc_libml.stdout.lower())
            self.assertNotIn("reboot", proc_libml.stdout.lower())

            # 7) Outer-only match (no inner detail match) must still exit 0 with fallback detail under pipefail.
            proc_fallback = subprocess.run(
                [PREFLIGHT_SH, "--diagnose-error", "error: cannot open shared object"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_fallback.returncode, 0, proc_fallback.stderr)
            self.assertIn("EGL init failed", proc_fallback.stdout)

    def test_auto_falls_back_on_container_egl_failure_and_refuses_camera_world_on_cpu(self) -> None:
        run_sim_sh = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "run_gazebo_sim.sh"))
        with tempfile.TemporaryDirectory(prefix="gpu_auto_egl_", dir=_temp_parent()) as scratch:
            bin_dir = _make_mock_bin_dir(scratch, _wrap_nvidia_smi_xml("<processes/>"))
            egl_json = os.path.join(scratch, "10_nvidia.json")
            with open(egl_json, "w", encoding="utf-8") as fh:
                fh.write('{"file_format_version":"1.0.0"}\n')
            mock_docker_egl_fail = (
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi; if [ "${1:-}" = "image" ]; then echo 1; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then echo "EGL probe failed" >&2; exit 125; fi\n'
                "exit 0\n"
            )
            _write_executable(os.path.join(bin_dir, "docker"), mock_docker_egl_fail)
            env = dict(
                os.environ,
                PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                TMPDIR=scratch,
                SIM_GPU_EGL_VENDOR_JSON=egl_json,
            )

            # C5: auto + failed container EGL -> CPU fallback (rc=0, GPU_REASON set); nvidia -> rc=1.
            proc_auto = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "auto", "--image", "dummy:local", "--check-container-egl", "--print-env"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_auto.returncode, 0, proc_auto.stderr)
            self.assertIn("RESOLVED_GPU=cpu", proc_auto.stdout)
            self.assertIn("GPU_REASON=container_egl_failed", proc_auto.stdout)

            proc_nv = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia", "--image", "dummy:local", "--check-container-egl"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_nv.returncode, 1)
            self.assertIn("REFUSED:", proc_nv.stderr)

            # Non-NVIDIA renderer under auto also falls back to CPU (rc=0), while nvidia refuses (rc=1).
            mock_docker_mesa = (
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then echo "nvidia runc "; exit 0; fi; if [ "${1:-}" = "image" ]; then echo 1; exit 0; fi\n'
                'if [ "${1:-}" = "run" ]; then echo "OpenGL core profile renderer: llvmpipe"; exit 0; fi\n'
                "exit 0\n"
            )
            _write_executable(os.path.join(bin_dir, "docker"), mock_docker_mesa)
            proc_auto_mesa = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "auto", "--image", "dummy:local", "--check-container-egl", "--print-env"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_auto_mesa.returncode, 0, proc_auto_mesa.stderr)
            self.assertIn("RESOLVED_GPU=cpu", proc_auto_mesa.stdout)
            self.assertIn("GPU_REASON=container_egl_non_nvidia", proc_auto_mesa.stdout)

            proc_nv_mesa = subprocess.run(
                [PREFLIGHT_SH, "--gpu", "nvidia", "--image", "dummy:local", "--check-container-egl"],
                env=env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_nv_mesa.returncode, 1)
            self.assertIn("REFUSED:", proc_nv_mesa.stderr)

            # Default --gpu auto in run_gazebo_sim.sh: foreign GPU falls back with 1-line log on non-camera world,
            # and refuses startup on a camera-sensor world (C2); explicit --gpu cpu prints VOID warning.
            with _ForeignPidHelper() as foreign_pid:
                busy_xml = _wrap_nvidia_smi_xml(
                    f"<processes><process_info><pid>{foreign_pid}</pid><type>C</type>"
                    "<process_name>train</process_name><used_memory>2048 MiB</used_memory>"
                    "</process_info></processes>"
                )
                busy_bin = _make_mock_bin_dir(scratch, busy_xml)
                busy_env = dict(env, PATH=f"{busy_bin}:{os.environ.get('PATH', '')}")

                proc_default = subprocess.run(
                    [run_sim_sh, "--headless", "--dry-run", "--image", "dummy:local"],
                    env=busy_env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc_default.returncode, 0, proc_default.stderr)
                self.assertIn("LIBGL_ALWAYS_SOFTWARE=1", proc_default.stdout)
                fallback_lines = [
                    ln for ln in proc_default.stderr.splitlines()
                    if "[run_gazebo_sim] GPU auto fallback -> CPU (llvmpipe):" in ln
                ]
                self.assertEqual(len(fallback_lines), 1, proc_default.stderr)
                self.assertIn("gpu_busy_or_unreadable_process", fallback_lines[0])
                self.assertIn(f"pid={foreign_pid}", fallback_lines[0])
                self.assertIn("uid=", fallback_lines[0])
                self.assertIn("name=train", fallback_lines[0])

                cam_world = os.path.join(scratch, "cam_world.sdf")
                with open(cam_world, "w", encoding="utf-8") as fh:
                    fh.write(
                        '<?xml version="1.0"?>\n'
                        '<sdf version="1.9"><world name="cam_test">'
                        '<model name="rig"><link name="base">'
                        '<sensor name="cam1" type="camera"><camera/></sensor>'
                        "</link></model></world></sdf>\n"
                    )

                proc_cam_auto = subprocess.run(
                    [run_sim_sh, "--headless", "--dry-run", "--world", cam_world, "--image", "dummy:local"],
                    env=busy_env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc_cam_auto.returncode, 1)
                self.assertIn("REFUSED:", proc_cam_auto.stderr)
                self.assertIn("cam1(camera)", proc_cam_auto.stderr)
                self.assertIn("VOID", proc_cam_auto.stderr)

                proc_cam_cpu = subprocess.run(
                    [run_sim_sh, "--headless", "--dry-run", "--gpu", "cpu", "--world", cam_world, "--image", "dummy:local"],
                    env=busy_env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertEqual(proc_cam_cpu.returncode, 0, proc_cam_cpu.stderr)
                self.assertIn("[run_gazebo_sim] VOID:", proc_cam_cpu.stderr)
                self.assertIn("cam1(camera)", proc_cam_cpu.stderr)

            # Default --gpu auto on a clean mock GPU selects --runtime=nvidia in --dry-run.
            clean_bin = _make_mock_bin_dir(scratch, _wrap_nvidia_smi_xml("<processes/>"))
            clean_env = dict(env, PATH=f"{clean_bin}:{os.environ.get('PATH', '')}")
            proc_clean = subprocess.run(
                [run_sim_sh, "--headless", "--dry-run", "--image", "dummy:local"],
                env=clean_env,
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_clean.returncode, 0, proc_clean.stderr)
            self.assertIn("--runtime=nvidia", proc_clean.stdout)
            self.assertNotIn("GPU auto fallback", proc_clean.stderr)

            # F2: camera-sensor guard fails closed by name on parse error, xacro:include, and unexpanded xacro,
            # and detects all GPU-rendering sensor types (including gpu_lidar/thermal/segmentation/boundingbox).
            check_cam_py = os.path.join(CHECKS_DIR, "check_camera_sensors.py")

            bad_xml_world = os.path.join(scratch, "bad_parse.sdf")
            with open(bad_xml_world, "w", encoding="utf-8") as fh:
                fh.write("<sdf version='1.9'><world name='broken'><model></sdf>\n")
            proc_parse = subprocess.run(
                [sys.executable, "-B", check_cam_py, "--world", bad_xml_world],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_parse.returncode, 2)
            self.assertIn("REFUSED:", proc_parse.stderr)
            self.assertIn("XML parse error", proc_parse.stderr)
            self.assertIn("bad_parse.sdf", proc_parse.stderr)

            xacro_inc_world = os.path.join(scratch, "xacro_inc.sdf")
            with open(xacro_inc_world, "w", encoding="utf-8") as fh:
                fh.write(
                    '<?xml version="1.0"?>\n'
                    '<sdf version="1.9" xmlns:xacro="http://www.ros.org/wiki/xacro">'
                    '<world name="w"><xacro:include filename="extra_cams.xacro"/></world></sdf>\n'
                )
            proc_xinc = subprocess.run(
                [sys.executable, "-B", check_cam_py, "--world", xacro_inc_world],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_xinc.returncode, 2)
            self.assertIn("REFUSED:", proc_xinc.stderr)
            self.assertIn("xacro include", proc_xinc.stderr)
            self.assertIn("extra_cams.xacro", proc_xinc.stderr)

            xacro_unexp_world = os.path.join(scratch, "xacro_unexp.sdf")
            with open(xacro_unexp_world, "w", encoding="utf-8") as fh:
                fh.write(
                    '<?xml version="1.0"?>\n'
                    '<sdf version="1.9" xmlns:xacro="http://www.ros.org/wiki/xacro">'
                    '<world name="w"><xacro:if value="$(arg enable_cameras)">'
                    '<model name="r"><link name="l"><sensor name="c" type="camera"/></link></model>'
                    "</xacro:if></world></sdf>\n"
                )
            proc_xunexp = subprocess.run(
                [sys.executable, "-B", check_cam_py, "--world", xacro_unexp_world],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_xunexp.returncode, 2)
            self.assertIn("REFUSED:", proc_xunexp.stderr)
            self.assertIn("unexpanded xacro", proc_xunexp.stderr)
            self.assertIn("xacro:if", proc_xunexp.stderr)

            # End-to-end through run_gazebo_sim.sh: unexpanded xacro world is refused fail-closed.
            proc_sim_xunexp = subprocess.run(
                [run_sim_sh, "--headless", "--dry-run", "--world", xacro_unexp_world, "--image", "dummy:local"],
                env=clean_env, capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_sim_xunexp.returncode, 1)
            self.assertIn("unexpanded xacro", proc_sim_xunexp.stderr)

            # Raw .xacro file passed via --urdf is also refused by name.
            raw_xacro = os.path.join(scratch, "robot.urdf.xacro")
            with open(raw_xacro, "w", encoding="utf-8") as fh:
                fh.write('<robot name="r"/>\n')
            proc_raw_xacro = subprocess.run(
                [sys.executable, "-B", check_cam_py, "--world",
                 os.path.join(SCRIPT_DIR, "..", "..", "worlds", "basic", "calibration_room.sdf"), "--urdf", raw_xacro],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_raw_xacro.returncode, 2)
            self.assertIn("unexpanded xacro file", proc_raw_xacro.stderr)

            # Extra GPU-rendering sensor types are detected.
            gpu_sens_world = os.path.join(scratch, "gpu_sens.sdf")
            with open(gpu_sens_world, "w", encoding="utf-8") as fh:
                fh.write(
                    '<?xml version="1.0"?>\n'
                    '<sdf version="1.9"><world name="w"><model name="m"><link name="l">'
                    '<sensor name="gl" type="gpu_lidar"/>'
                    '<sensor name="th" type="thermal_camera"/>'
                    '<sensor name="sg" type="segmentation_camera"/>'
                    '<sensor name="bb" type="boundingbox_camera"/>'
                    "</link></model></world></sdf>\n"
                )
            proc_gs = subprocess.run(
                [sys.executable, "-B", check_cam_py, "--world", gpu_sens_world],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            self.assertEqual(proc_gs.returncode, 0, proc_gs.stderr)
            for token in ("gl(gpu_lidar)", "th(thermal_camera)", "sg(segmentation_camera)", "bb(boundingbox_camera)"):
                self.assertIn(token, proc_gs.stdout)

    def test_display_manager_greeter_graphics_allowed_and_foreign_or_compute_refused(self) -> None:
        with _ForeignPidHelper() as foreign_pid:
            # 1. Greeter graphics-only processes pass and are reported by name (regardless of VRAM).
            for greeter_user in ("gdm", "gdm-greeter"):
                for exe_path, nvsmi_name in (
                    ("/usr/bin/gnome-shell", "/usr/bin/gnome-shell"),
                    ("/usr/bin/Xwayland", "/usr/bin/Xwayland"),
                    ("/usr/bin/Xorg", "/usr/bin/Xorg"),
                    ("/usr/lib/xorg/Xorg", "Xorg"),
                ):
                    with self.subTest(user=greeter_user, exe=exe_path, nvsmi=nvsmi_name):
                        xml_text = _wrap_nvidia_smi_xml(
                            "<processes>"
                            f"<process_info><pid>{os.getpid()}</pid><type>C+G</type>"
                            "<process_name>/usr/libexec/gnome-remote-desktop-daemon</process_name>"
                            "<used_memory>96 MiB</used_memory></process_info>"
                            f"<process_info><pid>{foreign_pid}</pid><type>G</type>"
                            f"<process_name>{nvsmi_name}</process_name>"
                            "<used_memory>512 MiB</used_memory></process_info>"
                            "</processes>"
                        )
                        rc, msg = check_gpu_processes.audit_nvidia_smi_xml(
                            xml_text,
                            os.getuid(),
                            uid_to_user=lambda _u, u=greeter_user: u,
                            read_cmdline_argv0=lambda _p, e=exe_path: e,
                        )
                        self.assertEqual(rc, 0, msg)
                        self.assertIn("self_processes=1", msg)
                        self.assertIn("accepted_greeter_processes=", msg)
                        self.assertIn(f"pid={foreign_pid}", msg)
                        self.assertIn(f"user={greeter_user}", msg)
                        self.assertIn(f"exe={exe_path}", msg)

            # 2. Compute (C or C+G) process of a greeter user MUST be refused.
            for bad_type in ("C", "C+G"):
                with self.subTest(bad_type=bad_type):
                    xml_c = _wrap_nvidia_smi_xml(
                        "<processes>"
                        f"<process_info><pid>{foreign_pid}</pid><type>{bad_type}</type>"
                        "<process_name>/usr/bin/gnome-shell</process_name>"
                        "<used_memory>2 MiB</used_memory></process_info>"
                        "</processes>"
                    )
                    rc_c, msg_c = check_gpu_processes.audit_nvidia_smi_xml(
                        xml_c,
                        os.getuid(),
                        uid_to_user=lambda _u: "gdm-greeter",
                        read_cmdline_argv0=lambda _p: "/usr/bin/gnome-shell",
                    )
                    self.assertEqual(rc_c, 1, f"greeter {bad_type} must be refused, got rc={rc_c} msg={msg_c}")
                    self.assertIn(f"type={bad_type}", msg_c)

            # 3. Unknown or non-greeter foreign user's gnome-shell MUST be refused.
            for bad_user in (None, "alice", "root"):
                with self.subTest(bad_user=bad_user):
                    xml_u = _wrap_nvidia_smi_xml(
                        "<processes>"
                        f"<process_info><pid>{foreign_pid}</pid><type>G</type>"
                        "<process_name>/usr/bin/gnome-shell</process_name>"
                        "<used_memory>2 MiB</used_memory></process_info>"
                        "</processes>"
                    )
                    rc_u, msg_u = check_gpu_processes.audit_nvidia_smi_xml(
                        xml_u,
                        os.getuid(),
                        uid_to_user=lambda _u, u=bad_user: u,
                        read_cmdline_argv0=lambda _p: "/usr/bin/gnome-shell",
                    )
                    self.assertEqual(rc_u, 1, f"foreign user {bad_user!r} gnome-shell must be refused: {msg_u}")

            # 4. Greeter graphics process with non-allowlisted or mismatched executable MUST be refused.
            for bad_argv0, bad_pname in (
                ("/tmp/gnome-shell", "/tmp/gnome-shell"),
                ("/usr/bin/python3", "/usr/bin/python3"),
                ("/usr/bin/gnome-shell", "/tmp/gnome-shell"),
                (None, "/usr/bin/gnome-shell"),
            ):
                with self.subTest(bad_argv0=bad_argv0, bad_pname=bad_pname):
                    xml_e = _wrap_nvidia_smi_xml(
                        "<processes>"
                        f"<process_info><pid>{foreign_pid}</pid><type>G</type>"
                        f"<process_name>{bad_pname}</process_name>"
                        "<used_memory>2 MiB</used_memory></process_info>"
                        "</processes>"
                    )
                    rc_e, msg_e = check_gpu_processes.audit_nvidia_smi_xml(
                        xml_e,
                        os.getuid(),
                        uid_to_user=lambda _u: "gdm-greeter",
                        read_cmdline_argv0=lambda _p, a=bad_argv0: a,
                    )
                    self.assertEqual(rc_e, 1, f"non-allowlisted greeter exe must be refused: {msg_e}")


if __name__ == "__main__":
    unittest.main()
