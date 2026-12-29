#!/usr/bin/env python3
"""Unit tests for bounded docker-run timeouts, preflight buildpool labels, and multi-slot G6 gate parity."""

from __future__ import annotations

import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import time
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
CHECKS_DIR = SIM_ROOT / "scripts" / "checks"
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import gz_rolltainer_gate as gate  # noqa: E402


def _make_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class DockerTimeoutAndSlotParityTests(unittest.TestCase):
    def test_gpu_preflight_stalled_docker_run_fails_fast_with_timeout_and_cleanup(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_gpu_timeout_") as tmp:
            tmp_path = Path(tmp)
            bin_dir = tmp_path / "bin"
            bin_dir.mkdir()
            log_file = tmp_path / "docker_calls.log"

            _make_exec(
                bin_dir / "nvidia-smi",
                """#!/usr/bin/env bash
if [[ "$*" == *"-q"* ]]; then
  echo '<nvidia_smi_log><gpu><processes></processes></gpu></nvidia_smi_log>'
else
  echo 'NVIDIA GeForce RTX 4060, 580.196.07'
fi
""",
            )
            _make_exec(
                bin_dir / "docker",
                f"""#!/usr/bin/env bash
echo "CALL: $*" >> "{log_file}"
case "$1" in
  info)
    echo "nvidia runc"
    exit 0
    ;;
  run)
    sleep 30
    exit 0
    ;;
  ps)
    echo "stuck_cid_123456"
    exit 0
    ;;
  rm)
    exit 0
    ;;
esac
exit 0
""",
            )
            egl_json = tmp_path / "10_nvidia.json"
            egl_json.write_text('{"file_format_version":"1.0.0"}\n', encoding="utf-8")
            env = os.environ.copy()
            env["PATH"] = f"{bin_dir}:{env.get('PATH', '')}"
            env["SIM_GPU_EGL_VENDOR_JSON"] = str(egl_json)
            env["GAZEBO_SIM_DOCKER_TIMEOUT_S"] = "1"
            env["BUILDPOOL_SIM_RUN_ID"] = "lease-test-999"

            t0 = time.monotonic()
            proc = subprocess.run(
                [
                    "bash",
                    str(SIM_ROOT / "scripts" / "runtime" / "sim_gpu_preflight.sh"),
                    "--gpu",
                    "auto",
                    "--image",
                    "gazebo_sim:test",
                    "--check-container-egl",
                    "--print-env",
                ],
                env=env,
                capture_output=True,
                text=True,
                timeout=15.0,
            )
            elapsed = time.monotonic() - t0
            self.assertEqual(proc.returncode, 124, proc.stderr)
            self.assertLess(elapsed, 8.0)
            self.assertIn("SIM_FAIL[DOCKER_RUN_TIMEOUT]", proc.stderr)
            calls = log_file.read_text(encoding="utf-8")
            self.assertIn("--label buildpool_run=lease-test-999", calls)
            self.assertIn("CALL: rm -f stuck_cid_123456", calls)

    def test_preflight_bounded_probe_fails_fast_and_tags_buildpool_run(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_preflight_timeout_") as tmp:
            tmp_path = Path(tmp)
            bin_dir = tmp_path / "bin"
            bin_dir.mkdir()
            log_file = tmp_path / "docker_calls.log"
            _make_exec(
                bin_dir / "docker",
                f"""#!/usr/bin/env bash
echo "CALL: $*" >> "{log_file}"
case "$1" in
  run)
    sleep 30
    exit 0
    ;;
  ps)
    echo "probe_cid_abcdef"
    exit 0
    ;;
  rm)
    exit 0
    ;;
esac
exit 0
""",
            )
            env = os.environ.copy()
            env["PATH"] = f"{bin_dir}:{env.get('PATH', '')}"
            env["GAZEBO_SIM_DOCKER_TIMEOUT_S"] = "1"
            env["BUILDPOOL_SIM_RUN_ID"] = "lease-probe-42"

            script = (
                f'source "{SIM_ROOT / "scripts" / "lib" / "args.sh"}"; '
                f'source "{SIM_ROOT / "scripts" / "lib" / "preflight.sh"}"; '
                'IMAGE="gazebo_sim:test"; '
                'run_bounded_docker_probe "unit_probe" --entrypoint true "$IMAGE"'
            )
            proc = subprocess.run(
                ["bash", "-lc", script],
                env=env,
                capture_output=True,
                text=True,
                timeout=15.0,
            )
            self.assertEqual(proc.returncode, 124, proc.stderr)
            self.assertIn("SIM_FAIL[DOCKER_RUN_TIMEOUT]", proc.stderr)
            calls = log_file.read_text(encoding="utf-8")
            self.assertIn("--label buildpool_run=lease-probe-42", calls)
            self.assertIn("CALL: rm -f probe_cid_abcdef", calls)

    def test_gz_rolltainer_gate_slot_shifts_ports_and_enforces_leased_slot(self) -> None:
        prof0 = gate.resolve_robot_gate_profile("trolley_cart", slot=0)
        prof2 = gate.resolve_robot_gate_profile("trolley_cart", slot=2)
        self.assertEqual([s[1] + 200 for s in prof0.stream_specs], [s[1] for s in prof2.stream_specs])
        self.assertEqual([p + 200 for p in prof0.target_ports], list(prof2.target_ports))

        cmd0 = gate.build_launcher_cmd(
            robot="trolley_cart",
            world="rolltainer/rolltainer_real_rack.sdf",
            image="gazebo_sim:local",
            gpu="auto",
            enable_lift=False,
            enable_depth=False,
            ready_file=Path("/tmp/r"),
            container_log=Path("/tmp/c"),
            run_meta_file=Path("/tmp/m"),
            run_id="rid",
            seed=None,
            slot=0,
        )
        self.assertNotIn("--slot", cmd0)

        cmd2 = gate.build_launcher_cmd(
            robot="trolley_cart",
            world="rolltainer/rolltainer_real_rack.sdf",
            image="gazebo_sim:local",
            gpu="auto",
            enable_lift=False,
            enable_depth=False,
            ready_file=Path("/tmp/r"),
            container_log=Path("/tmp/c"),
            run_meta_file=Path("/tmp/m"),
            run_id="rid",
            seed=None,
            slot=2,
        )
        self.assertIn("--slot", cmd2)
        self.assertEqual(cmd2[cmd2.index("--slot") + 1], "2")

        parser = gate.build_arg_parser()
        orig_leased = os.environ.get("BUILDPOOL_SIM_SLOT")
        try:
            os.environ["BUILDPOOL_SIM_SLOT"] = "1"
            args_conflict = parser.parse_args(["--slot", "0"])
            with self.assertRaises(ValueError):
                gate.validate_args(args_conflict)
            args_ok = parser.parse_args(["--slot", "1"])
            gate.validate_args(args_ok)
        finally:
            if orig_leased is None:
                os.environ.pop("BUILDPOOL_SIM_SLOT", None)
            else:
                os.environ["BUILDPOOL_SIM_SLOT"] = orig_leased


if __name__ == "__main__":
    unittest.main()
