#!/usr/bin/env python3
"""Unit tests for scripts/lib/lifecycle.sh graceful bridge stop & SIM_RUN_HEALTH flush."""
from __future__ import annotations

import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
LIFECYCLE_SH = REPO_ROOT / "scripts" / "lib" / "lifecycle.sh"


def _make_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class LifecycleHealthShutdownTests(unittest.TestCase):
    def test_cleanup_sends_sigint_and_waits_for_sim_run_health_before_dump_and_rm(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_lifecycle_health_") as tmp:
            tmp_path = Path(tmp)
            bin_dir = tmp_path / "bin"
            bin_dir.mkdir()
            calls_log = tmp_path / "docker_calls.log"
            signaled_flag = tmp_path / "signaled"
            cont_log = tmp_path / "gazebo_sim_container.log"

            _make_exec(
                bin_dir / "docker",
                f"""#!/usr/bin/env bash
echo "$*" >> "{calls_log}"
case "$1" in
  inspect)
    echo "true"
    exit 0
    ;;
  exec)
    if [[ "$*" == *"pkill -INT -f gazebo_sim_link_bridge"* ]]; then
      touch "{signaled_flag}"
      exit 0
    fi
    if [[ "$*" == *"pgrep -f gazebo_sim_link_bridge"* ]]; then
      exit 0
    fi
    exit 0
    ;;
  logs)
    echo "boot line"
    if [ -f "{signaled_flag}" ]; then
      echo "[gazebo_sim_link_bridge_node]: SIM_RUN_HEALTH: OK target_rtf=2.00 achieved_rtf=2.000"
    fi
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

            script = f"""
set -euo pipefail
source "{LIFECYCLE_SH}"
CONTAINER_ID="0123456789abcdef0123456789abcdef"
CONTAINER_STARTED=1
CONTAINER_LOG="{cont_log}"
TRANSPORT_MODE="gzs1"
RUN_META_FILE=""
SIGNAL_RC=0
WATCH_PID=""
DOCKER_WAIT_PID=""
RELAY_PIDS=()
XAUTH_FILE=""
XAUTH_DIR=""
UDS_DIR=""
CONTROL_DIR=""
cleanup
"""
            proc = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=15)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("SIM_RUN_HEALTH: OK", cont_log.read_text(encoding="utf-8"))
            calls = calls_log.read_text(encoding="utf-8").splitlines()
            idx_pkill = next(i for i, c in enumerate(calls) if "pkill -INT -f gazebo_sim_link_bridge" in c)
            idx_dump = next(i for i, c in enumerate(calls) if c.startswith("logs 0123456789"))
            idx_rm = next(i for i, c in enumerate(calls) if c.startswith("rm -f 0123456789"))
            self.assertLess(idx_pkill, idx_dump)
            self.assertLess(idx_dump, idx_rm)

    def test_cleanup_exits_fast_on_legacy_image_without_health_line(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_lifecycle_legacy_") as tmp:
            tmp_path = Path(tmp)
            bin_dir = tmp_path / "bin"
            bin_dir.mkdir()
            signaled_flag = tmp_path / "signaled"
            cont_log = tmp_path / "gazebo_sim_container.log"

            _make_exec(
                bin_dir / "docker",
                f"""#!/usr/bin/env bash
case "$1" in
  inspect) echo "true"; exit 0 ;;
  exec)
    if [[ "$*" == *"pkill -INT -f gazebo_sim_link_bridge"* ]]; then
      touch "{signaled_flag}"; exit 0
    fi
    if [[ "$*" == *"pgrep -f gazebo_sim_link_bridge"* ]]; then
      [ -f "{signaled_flag}" ] && exit 1 || exit 0
    fi
    exit 0 ;;
  logs) echo "legacy log without health line"; exit 0 ;;
  rm) exit 0 ;;
esac
exit 0
""",
            )
            env = os.environ.copy()
            env["PATH"] = f"{bin_dir}:{env.get('PATH', '')}"
            script = f"""
set -euo pipefail
source "{LIFECYCLE_SH}"
CONTAINER_ID="abcdef0123456789abcdef0123456789"
CONTAINER_STARTED=1
CONTAINER_LOG="{cont_log}"
TRANSPORT_MODE="gzs1"
RUN_META_FILE=""
SIGNAL_RC=0
WATCH_PID=""
DOCKER_WAIT_PID=""
RELAY_PIDS=()
XAUTH_FILE=""
XAUTH_DIR=""
UDS_DIR=""
CONTROL_DIR=""
cleanup
"""
            proc = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=5)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("legacy log without health line", cont_log.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
