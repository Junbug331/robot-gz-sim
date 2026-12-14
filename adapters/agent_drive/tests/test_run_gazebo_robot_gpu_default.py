#!/usr/bin/env python3
"""Unit tests for sim/robot-gz-sim/adapters/agent_drive/scripts/run_gazebo_robot.sh GPU defaults and launcher layout."""

import json
import os
import shutil
import stat
import subprocess
import tempfile
import unittest

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
GAZEBO_DIR = os.path.abspath(os.path.join(TEST_DIR, ".."))
SIM_ROOT = os.path.abspath(os.path.join(GAZEBO_DIR, "..", ".."))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, "..", ".."))
LAUNCHER_SCRIPTS = os.path.join(GAZEBO_DIR, "scripts")
SIM_SCRIPTS = os.path.join(SIM_ROOT, "scripts")
REAL_RUN_SIM = os.path.join(SIM_SCRIPTS, "run_gazebo_sim.sh")
REAL_GEN_MAP = os.path.join(SIM_SCRIPTS, "generators", "generate_world_map.py")
REAL_CHECKED_MKTEMP = os.path.join(REPO_ROOT, "tools", "shell", "checked_mktemp.sh")


def _stage_checked_mktemp(fake_shell: str) -> None:
    dst = os.path.join(fake_shell, "checked_mktemp.sh")
    if os.path.isfile(REAL_CHECKED_MKTEMP):
        os.symlink(REAL_CHECKED_MKTEMP, dst)
        return
    with open(dst, "w", encoding="utf-8") as fh:
        fh.write(
            "checked_mktemp() {\n"
            '    if CHECKED_MKTEMP_PATH=$(mktemp "$@"); then\n'
            '        [ -n "$CHECKED_MKTEMP_PATH" ] || return 1\n'
            "    else\n"
            "        return $?\n"
            "    fi\n"
            "}\n"
        )


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def _write_executable(path: str, content: str) -> None:
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(content)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _resolve_world_via_cli(name: str) -> str:
    return subprocess.check_output(["bash", REAL_RUN_SIM, "--resolve-world", name], text=True).strip()


class RunGazeboRobotGpuDefaultTest(unittest.TestCase):
    def test_run_gazebo_robot_defaults_to_gpu_auto_and_preserves_explicit_cpu(self) -> None:
        with tempfile.TemporaryDirectory(prefix="robot_gpu_auto_", dir=_temp_parent()) as scratch:
            fake_repo = os.path.join(scratch, "repo")
            fake_sim_root = os.path.join(fake_repo, "sim", "robot-gz-sim")
            fake_launcher_scripts = os.path.join(fake_sim_root, "adapters", "agent_drive", "scripts")
            fake_sim_scripts = os.path.join(fake_sim_root, "scripts")
            fake_models = os.path.join(fake_sim_root, "models")
            fake_stage_worlds = os.path.join(scratch, "staged_worlds")
            fake_robots = os.path.join(fake_sim_root, "adapters", "agent_drive", "robots")
            fake_cfg = os.path.join(fake_sim_root, "adapters", "agent_drive", "config", "gazebo_generic")
            fake_shell = os.path.join(fake_repo, "tools", "shell")
            for d in (fake_launcher_scripts, fake_sim_scripts, fake_models,
                      os.path.join(fake_repo, "app"),
                      os.path.join(fake_sim_scripts, "runtime"),
                      os.path.join(fake_sim_scripts, "checks"),
                      os.path.join(fake_sim_scripts, "generators"),
                      fake_stage_worlds, fake_robots, fake_cfg, fake_shell):
                os.makedirs(d, exist_ok=True)
            with open(os.path.join(fake_repo, "CMakeLists.txt"), "w", encoding="utf-8") as fh:
                fh.write("project(agent_drive)\n")
            _stage_checked_mktemp(fake_shell)
            _stage_checked_mktemp(os.path.join(fake_sim_scripts, "runtime"))
            for name in ("run_gazebo_robot.sh", "gazebo_robot_helpers.sh", "adapter_workspace.sh", "stage_robot_profile.py"):
                os.symlink(os.path.join(LAUNCHER_SCRIPTS, name), os.path.join(fake_launcher_scripts, name))
            for sub, name in (("runtime", "pid_guard.sh"), ("checks", "check_loopback_ports.py"),
                              ("generators", "generate_world_map.py")):
                os.symlink(os.path.join(SIM_SCRIPTS, sub, name), os.path.join(fake_sim_scripts, sub, name))
            shutil.copyfile(_resolve_world_via_cli("calibration_room.sdf"),
                            os.path.join(fake_stage_worlds, "calibration_room.sdf"))
            os.symlink(os.path.join(GAZEBO_DIR, "robots", "generic_diff_drive.robot.yaml"),
                       os.path.join(fake_robots, "generic_diff_drive.robot.yaml"))
            with open(os.path.join(fake_cfg, "main.yaml"), "w", encoding="utf-8") as fh:
                fh.write("robot:\n  description: generic_diff_drive\n")
            recorded = os.path.join(scratch, "sim_argv.txt")
            _write_executable(
                os.path.join(fake_sim_scripts, "run_gazebo_sim.sh"),
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "--list-models" ]; then echo generic_diff_drive; exit 0; fi\n'
                f'if [ "${{1:-}}" = "--resolve-world" ]; then printf "%s/%s\\n" "{fake_stage_worlds}" "$2"; exit 0; fi\n'
                f'printf "%s\\n" "$@" > "{recorded}"\nexit 0\n',
            )
            robot_sh = os.path.join(fake_launcher_scripts, "run_gazebo_robot.sh")
            env = dict(os.environ, TMPDIR=scratch)

            proc_auto = subprocess.run(
                [robot_sh, "--robot", "gazebo_generic", "--headless", "--sim-only", "--dry-run"],
                env=env, capture_output=True, text=True, timeout=15.0, check=False,
            )
            self.assertEqual(proc_auto.returncode, 0, proc_auto.stderr)
            with open(recorded, encoding="utf-8") as fh:
                argv_auto = fh.read().splitlines()
            idx_auto = argv_auto.index("--gpu")
            self.assertEqual(argv_auto[idx_auto + 1], "auto", argv_auto)

            proc_cpu = subprocess.run(
                [robot_sh, "--robot", "gazebo_generic", "--headless", "--sim-only", "--dry-run", "--gpu", "cpu"],
                env=env, capture_output=True, text=True, timeout=15.0, check=False,
            )
            self.assertEqual(proc_cpu.returncode, 0, proc_cpu.stderr)
            with open(recorded, encoding="utf-8") as fh:
                argv_cpu = fh.read().splitlines()
            idx_cpu = argv_cpu.index("--gpu")
            self.assertEqual(argv_cpu[idx_cpu + 1], "cpu", argv_cpu)

    def test_run_gazebo_robot_stages_world_nav_graph_and_guards_edge_cases(self) -> None:
        with tempfile.TemporaryDirectory(prefix="robot_nav_graph_", dir=_temp_parent()) as scratch:
            fake_repo = os.path.join(scratch, "repo")
            fake_sim_root = os.path.join(fake_repo, "sim", "robot-gz-sim")
            fake_launcher_scripts = os.path.join(fake_sim_root, "adapters", "agent_drive", "scripts")
            fake_sim_scripts = os.path.join(fake_sim_root, "scripts")
            fake_models = os.path.join(fake_sim_root, "models")
            fake_stage_worlds = os.path.join(scratch, "staged_worlds")
            fake_robots = os.path.join(fake_sim_root, "adapters", "agent_drive", "robots")
            fake_cfg = os.path.join(fake_sim_root, "adapters", "agent_drive", "config", "gazebo_generic")
            fake_shell = os.path.join(fake_repo, "tools", "shell")
            for d in (fake_launcher_scripts, fake_sim_scripts, fake_models,
                      os.path.join(fake_repo, "app"),
                      os.path.join(fake_sim_scripts, "runtime"),
                      os.path.join(fake_sim_scripts, "checks"),
                      os.path.join(fake_sim_scripts, "generators"),
                      fake_stage_worlds, fake_robots, fake_cfg, fake_shell):
                os.makedirs(d, exist_ok=True)
            with open(os.path.join(fake_repo, "CMakeLists.txt"), "w", encoding="utf-8") as fh:
                fh.write("project(agent_drive)\n")
            _stage_checked_mktemp(fake_shell)
            _stage_checked_mktemp(os.path.join(fake_sim_scripts, "runtime"))
            for name in ("run_gazebo_robot.sh", "gazebo_robot_helpers.sh", "adapter_workspace.sh", "stage_robot_profile.py"):
                os.symlink(os.path.join(LAUNCHER_SCRIPTS, name), os.path.join(fake_launcher_scripts, name))
            for sub, name in (
                ("runtime", "pid_guard.sh"),
                ("checks", "check_loopback_ports.py"),
                ("generators", "generate_world_map.py"),
                ("generators", "rolltainer_world_gen.py"),
                ("generators", "rolltainer_catalog_presets.py"),
                ("generators", "rolltainer_catalog_sdf.py"),
                ("generators", "rolltainer_real_rack_sdf.py"),
            ):
                os.symlink(os.path.join(SIM_SCRIPTS, sub, name), os.path.join(fake_sim_scripts, sub, name))
            for wname in ("calibration_room.sdf", "warehouse.sdf", "rolltainer_pick.sdf"):
                shutil.copyfile(_resolve_world_via_cli(wname), os.path.join(fake_stage_worlds, wname))
            expected_nodes_file = os.path.join(fake_stage_worlds, "warehouse_nodes.json")
            subprocess.check_call(
                ["python3", "-B", REAL_GEN_MAP, "--world", "warehouse.sdf", "--write-nodes", expected_nodes_file],
                stdout=subprocess.DEVNULL,
            )
            os.symlink(os.path.join(GAZEBO_DIR, "robots", "generic_diff_drive.robot.yaml"),
                       os.path.join(fake_robots, "generic_diff_drive.robot.yaml"))
            with open(os.path.join(fake_cfg, "main.yaml"), "w", encoding="utf-8") as fh:
                fh.write("robot:\n  description: generic_diff_drive\n")

            snap_dir = os.path.join(scratch, "staged_maps_snap")
            _write_executable(
                os.path.join(fake_sim_scripts, "run_gazebo_sim.sh"),
                "#!/usr/bin/env bash\n"
                "set -euo pipefail\n"
                'if [ "${1:-}" = "--list-models" ]; then echo generic_diff_drive; exit 0; fi\n'
                f'if [ "${{1:-}}" = "--resolve-world" ]; then printf "%s/%s\\n" "{fake_stage_worlds}" "$2"; exit 0; fi\n'
                f'rm -rf "{snap_dir}"\n'
                'run_dir="$(ls -1d "${TMPDIR}"/.gazebo_robot_run.* | head -n 1)"\n'
                f'cp -R "${{run_dir}}/maps" "{snap_dir}"\n'
                "exit 0\n",
            )
            robot_sh = os.path.join(fake_launcher_scripts, "run_gazebo_robot.sh")
            env = dict(os.environ, TMPDIR=scratch)

            def run_world(world_arg: str) -> subprocess.CompletedProcess[str]:
                if os.path.isdir(snap_dir):
                    shutil.rmtree(snap_dir)
                return subprocess.run(
                    [robot_sh, "--robot", "gazebo_generic", "--world", world_arg,
                     "--headless", "--sim-only", "--dry-run"],
                    env=env, capture_output=True, text=True, timeout=20.0, check=False,
                )

            # 1. warehouse.sdf basename: copies warehouse_nodes.json byte-for-byte and prints one line naming it.
            proc_wh = run_world("warehouse.sdf")
            self.assertEqual(proc_wh.returncode, 0, proc_wh.stderr)
            self.assertEqual(sorted(os.listdir(snap_dir)), ["warehouse.pcd", "warehouse_nodes.json"])
            with open(expected_nodes_file, "rb") as fh:
                expected_bytes = fh.read()
            with open(os.path.join(snap_dir, "warehouse_nodes.json"), "rb") as fh:
                staged_bytes = fh.read()
            self.assertEqual(staged_bytes, expected_bytes)
            parsed = json.loads(staged_bytes.decode("utf-8"))
            self.assertEqual(len(parsed["nodes"]), 31)
            self.assertEqual(len(parsed["edges"]), 37)
            staged_lines = [ln for ln in proc_wh.stdout.splitlines() if "Nav graph staged:" in ln]
            self.assertEqual(len(staged_lines), 1, proc_wh.stdout)
            self.assertIn("maps/warehouse_nodes.json", staged_lines[0])

            # 2. World with no nav graph (calibration_room.sdf): no nodes file, no new line or warning.
            proc_cal = run_world("calibration_room.sdf")
            self.assertEqual(proc_cal.returncode, 0, proc_cal.stderr)
            self.assertEqual(sorted(os.listdir(snap_dir)), ["calibration_room.pcd"])
            self.assertNotIn("Nav graph", proc_cal.stdout + proc_cal.stderr)
            self.assertNotIn("WARN", proc_cal.stdout + proc_cal.stderr)

            # 3. rolltainer_pick.sdf branch (generated world.sdf, MAP_STEM=rolltainer_pick): no nodes file or warning.
            proc_rt = run_world("rolltainer_pick.sdf")
            self.assertEqual(proc_rt.returncode, 0, proc_rt.stderr)
            self.assertEqual(sorted(os.listdir(snap_dir)), ["rolltainer_pick.pcd"])
            self.assertNotIn("Nav graph", proc_rt.stdout + proc_rt.stderr)

            # 4. World passed by full path: still finds warehouse_nodes.json beside it.
            proc_wh_path = run_world(os.path.join(fake_stage_worlds, "warehouse.sdf"))
            self.assertEqual(proc_wh_path.returncode, 0, proc_wh_path.stderr)
            self.assertEqual(sorted(os.listdir(snap_dir)), ["warehouse.pcd", "warehouse_nodes.json"])

            # 5. External world path sharing the basename warehouse.sdf without sibling nodes: never steals repo graph.
            ext_dir = os.path.join(scratch, "ext_world")
            os.makedirs(ext_dir, exist_ok=True)
            ext_sdf = os.path.join(ext_dir, "warehouse.sdf")
            shutil.copyfile(os.path.join(fake_stage_worlds, "calibration_room.sdf"), ext_sdf)
            proc_ext = run_world(ext_sdf)
            self.assertEqual(proc_ext.returncode, 0, proc_ext.stderr)
            self.assertEqual(sorted(os.listdir(snap_dir)), ["warehouse.pcd"])
            self.assertNotIn("Nav graph", proc_ext.stdout + proc_ext.stderr)

            # 6. Empty or invalid JSON nav graph beside a world fails closed with exit 2 naming the file.
            ext_nodes = os.path.join(ext_dir, "warehouse_nodes.json")
            for bad_content in ("", "{not-json", "[]"):
                with open(ext_nodes, "w", encoding="utf-8") as fh:
                    fh.write(bad_content)
                proc_bad = run_world(ext_sdf)
                self.assertEqual(proc_bad.returncode, 2, f"expected refusal for {bad_content!r}: {proc_bad.stdout}")
                self.assertIn("REFUSED:", proc_bad.stderr)
                self.assertIn(ext_nodes, proc_bad.stderr)


if __name__ == "__main__":
    unittest.main()
