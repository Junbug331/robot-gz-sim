#!/usr/bin/env python3
"""Tests verifying drop-in extensibility for worlds, models, sensors, and Gazebo plugins."""
from __future__ import annotations

import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


class TestDropinExtensibility(unittest.TestCase):
    def test_build_gz_resource_path_discovers_all_and_new_world_categories(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "models").mkdir()
            (root / "worlds" / "basic").mkdir(parents=True)
            (root / "worlds" / "my_new_site").mkdir(parents=True)
            cmd = [
                "bash",
                "-c",
                f'source "{REPO_ROOT / "scripts/runtime/sim_model_cli.sh"}" && build_gz_resource_path "{root}" /opt/gazebo_sim 1',
            ]
            res = subprocess.run(cmd, capture_output=True, text=True, check=True)
            parts = res.stdout.strip().split(":")
            self.assertIn("/opt/gazebo_sim/models", parts)
            self.assertIn("/opt/gazebo_sim/models/jetty_demo", parts)
            self.assertIn("/opt/gazebo_sim/worlds", parts)
            self.assertIn("/opt/gazebo_sim/worlds/basic", parts)
            self.assertIn("/opt/gazebo_sim/worlds/my_new_site", parts)

    def test_print_resource_path_covers_every_repo_world_subdir(self) -> None:
        res = subprocess.run(
            [str(REPO_ROOT / "scripts" / "run_gazebo_sim.sh"), "--print-resource-path"],
            capture_output=True,
            text=True,
            check=True,
        )
        parts = set(res.stdout.strip().split(":"))
        for sub in sorted((REPO_ROOT / "worlds").iterdir()):
            if sub.is_dir() and not sub.name.startswith("."):
                self.assertIn(str(sub), parts, f"missing world category {sub.name} on GZ_SIM_RESOURCE_PATH")

    def test_container_scripts_and_docker_run_use_dynamic_world_discovery(self) -> None:
        for rel in ("docker/container_launch.sh", "docker/entrypoint.sh"):
            src = (REPO_ROOT / rel).read_text(encoding="utf-8")
            self.assertIn("for _wdir in /opt/gazebo_sim/worlds/*", src, rel)
        docker_run_src = (REPO_ROOT / "scripts" / "lib" / "docker_run.sh").read_text(encoding="utf-8")
        self.assertIn("build_gz_resource_path", docker_run_src)

    def test_plugins_cmake_uses_gazebo_sim_add_plugin_helper(self) -> None:
        cmake = (REPO_ROOT / "plugins" / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("function(gazebo_sim_add_plugin target)", cmake)
        for plugin in (
            "SweptLidarPlugin",
            "DiffDriveFidelityPlugin",
            "OrgoDeckPlugin",
            "Gzs1ArmPlugin",
            "Gzs1GripperPlugin",
            "WalkingPersonPlugin",
            "DepthCameraPlugin",
            "FisheyeCameraPlugin",
            "ContactMonitorPlugin",
        ):
            self.assertIn(f"gazebo_sim_add_plugin({plugin}", cmake)

    def test_extending_doc_exists_and_linked_from_readme(self) -> None:
        self.assertTrue((REPO_ROOT / "docs" / "EXTENDING.md").is_file())
        readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
        self.assertIn("docs/EXTENDING.md", readme)

    def test_xacro_spawn_auto_generates_body_visual_xacro_for_ros2_direct_launch(self) -> None:
        import shutil
        import sys
        launch_dir = str(REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch")
        if launch_dir not in sys.path:
            sys.path.insert(0, launch_dir)
        from launch_lib import model_loader, xacro_spawn

        defaults = model_loader.load_robot_defaults("trolley_cart", str(REPO_ROOT / "models"))
        self.assertTrue(defaults["requires_body_visual_xacro"])
        generated = xacro_spawn._ensure_body_visual_xacro(str(REPO_ROOT / "models"), "trolley_cart", defaults, "")
        try:
            self.assertTrue(Path(generated).is_file())
            self.assertIn("trolley_cart", Path(generated).read_text(encoding="utf-8"))
        finally:
            shutil.rmtree(Path(generated).parent, ignore_errors=True)
        with self.assertRaises(RuntimeError):
            xacro_spawn._ensure_body_visual_xacro(str(REPO_ROOT / "models"), "trolley_cart", defaults, "/nonexistent/body.xacro")


if __name__ == "__main__":
    unittest.main()
