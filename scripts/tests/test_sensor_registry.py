#!/usr/bin/env python3
"""Contract and parity tests for the central sensor registry (models/common/sensor_registry.yaml)."""
from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
COMMON_DIR = MODELS_DIR / "common"
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import model_loader, sensor_nodes, sensor_registry


class TestSensorRegistry(unittest.TestCase):
    def test_registry_schema_aliases_and_referenced_files(self) -> None:
        doc = sensor_registry.load_sensor_registry(str(MODELS_DIR))
        self.assertEqual(doc["schema_version"], 1)

        seen_cam_tokens: set[str] = set()
        for canon, spec in doc["depth_cameras"].items():
            self.assertTrue(spec.get("display_name"), canon)
            self.assertGreater(float(spec["baseline_m"]), 0.0, canon)
            self.assertGreater(float(spec["min_depth_m"]), 0.0, canon)
            self.assertGreater(float(spec["max_depth_m"]), float(spec["min_depth_m"]), canon)
            min_by_res = spec.get("min_depth_by_resolution_m")
            if min_by_res is not None:
                self.assertIsInstance(min_by_res, dict, canon)
                for res_key, val_m in min_by_res.items():
                    self.assertRegex(str(res_key), r"^[0-9]+x[0-9]+$", f"{canon}:{res_key}")
                    self.assertGreaterEqual(float(val_m), float(spec["min_depth_m"]), f"{canon}:{res_key}")
                    self.assertLess(float(val_m), float(spec["max_depth_m"]), f"{canon}:{res_key}")
            self.assertEqual(len(spec["t_color_from_depth_opt_m"]), 3, canon)
            self.assertTrue((COMMON_DIR / spec["xacro_file"]).is_file(), f"missing xacro {spec['xacro_file']}")
            for tok in [canon, *(spec.get("aliases") or [])]:
                low = str(tok).strip().lower()
                self.assertNotIn(low, seen_cam_tokens, f"duplicate depth camera alias {low!r}")
                seen_cam_tokens.add(low)

        seen_lidar_tokens: set[str] = set()
        for canon, spec in doc["lidars_2d"].items():
            self.assertTrue(spec.get("display_name"), canon)
            self.assertGreater(int(spec["beams"]), 0, canon)
            self.assertGreater(float(spec["rate_hz"]), 0.0, canon)
            self.assertGreater(float(spec["max_range_m"]), float(spec["min_range_m"]), canon)
            mesh_rel = spec.get("housing_mesh")
            if mesh_rel:
                self.assertTrue((COMMON_DIR / "meshes" / mesh_rel).is_file(), f"missing housing mesh {mesh_rel}")
            for tok in [canon, *(spec.get("aliases") or [])]:
                low = str(tok).strip().lower()
                self.assertNotIn(low, seen_lidar_tokens, f"duplicate lidar alias {low!r}")
                seen_lidar_tokens.add(low)

    def test_all_six_swappable_tb3_lidars_present_and_match_xacro(self) -> None:
        presets = sensor_registry.get_swappable_lidar_presets(str(MODELS_DIR))
        self.assertEqual(
            set(presets.keys()),
            {"lds_01", "lds_02", "lds_03", "ydlidar_tg50", "ydlidar_tg15", "rplidar_s3"},
        )
        # Verify previously missing lds_01 and lds_03 presets match tb3_lidar_2d.urdf.xacro exactly.
        self.assertEqual(presets["lds_01"]["beams"], 360)
        self.assertAlmostEqual(presets["lds_01"]["min_range_m"], 0.12)
        self.assertAlmostEqual(presets["lds_01"]["max_range_m"], 3.5)
        self.assertAlmostEqual(presets["lds_01"]["range_noise_per_m"], 0.015)

        self.assertEqual(presets["lds_03"]["beams"], 400)
        self.assertAlmostEqual(presets["lds_03"]["rate_hz"], 10.0)
        self.assertAlmostEqual(presets["lds_03"]["min_range_m"], 0.05)
        self.assertAlmostEqual(presets["lds_03"]["max_range_m"], 12.0)
        self.assertAlmostEqual(presets["lds_03"]["range_noise_per_m"], 0.003)

    def test_arm_xacros_delegate_to_shared_wrist_camera_dispatcher(self) -> None:
        for arm_file in ("open_manipulator_x.urdf.xacro", "so_arm101.urdf.xacro"):
            txt = (COMMON_DIR / arm_file).read_text(encoding="utf-8")
            self.assertIn("wrist_rgbd_camera.urdf.xacro", txt, arm_file)
            self.assertIn("<xacro:wrist_rgbd_camera", txt, arm_file)
            self.assertNotIn("<xacro:realsense_d435", txt, f"{arm_file} should delegate to wrist_rgbd_camera")
            self.assertNotIn("<xacro:orbbec_gemini_336", txt, f"{arm_file} should delegate to wrist_rgbd_camera")

    def test_no_duplicated_sensor_preset_tables_in_launch_or_cli(self) -> None:
        sensor_nodes_src = (LAUNCH_DIR / "launch_lib" / "sensor_nodes.py").read_text(encoding="utf-8")
        self.assertNotIn("_SWAPPABLE_LIDAR_PRESETS", sensor_nodes_src)
        self.assertNotIn("_WRIST_CAMERA_ALIASES", sensor_nodes_src)
        self.assertNotIn("_SWAPPABLE_WRIST_CAMERA_PRESETS", sensor_nodes_src)

        model_loader_src = (LAUNCH_DIR / "launch_lib" / "model_loader.py").read_text(encoding="utf-8")
        self.assertNotIn('sensor_model == "orbbec_gemini_336"', model_loader_src)

        args_src = (REPO_ROOT / "scripts" / "lib" / "args.sh").read_text(encoding="utf-8")
        self.assertIn("resolve_wrist_camera_from_registry", args_src)
        self.assertNotRegex(args_src, re.compile(r"gemini_336\|gemini336"))

        docker_run_src = (REPO_ROOT / "scripts" / "lib" / "docker_run.sh").read_text(encoding="utf-8")
        self.assertIn("depth_camera_display_name_from_registry", docker_run_src)
        self.assertNotIn('"$eff_model" = "orbbec_gemini_336"', docker_run_src)

    def test_depth_camera_resolution_and_aliases(self) -> None:
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("d435"), "realsense_d435")
        self.assertEqual(sensor_nodes.normalize_wrist_camera_model("gemini_336"), "orbbec_gemini_336")
        self.assertEqual(sensor_registry.get_depth_camera_display_name("realsense_d435"), "RealSense D435")
        self.assertEqual(sensor_registry.get_depth_camera_display_name("orbbec_gemini_336"), "Orbbec Gemini 336")
        self.assertEqual(
            model_loader._parse_depth_t_color_from_depth_opt_m({}, "front_depth", "realsense_d435", "test"),
            [0.015, 0.0, 0.0],
        )
        self.assertEqual(
            model_loader._parse_depth_t_color_from_depth_opt_m({}, "front_depth", "orbbec_gemini_336", "test"),
            [-0.014005, 0.000005, -0.001663],
        )


if __name__ == "__main__":
    unittest.main()
