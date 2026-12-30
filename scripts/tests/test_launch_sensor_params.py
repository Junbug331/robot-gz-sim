#!/usr/bin/env python3
"""Unit tests for rig-agnostic camera & depth sensor parameterization in generic_diff_drive_sim.launch.py."""
from __future__ import annotations

import contextlib
import importlib.util
import pathlib
import sys
import tempfile
import types
import unittest

import yaml

SIM_ROOT = pathlib.Path(__file__).resolve().parents[2]
BRIDGE_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
LAUNCH_PY = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
DEPTH_RELAY_CPP = BRIDGE_DIR / "src" / "DepthRelay.cpp"
LINK_BRIDGE_CPP = BRIDGE_DIR / "src" / "GazeboSimLinkBridge.cpp"
MODELS_DIR = SIM_ROOT / "models"
ALL_MODELS = (
    "lifter_amr",
    "trolley_cart",
    "arm_amr",
    "dual_lidar_amr",
    "compact_amr_wb474",
    "compact_amr_wb461",
    "generic_diff_drive",
)


class _FakeNode:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.package = kwargs.get("package")
        self.executable = kwargs.get("executable")
        self.name = kwargs.get("name")
        self.parameters = kwargs.get("parameters", [])
        self.arguments = kwargs.get("arguments", [])
        self.remappings = kwargs.get("remappings", [])


class _FakeAction:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class _FakeLaunchConfiguration:
    def __init__(self, name: str):
        self.name = name

    def perform(self, context: dict[str, str]) -> str:
        return str(context.get(self.name, ""))


@contextlib.contextmanager
def _load_launch_module(models_root: pathlib.Path):
    stub_names = (
        "ament_index_python",
        "ament_index_python.packages",
        "launch",
        "launch.actions",
        "launch.event_handlers",
        "launch.events",
        "launch.launch_description_sources",
        "launch.substitutions",
        "launch_ros",
        "launch_ros.actions",
        "launch_ros.parameter_descriptions",
    )
    saved = {name: sys.modules.get(name) for name in stub_names}
    try:
        for name in stub_names:
            mod = types.ModuleType(name)
            if name == "launch_ros.actions":
                mod.Node = _FakeNode  # type: ignore[attr-defined]
            elif name == "launch.substitutions":
                mod.LaunchConfiguration = _FakeLaunchConfiguration  # type: ignore[attr-defined]
                mod.Command = _FakeAction  # type: ignore[attr-defined]
            else:
                mod.__getattr__ = lambda _attr: _FakeAction  # type: ignore[method-assign]
            sys.modules[name] = mod

        spec = importlib.util.spec_from_file_location("generic_diff_drive_sim_launch_sensor_test", LAUNCH_PY)
        assert spec and spec.loader
        launch_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_mod)
        launch_mod.MODELS_ROOT = str(models_root)
        yield launch_mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


def _base_launch_context(robot: str, world_path: pathlib.Path, **overrides: str) -> dict[str, str]:
    ctx = {
        "world": str(world_path),
        "headless": "true",
        "robot": robot,
        "sim_seed": "42",
        "transport_mode": "gzs1",
        "sim_backend": "cli",
        "enable_sim_clock": "false",
        "enable_depth": "false",
        "enable_cameras": "false",
        "camera_width": "640",
        "camera_height": "360",
        "camera_fps": "30",
        "publish_odom_tf": "true",
        "enable_d455_full_streams": "false",
        "enable_front_d455_color": "false",
        "enable_front_d455_depth": "false",
        "enable_front_d455_aligned_depth": "false",
        "enable_front_d455_pointcloud": "false",
        "enable_front_d455_infra": "false",
        "enable_front_d455_imu": "false",
        "enable_back_d455_color": "false",
        "enable_back_d455_depth": "false",
        "enable_back_d455_aligned_depth": "false",
        "enable_back_d455_pointcloud": "false",
        "enable_back_d455_infra": "false",
        "enable_back_d455_imu": "false",
        "enable_wt901_imu": "true",
        "d455_depth_width": "848",
        "d455_depth_height": "480",
        "d455_depth_fps": "30",
        "d455_color_width": "848",
        "d455_color_height": "480",
        "d455_color_fps": "30",
        "d455_subpixel_rms_px": "0.08",
        "depth_source": "analytic",
        "enable_lidar_1": "auto",
        "enable_arm": "auto",
        "imu_latency_s": "auto",
        "watchdog_ms": "auto",
        "lidar_noise_std_m": "auto",
        "lidar_scan_z_m": "auto",
        "slices_per_rev": "20",
        "zero_slip": "false",
        "use_slip_map": "false",
        "slip_map_uri": "",
        "unsafe_disable_watchdog_for_red_test": "false",
        "bind_host": "127.0.0.1",
        "spawn_x": "auto",
        "spawn_y": "auto",
        "spawn_z": "auto",
        "spawn_yaw": "auto",
        "initial_lift_height_m": "auto",
        "body_visual_xacro": "",
        "rig93_calibrated_lidar_mounts": "false",
    }
    ctx.update(overrides)
    return ctx


def _write_synthetic_model(root: pathlib.Path, name: str, model_doc: dict) -> None:
    mdir = root / name
    mdir.mkdir(parents=True, exist_ok=True)
    (mdir / "model.yaml").write_text(yaml.safe_dump(model_doc, sort_keys=False), encoding="utf-8")
    (mdir / "launch_defaults.yaml").write_text(
        yaml.safe_dump(
            {
                "enable_lidar_1": False,
                "imu_latency_s": 0.011,
                "watchdog_ms": 400,
                "lidar_noise_std_m": 0.003,
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    (mdir / f"{name}.urdf.xacro").write_text("<robot name='synthetic'/>\n", encoding="utf-8")


def _nodes_by_exec(actions: list, executable: str) -> list[_FakeNode]:
    return [a for a in actions if isinstance(a, _FakeNode) and a.executable == executable]


def _node_by_name(actions: list, name: str) -> _FakeNode:
    matches = [a for a in actions if isinstance(a, _FakeNode) and a.name == name]
    assert len(matches) == 1, f"expected 1 node named {name!r}, got {len(matches)}"
    return matches[0]


class LaunchSensorParamsTests(unittest.TestCase):
    def test_all_seven_real_models_preserve_defaults_and_extract_sensors(self) -> None:
        with _load_launch_module(MODELS_DIR) as mod:
            for robot in ALL_MODELS:
                with self.subTest(robot=robot):
                    kin = mod._load_robot_kinematics(robot)
                    self.assertGreater(kin["wheel_radius_m"], 0.0)
                    self.assertGreater(kin["wheel_separation_m"], 0.0)
                    self.assertGreater(kin["max_wheel_speed_rad_s"], 0.0)
                    if robot in ("lifter_amr", "dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461"):
                        self.assertTrue(kin["has_depth"])
                        self.assertFalse(kin["has_cameras"])
                        self.assertEqual(kin["cameras"], [])
                        self.assertEqual(
                            kin["front_depth"],
                            {
                                "present": True,
                                "model": "realsense_d455",
                                "ros_ns": "front_d455",
                                "topic": "/depth_0/image",
                                "baseline_m": 0.095,
                                "min_depth_m": 0.32,
                                "max_depth_m": 6.0,
                            },
                        )
                        self.assertEqual(
                            kin["back_depth"],
                            {
                                "present": True,
                                "model": "realsense_d455",
                                "ros_ns": "back_d455",
                                "topic": "/depth_1/image",
                                "baseline_m": 0.095,
                                "min_depth_m": 0.32,
                                "max_depth_m": 6.0,
                            },
                        )
                    elif robot == "trolley_cart":
                        self.assertFalse(kin["has_depth"])
                        self.assertTrue(kin["has_cameras"])
                        self.assertEqual(
                            kin["cameras"],
                            [(0, 0, "/camera_0/image"), (1, 4, "/camera_4/image")],
                        )
                        self.assertEqual(kin["cameras"][0].sensor_id, 0)
                        self.assertEqual(kin["cameras"][0].device_id, 0)
                        self.assertEqual(kin["cameras"][0].topic, "/camera_0/image")
                        self.assertEqual(kin["cameras"][1].sensor_id, 1)
                        self.assertEqual(kin["cameras"][1].device_id, 4)
                        self.assertEqual(kin["cameras"][1].topic, "/camera_4/image")
                    else:
                        self.assertFalse(kin["has_depth"])
                        self.assertFalse(kin["has_cameras"])
                        self.assertEqual(kin["cameras"], [])
                        self.assertFalse(kin["front_depth"]["present"])
                        self.assertFalse(kin["back_depth"]["present"])
                        self.assertEqual(kin["front_depth"]["ros_ns"], "front_d455")
                        self.assertEqual(kin["back_depth"]["ros_ns"], "back_d455")

    def test_lifter_amr_and_trolley_cart_runtime_node_wiring_is_backward_compatible(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_real_wiring_") as tmp:
            world = pathlib.Path(tmp) / "world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">'
                '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                "</world></sdf>\n",
                encoding="utf-8",
            )
            body_vis = pathlib.Path(tmp) / "body_visual.xacro"
            body_vis.write_text("<robot/>\n", encoding="utf-8")

            with _load_launch_module(MODELS_DIR) as mod:
                # lifter_amr with d455 depth relay + ros2 bridge
                lifter_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "lifter_amr",
                        world,
                        transport_mode="both",
                        enable_depth="true",
                        depth_source="d455",
                        d455_depth_width="848",
                        d455_depth_height="480",
                    )
                )
                bridge = _nodes_by_exec(lifter_actions, "gazebo_sim_link_bridge_node")[0]
                bp = bridge.parameters[0]
                self.assertEqual(bp["depth_width"], 848)
                self.assertEqual(bp["depth_height"], 480)
                self.assertTrue(bp["enable_depth_0"])
                self.assertTrue(bp["enable_depth_1"])
                self.assertEqual(bp["depth0_ros_ns"], "front_d455")
                self.assertEqual(bp["depth1_ros_ns"], "back_d455")
                self.assertEqual(bp["depth0_gz_topic"], "/depth_0/image")
                self.assertEqual(bp["depth1_gz_topic"], "/depth_1/image")
                self.assertFalse(bp["enable_camera_0"])
                self.assertFalse(bp["enable_camera_1"])
                self.assertNotIn("camera0_device_id", bp)
                self.assertNotIn("camera1_device_id", bp)

                front_proc = _node_by_name(lifter_actions, "front_d455_depth_processor")
                back_proc = _node_by_name(lifter_actions, "back_d455_depth_processor")
                self.assertEqual(front_proc.parameters[0]["topic_ns"], "/front_d455")
                self.assertEqual(front_proc.parameters[0]["depth_optical_frame"], "front_d455_depth_optical_frame")
                self.assertAlmostEqual(front_proc.parameters[0]["baseline_m"], 0.095, places=6)
                self.assertAlmostEqual(front_proc.parameters[0]["min_depth_m"], 0.35, places=6)
                self.assertAlmostEqual(front_proc.parameters[0]["max_depth_m"], 6.0, places=6)
                self.assertEqual(back_proc.parameters[0]["topic_ns"], "/back_d455")
                self.assertAlmostEqual(back_proc.parameters[0]["baseline_m"], 0.095, places=6)

                ros2_bridge = _node_by_name(lifter_actions, "ros2_sensor_bridge")
                self.assertIn("/depth_0/image@sensor_msgs/msg/Image[gz.msgs.Image", ros2_bridge.arguments)
                self.assertIn("/depth_1/image@sensor_msgs/msg/Image[gz.msgs.Image", ros2_bridge.arguments)

                # trolley_cart with cameras enabled
                cart_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="gzs1",
                        enable_cameras="true",
                        body_visual_xacro=str(body_vis),
                    )
                )
                cart_bridge = _nodes_by_exec(cart_actions, "gazebo_sim_link_bridge_node")[0]
                cp = cart_bridge.parameters[0]
                self.assertTrue(cp["enable_camera_0"])
                self.assertTrue(cp["enable_camera_1"])
                self.assertFalse(cp["enable_depth_0"])
                self.assertFalse(cp["enable_depth_1"])
                self.assertEqual(cp["camera0_device_id"], 0)
                self.assertEqual(cp["camera0_topic"], "/camera_0/image")
                self.assertEqual(cp["camera0_nominal_exposure_absolute"], 60)
                self.assertAlmostEqual(cp["camera0_delivery_latency_s"], 0.018, places=6)
                self.assertEqual(cp["camera1_device_id"], 4)
                self.assertEqual(cp["camera1_topic"], "/camera_4/image")
                self.assertEqual(cp["camera1_nominal_exposure_absolute"], 157)
                self.assertAlmostEqual(cp["camera1_delivery_latency_s"], 0.0, places=6)
                self.assertEqual(cp["camera_width_px"], 640)
                self.assertEqual(cp["camera_height_px"], 360)

                # trolley_cart with auto camera_width/camera_height defaults to calibration resolution 1920x1080.
                cart_auto = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="gzs1",
                        enable_cameras="true",
                        camera_width="auto",
                        camera_height="auto",
                        body_visual_xacro=str(body_vis),
                    )
                )
                cp_auto = _nodes_by_exec(cart_auto, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertEqual(cp_auto["camera_width_px"], 1920)
                self.assertEqual(cp_auto["camera_height_px"], 1080)
                # In gzs1-only mode GazeboSimLinkBridge subscribes directly to gz-transport;
                # robot_camera_bridge is skipped to avoid ~370 MB/s wasted ROS 2 image copies.
                self.assertFalse(any(getattr(a, "name", None) == "robot_camera_bridge" for a in cart_actions))
                cart_both = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="both",
                        enable_cameras="true",
                        body_visual_xacro=str(body_vis),
                    )
                )
                cam_bridge = _node_by_name(cart_both, "robot_camera_bridge")
                self.assertEqual(
                    cam_bridge.arguments,
                    [
                        "/camera_0/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/camera_0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                        "/camera_4/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/camera_4/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    ],
                )

    def test_synthetic_custom_camera_and_depth_models_wire_without_code_edits(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_custom_models_") as tmp:
            tmp_path = pathlib.Path(tmp)
            world = tmp_path / "world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">'
                '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                "</world></sdf>\n",
                encoding="utf-8",
            )

            # Custom dual-camera + dual-depth rig with non-default namespaces, topics, baselines, and reversed camera order.
            _write_synthetic_model(
                tmp_path,
                "custom_rig",
                {
                    "model_schema_version": 1,
                    "model": "custom_rig",
                    "geometry": {"wheel_base_m": 0.52, "wheel_radius_m": 0.09},
                    "limits": {"max_wheel_speed_rad_s": 30.0},
                    "sensors": {
                        "rgb_right": {
                            "sensor_id": 1,
                            "device_id": 7,
                            "topic": "/stereo/right/image",
                        },
                        "camera_2": {
                            "sensor_id": 0,
                            "device_id": 2,
                        },
                        "front_depth": {
                            "ros_ns": "front_stereo",
                            "topic": "/rgbd/front/depth",
                            "baseline_m": 0.055,
                            "min_depth_m": 0.25,
                            "max_depth_m": 8.5,
                        },
                        "back_depth": {
                            "ros_ns": "rear_tof",
                            "topic": "/rgbd/rear/depth",
                            "baseline_m": 0.120,
                            "min_depth_m": 0.40,
                            "max_depth_m": 5.0,
                        },
                    },
                },
            )

            # Single-camera + single-depth rig
            _write_synthetic_model(
                tmp_path,
                "single_sensor_rig",
                {
                    "model_schema_version": 1,
                    "model": "single_sensor_rig",
                    "geometry": {"wheel_base_m": 0.45, "wheel_radius_m": 0.075},
                    "limits": {"max_wheel_speed_rad_s": 20.0},
                    "sensors": {
                        "camera_9": {
                            "sensor_id": 0,
                            "device_id": 9,
                            "topic": "/front_cam/rgb/image",
                        },
                        "front_depth": {
                            "ros_ns": "mono_depth",
                            "topic": "/mono_depth/image",
                            "baseline_m": 0.050,
                            "min_depth_m": 0.20,
                            "max_depth_m": 4.0,
                        },
                    },
                },
            )

            with _load_launch_module(tmp_path) as mod:
                kin = mod._load_robot_kinematics("custom_rig")
                self.assertTrue(kin["has_cameras"])
                self.assertTrue(kin["has_depth"])
                self.assertEqual(
                    kin["cameras"],
                    [(0, 2, "/camera_2/image"), (1, 7, "/stereo/right/image")],
                )
                self.assertEqual(kin["front_depth"]["ros_ns"], "front_stereo")
                self.assertEqual(kin["front_depth"]["topic"], "/rgbd/front/depth")
                self.assertAlmostEqual(kin["front_depth"]["baseline_m"], 0.055, places=6)
                self.assertEqual(kin["back_depth"]["ros_ns"], "rear_tof")
                self.assertEqual(kin["back_depth"]["topic"], "/rgbd/rear/depth")
                self.assertAlmostEqual(kin["back_depth"]["baseline_m"], 0.120, places=6)

                actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "custom_rig",
                        world,
                        transport_mode="both",
                        enable_depth="true",
                        depth_source="d455",
                        d455_depth_width="1280",
                        d455_depth_height="720",
                        enable_cameras="true",
                    )
                )
                bp = _nodes_by_exec(actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(bp["enable_camera_0"])
                self.assertTrue(bp["enable_camera_1"])
                self.assertTrue(bp["enable_depth_0"])
                self.assertTrue(bp["enable_depth_1"])
                self.assertEqual(bp["camera0_device_id"], 2)
                self.assertEqual(bp["camera0_topic"], "/camera_2/image")
                self.assertEqual(bp["camera1_device_id"], 7)
                self.assertEqual(bp["camera1_topic"], "/stereo/right/image")
                self.assertEqual(bp["depth0_ros_ns"], "front_stereo")
                self.assertEqual(bp["depth1_ros_ns"], "rear_tof")
                self.assertEqual(bp["depth0_gz_topic"], "/rgbd/front/depth")
                self.assertEqual(bp["depth1_gz_topic"], "/rgbd/rear/depth")
                self.assertEqual(bp["depth_width"], 1280)
                self.assertEqual(bp["depth_height"], 720)

                f_proc = _node_by_name(actions, "front_stereo_depth_processor").parameters[0]
                b_proc = _node_by_name(actions, "rear_tof_depth_processor").parameters[0]
                self.assertEqual(f_proc["topic_ns"], "/front_stereo")
                self.assertEqual(f_proc["depth_optical_frame"], "front_stereo_depth_optical_frame")
                self.assertAlmostEqual(f_proc["baseline_m"], 0.055, places=6)
                self.assertAlmostEqual(f_proc["min_depth_m"], 0.25, places=6)
                self.assertAlmostEqual(f_proc["max_depth_m"], 8.5, places=6)
                self.assertEqual(b_proc["topic_ns"], "/rear_tof")
                self.assertEqual(b_proc["depth_optical_frame"], "rear_tof_depth_optical_frame")
                self.assertAlmostEqual(b_proc["baseline_m"], 0.120, places=6)
                self.assertAlmostEqual(b_proc["min_depth_m"], 0.40, places=6)
                self.assertAlmostEqual(b_proc["max_depth_m"], 5.0, places=6)

                d455_bridge = _node_by_name(actions, "d455_sensor_bridge")
                self.assertIn("/front_stereo/gz_depth_raw@sensor_msgs/msg/Image[gz.msgs.Image", d455_bridge.arguments)
                self.assertIn("/rear_tof/gz_depth_raw@sensor_msgs/msg/Image[gz.msgs.Image", d455_bridge.arguments)

                ros2_bridge = _node_by_name(actions, "ros2_sensor_bridge")
                self.assertIn("/rgbd/front/depth@sensor_msgs/msg/Image[gz.msgs.Image", ros2_bridge.arguments)
                self.assertIn("/rgbd/rear/depth@sensor_msgs/msg/Image[gz.msgs.Image", ros2_bridge.arguments)

                cam_bridge = _node_by_name(actions, "robot_camera_bridge")
                self.assertEqual(
                    cam_bridge.arguments,
                    [
                        "/camera_2/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/camera_2/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                        "/stereo/right/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/stereo/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    ],
                )

                # Single-sensor rig only creates 1 camera bridge pair, 1 depth processor, and 1 ros2 depth topic.
                single_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "single_sensor_rig",
                        world,
                        transport_mode="both",
                        enable_depth="true",
                        depth_source="d455",
                        enable_cameras="true",
                    )
                )
                sbp = _nodes_by_exec(single_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(sbp["enable_depth_0"])
                self.assertFalse(sbp["enable_depth_1"])
                self.assertEqual(sbp["depth0_ros_ns"], "mono_depth")
                self.assertEqual(sbp["depth0_gz_topic"], "/mono_depth/image")
                self.assertNotIn("depth1_ros_ns", sbp)
                self.assertNotIn("depth1_gz_topic", sbp)
                self.assertTrue(sbp["enable_camera_0"])
                self.assertFalse(sbp["enable_camera_1"])
                self.assertEqual(sbp["camera0_device_id"], 9)
                self.assertEqual(sbp["camera0_topic"], "/front_cam/rgb/image")
                self.assertNotIn("camera1_device_id", sbp)
                self.assertNotIn("camera1_topic", sbp)
                mono_procs = _nodes_by_exec(single_actions, "d455_depth_processor_node")
                self.assertEqual(len(mono_procs), 1)
                self.assertAlmostEqual(mono_procs[0].parameters[0]["min_depth_m"], 0.20, places=6)
                self.assertEqual(
                    _node_by_name(single_actions, "robot_camera_bridge").arguments,
                    [
                        "/front_cam/rgb/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/front_cam/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    ],
                )
                single_ros2 = _node_by_name(single_actions, "ros2_sensor_bridge")
                self.assertIn("/mono_depth/image@sensor_msgs/msg/Image[gz.msgs.Image", single_ros2.arguments)
                self.assertNotIn("/depth_1/image@sensor_msgs/msg/Image[gz.msgs.Image", single_ros2.arguments)

    def test_invalid_sensor_entries_and_depth_dimensions_fail_closed(self) -> None:
        invalid_sensor_blocks = [
            ("empty_ros_ns", {"front_depth": {"ros_ns": ""}}),
            ("slash_ros_ns", {"front_depth": {"ros_ns": "front/d455"}}),
            ("leading_slash_ros_ns", {"back_depth": {"ros_ns": "/back_d455"}}),
            ("hyphen_ros_ns", {"front_depth": {"ros_ns": "front-d455"}}),
            ("relative_depth_topic", {"front_depth": {"topic": "depth_0/image"}}),
            ("empty_depth_topic", {"back_depth": {"topic": ""}}),
            ("double_slash_topic", {"front_depth": {"topic": "/depth_0//image"}}),
            ("zero_baseline", {"front_depth": {"baseline_m": 0.0}}),
            ("negative_baseline", {"front_depth": {"baseline_m": -0.095}}),
            ("bool_baseline", {"front_depth": {"baseline_m": True}}),
            ("inverted_depth_range", {"front_depth": {"min_depth_m": 5.0, "max_depth_m": 4.0}}),
            ("over_65m_depth_100", {"front_depth": {"min_depth_m": 0.35, "max_depth_m": 100.0}}),
            ("over_65m_depth_65_1", {"back_depth": {"min_depth_m": 0.35, "max_depth_m": 65.1}}),
            ("dup_depth_ros_ns", {
                "front_depth": {"ros_ns": "same_ns", "topic": "/depth_0/image"},
                "back_depth": {"ros_ns": "same_ns", "topic": "/depth_1/image"},
            }),
            ("dup_depth_topic", {
                "front_depth": {"ros_ns": "front_d455", "topic": "/same/depth"},
                "back_depth": {"ros_ns": "back_d455", "topic": "/same/depth"},
            }),
            ("negative_cam_device_id", {"camera_0": {"sensor_id": 0, "device_id": -1}}),
            ("bool_cam_sensor_id", {"camera_0": {"sensor_id": True, "device_id": 0}}),
            ("duplicate_cam_sensor_id", {
                "camera_0": {"sensor_id": 0, "device_id": 0},
                "camera_4": {"sensor_id": 0, "device_id": 4},
            }),
            ("duplicate_cam_device_id", {
                "camera_0": {"sensor_id": 0, "device_id": 2},
                "camera_4": {"sensor_id": 1, "device_id": 2},
            }),
            ("dup_cam_topic", {
                "camera_0": {"sensor_id": 0, "device_id": 0, "topic": "/shared/image"},
                "camera_4": {"sensor_id": 1, "device_id": 4, "topic": "/shared/image"},
            }),
            ("dup_cam_info_topic", {
                "camera_0": {"sensor_id": 0, "device_id": 0, "topic": "/cams/left_raw"},
                "camera_4": {"sensor_id": 1, "device_id": 4, "topic": "/cams/right_raw"},
            }),
            ("cam_topic_self_info_collision", {
                "camera_0": {"sensor_id": 0, "device_id": 0, "topic": "/camera_info"},
            }),
            ("invalid_cam_topic", {"camera_0": {"sensor_id": 0, "device_id": 0, "topic": "camera_0/image"}}),
            ("invalid_depth_model_empty", {"front_depth": {"model": "   "}}),
        ]
        with tempfile.TemporaryDirectory(prefix="launch_invalid_models_") as tmp:
            tmp_path = pathlib.Path(tmp)
            world = tmp_path / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module(tmp_path) as mod:
                for case_name, sensors in invalid_sensor_blocks:
                    with self.subTest(case=case_name):
                        _write_synthetic_model(
                            tmp_path,
                            case_name,
                            {
                                "model_schema_version": 1,
                                "model": case_name,
                                "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                                "limits": {"max_wheel_speed_rad_s": 25.0},
                                "sensors": sensors,
                            },
                        )
                        with self.assertRaises(RuntimeError):
                            mod._load_robot_kinematics(case_name)

                # Invalid launch depth resolution arguments fail closed.
                _write_synthetic_model(
                    tmp_path,
                    "valid_depth_rig",
                    {
                        "model_schema_version": 1,
                        "model": "valid_depth_rig",
                        "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                        "limits": {"max_wheel_speed_rad_s": 25.0},
                        "sensors": {"front_depth": {"topic": "/depth_0/image"}},
                    },
                )
                for bad_w, bad_h in (
                    ("0", "480"),
                    ("4097", "480"),
                    ("640", "0"),
                    ("640", "2049"),
                    ("3000", "2000"),
                    ("abc", "480"),
                    ("6_40", "480"),
                    ("+640", "480"),
                    ("640", "-480"),
                ):
                    with self.subTest(dims=f"{bad_w}x{bad_h}"):
                        with self.assertRaises(RuntimeError):
                            mod._build_robot_nodes(
                                _base_launch_context(
                                    "valid_depth_rig",
                                    world,
                                    enable_depth="true",
                                    depth_source="d455",
                                    d455_depth_width=bad_w,
                                    d455_depth_height=bad_h,
                                )
                            )

    def test_review_adversarial_probes_single_slots_three_cams_tof_and_normalization(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_adversarial_probes_") as tmp:
            tmp_path = pathlib.Path(tmp)
            world = tmp_path / "world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">'
                '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                "</world></sdf>\n",
                encoding="utf-8",
            )

            # Probe: single_collide — front_depth uses default back_d455 ns & /depth_1/image while back_depth is absent.
            _write_synthetic_model(
                tmp_path,
                "single_collide",
                {
                    "model_schema_version": 1,
                    "model": "single_collide",
                    "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                    "limits": {"max_wheel_speed_rad_s": 25.0},
                    "sensors": {
                        "front_depth": {
                            "ros_ns": "back_d455",
                            "topic": "/depth_1/image",
                            "max_depth_m": 65.0,
                        }
                    },
                },
            )

            # Probe: single_cam_dev4 — single camera with device_id=4 disables slot 1 cleanly.
            _write_synthetic_model(
                tmp_path,
                "single_cam_dev4",
                {
                    "model_schema_version": 1,
                    "model": "single_cam_dev4",
                    "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                    "limits": {"max_wheel_speed_rad_s": 25.0},
                    "sensors": {
                        "camera_4": {
                            "sensor_id": 0,
                            "device_id": 4,
                            "topic": "/cam_main/image",
                        }
                    },
                },
            )

            # Probe: three_cams — 3 cameras must fail closed under GZS1 when cameras are enabled, but succeed under ROS 2.
            _write_synthetic_model(
                tmp_path,
                "three_cams",
                {
                    "model_schema_version": 1,
                    "model": "three_cams",
                    "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                    "limits": {"max_wheel_speed_rad_s": 25.0},
                    "sensors": {
                        "camera_0": {"sensor_id": 0, "device_id": 0, "topic": "/cam0/image"},
                        "camera_1": {"sensor_id": 1, "device_id": 1, "topic": "/cam1/image"},
                        "camera_2": {"sensor_id": 2, "device_id": 2, "topic": "/cam2/image"},
                    },
                },
            )

            # Probe: tof_short — non-D455 depth sensor keeps min_depth_m=0.15 m without 0.35 m clamping.
            _write_synthetic_model(
                tmp_path,
                "tof_short",
                {
                    "model_schema_version": 1,
                    "model": "tof_short",
                    "geometry": {"wheel_base_m": 0.5, "wheel_radius_m": 0.08},
                    "limits": {"max_wheel_speed_rad_s": 25.0},
                    "sensors": {
                        "front_depth": {
                            "model": "custom_tof",
                            "ros_ns": "short_tof",
                            "topic": "/short_tof/depth",
                            "min_depth_m": 0.15,
                            "max_depth_m": 4.0,
                        }
                    },
                },
            )

            with _load_launch_module(tmp_path) as mod:
                # 1. single_collide succeeds with enable_depth_1=False and no depth1_* params; also checks 65.0 m upper bound.
                sc_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "single_collide",
                        world,
                        enable_depth="true",
                        depth_source="d455",
                        d455_depth_width="0640",
                        d455_depth_height="0480",
                    )
                )
                sc_bp = _nodes_by_exec(sc_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(sc_bp["enable_depth_0"])
                self.assertFalse(sc_bp["enable_depth_1"])
                self.assertEqual(sc_bp["depth0_ros_ns"], "back_d455")
                self.assertEqual(sc_bp["depth0_gz_topic"], "/depth_1/image")
                self.assertNotIn("depth1_ros_ns", sc_bp)
                self.assertNotIn("depth1_gz_topic", sc_bp)
                self.assertEqual(sc_bp["depth_width"], 640)
                self.assertEqual(sc_bp["depth_height"], 480)
                rsp = _nodes_by_exec(sc_actions, "robot_state_publisher")[0]
                xacro_cmd = rsp.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("d455_depth_width:=640", xacro_cmd)
                self.assertIn("d455_depth_height:=480", xacro_cmd)

                # 2. single_cam_dev4 sets enable_camera_1=False and omits camera1_* params.
                c4_actions = mod._build_robot_nodes(
                    _base_launch_context("single_cam_dev4", world, transport_mode="gzs1", enable_cameras="true")
                )
                c4_bp = _nodes_by_exec(c4_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(c4_bp["enable_cameras"])
                self.assertTrue(c4_bp["enable_camera_0"])
                self.assertFalse(c4_bp["enable_camera_1"])
                self.assertEqual(c4_bp["camera0_device_id"], 4)
                self.assertEqual(c4_bp["camera0_topic"], "/cam_main/image")
                self.assertNotIn("camera1_device_id", c4_bp)
                self.assertNotIn("camera1_topic", c4_bp)

                # 3. three_cams fails closed under GZS1 ("gzs1" and "both") when cameras are enabled.
                for mode in ("gzs1", "both"):
                    with self.subTest(three_cams_mode=mode):
                        with self.assertRaises(RuntimeError):
                            mod._build_robot_nodes(
                                _base_launch_context("three_cams", world, transport_mode=mode, enable_cameras="true")
                            )
                # Under ROS 2 transport (no GZS1 link bridge), all 3 cameras bridge cleanly.
                ros2_3cam = mod._build_robot_nodes(
                    _base_launch_context("three_cams", world, transport_mode="ros2", enable_cameras="true")
                )
                cam_bridge_3 = _node_by_name(ros2_3cam, "robot_camera_bridge")
                self.assertEqual(len(cam_bridge_3.arguments), 6)

                # 4. tof_short preserves 0.15 m at both 320x240 and 848x480 without 0.35 m clamping.
                for w_str, h_str in (("320", "240"), ("848", "480")):
                    with self.subTest(tof_dims=f"{w_str}x{h_str}"):
                        tof_actions = mod._build_robot_nodes(
                            _base_launch_context(
                                "tof_short",
                                world,
                                enable_depth="true",
                                depth_source="d455",
                                d455_depth_width=w_str,
                                d455_depth_height=h_str,
                            )
                        )
                        tof_proc = _node_by_name(tof_actions, "short_tof_depth_processor").parameters[0]
                        self.assertAlmostEqual(tof_proc["min_depth_m"], 0.15, places=6)

                # 5. Trailing newline in ros_ns rejected (_ROS_NS_RE.fullmatch parity with C++).
                with self.assertRaises(RuntimeError):
                    mod._validate_ros_ns("front_d455\n", "ros_ns", "synthetic.yaml")

                # 6. Direct launch enable_depth:=true on non-depth model fails closed (analytic or d455).
                with self.assertRaises(RuntimeError):
                    mod._build_robot_nodes(
                        _base_launch_context("single_cam_dev4", world, enable_depth="true", depth_source="analytic")
                    )

    def test_ros2_transport_supports_rendered_depth_cameras_and_gripper(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_ros2_sensors_") as tmp:
            world = pathlib.Path(tmp) / "world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">'
                '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                "</world></sdf>\n",
                encoding="utf-8",
            )
            with _load_launch_module(MODELS_DIR) as mod:
                # lifter_amr with transport_mode=ros2 + enable_depth=true + depth_source=d455 wires D455 processors.
                lifter_ros2 = mod._build_robot_nodes(
                    _base_launch_context(
                        "lifter_amr",
                        world,
                        transport_mode="ros2",
                        enable_depth="true",
                        depth_source="d455",
                    )
                )
                self.assertEqual(_nodes_by_exec(lifter_ros2, "gazebo_sim_link_bridge_node"), [])
                self.assertEqual(len(_nodes_by_exec(lifter_ros2, "d455_depth_processor_node")), 2)
                _node_by_name(lifter_ros2, "d455_sensor_bridge")

                # tb3_pi_omx with transport_mode=ros2 + gripper + cameras + depth (auto realsense) succeeds.
                tb3_ros2 = mod._build_robot_nodes(
                    _base_launch_context(
                        "tb3_pi_omx",
                        world,
                        transport_mode="ros2",
                        enable_arm="true",
                        enable_gripper="true",
                        enable_cameras="true",
                        enable_depth="true",
                        depth_source="realsense",
                    )
                )
                self.assertEqual(_nodes_by_exec(tb3_ros2, "gazebo_sim_link_bridge_node"), [])
                self.assertEqual(len(_nodes_by_exec(tb3_ros2, "d455_depth_processor_node")), 1)
                _node_by_name(tb3_ros2, "robot_camera_bridge")
                rsp = _nodes_by_exec(tb3_ros2, "robot_state_publisher")[0]
                xacro_cmd = rsp.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("enable_gripper:=true", xacro_cmd)
                self.assertIn("enable_cameras:=true", xacro_cmd)

    def test_source_guards_for_parameterized_depth_relay_and_launch(self) -> None:
        relay_src = DEPTH_RELAY_CPP.read_text(encoding="utf-8")
        for param in ("depth0_ros_ns", "depth1_ros_ns", "depth0_gz_topic", "depth1_gz_topic", "depth_height"):
            self.assertIn(f'"{param}"', relay_src, f"DepthRelay.cpp missing parameter {param}")
        self.assertNotIn("msg->height != 480", relay_src)
        self.assertNotIn("info->height == 480u", relay_src)
        for locale_fn in ("std::isalpha", "std::isalnum", "std::isspace", "std::iscntrl"):
            self.assertNotIn(locale_fn, relay_src, f"DepthRelay.cpp must not use locale-dependent {locale_fn}")

        bridge_src = LINK_BRIDGE_CPP.read_text(encoding="utf-8")
        for param in ("enable_depth_0", "enable_depth_1", "enable_camera_0", "enable_camera_1"):
            self.assertIn(f'"{param}"', bridge_src, f"GazeboSimLinkBridge.cpp missing parameter {param}")
        for locale_fn in ("std::isalpha", "std::isalnum", "std::isspace", "std::iscntrl"):
            self.assertNotIn(locale_fn, bridge_src, f"GazeboSimLinkBridge.cpp must not use locale-dependent {locale_fn}")

        launch_src = LAUNCH_PY.read_text(encoding="utf-8")
        self.assertNotIn('"baseline_m": 0.095', launch_src)
        self.assertNotIn('"/camera_4/image@sensor_msgs/msg/Image[gz.msgs.Image"', launch_src)

    def test_trolley_cart_enable_camera_0_false_and_so101_jaw_mu(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            world = pathlib.Path(td) / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="w"/></sdf>', encoding="utf-8")
            with _load_launch_module(MODELS_DIR) as mod:
                # trolley_cart with enable_cameras=true and enable_camera_0=false disables only camera_0.
                cart_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="gzs1",
                        enable_cameras="true",
                        enable_camera_0="false",
                    )
                )
                bp = _nodes_by_exec(cart_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(bp["enable_cameras"])
                self.assertFalse(bp["enable_camera_0"])
                self.assertTrue(bp["enable_camera_1"])
                rsp_cart = _nodes_by_exec(cart_actions, "robot_state_publisher")[0]
                cart_xacro = rsp_cart.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("enable_cameras:=true", cart_xacro)
                self.assertIn("enable_camera_0:=false", cart_xacro)

                # tb3_pi_so101 forwards so101_jaw_mu:=0.3 to xacro.
                so_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "tb3_pi_so101",
                        world,
                        transport_mode="gzs1",
                        enable_arm="true",
                        enable_gripper="true",
                        so101_jaw_mu="0.3",
                    )
                )
                rsp_so = _nodes_by_exec(so_actions, "robot_state_publisher")[0]
                so_xacro = rsp_so.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("so101_jaw_mu:=0.3", so_xacro)

                # camera_advertise_host_slot_ports defaults True and forwards False for closed net on slot >= 1.
                self.assertTrue(bp["camera_advertise_host_slot_ports"])
                closed_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="gzs1",
                        enable_cameras="true",
                        sim_slot="2",
                        camera_advertise_host_slot_ports="false",
                    )
                )
                bp_closed = _nodes_by_exec(closed_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertEqual(bp_closed["sim_slot"], 2)
                self.assertFalse(bp_closed["camera_advertise_host_slot_ports"])

                # Profile mount overrides containing spaces and negative floats must stay quoted as one xacro argv token.
                import shlex
                ov_actions = mod._build_robot_nodes(
                    _base_launch_context(
                        "trolley_cart",
                        world,
                        transport_mode="gzs1",
                        wheel_base_m="0.288",
                        gear_ratio="1.3462",
                        lidar_0_mount_xyz="0.416663 -0.003633 0.135",
                        lidar_0_mount_yaw_rad="-1.581531",
                        camera_0_mount_xyz="0.410000 0.050000 0.162941",
                        camera_0_mount_rpy="0.040275 -0.831580 -0.044061",
                    )
                )
                rsp_ov = _nodes_by_exec(ov_actions, "robot_state_publisher")[0]
                ov_xacro_cmd = rsp_ov.parameters[0]["robot_description"].args[0].args[0]
                ov_argv = shlex.split("".join(ov_xacro_cmd))
                self.assertIn("wheel_base_m:=0.288", ov_argv)
                self.assertIn("lidar_0_mount_xyz:=0.416663 -0.003633 0.135", ov_argv)
                self.assertIn("camera_0_mount_rpy:=0.040275 -0.831580 -0.044061", ov_argv)
                self.assertNotIn("-0.003633", ov_argv)


if __name__ == "__main__":
    unittest.main()
