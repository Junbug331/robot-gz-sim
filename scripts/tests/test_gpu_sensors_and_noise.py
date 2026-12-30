#!/usr/bin/env python3
"""Unit tests for GPU sensors (2D/3D gpu_lidar, cameras, bumper contact), noise/drift, and deskew math."""
from __future__ import annotations

import contextlib
import importlib.util
import math
import pathlib
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET

import numpy as np

SIM_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = SIM_ROOT / "models"
COMMON_DIR = MODELS_DIR / "common"
BRIDGE_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
SCRIPTS_DIR = BRIDGE_DIR / "scripts"
LAUNCH_PY = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
RUN_SIM_SH = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
CHECK_CAM_PY = SIM_ROOT / "scripts" / "checks" / "check_camera_sensors.py"
CALIB_WORLD = SIM_ROOT / "worlds" / "basic" / "calibration_room.sdf"
GOLDEN_JSON = SIM_ROOT / "cpp" / "tests" / "golden_frames.json"

ALL_ROBOTS = (
    "lifter_amr",
    "trolley_cart",
    "dual_lidar_amr",
    "arm_amr",
    "compact_amr_wb474",
    "compact_amr_wb461",
    "generic_diff_drive",
)

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import gpu_lidar_swept_composer as glc  # noqa: E402
import gzs1_wire  # noqa: E402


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
def _load_launch_module():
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
            elif name == "ament_index_python.packages":
                mod.get_package_share_directory = lambda _pkg: str(BRIDGE_DIR)  # type: ignore[attr-defined]
            else:
                mod.__getattr__ = lambda _attr: _FakeAction  # type: ignore[method-assign]
            sys.modules[name] = mod

        spec = importlib.util.spec_from_file_location("generic_diff_drive_sim_gpu_test", LAUNCH_PY)
        assert spec and spec.loader
        launch_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_mod)
        launch_mod.MODELS_ROOT = str(MODELS_DIR)
        yield launch_mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


def _ray_square_room(x: float, y: float, yaw: float, phys_angles: np.ndarray, half_m: float = 4.9) -> np.ndarray:
    """Exact raycast from (x, y, yaw) against axis-aligned square walls at +/- half_m."""
    w_angles = yaw + phys_angles
    ca = np.cos(w_angles)
    sa = np.sin(w_angles)
    ranges = np.full(phys_angles.shape, np.inf, dtype=np.float64)
    for axis_pos, d in ((x, ca), (y, sa)):
        pos = d > 1e-9
        neg = d < -1e-9
        t_pos = np.where(pos, (half_m - axis_pos) / np.where(pos, d, 1.0), np.inf)
        t_neg = np.where(neg, (-half_m - axis_pos) / np.where(neg, d, -1.0), np.inf)
        ranges = np.minimum(ranges, np.minimum(t_pos, t_neg))
    return ranges.astype(np.float32)


def _square_wall_rms(
    scan: glc.ComposedScan,
    yaw_start: float,
    omega_applied: float,
    use_linear_time_inc: bool = False,
    half_m: float = 4.9,
) -> float:
    n = scan.ranges_m.size
    dur_s = max(0, scan.sim_end_ns - scan.sim_start_ns) * 1e-9
    time_inc = (dur_s / float(n - 1)) if n > 1 else 0.0
    errs = []
    for i in range(n):
        r = float(scan.ranges_m[i])
        if r <= 0.1:
            continue
        dt_s = (i * time_inc) if use_linear_time_inc else (int(scan.offsets_us[i]) * 1e-6)
        theta = yaw_start + omega_applied * dt_s
        dev_b = scan.angle_min_rad + i * scan.sweep_direction * scan.angle_increment_rad
        phys_b = -dev_b if (scan.sweep_direction < 0) else dev_b
        wx = r * math.cos(theta + phys_b)
        wy = r * math.sin(theta + phys_b)
        errs.append(min(abs(half_m - wx), abs(-half_m - wx), abs(half_m - wy), abs(-half_m - wy)))
    assert errs, "no valid ranges in scan"
    return math.sqrt(sum(e * e for e in errs) / len(errs))


class GpuSensorsAndNoiseTests(unittest.TestCase):
    def test_common_gpu_sensor_and_drift_xacros_pin_tags(self) -> None:
        gpu_lidar_xml = (COMMON_DIR / "gpu_lidar.urdf.xacro").read_text(encoding="utf-8")
        for token in (
            'name="gpu_lidar_2d"',
            'name="gpu_lidar_3d"',
            'type="gpu_lidar"',
            "<type>gaussian</type>",
            "<stddev>${range_noise_stddev}</stddev>",
            "<mean>${range_bias_mean}</mean>",
            "<frame_id>",
            "<vertical>",
        ):
            self.assertIn(token, gpu_lidar_xml, f"gpu_lidar.urdf.xacro missing {token}")

        bumper_xml = (COMMON_DIR / "bumper_contact.urdf.xacro").read_text(encoding="utf-8")
        for token in (
            'name="bumper_contact"',
            "enable:=false",
            'type="contact"',
            "<preserveFixedJoint>true</preserveFixedJoint>",
            "${name}_link_collision",
            "<topic>${topic}</topic>",
        ):
            self.assertIn(token, bumper_xml, f"bumper_contact.urdf.xacro missing {token}")
        # gz-sim-contact-system reads <topic> inside <contact>, not directly under <sensor>.
        self.assertRegex(bumper_xml, r"<contact>\s*<collision>\$\{name\}_link_collision</collision>\s*<topic>\$\{topic\}</topic>\s*</contact>")

        d455_xml = (COMMON_DIR / "realsense_d455.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("color_noise_stddev:=0.005", d455_xml)
        self.assertIn("infra_noise_stddev:=0.007", d455_xml)
        self.assertEqual(d455_xml.count("<dynamic_bias_stddev>"), 6)
        self.assertEqual(d455_xml.count("<dynamic_bias_correlation_time>"), 6)

        wt901_xml = (COMMON_DIR / "wt901_imu.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("enable_gz_imu_noise:=false", wt901_xml)
        self.assertEqual(wt901_xml.count("<dynamic_bias_stddev>"), 6)
        self.assertEqual(wt901_xml.count("<dynamic_bias_correlation_time>"), 6)

    def test_all_robots_declare_lidar_backend_and_bumper_args(self) -> None:
        for robot in ALL_ROBOTS:
            with self.subTest(robot=robot):
                text = (MODELS_DIR / robot / f"{robot}.urdf.xacro").read_text(encoding="utf-8")
                self.assertIn('name="lidar_backend" default="swept"', text)
                self.assertIn('name="gpu_lidar_sub_sweeps"', text)
                self.assertIn('name="enable_bumper_contact" default="false"', text)
                self.assertIn("../common/gpu_lidar.urdf.xacro", text)
                self.assertIn("../common/bumper_contact.urdf.xacro", text)
                self.assertIn("<xacro:gpu_lidar_2d", text)
                self.assertIn("<xacro:bumper_contact", text)

    def test_gzs1_lidar_encoder_matches_golden_frames(self) -> None:
        checked = gzs1_wire.verify_golden_json(str(GOLDEN_JSON))
        self.assertEqual(checked, 7)

    def test_2d_gpu_lidar_rolling_shutter_distortion_and_deskew_ccw(self) -> None:
        """Rotating flat wall at 1.0 rad/s: raw scan shows strong motion skew, deskewing flattens to < 5 mm."""
        cfg = glc.ComposerConfig(
            sensor_id=0,
            num_beams=811,
            fov_min_deg=-45.0,
            fov_max_deg=225.0,
            scan_rate_hz=15.0,
            sweep_direction=1,
            upside_down=False,
            sub_sweeps_per_rev=12,
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            seed=42,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(math.radians(-45.0), math.radians(225.0), 811)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        omega = 1.0
        dt_sub_ns = int(round(1e9 / (15.0 * 12)))
        composed = None
        for step in range(composer.active_captures):
            t_ns = 1_000_000_000 + step * dt_sub_ns
            yaw = omega * (step * dt_sub_ns * 1e-9)
            raw_r = _ray_square_room(0.0, 0.0, yaw, raw_angles, half_m=4.9)
            composed = composer.ingest_subscan(t_ns, raw_r, float(raw_angles[0]), raw_inc)
        assert composed is not None
        self.assertEqual(composed.offsets_us[0], 0)
        dur_us = int(composed.offsets_us[-1])
        self.assertGreaterEqual(dur_us, 45000)
        self.assertLessEqual(dur_us, 55000)

        rms_raw = _square_wall_rms(composed, yaw_start=0.0, omega_applied=0.0)
        rms_deskew_exact = _square_wall_rms(composed, yaw_start=0.0, omega_applied=omega, use_linear_time_inc=False)
        rms_deskew_linear = _square_wall_rms(composed, yaw_start=0.0, omega_applied=omega, use_linear_time_inc=True)
        self.assertGreater(rms_raw, 0.045, f"expected strong raw motion skew, got {rms_raw:.4f} m")
        self.assertLess(rms_deskew_exact, 0.002, f"exact offset deskew residual too high: {rms_deskew_exact:.4f} m")
        self.assertLess(rms_deskew_linear, 0.006, f"linear time_increment deskew residual too high: {rms_deskew_linear:.4f} m")

    def test_2d_gpu_lidar_cw_upside_down_and_sim_view_mask(self) -> None:
        """STL-27L CW upside-down 360-deg scanner with sim_view_deg mask deskews cleanly."""
        cfg = glc.ComposerConfig(
            sensor_id=0,
            num_beams=2160,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=10.0,
            sweep_direction=-1,
            upside_down=True,
            min_range_m=0.03,
            max_range_m=25.0,
            sub_sweeps_per_rev=10,
            sim_view_deg=(2.8, 181.0),
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            seed=99,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 2160.0), 2160)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        omega = 1.0
        dt_sub_ns = int(round(1e9 / (10.0 * 10)))
        composed = None
        for step in range(composer.active_captures):
            t_ns = 2_000_000_000 + step * dt_sub_ns
            yaw = omega * (step * dt_sub_ns * 1e-9)
            raw_r = _ray_square_room(0.0, 0.0, yaw, raw_angles, half_m=4.9)
            composed = composer.ingest_subscan(t_ns, raw_r, float(raw_angles[0]), raw_inc)
        assert composed is not None
        valid_frac = float(np.count_nonzero(composed.ranges_m > 0.0)) / 2160.0
        self.assertGreater(valid_frac, 0.45)
        self.assertLess(valid_frac, 0.55)
        rms_raw = _square_wall_rms(composed, yaw_start=0.0, omega_applied=0.0)
        rms_deskew_linear = _square_wall_rms(composed, yaw_start=0.0, omega_applied=omega, use_linear_time_inc=True)
        self.assertGreater(rms_raw, 0.05)
        self.assertLess(rms_deskew_linear, 0.010)

    def test_thermal_range_bias_drift_is_nonzero_and_bounded(self) -> None:
        rng = np.random.default_rng(7)
        bias = 0.0
        samples = []
        for _ in range(500):
            bias = glc.step_ou_bias(bias, rw_std=0.001, corr_time_s=60.0, dt_s=1.0 / 15.0, z=float(rng.standard_normal()))
            samples.append(bias)
        arr = np.asarray(samples)
        self.assertGreater(float(np.std(arr)), 1e-4)
        self.assertLess(float(np.max(np.abs(arr))), 0.05)

    def test_ogre2_cube_seam_despiker_removes_single_texel_glitches_but_keeps_edges(self) -> None:
        raw = np.full(811, 4.90, dtype=np.float32)
        # Inject OGRE2 3-face boundary single-texel spikes at 270, 540, 810.
        raw[270] = 4.32
        raw[540] = 5.77
        raw[810] = 5.48
        # Inject a genuine 4-beam foreground pole obstacle at 1.80 m.
        raw[100:104] = 1.80
        cleaned = glc._despike_gpu_seam_glitches(raw)
        self.assertAlmostEqual(float(cleaned[270]), 4.90, places=3)
        self.assertAlmostEqual(float(cleaned[540]), 4.90, places=3)
        self.assertAlmostEqual(float(cleaned[810]), 4.90, places=3)
        # Foreground obstacle must remain untouched.
        for idx in range(100, 104):
            self.assertAlmostEqual(float(cleaned[idx]), 1.80, places=3)

    def test_3d_pointcloud_rolling_shutter_stitching_and_deskew(self) -> None:
        """16-ring 3D GPU LiDAR sub-sweeps stitched over a 1.0 rad/s spin deskew back to flat walls."""
        az = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        elev = np.linspace(math.radians(-15.0), math.radians(15.0), 16)
        omega = 1.0
        k = 10
        sub_clouds = []
        for m in range(k):
            t_ns = m * 10_000_000  # 10 ms spacing over 90 ms
            yaw = omega * (t_ns * 1e-9)
            r2d = _ray_square_room(0.0, 0.0, yaw, az, half_m=4.9)
            pts_list = []
            for el in elev:
                ce = math.cos(el)
                se = math.sin(el)
                x = r2d * np.cos(az)
                y = r2d * np.sin(az)
                z = (r2d / max(ce, 0.1)) * se
                pts_list.append(np.column_stack((x, y, z)))
            sub_clouds.append((t_ns, np.vstack(pts_list).astype(np.float32)))

        stitched, t0, t1 = glc.stitch_3d_pointcloud_sectors(sub_clouds)
        self.assertEqual(t0, 0)
        self.assertEqual(t1, 90_000_000)
        self.assertEqual(stitched.shape[1], 4)
        self.assertGreater(stitched.shape[0], 5000)

        # Raw undeskewed XY vs deskewed XY using per-point time column.
        x, y, dt = stitched[:, 0], stitched[:, 1], stitched[:, 3]
        raw_err = np.minimum.reduce((np.abs(4.9 - x), np.abs(-4.9 - x), np.abs(4.9 - y), np.abs(-4.9 - y)))
        c = np.cos(omega * dt)
        s = np.sin(omega * dt)
        xw = c * x - s * y
        yw = s * x + c * y
        de_err = np.minimum.reduce((np.abs(4.9 - xw), np.abs(-4.9 - xw), np.abs(4.9 - yw), np.abs(-4.9 - yw)))
        self.assertGreater(float(np.sqrt(np.mean(raw_err ** 2))), 0.08)
        self.assertLess(float(np.sqrt(np.mean(de_err ** 2))), 0.003)

    def test_launch_wiring_gpu_lidar_and_bumper_contact(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_gpu_lidar_test_") as tmp:
            world = pathlib.Path(tmp) / "plain_world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">\n'
                '  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>\n'
                "</world></sdf>\n",
                encoding="utf-8",
            )
            self_closing_world = pathlib.Path(tmp) / "self_closing.sdf"
            self_closing_world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                sc_patched = pathlib.Path(mod._ensure_world_plugins(str(self_closing_world), need_sensors=True, need_contact=True))
                sc_text = sc_patched.read_text(encoding="utf-8")
                self.assertIn("gz-sim-sensors-system", sc_text)
                self.assertIn("gz-sim-contact-system", sc_text)
                self.assertIn("</world>", sc_text)
                sc_patched.unlink(missing_ok=True)
                ctx = {
                    "world": str(world),
                    "headless": "true",
                    "robot": "lifter_amr",
                    "sim_seed": "42",
                    "transport_mode": "both",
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
                    "enable_lidar_1": "true",
                    "lidar_backend": "gpu_lidar",
                    "gpu_lidar_sub_sweeps": "12",
                    "enable_bumper_contact": "true",
                    "enable_arm": "false",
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
                actions = mod._build_robot_nodes(ctx)

                # Patched world must contain BOTH gz-sim-sensors-system (ogre2) and gz-sim-contact-system.
                gz_procs = [a for a in actions if isinstance(a, _FakeAction) and isinstance(a.kwargs.get("cmd"), list) and "gz" in a.kwargs["cmd"]]
                self.assertEqual(len(gz_procs), 1)
                patched_world = pathlib.Path(gz_procs[0].kwargs["cmd"][-1])
                patched_text = patched_world.read_text(encoding="utf-8")
                self.assertIn("gz-sim-sensors-system", patched_text)
                self.assertIn("<render_engine>ogre2</render_engine>", patched_text)
                self.assertIn("gz-sim-contact-system", patched_text)
                self.assertIn("libContactMonitorPlugin.so", patched_text)
                self.assertIn("gazebo_sim::ContactMonitorPlugin", patched_text)
                # gz-sim-contact-system must load AFTER gz-sim-user-commands-system so dynamically spawned sensors register in EachNew.
                self.assertGreater(
                    patched_text.index("gz-sim-contact-system"),
                    patched_text.index("gz-sim-user-commands-system"),
                )
                patched_world.unlink(missing_ok=True)

                # Xacro receives lidar_backend:=gpu_lidar, gpu_lidar_sub_sweeps:=12, enable_bumper_contact:=true.
                rsp = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
                xacro_cmd = rsp.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("lidar_backend:=gpu_lidar", xacro_cmd)
                self.assertIn("gpu_lidar_sub_sweeps:=12", xacro_cmd)
                self.assertIn("enable_bumper_contact:=true", xacro_cmd)

                # Bridge disables SweptLidar sockets under gpu_lidar so no unused ports are bound; composer binds 26560 & 26561.
                bridge = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertFalse(bridge.parameters[0]["enable_lidar_0"])
                self.assertFalse(bridge.parameters[0]["enable_lidar_1"])
                self.assertNotIn("lidar0_port", bridge.parameters[0])
                self.assertNotIn("lidar1_port", bridge.parameters[0])

                raw_bridge = [a for a in actions if isinstance(a, _FakeNode) and a.name == "gpu_lidar_raw_bridge"][0]
                self.assertIn("/lidar_0/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan", raw_bridge.arguments)
                self.assertIn("/lidar_1/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan", raw_bridge.arguments)

                composers = [
                    a for a in actions
                    if isinstance(a, _FakeAction)
                    and isinstance(a.kwargs.get("cmd"), list)
                    and any("gpu_lidar_swept_composer.py" in str(x) for x in a.kwargs["cmd"])
                ]
                self.assertEqual(len(composers), 2)
                self.assertIn("26560", composers[0].kwargs["cmd"])
                self.assertIn("26561", composers[1].kwargs["cmd"])

                # Invalid lidar_backend fails closed.
                bad_ctx = dict(ctx, lidar_backend="invalid_backend")
                with self.assertRaises(RuntimeError):
                    mod._build_robot_nodes(bad_ctx)

    def test_run_gazebo_sim_cli_lidar_backend_and_bumper_flags(self) -> None:
        # Invalid --lidar-backend exits 2 cleanly.
        bad = subprocess.run(
            ["bash", str(RUN_SIM_SH), "--dry-run", "--gpu", "cpu", "--robot", "lifter_amr", "--lidar-backend", "bogus"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(bad.returncode, 2)
        self.assertIn("unsupported --lidar-backend", bad.stderr)

        # --lidar-backend gpu_lidar --enable-bumper-contact --dry-run --gpu cpu passes env vars cleanly.
        ok = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--dry-run", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "calibration_room.sdf",
                "--lidar-backend", "gpu_lidar", "--enable-bumper-contact",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(ok.returncode, 0, ok.stderr)
        self.assertIn("GAZEBO_SIM_LIDAR_BACKEND=gpu_lidar", ok.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_BUMPER_CONTACT=1", ok.stdout)

    def test_xacro_expansion_gpu_lidar_and_3d_and_bumper_when_xacro_available(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on host (verified in ROS 2 container)")

        with tempfile.TemporaryDirectory(prefix="gpu_sensors_xacro_") as tmp:
            tmp_path = pathlib.Path(tmp)
            # 1. lifter_amr with gpu_lidar + bumper contact
            proc = subprocess.run(
                [
                    xacro_bin,
                    str(MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro"),
                    "lidar_backend:=gpu_lidar",
                    "gpu_lidar_sub_sweeps:=12",
                    "enable_bumper_contact:=true",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            urdf_path = tmp_path / "lifter_gpu.urdf"
            urdf_path.write_text(proc.stdout, encoding="utf-8")
            root = ET.fromstring(proc.stdout)
            self.assertEqual(len(root.findall(".//plugin[@filename='libSweptLidarPlugin.so']")), 0)
            gpu_sensors = root.findall(".//sensor[@type='gpu_lidar']")
            self.assertEqual(len(gpu_sensors), 2)
            contact_sensors = root.findall(".//sensor[@type='contact']")
            self.assertEqual(len(contact_sensors), 1)
            cam_check = subprocess.run(
                [sys.executable, "-B", str(CHECK_CAM_PY), "--world", str(CALIB_WORLD), "--urdf", str(urdf_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(cam_check.returncode, 0, cam_check.stderr)
            self.assertIn("gpu_lidar_0(gpu_lidar)", cam_check.stdout)
            self.assertIn("gpu_lidar_1(gpu_lidar)", cam_check.stdout)

            # 2. generic_diff_drive full-circle gpu_lidar + bumper contact expansion
            proc_gen = subprocess.run(
                [
                    xacro_bin,
                    str(MODELS_DIR / "generic_diff_drive" / "generic_diff_drive.urdf.xacro"),
                    "lidar_backend:=gpu_lidar",
                    "enable_bumper_contact:=true",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_gen.returncode, 0, proc_gen.stderr)
            root_gen = ET.fromstring(proc_gen.stdout)
            self.assertEqual(len(root_gen.findall(".//sensor[@type='gpu_lidar']")), 1)
            self.assertEqual(len(root_gen.findall(".//sensor[@type='contact']")), 1)

            # 3. Reusable 3D GPU LiDAR 16-ch test expansion
            test_3d_xacro = tmp_path / "test_3d.urdf.xacro"
            test_3d_xacro.write_text(
                f'<?xml version="1.0"?>\n'
                f'<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test_3d">\n'
                f'  <xacro:include filename="{COMMON_DIR / "gpu_lidar.urdf.xacro"}"/>\n'
                f'  <link name="base_link"/>\n'
                f'  <xacro:gpu_lidar_3d name="vlp16" parent="base_link" vertical_samples="16"/>\n'
                f'</robot>\n',
                encoding="utf-8",
            )
            proc3d = subprocess.run([xacro_bin, str(test_3d_xacro)], capture_output=True, text=True, check=False)
            self.assertEqual(proc3d.returncode, 0, proc3d.stderr)
            root3d = ET.fromstring(proc3d.stdout)
            s3d = root3d.find(".//sensor[@type='gpu_lidar']")
            assert s3d is not None
            self.assertEqual(s3d.findtext(".//vertical/samples"), "16")
            self.assertEqual(s3d.findtext(".//horizontal/samples"), "1024")

    def test_gpu_lidar_continuous_se2_reprojection_at_86deg_s_and_1mps(self) -> None:
        """With 100 Hz pose history, 10-sub-sweep GPU LiDAR produces continuous < 2 mm deskew at 86 deg/s + 1 m/s."""
        cfg = glc.ComposerConfig(
            sensor_id=0,
            num_beams=720,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=10.0,
            sweep_direction=-1,
            upside_down=True,
            sub_sweeps_per_rev=10,
            mount_x_m=0.416,
            mount_y_m=0.0,
            mount_yaw_rad=0.0,
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            seed=123,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 720.0), 720)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        omega = 1.50  # 86 deg/s
        vx_w = 0.60
        vy_w = 0.20

        t0_ns = 1_000_000_000
        for k in range(16):
            t_ns = t0_ns + k * 10_000_000
            t_s = k * 0.01
            bx = vx_w * t_s
            by = vy_w * t_s
            byaw = omega * t_s
            c_b = math.cos(byaw)
            s_b = math.sin(byaw)
            vx_b = c_b * vx_w + s_b * vy_w
            vy_b = -s_b * vx_w + c_b * vy_w
            composer.ingest_pose(t_ns, bx, by, byaw, vx_b, vy_b, omega)

        dt_sub_ns = 10_000_000
        composed = None
        for step in range(composer.active_captures):
            t_ns = t0_ns + step * dt_sub_ns
            t_s = step * 0.01
            byaw = omega * t_s
            lx = vx_w * t_s + cfg.mount_x_m * math.cos(byaw)
            ly = vy_w * t_s + cfg.mount_x_m * math.sin(byaw)
            raw_r = _ray_square_room(lx, ly, byaw, raw_angles, half_m=4.9)
            composed = composer.ingest_subscan(t_ns, raw_r, float(raw_angles[0]), raw_inc)
        assert composed is not None
        diffs = np.diff(composed.offsets_us)
        self.assertTrue(np.all(diffs >= 0))
        self.assertLessEqual(int(diffs.max()), 200)

        errs = []
        for i in range(composed.ranges_m.size):
            r = float(composed.ranges_m[i])
            if r <= 0.1:
                continue
            dt_s = int(composed.offsets_us[i]) * 1e-6
            byaw = omega * dt_s
            lx = vx_w * dt_s + cfg.mount_x_m * math.cos(byaw)
            ly = vy_w * dt_s + cfg.mount_x_m * math.sin(byaw)
            dev_b = composed.angle_min_rad + i * composed.sweep_direction * composed.angle_increment_rad
            phys_b = -dev_b
            wx = lx + r * math.cos(byaw + phys_b)
            wy = ly + r * math.sin(byaw + phys_b)
            errs.append(min(abs(4.9 - wx), abs(-4.9 - wx), abs(4.9 - wy), abs(-4.9 - wy)))
        rms_cont = math.sqrt(sum(e * e for e in errs) / len(errs))
        self.assertLess(rms_cont, 0.002, f"continuous SE(2) GPU LiDAR deskew residual too high: {rms_cont:.4f} m")

    def test_gpu_lidar_edge_stray_physical_intensity_period_jitter_and_ghosts(self) -> None:
        """GPU LiDAR composer parity: edge stray, physical intensity scaling, period jitter, and world-anchored ghosts."""
        with tempfile.TemporaryDirectory(prefix="gpu_lidar_parity_") as td:
            ghost_log = pathlib.Path(td) / "ghosts.jsonl"
            cfg = glc.ComposerConfig(
                sensor_id=0,
                num_beams=360,
                fov_min_deg=-180.0,
                fov_max_deg=180.0,
                scan_rate_hz=10.0,
                sweep_direction=1,
                upside_down=False,
                sub_sweeps_per_rev=1,
                range_bias_rw_std=0.0,
                range_noise_per_m=0.0,
                heavy_tail_prob=0.0,
                burst_dropout_prob=0.0,
                edge_stray_prob=1.0,
                edge_stray_jump_m=0.25,
                edge_stray_offset_min_m=0.15,
                edge_stray_offset_max_m=0.40,
                beam_angle_jitter_rad=0.001,
                period_jitter_std_s=0.0005,
                normal_intensity=1000.0,
                physical_intensity_scaling=True,
                lone_ghost_rate_per_scan=0.0,
                lone_ghost_intensity=46500.0,
                ghost_log_path=str(ghost_log),
                seed=77,
            )
            composer = glc.RollingShutterLidarComposer(cfg)
            raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
            raw_inc = float(raw_angles[1] - raw_angles[0])
            raw = np.full(360, 5.0, dtype=np.float32)
            raw[90:120] = 1.5

            composer.ingest_pose(1_000_000_000, 0.0, 0.0, 0.0)
            self.assertTrue(composer.enqueue_ghost_command("mode=beam range=1.20 bearing_deg=0.0 sweeps=2 tag=test_g"))
            scan1 = composer.ingest_subscan(1_000_000_000, raw, float(raw_angles[0]), raw_inc)
            assert scan1 is not None

            near_int = float(np.median(scan1.intensities[95:115]))
            far_int = float(np.median(scan1.intensities[200:260]))
            self.assertGreater(near_int, far_int * 1.5)
            self.assertTrue(np.all((scan1.ranges_m > 0.0) == (scan1.intensities > 0.0)))

            self.assertAlmostEqual(float(scan1.ranges_m[180]), 1.20, places=2)
            self.assertAlmostEqual(float(scan1.intensities[180]), 46500.0, places=0)

            edge_vals = [float(scan1.ranges_m[k]) for k in (89, 90, 119, 120)]
            self.assertTrue(any(abs(v - 1.5) > 0.10 and abs(v - 5.0) > 0.10 for v in edge_vals))

            composer.ingest_pose(1_100_000_000, 0.20, 0.0, 0.0)
            scan2 = composer.ingest_subscan(1_100_000_000, raw, float(raw_angles[0]), raw_inc)
            assert scan2 is not None
            self.assertAlmostEqual(float(scan2.ranges_m[180]), 1.00, places=2)

            periods = [scan1.scan_period_s, scan2.scan_period_s]
            for k in range(3, 8):
                composer.ingest_pose(1_000_000_000 + k * 100_000_000, 0.20, 0.0, 0.0)
                sk = composer.ingest_subscan(1_000_000_000 + k * 100_000_000, raw, float(raw_angles[0]), raw_inc)
                assert sk is not None
                periods.append(sk.scan_period_s)
            self.assertGreater(float(np.std(periods)), 1e-5)

            composer.close()
            lines = [ln for ln in ghost_log.read_text(encoding="utf-8").splitlines() if ln.strip()]
            self.assertEqual(len(lines), 2)
            self.assertIn('"tag":"test_g"', lines[0])

    def test_gpu_lidar_finite_spot_edge_parity_default_off_and_persistence(self) -> None:
        """GPU LiDAR composer parity for finite-spot edge artifacts: default OFF, SHORT+BETWEEN, persistence."""
        base_kw = dict(
            sensor_id=0,
            num_beams=271,
            fov_min_deg=-45.0,
            fov_max_deg=45.0,
            scan_rate_hz=15.0,
            sweep_direction=1,
            upside_down=False,
            sub_sweeps_per_rev=1,
            range_noise_std_m=0.0,
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            seed=1398228304,
        )
        raw_angles = np.linspace(math.radians(-45.0), math.radians(45.0), 271)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(271, 5.0, dtype=np.float32)
        raw[100:115] = 0.50  # near wheel
        raw[200:215] = 2.50  # far box

        c_def = glc.RollingShutterLidarComposer(glc.ComposerConfig(**base_kw))
        c_off = glc.RollingShutterLidarComposer(glc.ComposerConfig(edge_spot_enabled=False, **base_kw))
        c_on = glc.RollingShutterLidarComposer(glc.ComposerConfig(edge_spot_enabled=True, **base_kw))

        n_short = 0
        n_between = 0
        m11 = 0
        m10 = 0
        prev_fired = False
        for k in range(250):
            ts = 1_000_000_000 + k * 66_666_667
            s_def = c_def.ingest_subscan(ts, raw, float(raw_angles[0]), raw_inc)
            s_off = c_off.ingest_subscan(ts, raw, float(raw_angles[0]), raw_inc)
            s_on = c_on.ingest_subscan(ts, raw, float(raw_angles[0]), raw_inc)
            assert s_def is not None and s_off is not None and s_on is not None
            np.testing.assert_array_equal(s_def.ranges_m, s_off.ranges_m)
            # Far outside edges must stay clean.
            self.assertTrue(np.all(s_on.ranges_m[:90] == 5.0))
            self.assertTrue(np.all(s_on.ranges_m[125:190] == 5.0))
            # Far 2.5 m box additive walk never teleports below 2.10 m.
            self.assertGreaterEqual(float(s_on.ranges_m[198:200].min()), 2.09)
            self.assertGreaterEqual(float(s_on.ranges_m[215:217].min()), 2.09)
            r115 = float(s_on.ranges_m[115])
            fired = r115 != 5.0
            if fired:
                if r115 < 0.49:
                    n_short += 1
                elif 0.51 < r115 < 4.95:
                    n_between += 1
            if k > 0 and prev_fired:
                if fired:
                    m11 += 1
                else:
                    m10 += 1
            prev_fired = fired

        self.assertGreater(n_short, 10)
        self.assertGreater(n_between, 15)
        self.assertGreater(m11 + m10, 30)
        self.assertGreater(m11 / float(m11 + m10), 0.70)

    def test_realism_presets_wire_gpu_lidar_and_gpu_depth_params(self) -> None:
        """--realism standard & high must forward ALL realism flags to gpu_lidar composer & d455 processor."""
        with tempfile.TemporaryDirectory(prefix="launch_gpu_realism_") as tmp:
            world = pathlib.Path(tmp) / "plain_world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                for level, exp_edge_noise, exp_glare, exp_beam_jit in (
                    ("standard", 0.015, 0.015, "0.00087"),
                    ("high", 0.035, 0.05, "0.0012"),
                ):
                    ctx = {
                        "world": str(world),
                        "headless": "true",
                        "robot": "lifter_amr",
                        "sim_seed": "42",
                        "transport_mode": "gzs1",
                        "sim_backend": "cli",
                        "enable_sim_clock": "false",
                        "enable_depth": "true",
                        "enable_gpu_depth": "true",
                        "depth_source": "d455",
                        "enable_cameras": "false",
                        "camera_width": "640",
                        "camera_height": "360",
                        "camera_fps": "30",
                        "publish_odom_tf": "true",
                        "enable_wt901_imu": "true",
                        "d455_depth_width": "848",
                        "d455_depth_height": "480",
                        "d455_depth_fps": "30",
                        "d455_color_width": "848",
                        "d455_color_height": "480",
                        "d455_color_fps": "30",
                        "enable_lidar_1": "false",
                        "lidar_backend": "gpu_lidar",
                        "gpu_lidar_sub_sweeps": "10",
                        "realism": level,
                        "enable_bumper_contact": "false",
                        "enable_arm": "false",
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
                    actions = mod._build_robot_nodes(ctx)
                    composers = [
                        a for a in actions
                        if isinstance(a, _FakeAction)
                        and isinstance(a.kwargs.get("cmd"), list)
                        and any("gpu_lidar_swept_composer.py" in str(x) for x in a.kwargs["cmd"])
                    ]
                    self.assertEqual(len(composers), 1)
                    cmd = composers[0].kwargs["cmd"]
                    self.assertIn("--physical-intensity-scaling", cmd)
                    self.assertEqual(cmd[cmd.index("--beam-angle-jitter-rad") + 1], exp_beam_jit)
                    self.assertGreater(float(cmd[cmd.index("--edge-stray-prob") + 1]), 0.0)
                    if level == "standard":
                        # Commit 67f64f5 moved lifter_amr standard from scalar multipath_behind_prob to a range table.
                        self.assertEqual(float(cmd[cmd.index("--multipath-behind-prob") + 1]), 0.0)
                        lib_dir = str(SIM_ROOT / "scripts" / "lib")
                        if lib_dir not in sys.path:
                            sys.path.insert(0, lib_dir)
                        import realism_presets as rp
                        std_ov = rp.resolve_realism_overrides("standard", "lifter_amr")
                        self.assertTrue(std_ov.get("lidar_multipath_behind_range_table", "").strip())
                    else:
                        self.assertGreater(float(cmd[cmd.index("--multipath-behind-prob") + 1]), 0.0)
                    self.assertGreater(float(cmd[cmd.index("--grazing-noise-scale-m") + 1]), 0.0)
                    self.assertGreater(float(cmd[cmd.index("--period-jitter-std-s") + 1]), 0.0)

                    raw_bridge = [a for a in actions if isinstance(a, _FakeNode) and a.name == "gpu_lidar_raw_bridge"][0]
                    self.assertIn("/gazebo_sim/fault/lidar_ghost@std_msgs/msg/String[gz.msgs.StringMsg", raw_bridge.arguments)
                    self.assertIn("/gazebo_sim/ground_truth@std_msgs/msg/String[gz.msgs.StringMsg", raw_bridge.arguments)

                    d455_nodes = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "d455_depth_processor_node"]
                    self.assertGreaterEqual(len(d455_nodes), 1)
                    dparams = d455_nodes[0].parameters[0]
                    self.assertAlmostEqual(float(dparams["edge_noise_std_m"]), exp_edge_noise, places=5)
                    self.assertAlmostEqual(float(dparams["glare_dropout_prob"]), exp_glare, places=5)
                    self.assertGreater(float(dparams["edge_dropout_prob"]), 0.0)
                    self.assertGreater(float(dparams["far_dropout_prob"]), 0.0)

    def test_gpu_lidar_multipath_behind_obstacle_parity_and_zero_rng_when_disabled(self) -> None:
        """GPU apply_multipath_behind_pass & composer must match C++ behind-wall bounce physics and zero-RNG disabled."""
        import gpu_lidar_realism as glr
        import gpu_lidar_swept_composer as glc

        rng_a = np.random.default_rng(12345)
        rng_b = np.random.default_rng(12345)
        r_off = np.array([2.5, 0.0, 3.0, 4.0], dtype=np.float32)
        i_off = np.array([10000.0, 0.0, 10000.0, 10000.0], dtype=np.float32)
        glr.apply_multipath_behind_pass(r_off, i_off, 0.05, 25.0, 0.0, 0.60, 2.60, 0.72, 200.0, rng_a)
        self.assertEqual(float(rng_a.random()), float(rng_b.random()))
        self.assertTrue(np.allclose(r_off, [2.5, 0.0, 3.0, 4.0]))

        cfg = glc.ComposerConfig(
            sensor_id=0,
            num_beams=811,
            fov_min_deg=-45.0,
            fov_max_deg=225.0,
            scan_rate_hz=15.0,
            sub_sweeps_per_rev=1,
            min_range_m=0.05,
            max_range_m=10.0,
            range_noise_std_m=0.0,
            range_noise_per_m=0.0,
            range_bias_rw_std=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            multipath_behind_prob=0.50,
            multipath_behind_min_m=0.60,
            multipath_behind_max_m=2.60,
            multipath_intensity_scale=0.72,
            normal_intensity=10000.0,
            seed=20261218,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(math.radians(-45.0), math.radians(225.0), 811)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(811, 3.0, dtype=np.float32)
        raw[0] = np.inf
        raw[1] = 9.8
        composer.ingest_pose(1_000_000_000, 0.0, 0.0, 0.0)
        scan = composer.ingest_subscan(1_000_000_000, raw, float(raw_angles[0]), raw_inc)
        assert scan is not None
        self.assertEqual(float(scan.ranges_m[0]), 0.0)
        self.assertEqual(float(scan.intensities[0]), 0.0)
        self.assertAlmostEqual(float(scan.ranges_m[1]), 9.8, places=4)
        self.assertAlmostEqual(float(scan.intensities[1]), 10000.0, places=1)
        tail = scan.ranges_m[2:]
        tint = scan.intensities[2:]
        jumped = tail > 3.001
        self.assertGreater(int(np.sum(jumped)), 320)
        self.assertLess(int(np.sum(jumped)), 480)
        deltas = tail[jumped] - 3.0
        self.assertTrue(np.all((deltas >= 0.599) & (deltas <= 2.601)))
        self.assertTrue(np.allclose(tint[jumped], 7200.0, atol=1.0))
        self.assertTrue(np.allclose(tint[~jumped], 10000.0, atol=1.0))
        composer.close()

    def test_gpu_lidar_phase_offset_and_tim571_intensity_decay(self) -> None:
        raw_angles = np.linspace(math.radians(-45.0), math.radians(225.0), 811)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(811, 3.0, dtype=np.float32)
        dt_sub_ns = int(round(1e9 / (15.0 * 10)))

        cfg0 = glc.ComposerConfig(
            sensor_id=0, num_beams=811, fov_min_deg=-45.0, fov_max_deg=225.0,
            scan_rate_hz=15.0, sub_sweeps_per_rev=10, range_noise_std_m=0.0,
            range_noise_per_m=0.0, range_bias_rw_std=0.0, heavy_tail_prob=0.0,
            burst_dropout_prob=0.0, normal_intensity=11800.0,
            physical_intensity_scaling=True, intensity_range_atten_k=0.008,
            scan_phase_offset_ns=0, seed=42,
        )
        cfg1 = glc.ComposerConfig(
            sensor_id=1, num_beams=811, fov_min_deg=-45.0, fov_max_deg=225.0,
            scan_rate_hz=15.0, sub_sweeps_per_rev=10, range_noise_std_m=0.0,
            range_noise_per_m=0.0, range_bias_rw_std=0.0, heavy_tail_prob=0.0,
            burst_dropout_prob=0.0, normal_intensity=11800.0,
            physical_intensity_scaling=True, intensity_range_atten_k=0.008,
            scan_phase_offset_ns=14_000_000, seed=43,
        )
        c0 = glc.RollingShutterLidarComposer(cfg0)
        c1 = glc.RollingShutterLidarComposer(cfg1)
        t_first_0, t_first_1, scan0 = None, None, None
        for step in range(20):
            t_ns = 1_000_000_000 + step * dt_sub_ns
            s0 = c0.ingest_subscan(t_ns, raw, float(raw_angles[0]), raw_inc)
            s1 = c1.ingest_subscan(t_ns, raw, float(raw_angles[0]), raw_inc)
            if s0 is not None and t_first_0 is None:
                t_first_0 = s0.sim_start_ns
                scan0 = s0
            if s1 is not None and t_first_1 is None:
                t_first_1 = s1.sim_start_ns
        assert t_first_0 is not None and t_first_1 is not None and scan0 is not None
        # 14 ms offset on 10 sub-sweeps/rev (6.67 ms each) skips 2 sub-sweeps = +13.33 ms phase shift.
        phase_ms = (t_first_1 - t_first_0) * 1e-6
        self.assertGreaterEqual(phase_ms, 12.0)
        self.assertLessEqual(phase_ms, 15.0)
        # Physical intensity at 3.0 m perpendicular hit with k=0.008: 11800 / (1 + 0.008*9) ~= 11007.
        med_i = float(np.median(scan0.intensities[scan0.ranges_m > 0.1]))
        self.assertGreater(med_i, 9500.0)
        self.assertLess(med_i, 11800.0)
        c0.close()
        c1.close()

    def test_gpu_lidar_upside_down_ros_laserscan_physical_bearings(self) -> None:
        """ROS 2 LaserScan emitted for upside_down LiDARs uses ascending physical bearings while SWPT/GZS1 stays raw."""
        # 1. CCW upside_down (arm_amr: fov=[-45, +225], 271 beams, 1 deg step, sweep=+1)
        ranges_ccw = np.full(271, 5.0, dtype=np.float32)
        intens_ccw = np.full(271, 200.0, dtype=np.float32)
        # dev_bearing = -30 deg (index 15) -> phys_bearing = +30 deg!
        ranges_ccw[15] = 1.25
        intens_ccw[15] = 900.0
        scan_ccw = glc.ComposedScan(
            sensor_id=0, frame_id="lidar_0_link", sim_start_ns=1_000_000_000, sim_end_ns=1_050_000_000,
            angle_min_rad=math.radians(-45.0), angle_increment_rad=math.radians(1.0), sweep_direction=1,
            range_min_m=0.05, range_max_m=25.0, scan_period_s=1.0 / 15.0,
            ranges_m=ranges_ccw, intensities=intens_ccw, offsets_us=np.zeros(271, dtype=np.int32),
            active_range_bias_m=0.0,
        )
        ros_ccw = glc.build_ros_laserscan_fields(scan_ccw, upside_down=True)
        self.assertAlmostEqual(ros_ccw["angle_min"], math.radians(-225.0), places=5)
        self.assertAlmostEqual(ros_ccw["angle_max"], math.radians(45.0), places=5)
        self.assertGreater(ros_ccw["angle_increment"], 0.0)
        # Physical +30 deg is index 255 in [-225, +45]; physical -30 deg is index 195.
        self.assertAlmostEqual(ros_ccw["ranges"][255], 1.25, places=3)
        self.assertAlmostEqual(ros_ccw["intensities"][255], 900.0, places=1)
        self.assertAlmostEqual(ros_ccw["ranges"][195], 5.0, places=3)

        # 2. CW upside_down (trolley_cart: fov=[-180, +180], 360 beams, 1 deg step, sweep=-1)
        ranges_cw = np.full(360, 6.0, dtype=np.float32)
        intens_cw = np.full(360, 200.0, dtype=np.float32)
        # dev(270) = +180 - 270 = -90 deg -> phys(270) = +90 deg!
        ranges_cw[270] = 1.10
        intens_cw[270] = 750.0
        scan_cw = glc.ComposedScan(
            sensor_id=0, frame_id="lidar_0_link", sim_start_ns=1_000_000_000, sim_end_ns=1_099_722_000,
            angle_min_rad=math.radians(180.0), angle_increment_rad=math.radians(1.0), sweep_direction=-1,
            range_min_m=0.03, range_max_m=25.0, scan_period_s=0.1,
            ranges_m=ranges_cw, intensities=intens_cw, offsets_us=np.zeros(360, dtype=np.int32),
            active_range_bias_m=0.0,
        )
        ros_cw = glc.build_ros_laserscan_fields(scan_cw, upside_down=True)
        self.assertAlmostEqual(ros_cw["angle_min"], math.radians(-180.0), places=5)
        self.assertAlmostEqual(ros_cw["angle_max"], math.radians(179.0), places=5)
        self.assertGreater(ros_cw["angle_increment"], 0.0)
        self.assertAlmostEqual(ros_cw["ranges"][270], 1.10, places=3)
        self.assertAlmostEqual(ros_cw["intensities"][270], 750.0, places=1)
        self.assertAlmostEqual(ros_cw["ranges"][90], 6.0, places=3)

    def test_gpu_lidar_full_circle_beam_offset_no_double_scaling(self) -> None:
        """Full-circle continuous beam_off_ns matches SweptLidarPoseHistory without (n-1)/n double-scaling."""
        cfg = glc.ComposerConfig(
            sensor_id=0, num_beams=360, fov_min_deg=-180.0, fov_max_deg=180.0,
            scan_rate_hz=10.0, sweep_direction=1, upside_down=False, sub_sweeps_per_rev=10,
            range_noise_std_m=0.0, range_noise_per_m=0.0, range_bias_rw_std=0.0,
            heavy_tail_prob=0.0, burst_dropout_prob=0.0, seed=11,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(360, 4.0, dtype=np.float32)
        t0 = 1_000_000_000
        for k in range(15):
            composer.ingest_pose(t0 + k * 10_000_000, 0.0, 0.0, 0.0)
        composed = None
        for step in range(composer.active_captures):
            composed = composer.ingest_subscan(t0 + step * 10_000_000, raw, float(raw_angles[0]), raw_inc)
        assert composed is not None
        # Exact beam 359 offset = 359 / 360 * 100_000 us = 99722 us (double-scaled bug gave 99445 us).
        expected_last_us = int(round(359.0 * 100_000_000.0 / 360.0)) // 1000
        self.assertAlmostEqual(int(composed.offsets_us[-1]), expected_last_us, delta=2)

    def test_gpu_lidar_pre_scan_and_post_reset_timed_fault_anchoring(self) -> None:
        """Timed fault arriving before scan 1 or after reset anchors on the first active scan tick."""
        cfg = glc.ComposerConfig(
            sensor_id=0, num_beams=360, fov_min_deg=-180.0, fov_max_deg=180.0,
            scan_rate_hz=10.0, sub_sweeps_per_rev=1, range_noise_std_m=0.0,
            range_noise_per_m=0.0, range_bias_rw_std=0.0, heavy_tail_prob=0.0,
            burst_dropout_prob=0.0, seed=17,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(360, 3.0, dtype=np.float32)

        # Inject 0.5 s silence BEFORE any scan arrives (sim_ns=0).
        self.assertTrue(composer.apply_fault_command("0 -1.0 1 0.5", sim_ns=0))
        # First scan at t=10.0 s anchors expiry to 10.5 s -> silenced!
        self.assertIsNone(composer.ingest_subscan(10_000_000_000, raw, float(raw_angles[0]), raw_inc))
        self.assertIsNone(composer.ingest_subscan(10_300_000_000, raw, float(raw_angles[0]), raw_inc))
        # At t=10.6 s -> expired, scan resumes!
        self.assertIsNotNone(composer.ingest_subscan(10_600_000_000, raw, float(raw_angles[0]), raw_inc))

        # After reset, repeat anchoring on first post-reset tick.
        composer.reset()
        self.assertTrue(composer.apply_fault_command("0 -1.0 1 0.4", sim_ns=0))
        self.assertIsNone(composer.ingest_subscan(20_000_000_000, raw, float(raw_angles[0]), raw_inc))
        self.assertIsNotNone(composer.ingest_subscan(20_500_000_000, raw, float(raw_angles[0]), raw_inc))

    def test_gpu_lidar_edge_veiling_logged_to_ghost_jsonl(self) -> None:
        """edge_veiling hits write JSONL events matching SweptLidarPlugin when ghost_log_path is set."""
        with tempfile.TemporaryDirectory(prefix="gpu_edge_veil_log_") as td:
            log_path = pathlib.Path(td) / "veil.jsonl"
            cfg = glc.ComposerConfig(
                sensor_id=0, num_beams=360, fov_min_deg=-180.0, fov_max_deg=180.0,
                scan_rate_hz=10.0, sub_sweeps_per_rev=1, range_noise_std_m=0.0,
                range_noise_per_m=0.0, range_bias_rw_std=0.0, heavy_tail_prob=0.0,
                burst_dropout_prob=0.0, edge_veiling_prob=1.0, edge_jump_m=0.25,
                ghost_log_path=str(log_path), seed=23,
            )
            composer = glc.RollingShutterLidarComposer(cfg)
            raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
            raw_inc = float(raw_angles[1] - raw_angles[0])
            raw = np.full(360, 5.0, dtype=np.float32)
            raw[100:120] = 1.5
            composer.ingest_pose(1_000_000_000, 0.0, 0.0, 0.0)
            scan = composer.ingest_subscan(1_000_000_000, raw, float(raw_angles[0]), raw_inc)
            assert scan is not None
            composer.close()
            lines = [ln for ln in log_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
            self.assertGreaterEqual(len(lines), 2)
            self.assertTrue(any('"kind":"edge_veiling"' in ln for ln in lines), lines)

    def test_gpu_lidar_ghost_topic_and_cli_flags_wired_from_sensor_nodes(self) -> None:
        """sensor_nodes.py wires /gazebo_sim/fault/lidar_ghost and all missing realism CLI flags."""
        src = (
            (SCRIPTS_DIR / "gpu_lidar_swept_composer.py").read_text(encoding="utf-8")
            + "\n"
            + (SCRIPTS_DIR / "gpu_lidar_composer_util.py").read_text(encoding="utf-8")
        )
        self.assertIn('default="/gazebo_sim/fault/lidar_ghost"', src)
        for flag in (
            "--edge-jump-m",
            "--intensity-cos-floor",
            "--low-remission-dropout-prob",
            "--low-remission-max-range-m",
            "--low-remission-intensity",
        ):
            self.assertIn(flag, src)

        with tempfile.TemporaryDirectory(prefix="launch_gpu_cli_flags_") as tmp:
            world = pathlib.Path(tmp) / "plain_world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                ctx = {
                    "world": str(world), "headless": "true", "robot": "lifter_amr", "sim_seed": "42",
                    "transport_mode": "gzs1", "sim_backend": "cli", "enable_sim_clock": "false",
                    "enable_depth": "false", "enable_cameras": "false", "camera_width": "640",
                    "camera_height": "360", "camera_fps": "30", "publish_odom_tf": "true",
                    "enable_wt901_imu": "true", "d455_depth_width": "848", "d455_depth_height": "480",
                    "d455_depth_fps": "30", "d455_color_width": "848", "d455_color_height": "480",
                    "d455_color_fps": "30", "depth_source": "analytic", "enable_lidar_1": "false",
                    "lidar_backend": "gpu_lidar", "gpu_lidar_sub_sweeps": "10", "realism": "high",
                    "lidar_edge_jump_m": "0.33", "lidar_intensity_cos_floor": "0.22",
                    "lidar_stray_clutter_prob": "0.01", "lidar_stray_clutter_min_range_m": "0.30",
                    "lidar_stray_clutter_max_range_m": "3.5",
                    "enable_bumper_contact": "false", "enable_arm": "false", "imu_latency_s": "auto",
                    "watchdog_ms": "auto", "lidar_noise_std_m": "auto", "lidar_scan_z_m": "auto",
                    "slices_per_rev": "20", "zero_slip": "false", "use_slip_map": "false",
                    "slip_map_uri": "", "unsafe_disable_watchdog_for_red_test": "false",
                    "bind_host": "127.0.0.1", "spawn_x": "auto", "spawn_y": "auto", "spawn_z": "auto",
                    "spawn_yaw": "auto", "initial_lift_height_m": "auto", "body_visual_xacro": "",
                    "rig93_calibrated_lidar_mounts": "false",
                }
                actions = mod._build_robot_nodes(ctx)
                composers = [
                    a for a in actions
                    if isinstance(a, _FakeAction)
                    and isinstance(a.kwargs.get("cmd"), list)
                    and any("gpu_lidar_swept_composer.py" in str(x) for x in a.kwargs["cmd"])
                ]
                self.assertEqual(len(composers), 1)
                cmd = composers[0].kwargs["cmd"]
                self.assertEqual(cmd[cmd.index("--edge-jump-m") + 1], "0.33")
                self.assertEqual(cmd[cmd.index("--intensity-cos-floor") + 1], "0.22")
                self.assertGreater(float(cmd[cmd.index("--low-remission-dropout-prob") + 1]), 0.0)
                self.assertGreater(float(cmd[cmd.index("--low-remission-max-range-m") + 1]), 0.0)
                self.assertEqual(cmd[cmd.index("--stray-clutter-prob") + 1], "0.01")
                self.assertEqual(cmd[cmd.index("--stray-clutter-min-range-m") + 1], "0.30")
                self.assertEqual(cmd[cmd.index("--stray-clutter-max-range-m") + 1], "3.5")

    def test_pose_history_ring_buffer_wrap_overwrite_and_rewind(self) -> None:
        """Preallocated PoseHistory2D ring handles >2x overwrite, +/-pi yaw wrap, batch parity, and rewind."""
        import gpu_lidar_realism as glr

        hist = glr.PoseHistory2D(base_t_lidar_x_m=0.4, base_t_lidar_y_m=-0.05, base_yaw_lidar_rad=0.25, maxlen=8)
        t0 = 1_000_000_000
        # Push 20 entries (> 2*maxlen) crossing the +pi -> -pi yaw discontinuity smoothly.
        for k in range(20):
            t_ns = t0 + k * 10_000_000
            raw_yaw = glr.wrap_pi(2.7 + 0.08 * k)
            hist.ingest_base_pose(t_ns, 0.1 * k, -0.05 * k, raw_yaw, 10.0, 0.0, 8.0)

        self.assertEqual(len(hist), 8)
        query_ts = np.array([t0 + 13 * 10_000_000 + 5_000_000, t0 + 16 * 10_000_000 + 2_500_000, t0 + 19 * 10_000_000], dtype=np.int64)
        batch = hist.sample_batch_world_T_lidar(query_ts)
        assert batch is not None
        bx, by, byaw = batch
        for idx, q_ns in enumerate(query_ts.tolist()):
            p = hist.sample_world_T_lidar(q_ns)
            assert p is not None
            self.assertAlmostEqual(float(bx[idx]), p.x_m, places=6)
            self.assertAlmostEqual(float(by[idx]), p.y_m, places=6)
            self.assertAlmostEqual(glr.wrap_pi(float(byaw[idx]) - p.yaw_rad), 0.0, places=6)

        # Rewind clears old entries cleanly.
        hist.ingest_base_pose(500_000_000, 1.0, 2.0, 0.0)
        self.assertEqual(len(hist), 1)
        p_rw = hist.latest_world_T_lidar()
        assert p_rw is not None
        self.assertAlmostEqual(p_rw.x_m, 1.4, places=5)

    def test_active_sector_despike_and_bearing_non_uniformity(self) -> None:
        """Active-sector despike preserves copy-on-write & fixes seam glitches; bearing non-uniformity shifts hits."""
        import gpu_lidar_realism as glr

        # 1. Copy-on-write when no glitch; fixes glitch inside active sector without mutating caller array.
        clean = np.full(360, 4.0, dtype=np.float32)
        lookup_sec = np.arange(50, 90, dtype=np.int32)
        out_clean = glc._despike_gpu_seam_glitches_sector(clean, lookup_sec, full_circle=True)
        self.assertIs(out_clean, clean)

        glitched = np.full(360, 4.0, dtype=np.float32)
        glitched[70] = 9.5  # seam glitch inside active sector
        glitched[200] = 9.5  # outside active sector
        out_fix = glc._despike_gpu_seam_glitches_sector(glitched, lookup_sec, full_circle=True)
        self.assertIsNot(out_fix, glitched)
        self.assertAlmostEqual(float(glitched[70]), 9.5, places=4)  # caller input not mutated
        self.assertAlmostEqual(float(out_fix[70]), 4.0, places=4)
        self.assertAlmostEqual(float(out_fix[200]), 9.5, places=4)

        # Wraparound sector straddling 0 / n-1 boundary.
        wrap_lookup = np.array([356, 357, 358, 359, 0, 1, 2, 3], dtype=np.int32)
        glitched_w = np.full(360, 3.0, dtype=np.float32)
        glitched_w[1] = 8.0
        glitched_w[358] = 8.0
        out_w = glc._despike_gpu_seam_glitches_sector(glitched_w, wrap_lookup, full_circle=True)
        self.assertAlmostEqual(float(out_w[1]), 3.0, places=4)
        self.assertAlmostEqual(float(out_w[358]), 3.0, places=4)

        # 2. Bearing non-uniformity: 0.0 is bit-identical; +5% scale & knots shift sampled beam index while header stays nominal.
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw = np.full(360, 8.0, dtype=np.float32)
        raw[179:182] = 1.5  # 3-beam pillar centered at 0 deg (not a 1-pixel OGRE2 seam glitch)

        def _compose(scale_err: float, knots_spec: str) -> glc.ComposedScan:
            cfg = glc.ComposerConfig(
                sensor_id=0, num_beams=360, fov_min_deg=-180.0, fov_max_deg=180.0,
                scan_rate_hz=10.0, sub_sweeps_per_rev=1, range_noise_std_m=0.0,
                range_noise_per_m=0.0, range_bias_rw_std=0.0, heavy_tail_prob=0.0,
                burst_dropout_prob=0.0, bearing_scale_error=scale_err,
                beam_bearing_bias_deg=knots_spec, seed=99,
            )
            c = glc.RollingShutterLidarComposer(cfg)
            s = c.ingest_subscan(1_000_000_000, raw, float(raw_angles[0]), raw_inc)
            assert s is not None
            return s

        s_nom = _compose(0.0, "")
        s_sc = _compose(0.05, "")
        s_kn = _compose(0.0, "-180:5.0,180:5.0")
        self.assertAlmostEqual(s_nom.angle_min_rad, s_sc.angle_min_rad, places=9)
        self.assertAlmostEqual(s_nom.angle_increment_rad, s_sc.angle_increment_rad, places=9)
        nom_center = float(np.mean(np.nonzero(s_nom.ranges_m < 3.0)[0]))
        sc_center = float(np.mean(np.nonzero(s_sc.ranges_m < 3.0)[0]))
        kn_center = float(np.mean(np.nonzero(s_kn.ranges_m < 3.0)[0]))
        self.assertAlmostEqual(nom_center, 180.0, delta=0.5)
        self.assertAlmostEqual(sc_center, 180.0 / 1.05, delta=1.5)
        self.assertAlmostEqual(kn_center, 175.0, delta=1.0)

        # Invalid knot spec fails closed.
        with self.assertRaises(ValueError):
            glr.parse_beam_bearing_bias_knots("10:0.1,10:0.2")

    def test_fisheye_camera_rectilinear_xacro_and_trolley_cart_camera_modes(self) -> None:
        """Pin single-pass rectilinear camera source for narrow/standard lenses while preserving wideangle fisheye."""
        fisheye_xml = (COMMON_DIR / "fisheye_camera.urdf.xacro").read_text(encoding="utf-8")
        for token in (
            "src_projection:=equidistant",
            "src_hfov_rad:=1.72",
            "raw_width:=0",
            "raw_height:=0",
            "<xacro:if value=\"${_src_proj == 'rectilinear'}\">",
            'type="camera"',
            "<horizontal_fov>${src_hfov_rad}</horizontal_fov>",
            "<src_projection>${_src_proj}</src_projection>",
            "<src_hfov_rad>${src_hfov_rad}</src_hfov_rad>",
            'type="wideanglecamera"',
        ):
            self.assertIn(token, fisheye_xml, f"fisheye_camera.urdf.xacro missing {token}")

        cart_xml = (MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        cam0_idx = cart_xml.index('name="camera_0"')
        cam4_idx = cart_xml.index('name="camera_4"')
        cam0_block = cart_xml[cam0_idx:cam4_idx]
        cam4_block = cart_xml[cam4_idx:]
        self.assertIn('lens_model="standard"', cam0_block)
        self.assertIn('src_projection="rectilinear"', cam0_block)
        self.assertIn('src_hfov_rad="1.72"', cam0_block)
        self.assertNotIn('lens_model="standard"', cam4_block)
        self.assertIn('raw_cutoff_rad="${_c4_raw_cutoff}"', cam4_block)
        self.assertIn("else '1.56'", cart_xml)
        self.assertNotIn('src_projection="rectilinear"', cam4_block)

    def test_gzs1_wire_flags_and_gpu_lidar_unknown_provenance(self) -> None:
        """gzs1_wire exposes header flags (default 0) and gpu_lidar composer emits flags=0 (post-IPC unknown)."""
        import gzs1_wire

        f0 = gzs1_wire.encode_lidar_scan(
            0, 1, 2000, 1000, 2000, -1.0, 0.5, 0.05, 25.0, 1, [2.0, 3.0], [100.0, 100.0], [0, 1]
        )
        d0 = gzs1_wire.decode_lidar_scan(f0)
        self.assertEqual(d0["flags"], 0)

        f1 = gzs1_wire.encode_lidar_scan(
            0, 2, 2000, 1000, 2000, -1.0, 0.5, 0.05, 25.0, 1, [2.0, 3.0], [100.0, 100.0], [0, 1],
            flags=gzs1_wire.GZS1_HEADER_FLAG_ACQ_TIME_VALID,
        )
        d1 = gzs1_wire.decode_lidar_scan(f1)
        self.assertEqual(d1["flags"], 0x0001)

        src = (SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts" / "gpu_lidar_swept_composer.py").read_text(encoding="utf-8")
        self.assertNotIn("GZS1_HEADER_FLAG_ACQ_TIME_VALID", src)

    def test_smart_cart_stl27l_rec1_drift_and_sweep_jitter(self) -> None:
        """Smart-Cart B-L2 matches REC1_DRIFT.md (1.2 mm flat, 0.3 mm per-sweep jitter, 0.018 mm/sqrt(s) tau=1200 s)."""
        import numpy as np
        import yaml
        import gpu_lidar_swept_composer as comp

        # 1. Verify model.yaml, sensor_registry.yaml, and xacro carry measured REC1_DRIFT.md numbers
        mdata = yaml.safe_load((MODELS_DIR / "trolley_cart" / "model.yaml").read_text(encoding="utf-8"))
        l0 = mdata["sensors"]["lidar_0"]
        self.assertAlmostEqual(float(l0["range_noise_std_m"]), 0.0012, places=6)
        self.assertAlmostEqual(float(l0["range_noise_per_m"]), 0.0002, places=6)
        self.assertAlmostEqual(float(l0["range_sweep_jitter_std_m"]), 0.0003, places=6)
        self.assertAlmostEqual(float(l0["range_bias_rw_std"]), 0.000018, places=7)
        self.assertAlmostEqual(float(l0["range_bias_corr_time_s"]), 1200.0, places=3)

        xacro = (MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("<range_sweep_jitter_std_m>${lidar_sweep_jitter}</range_sweep_jitter_std_m>", xacro)
        self.assertIn("<range_bias_corr_time_s>1200.0</range_bias_corr_time_s>", xacro)
        self.assertIn("0.000018", xacro)

        # 2. Verify range_sweep_jitter_std_m=0.0 consumes zero RNG draws (bit-identical)
        c_zero_a = comp.RollingShutterLidarComposer(comp.ComposerConfig(
            sensor_id=0, frame_id="lidar_0_link", num_beams=36, fov_min_deg=-180.0, fov_max_deg=180.0,
            scan_rate_hz=9.895, sweep_direction=-1, upside_down=True, min_range_m=0.03, max_range_m=25.0,
            sub_sweeps_per_rev=1, range_noise_std_m=0.0, range_noise_per_m=0.0, range_bias_rw_std=0.0,
            range_sweep_jitter_std_m=0.0, heavy_tail_prob=0.0, burst_dropout_prob=0.0, dropout_prob=0.0, seed=42,
        ))
        out_z, _, _ = c_zero_a._post_process_scan(np.full(36, 2.0, dtype=np.float64), 0.0)
        self.assertTrue(np.allclose(out_z, 2.0, atol=1e-12))

        # 3. Verify shared per-sweep jitter shifts all beams in a sweep identically with ~0.3 mm sweep-to-sweep std
        c_jit = comp.RollingShutterLidarComposer(comp.ComposerConfig(
            sensor_id=0, frame_id="lidar_0_link", num_beams=36, fov_min_deg=-180.0, fov_max_deg=180.0,
            scan_rate_hz=9.895, sweep_direction=-1, upside_down=True, min_range_m=0.03, max_range_m=25.0,
            sub_sweeps_per_rev=1, range_noise_std_m=0.0, range_noise_per_m=0.0, range_bias_rw_std=0.0,
            range_sweep_jitter_std_m=0.0003, heavy_tail_prob=0.0, burst_dropout_prob=0.0, dropout_prob=0.0, seed=7,
        ))
        sweep_offsets = []
        for _ in range(400):
            out_s, _, _ = c_jit._post_process_scan(np.full(36, 2.0, dtype=np.float64), 0.0)
            self.assertLess(float(np.ptp(out_s)), 1e-12)  # shared across all beams in the sweep
            sweep_offsets.append(float(out_s[0]) - 2.0)
        self.assertTrue(0.00022 < float(np.std(sweep_offsets)) < 0.00038)

        # 4. Verify 23-min OU drift stays well below 1.5 mm (stationary RMS = 0.018*sqrt(600) = 0.44 mm)
        rng = np.random.default_rng(123)
        bias = 0.0
        biases = []
        for _ in range(13800):  # ~23 min @ 9.895 Hz
            bias = comp.step_ou_bias(bias, 0.000018, 1200.0, 1.0 / 9.895, float(rng.standard_normal()))
            biases.append(bias)
        self.assertLess(max(abs(b) for b in biases), 0.0020)


if __name__ == "__main__":
    unittest.main()
