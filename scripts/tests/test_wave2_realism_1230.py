#!/usr/bin/env python3
"""Contract and regression tests for Wave-2 sensor realism upgrades (2026-12-30):
  - Item 1: Front camera_4 rotational motion blur (opt-in, default 0.0, camera_4 ONLY)
  - Item 3: Lifter dual-LiDAR physical bracket offset (~9.5 mm on lifter_rig_1230 ONLY)
  - Item 4: Opt-in sporadic brief IMU (0.15..0.27 s) & wheel-readout (0.17..0.40 s) hiccups
  - Item 6: Configurable robot payload mass (--payload-mass-kg, default 0.0 bit-identical)
"""
from __future__ import annotations

import ast
import contextlib
import importlib.util
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
BRIDGE_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
PRESETS_YAML = BRIDGE_DIR / "config" / "realism_presets.yaml"
LAUNCH_PY = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
ROS2_STD_LAUNCH_PY = BRIDGE_DIR / "launch" / "ros2_standard_sim.launch.py"
MODELS_DIR = REPO_ROOT / "models"
RUN_SIM_SH = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"
XACRO_NS = "{http://www.ros.org/wiki/xacro}"

WAVE2_KEYS = (
    "camera_4_motion_blur_shutter_s",
    "lidar_1_mount_offset_x_m",
    "lidar_1_mount_offset_y_m",
    "lidar_1_mount_offset_yaw_rad",
    "imu_dropout_rate_hz",
    "imu_dropout_min_s",
    "imu_dropout_max_s",
    "wheel_dropout_rate_hz",
    "wheel_dropout_min_s",
    "wheel_dropout_max_s",
    "payload_mass_kg",
    "payload_x_m",
    "payload_y_m",
    "payload_z_m",
)

UNTOUCHED_PRESETS = (
    "ideal",
    "standard",
    "high",
    "lifter_rig_1224",
    "lifter_tim571_edge_1225",
    "tb3_lds01_loss_1225",
    "cart_wall_texture_1228",
    "trolley_cart_corridor_1228",
    "lifter_rig_1229",
    "smart_cart_nov_15hz",
)


class _FakeNode:
    def __init__(self, **kwargs):
        self.executable = kwargs.get("executable")
        self.parameters = kwargs.get("parameters", [])


class _FakeAction:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class _FakeLC:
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
    saved = {n: sys.modules.get(n) for n in stub_names}
    try:
        for n in stub_names:
            mod = types.ModuleType(n)
            if n == "launch_ros.actions":
                mod.Node = _FakeNode  # type: ignore[attr-defined]
            elif n == "launch.substitutions":
                mod.LaunchConfiguration = _FakeLC  # type: ignore[attr-defined]
                mod.Command = _FakeAction  # type: ignore[attr-defined]
            else:
                mod.__getattr__ = lambda _a: _FakeAction  # type: ignore[method-assign]
            sys.modules[n] = mod

        spec = importlib.util.spec_from_file_location("launch_wave2_1230_test_mod", LAUNCH_PY)
        assert spec and spec.loader
        lmod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(lmod)
        lmod.MODELS_ROOT = str(MODELS_DIR)
        yield lmod
    finally:
        for n, orig in saved.items():
            if orig is None:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = orig


def _base_ctx(robot: str, world: Path, body_vis: Path | None = None, **ov: str) -> dict[str, str]:
    ctx = {
        "world": str(world),
        "headless": "true",
        "robot": robot,
        "sim_seed": "42",
        "transport_mode": "gzs1",
        "sim_backend": "cli",
        "enable_sim_clock": "false",
        "enable_depth": "false",
        "enable_cameras": "true" if robot == "trolley_cart" else "false",
        "camera_width": "1920",
        "camera_height": "1080",
        "camera_fps": "30",
        "publish_odom_tf": "true",
        "enable_wt901_imu": "true",
        "d455_depth_width": "848",
        "d455_depth_height": "480",
        "d455_depth_fps": "30",
        "d455_color_width": "848",
        "d455_color_height": "480",
        "d455_color_fps": "30",
        "depth_source": "analytic",
        "enable_lidar_1": "auto",
        "enable_arm": "auto",
        "enable_gripper": "auto",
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
        "body_visual_xacro": str(body_vis) if body_vis else "",
        "rig93_calibrated_lidar_mounts": "false",
        "realism": "",
    }
    ctx.update(ov)
    return ctx


def _xacro_tokens(actions: list) -> list[str]:
    rsp = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
    return [str(t) for t in rsp.parameters[0]["robot_description"].args[0].args[0] if str(t).strip()]


def _bridge_params(actions: list) -> dict:
    return [a for a in actions if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0].parameters[0]


def _ray_aabb_hit_2d(ox: float, oy: float, dx: float, dy: float, xmin: float, xmax: float, ymin: float, ymax: float) -> float | None:
    tmin = -1e18
    tmax = 1e18
    for o, d, lo, hi in ((ox, dx, xmin, xmax), (oy, dy, ymin, ymax)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
        else:
            t1 = (lo - o) / d
            t2 = (hi - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
    if tmax < 0.0:
        return None
    return tmin if tmin >= 0.0 else tmax


class Wave2Realism1230Tests(unittest.TestCase):
    def test_existing_presets_strictly_untouched_with_zero_wave2_keys(self) -> None:
        doc = yaml.safe_load(PRESETS_YAML.read_text(encoding="utf-8"))
        presets = doc["presets"]
        for pname in UNTOUCHED_PRESETS:
            spec = presets[pname]
            for sec in ("lidar", "imu", "depth"):
                sec_map = spec.get(sec) or {}
                for k in WAVE2_KEYS:
                    self.assertNotIn(k, sec_map, f"preset '{pname}.{sec}' must stay untouched (found {k})")
            for robot, ov in (spec.get("robot_overrides") or {}).items():
                for k in WAVE2_KEYS:
                    self.assertNotIn(k, ov or {}, f"preset '{pname}.robot_overrides.{robot}' must stay untouched (found {k})")

    def test_smart_cart_1230_and_lifter_rig_1230_presets_and_launch_wiring(self) -> None:
        doc = yaml.safe_load(PRESETS_YAML.read_text(encoding="utf-8"))
        sc = doc["presets"]["smart_cart_1230"]["robot_overrides"]["trolley_cart"]
        self.assertAlmostEqual(float(sc["camera_4_motion_blur_shutter_s"]), 0.008, places=5)
        self.assertAlmostEqual(float(sc["imu_dropout_rate_hz"]), 0.025, places=5)
        self.assertAlmostEqual(float(sc["imu_dropout_min_s"]), 0.15, places=3)
        self.assertAlmostEqual(float(sc["imu_dropout_max_s"]), 0.27, places=3)
        self.assertAlmostEqual(float(sc["wheel_dropout_rate_hz"]), 0.015, places=5)
        self.assertAlmostEqual(float(sc["wheel_dropout_min_s"]), 0.17, places=3)
        self.assertAlmostEqual(float(sc["wheel_dropout_max_s"]), 0.40, places=3)

        lr = doc["presets"]["lifter_rig_1230"]["robot_overrides"]["lifter_amr"]
        ox = float(lr["lidar_1_mount_offset_x_m"])
        oy = float(lr["lidar_1_mount_offset_y_m"])
        oyaw = float(lr["lidar_1_mount_offset_yaw_rad"])
        self.assertAlmostEqual(ox, 0.0067, places=5)
        self.assertAlmostEqual(oy, -0.0067, places=5)
        self.assertAlmostEqual(oyaw, 0.0, places=5)
        self.assertAlmostEqual(math.hypot(ox, oy), 0.0094752, places=5)

        # Verify model.yaml keeps nominal lifter lidar_1 extrinsics (offset is sim-physical only).
        lifter_model = yaml.safe_load((MODELS_DIR / "lifter_amr" / "model.yaml").read_text(encoding="utf-8"))
        self.assertAlmostEqual(float(lifter_model["sensors"]["lidar_1"]["mount_xyz_m"][0]), 0.589487, places=6)
        self.assertAlmostEqual(float(lifter_model["sensors"]["lidar_1"]["mount_xyz_m"][1]), -0.290578, places=6)

        # Verify ros2_standard_sim.launch.py parses and declares+forwards all 14 new args.
        std_src = ROS2_STD_LAUNCH_PY.read_text(encoding="utf-8")
        ast.parse(std_src, filename=str(ROS2_STD_LAUNCH_PY))
        for arg_name in WAVE2_KEYS:
            self.assertIn(f'DeclareLaunchArgument("{arg_name}"', std_src)
            self.assertIn(f'"{arg_name}": LaunchConfiguration("{arg_name}")', std_src)

        with tempfile.TemporaryDirectory(prefix="wave2_launch_") as td:
            world = Path(td) / "world.sdf"
            world.write_text(
                '<sdf version="1.9"><world name="default">'
                '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
                "</world></sdf>\n",
                encoding="utf-8",
            )
            body_vis = Path(td) / "body_visual.xacro"
            body_vis.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"/>\n', encoding="utf-8")

            with _load_launch_module() as lmod:
                # 1. smart_cart_1230 wires blur, IMU dropout, and wheel dropout.
                act_sc = lmod._build_robot_nodes(_base_ctx("trolley_cart", world, body_vis, realism="smart_cart_1230"))
                toks_sc = _xacro_tokens(act_sc)
                bp_sc = _bridge_params(act_sc)
                for expected in (
                    "camera_4_motion_blur_shutter_s:=0.008",
                    "wheel_dropout_rate_hz:=0.015",
                    "wheel_dropout_min_s:=0.17",
                    "wheel_dropout_max_s:=0.40",
                ):
                    self.assertIn(expected, toks_sc)
                self.assertAlmostEqual(bp_sc["dropout_rate_hz"], 0.025, places=5)
                self.assertAlmostEqual(bp_sc["dropout_min_s"], 0.15, places=3)
                self.assertAlmostEqual(bp_sc["dropout_max_s"], 0.27, places=3)

                # 2. standard / realistic / smart_cart_nov_15hz leak ZERO wave-2 xacro tokens and keep IMU dropout OFF.
                for baseline in ("standard", "realistic", "smart_cart_nov_15hz"):
                    act_b = lmod._build_robot_nodes(_base_ctx("trolley_cart", world, body_vis, realism=baseline))
                    toks_b = _xacro_tokens(act_b)
                    bp_b = _bridge_params(act_b)
                    for k in WAVE2_KEYS:
                        self.assertFalse(any(t.startswith(f"{k}:=") for t in toks_b), f"{baseline} leaked {k}")
                    self.assertEqual(bp_b["dropout_rate_hz"], 0.0)
                    self.assertEqual(bp_b["dropout_min_s"], 0.0)
                    self.assertEqual(bp_b["dropout_max_s"], 0.0)

                # 3. lifter_rig_1230 forwards lidar_1_mount_offset_*, while lifter_rig_1229 & standard do not.
                act_l30 = lmod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="lifter_rig_1230"))
                toks_l30 = _xacro_tokens(act_l30)
                self.assertIn("lidar_1_mount_offset_x_m:=0.0067", toks_l30)
                self.assertIn("lidar_1_mount_offset_y_m:=-0.0067", toks_l30)
                self.assertIn("lidar_1_mount_offset_yaw_rad:=0.0", toks_l30)
                self.assertEqual(_bridge_params(act_l30)["dropout_rate_hz"], 0.0)

                for baseline in ("standard", "lifter_rig_1229"):
                    act_lb = lmod._build_robot_nodes(_base_ctx("lifter_amr", world, realism=baseline))
                    toks_lb = _xacro_tokens(act_lb)
                    for k in WAVE2_KEYS:
                        self.assertFalse(any(t.startswith(f"{k}:=") for t in toks_lb), f"{baseline} leaked {k}")

                # 4. payload_mass_kg forwards on valid float and fails closed on invalid values.
                act_pl = lmod._build_robot_nodes(_base_ctx("trolley_cart", world, body_vis, payload_mass_kg="35"))
                self.assertIn("payload_mass_kg:=35", _xacro_tokens(act_pl))
                act_pl_l = lmod._build_robot_nodes(_base_ctx("lifter_amr", world, payload_mass_kg="35.0"))
                self.assertIn("payload_mass_kg:=35.0", _xacro_tokens(act_pl_l))
                for bad_mass in ("-5", "-0.01", "abc", "nan", "inf", "501"):
                    with self.subTest(bad_mass=bad_mass):
                        with self.assertRaises(RuntimeError):
                            lmod._build_robot_nodes(_base_ctx("lifter_amr", world, payload_mass_kg=bad_mass))

    def test_xacro_camera4_only_blur_lidar1_offset_pocket_clearance_and_payload_inertia(self) -> None:
        # 1. fisheye_camera.urdf.xacro defaults motion_blur_shutter_s:=0.0 and gates emission behind > 0.0.
        fc_path = MODELS_DIR / "common" / "fisheye_camera.urdf.xacro"
        fc_txt = fc_path.read_text(encoding="utf-8")
        fc_root = ET.fromstring(fc_txt)
        macro = fc_root.find(f".//{XACRO_NS}macro[@name='fisheye_camera']")
        self.assertIsNotNone(macro)
        assert macro is not None
        self.assertIn("motion_blur_shutter_s:=0.0", macro.attrib.get("params", ""))
        self.assertIn("motion_blur_max_px:=48.0", macro.attrib.get("params", ""))
        blur_ifs = [
            el for el in fc_root.findall(f".//{XACRO_NS}if")
            if "motion_blur_shutter_s" in el.attrib.get("value", "")
        ]
        self.assertEqual(len(blur_ifs), 1)
        self.assertIsNotNone(blur_ifs[0].find("motion_blur_shutter_s"))
        self.assertIsNotNone(blur_ifs[0].find("motion_blur_max_px"))

        # 2. trolley_cart.urdf.xacro wires motion_blur_shutter_s ONLY to camera_4, NOT camera_0.
        tc_path = MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro"
        tc_root = ET.fromstring(tc_path.read_text(encoding="utf-8"))
        self.assertEqual(tc_root.find(f"./{XACRO_NS}arg[@name='camera_4_motion_blur_shutter_s']").attrib["default"], "0.0")
        cam_calls = tc_root.findall(f".//{XACRO_NS}fisheye_camera")
        self.assertEqual(len(cam_calls), 2)
        by_name = {c.attrib["name"]: c for c in cam_calls}
        self.assertNotIn("motion_blur_shutter_s", by_name["camera_0"].attrib)
        self.assertEqual(by_name["camera_4"].attrib.get("motion_blur_shutter_s"), "$(arg camera_4_motion_blur_shutter_s)")

        # 3. lifter_amr.urdf.xacro lidar_1 bracket offset defaults 0.0 and preserves outward pocket clearance.
        la_path = MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro"
        la_txt = la_path.read_text(encoding="utf-8")
        la_root = ET.fromstring(la_txt)
        for arg_name in ("lidar_1_mount_offset_x_m", "lidar_1_mount_offset_y_m", "lidar_1_mount_offset_yaw_rad"):
            el = la_root.find(f"./{XACRO_NS}arg[@name='{arg_name}']")
            self.assertIsNotNone(el, arg_name)
            assert el is not None
            self.assertEqual(el.attrib["default"], "0.0")
        l0_call = la_root.find(f".//{XACRO_NS}sick_tim_upright_link[@joint_name='lidar_0_joint']")
        l1_call = la_root.find(f".//{XACRO_NS}sick_tim_upright_link[@joint_name='lidar_1_joint']")
        self.assertIsNotNone(l0_call)
        self.assertIsNotNone(l1_call)
        assert l0_call is not None and l1_call is not None
        self.assertEqual(l0_call.attrib["x"], "${l0_x}")
        self.assertEqual(l0_call.attrib["y"], "${l0_y}")
        self.assertEqual(l0_call.attrib["yaw"], "${l0_yaw}")
        self.assertEqual(l1_call.attrib["x"], "${l1_x_eff}")
        self.assertEqual(l1_call.attrib["y"], "${l1_y_eff}")
        self.assertEqual(l1_call.attrib["yaw"], "${l1_yaw_eff}")

        # Verify nominal string preservation when offset==0 and shifted numeric pose when offset=(+0.0067, -0.0067).
        l1_x_eff_prop = la_root.find(f"./{XACRO_NS}property[@name='l1_x_eff']")
        l1_y_eff_prop = la_root.find(f"./{XACRO_NS}property[@name='l1_y_eff']")
        l1_yaw_eff_prop = la_root.find(f"./{XACRO_NS}property[@name='l1_yaw_eff']")
        self.assertIsNotNone(l1_x_eff_prop)
        self.assertIsNotNone(l1_y_eff_prop)
        self.assertIsNotNone(l1_yaw_eff_prop)
        assert l1_x_eff_prop is not None and l1_y_eff_prop is not None and l1_yaw_eff_prop is not None
        self.assertEqual(
            eval(l1_x_eff_prop.attrib["value"][2:-1], {"__builtins__": {"float": float}}, {"l1_x": "0.589487", "l1_ox": 0.0}),
            "0.589487",
        )
        self.assertAlmostEqual(
            float(eval(l1_x_eff_prop.attrib["value"][2:-1], {"__builtins__": {"float": float}}, {"l1_x": "0.589487", "l1_ox": 0.0067})),
            0.596187,
            places=6,
        )
        self.assertEqual(
            eval(l1_y_eff_prop.attrib["value"][2:-1], {"__builtins__": {"float": float}}, {"l1_y": "-0.290578", "l1_oy": 0.0}),
            "-0.290578",
        )
        self.assertAlmostEqual(
            float(eval(l1_y_eff_prop.attrib["value"][2:-1], {"__builtins__": {"float": float}}, {"l1_y": "-0.290578", "l1_oy": -0.0067})),
            -0.297278,
            places=6,
        )
        self.assertEqual(
            eval(l1_yaw_eff_prop.attrib["value"][2:-1], {"__builtins__": {"float": float}}, {"l1_yaw": "-2.362682", "l1_oyaw": 0.0}),
            "-2.362682",
        )

        # Verify nominal string preservation when offset==0 and outward clearance when offset=(+0.0067, -0.0067).
        l1_x_nom, l1_y_nom, l1_yaw_nom = 0.589487, -0.290578, -2.362682
        l1_x_off, l1_y_off = l1_x_nom + 0.0067, l1_y_nom - 0.0067
        # Pocket back AABB from lifter_amr.urdf.xacro: center (0.568822, -0.269644), size 0.040 x 0.040.
        px_c, py_c, half = 0.568822, -0.269644, 0.020
        outward_occluded = 0
        for i in range(811):
            ang_dev = math.radians(-45.0 + i * (270.0 / 810.0))
            ang_base = l1_yaw_nom + ang_dev
            hit = _ray_aabb_hit_2d(l1_x_off, l1_y_off, math.cos(ang_base), math.sin(ang_base),
                                   px_c - half, px_c + half, py_c - half, py_c + half)
            if hit is not None and hit >= 0.05:
                outward_occluded += 1
        self.assertEqual(outward_occluded, 0, "shifted lidar_1 must keep 0/811 outward rays occluded by pocket")

        # 4. Wheel dropout & payload_link gating on BOTH trolley_cart and lifter_amr.
        for robot_name, root, box_dims in (
            ("trolley_cart", tc_root, (0.45, 0.32, 0.24)),
            ("lifter_amr", la_root, (0.70, 0.50, 0.40)),
        ):
            with self.subTest(robot=robot_name):
                self.assertEqual(root.find(f"./{XACRO_NS}arg[@name='wheel_dropout_rate_hz']").attrib["default"], "0.0")
                self.assertEqual(root.find(f"./{XACRO_NS}arg[@name='wheel_dropout_min_s']").attrib["default"], "0.0")
                self.assertEqual(root.find(f"./{XACRO_NS}arg[@name='wheel_dropout_max_s']").attrib["default"], "0.0")
                self.assertEqual(root.find(f"./{XACRO_NS}arg[@name='payload_mass_kg']").attrib["default"], "0.0")

                # Wheel dropout tags only emitted inside xacro:if checking wheel_dropout_rate_hz > 0.0.
                wd_ifs = [
                    el for el in root.findall(f".//{XACRO_NS}if")
                    if "wheel_dropout_rate_hz" in el.attrib.get("value", "")
                ]
                self.assertEqual(len(wd_ifs), 1)
                self.assertIsNotNone(wd_ifs[0].find("wheel_dropout_rate_hz"))
                self.assertIsNotNone(wd_ifs[0].find("wheel_dropout_min_s"))
                self.assertIsNotNone(wd_ifs[0].find("wheel_dropout_max_s"))

                # payload_link and payload_joint are strictly inside <xacro:if value="${payload_kg > 1e-6}">.
                pl_ifs = [
                    el for el in root.findall(f".//{XACRO_NS}if")
                    if "payload_kg" in el.attrib.get("value", "")
                ]
                self.assertEqual(len(pl_ifs), 1)
                cond = pl_ifs[0].attrib["value"]
                self.assertTrue(cond.startswith("${") and cond.endswith("}"))
                expr = cond[2:-1]
                self.assertFalse(bool(eval(expr, {"__builtins__": {}}, {"payload_kg": 0.0})))
                self.assertTrue(bool(eval(expr, {"__builtins__": {}}, {"payload_kg": 35.0})))

                pl_link = pl_ifs[0].find("link[@name='payload_link']")
                pl_joint = pl_ifs[0].find("joint[@name='payload_joint']")
                self.assertIsNotNone(pl_link)
                self.assertIsNotNone(pl_joint)
                assert pl_link is not None and pl_joint is not None
                self.assertEqual(pl_joint.attrib["type"], "fixed")
                self.assertEqual(pl_joint.find("parent").attrib["link"], "base_link")
                self.assertEqual(pl_joint.find("child").attrib["link"], "payload_link")

                # Evaluate mass and box inertia tensor expressions at payload_mass_kg = 35.0.
                mass_expr = pl_link.find("inertial/mass").attrib["value"]
                inertia_el = pl_link.find("inertial/inertia")
                lx, ly, lz = box_dims
                env = {"payload_kg": 35.0}
                for arg_name, prop_name, fallback in (
                    ("payload_length_m", "payload_len_m", lx),
                    ("payload_width_m", "payload_wid_m", ly),
                    ("payload_height_m", "payload_h_m", lz),
                ):
                    arg_el = root.find(f"./{XACRO_NS}arg[@name='{arg_name}']")
                    if arg_el is not None:
                        env[prop_name] = float(arg_el.attrib["default"])
                mass_val = float(eval(mass_expr[2:-1], {"__builtins__": {}}, env))
                ixx = float(eval(inertia_el.attrib["ixx"][2:-1], {"__builtins__": {}}, env))
                iyy = float(eval(inertia_el.attrib["iyy"][2:-1], {"__builtins__": {}}, env))
                izz = float(eval(inertia_el.attrib["izz"][2:-1], {"__builtins__": {}}, env))
                self.assertAlmostEqual(mass_val, 35.0, places=9)
                self.assertAlmostEqual(ixx, 35.0 * (ly * ly + lz * lz) / 12.0, places=9)
                self.assertAlmostEqual(iyy, 35.0 * (lx * lx + lz * lz) / 12.0, places=9)
                self.assertAlmostEqual(izz, 35.0 * (lx * lx + ly * ly) / 12.0, places=9)
                self.assertGreater(ixx, 0.0)
                self.assertGreater(iyy, 0.0)
                self.assertGreater(izz, 0.0)
                self.assertGreater(ixx + iyy, izz)
                self.assertGreater(iyy + izz, ixx)
                self.assertGreater(izz + ixx, iyy)
                self.assertEqual(float(inertia_el.attrib["ixy"]), 0.0)
                self.assertEqual(float(inertia_el.attrib["ixz"]), 0.0)
                self.assertEqual(float(inertia_el.attrib["iyz"]), 0.0)

    def test_cli_payload_mass_kg_dry_run_and_validation(self) -> None:
        base_cmd = [
            "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
            "--world", "basic/calibration_room.sdf", "--dry-run",
        ]
        # Default (flag omitted) must NOT emit payload_mass_kg:=.
        p_def = subprocess.run(
            [*base_cmd, "--robot", "trolley_cart"],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_def.returncode, 0, msg=p_def.stdout + p_def.stderr)
        docker_def = next(ln for ln in p_def.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertNotIn("payload_mass_kg:=", docker_def)

        # Valid --payload-mass-kg works for gzs1 & ros2 and both robots.
        for robot, extra in (
            ("trolley_cart", ["--payload-mass-kg", "35"]),
            ("lifter_amr", ["--payload-mass-kg", "120.5"]),
            ("lifter_amr", ["--transport", "ros2", "--payload-mass-kg", "35"]),
            ("trolley_cart", ["--payload-mass-kg", "0"]),
        ):
            with self.subTest(robot=robot, extra=extra):
                p = subprocess.run(
                    [*base_cmd, "--robot", robot, *extra],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
                docker_line = next(ln for ln in p.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
                self.assertIn(f"payload_mass_kg:={extra[-1]}", docker_line)

        # Invalid or negative values fail closed with exit 2.
        for bad_val in ("-5", "-0.1", "abc", "NaN", "inf", "500.1", "999"):
            with self.subTest(bad_val=bad_val):
                p_bad = subprocess.run(
                    [*base_cmd, "--robot", "trolley_cart", "--payload-mass-kg", bad_val],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(p_bad.returncode, 2, msg=p_bad.stdout + p_bad.stderr)
                self.assertIn("REFUSED:", p_bad.stderr)

        # Refused in --fleet mode.
        fleet_yaml = REPO_ROOT / "fleets" / "mixed_warehouse_fleet.fleet.yaml"
        p_fleet = subprocess.run(
            ["bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--fleet", str(fleet_yaml),
             "--payload-mass-kg", "35", "--dry-run"],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_fleet.returncode, 2, msg=p_fleet.stdout + p_fleet.stderr)
        self.assertIn("REFUSED:", p_fleet.stderr)

    def test_plugins_and_imu_node_lockfree_and_default_off_contracts(self) -> None:
        fc_cpp = (REPO_ROOT / "plugins" / "fisheye_camera" / "FisheyeCameraPlugin.cpp").read_text(encoding="utf-8")
        self.assertIn("latest_yaw_rate_radps_", fc_cpp)
        self.assertIn("ISystemPostUpdate", fc_cpp)
        self.assertIn("ISystemReset", fc_cpp)
        self.assertIn("motion_blur_shutter_s", fc_cpp)

        dd_cpp = (REPO_ROOT / "plugins" / "diff_drive_fidelity" / "DiffDriveFidelityPlugin.cpp").read_text(encoding="utf-8")
        self.assertIn("wheel_dropout_.stepDt(dt_s)", dd_cpp)
        self.assertIn("wheel_dropout_.reset()", dd_cpp)
        self.assertIn("!wheel_dropout_active", dd_cpp)

        imu_cpp = (BRIDGE_DIR / "src" / "ImuNoiseDelayNode.cpp").read_text(encoding="utf-8")
        self.assertIn('declare_parameter<double>("dropout_rate_hz", 0.0)', imu_cpp)
        self.assertIn("sporadic_dropout_.stepDt(dt_s)", imu_cpp)
        self.assertIn("sporadic_dropout_.reset()", imu_cpp)
        # Ensure model_.step(sample_in) runs BEFORE sporadic_dropout_.stepDt(dt_s) so bias never spikes post-hiccup.
        idx_step = imu_cpp.index("model_.step(sample_in)")
        idx_drop = imu_cpp.index("sporadic_dropout_.stepDt(dt_s)")
        self.assertLess(idx_step, idx_drop)


if __name__ == "__main__":
    unittest.main()
