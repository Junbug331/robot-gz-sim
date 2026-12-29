#!/usr/bin/env python3
"""Unit tests pinning robot YAML, xacro, world SDF XML parsing, and C++ WheelCommandPolicy stop-bound parity."""

import argparse
import os
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODULE_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
BRIDGE_SCRIPTS = os.path.abspath(
    os.path.join(MODULE_ROOT, "ros2_ws", "src", "gazebo_sim_bridge", "scripts")
)
DEFAULT_ROBOT_YAML = os.path.abspath(
    os.path.join(MODULE_ROOT, "models", "generic_diff_drive", "model.yaml")
)
DEFAULT_XACRO = os.path.abspath(
    os.path.join(MODULE_ROOT, "models", "generic_diff_drive", "generic_diff_drive.urdf.xacro")
)
DEFAULT_WORLD = os.path.abspath(os.path.join(MODULE_ROOT, "worlds", "basic", "calibration_room.sdf"))

if BRIDGE_SCRIPTS not in sys.path:
    sys.path.insert(0, BRIDGE_SCRIPTS)

from stop_bound_policy import DEFAULT_STOP_ZERO_THRESH_RAD_S  # noqa: E402
from stop_bound_policy import compute_post_watchdog_stop_bound_s  # noqa: E402
from stop_bound_policy import compute_rig_stop_bound_s  # noqa: E402
from stop_bound_policy import parse_diff_drive_xacro  # noqa: E402
from stop_bound_policy import parse_world_step_dt_s  # noqa: E402

CONFIG = {
    "cpp_oracle": os.environ.get("GAZEBO_STOP_BOUND_ORACLE", ""),
    "xacro": DEFAULT_XACRO,
    "world": DEFAULT_WORLD,
    "robot_yaml": DEFAULT_ROBOT_YAML,
    "skip_robot_yaml": False,
}


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def _read_yaml_float(text: str, key: str, path: str) -> float:
    match = re.search(rf"^\s*{re.escape(key)}:\s*([0-9]+(?:\.[0-9]+)?)\s*$", text, re.MULTILINE)
    if not match:
        raise AssertionError(f"missing key '{key}' in {path}")
    return float(match.group(1))


def _query_cpp_oracle(
    oracle_bin: str,
    max_speed: float,
    decel: float,
    tau: float,
    dt: float,
    zero_thresh: float = DEFAULT_STOP_ZERO_THRESH_RAD_S,
) -> float:
    payload = struct.pack("<5d", float(max_speed), float(decel), float(tau), float(dt), float(zero_thresh))
    proc = subprocess.run(
        [oracle_bin],
        input=payload,
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise AssertionError(f"C++ oracle failed rc={proc.returncode}: {err}")
    return float(proc.stdout.decode("ascii").strip())


class StopBoundConsistencyTests(unittest.TestCase):
    def _discover_robot_pairs(self) -> list[tuple[str, str]]:
        models_dir = os.path.dirname(os.path.dirname(os.path.abspath(CONFIG["xacro"])))
        primary_yaml = os.path.abspath(CONFIG["robot_yaml"])
        pairs = [(primary_yaml, os.path.abspath(CONFIG["xacro"]))]
        if os.path.basename(primary_yaml) == "model.yaml":
            for entry in sorted(os.listdir(models_dir)):
                my = os.path.join(models_dir, entry, "model.yaml")
                if not os.path.isfile(my) or os.path.abspath(my) == primary_yaml:
                    continue
                xr = os.path.join(models_dir, entry, f"{entry}.urdf.xacro")
                self.assertTrue(
                    os.path.isfile(xr),
                    f"model spec '{my}' has no matching model xacro '{xr}'",
                )
                pairs.append((my, xr))
            return pairs
        robots_dir = os.path.dirname(primary_yaml)
        for entry in sorted(os.listdir(robots_dir)):
            if not entry.endswith(".robot.yaml"):
                continue
            ry = os.path.join(robots_dir, entry)
            if os.path.abspath(ry) == primary_yaml:
                continue
            stem = entry[:-len(".robot.yaml")]
            xr = os.path.join(models_dir, stem, f"{stem}.urdf.xacro")
            self.assertTrue(
                os.path.isfile(xr),
                f"robot description '{ry}' has no matching model xacro '{xr}'",
            )
            pairs.append((ry, xr))
        return pairs

    def test_robot_yaml_matches_actual_xacro_and_world_step_bound(self) -> None:
        if CONFIG["skip_robot_yaml"]:
            self.skipTest("--skip-robot-yaml set")
        step_dt_s = parse_world_step_dt_s(CONFIG["world"])
        self.assertGreater(step_dt_s, 0.0)
        pairs = self._discover_robot_pairs()

        for robot_yaml, xacro_path in pairs:
            xacro_cfg = parse_diff_drive_xacro(xacro_path)
            with open(robot_yaml, encoding="utf-8") as fh:
                text = fh.read()
            if os.path.basename(robot_yaml) == "model.yaml":
                doc = yaml.safe_load(text) or {}
                ver = doc.get("model_schema_version")
                self.assertTrue(
                    ver == 1 and not isinstance(ver, bool),
                    f"{robot_yaml}: missing or unsupported model_schema_version={ver!r} (required 1)",
                )
            yaml_max_speed = _read_yaml_float(text, "max_wheel_speed_rad_s", robot_yaml)
            yaml_stop_decel = _read_yaml_float(text, "default_stop_decel_rad_s2", robot_yaml)
            yaml_stop_s = _read_yaml_float(text, "max_watchdog_stop_s", robot_yaml)

            self.assertAlmostEqual(yaml_max_speed, xacro_cfg["max_wheel_speed_rad_s"], places=6, msg=robot_yaml)
            self.assertAlmostEqual(yaml_stop_decel, xacro_cfg["decel_limit_rad_s2"], places=6, msg=robot_yaml)
            derived_s = compute_rig_stop_bound_s(xacro_path, CONFIG["world"])
            self.assertAlmostEqual(yaml_stop_s, round(derived_s, 3), places=6, msg=robot_yaml)

    def test_declared_body_visual_generators_build_valid_xml_and_stls_without_collisions(self) -> None:
        models_dir = os.path.dirname(os.path.dirname(os.path.abspath(CONFIG["xacro"])))
        checked = 0
        for entry in sorted(os.listdir(models_dir)):
            defaults_path = os.path.join(models_dir, entry, "launch_defaults.yaml")
            if not os.path.isfile(defaults_path):
                continue
            with open(defaults_path, encoding="utf-8") as fh:
                defaults = yaml.safe_load(fh) or {}
            if not defaults.get("requires_body_visual_xacro"):
                continue
            gen_name = str(defaults.get("body_visual_generator", "")).strip()
            out_name = str(defaults.get("body_visual_output", "")).strip()
            self.assertTrue(gen_name and out_name, f"missing generator/output keys in {defaults_path}")
            for bound_key in ("body_visual_min_visuals", "body_visual_min_meshes"):
                self.assertIn(bound_key, defaults, f"missing {bound_key} in {defaults_path}")
            min_visuals = int(defaults["body_visual_min_visuals"])
            min_meshes = int(defaults["body_visual_min_meshes"])
            self.assertGreaterEqual(min_visuals, 1, f"body_visual_min_visuals must be >= 1 in {defaults_path}")
            gen_script = os.path.join(models_dir, entry, gen_name)
            self.assertTrue(os.path.isfile(gen_script), f"missing {gen_script}")
            with tempfile.TemporaryDirectory(prefix="body_vis_", dir=_temp_parent()) as scratch:
                proc = subprocess.run(
                    [sys.executable, "-B", gen_script, "--out-dir", scratch],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                out_xacro = os.path.join(scratch, out_name)
                self.assertTrue(os.path.isfile(out_xacro), out_xacro)
                tree = ET.parse(out_xacro)
                root = tree.getroot()
                collisions = [e for e in root.iter() if e.tag.endswith("collision")]
                visuals = [e for e in root.iter() if e.tag.endswith("visual")]
                meshes = [e for e in root.iter() if e.tag.endswith("mesh")]
                self.assertEqual(len(collisions), 0, f"{out_xacro} must contain zero <collision> elements")
                self.assertGreaterEqual(
                    len(visuals),
                    min_visuals,
                    f"{entry}: {len(visuals)} visuals < body_visual_min_visuals {min_visuals} ({defaults_path})",
                )
                self.assertGreaterEqual(
                    len(meshes),
                    min_meshes,
                    f"{entry}: {len(meshes)} meshes < body_visual_min_meshes {min_meshes} ({defaults_path})",
                )
                for mesh in meshes:
                    uri = mesh.attrib.get("filename", "")
                    self.assertTrue(uri.startswith("file://"), uri)
                    stl_path = uri[len("file://") :]
                    self.assertTrue(os.path.isfile(stl_path), stl_path)
                    size = os.path.getsize(stl_path)
                    self.assertGreater(size, 84, stl_path)
                    self.assertEqual((size - 84) % 50, 0, f"corrupt binary STL size {size} for {stl_path}")
            checked += 1
        self.assertGreaterEqual(checked, 1, "expected at least one model declaring requires_body_visual_xacro")

    def test_compiled_defaults_and_configured_rig_derive_distinct_bounds(self) -> None:
        rig_s = compute_rig_stop_bound_s(CONFIG["xacro"], CONFIG["world"])
        compiled_defaults_s = compute_post_watchdog_stop_bound_s(25.0, 16.0, 0.04, 0.001)
        ramp16_tau03_s = compute_post_watchdog_stop_bound_s(25.0, 16.0, 0.03, 0.001)
        coarse_10ms_s = compute_post_watchdog_stop_bound_s(25.0, 18.0, 0.03, 0.010)
        self.assertAlmostEqual(rig_s, 1.578, places=6)
        self.assertAlmostEqual(compiled_defaults_s, 1.822, places=6)
        self.assertAlmostEqual(ramp16_tau03_s, 1.749, places=6)
        self.assertGreater(compiled_defaults_s, ramp16_tau03_s)
        self.assertGreater(ramp16_tau03_s, rig_s)
        self.assertAlmostEqual(coarse_10ms_s, 1.580, places=6)

    def test_cpp_and_python_stop_bound_match_on_configured_inputs_and_sweep(self) -> None:
        oracle_bin = CONFIG["cpp_oracle"]
        if oracle_bin:
            self.assertTrue(
                os.path.isfile(oracle_bin),
                f"missing required --cpp-oracle binary (build gazebo_stop_bound_oracle first): '{oracle_bin}'",
            )
        else:
            candidates = (
                os.path.join(MODULE_ROOT, "plugins", "build", "gazebo_stop_bound_oracle"),
                "/opt/gazebo_sim/bin/gazebo_stop_bound_oracle",
            )
            oracle_bin = next((c for c in candidates if os.path.isfile(c)), "")
            if not oracle_bin:
                self.skipTest(
                    "gazebo_stop_bound_oracle C++ binary not built in this environment "
                    "(verified during simulator Docker build via --cpp-oracle)"
                )
        step_dt_s = parse_world_step_dt_s(CONFIG["world"])
        xacro_paths = (
            [os.path.abspath(CONFIG["xacro"])]
            if CONFIG["skip_robot_yaml"]
            else [xr for _, xr in self._discover_robot_pairs()]
        )
        cases = []
        for xacro_path in xacro_paths:
            xacro_cfg = parse_diff_drive_xacro(xacro_path)
            cases.append(
                (
                    xacro_cfg["max_wheel_speed_rad_s"],
                    xacro_cfg["decel_limit_rad_s2"],
                    xacro_cfg["tau_motor_s"],
                    step_dt_s,
                    DEFAULT_STOP_ZERO_THRESH_RAD_S,
                )
            )
        cases.extend(
            [
                (25.0, 16.0, 0.04, 0.001, DEFAULT_STOP_ZERO_THRESH_RAD_S),
                (25.0, 16.0, 0.03, 0.001, DEFAULT_STOP_ZERO_THRESH_RAD_S),
                (25.0, 18.0, 0.05, 0.001, DEFAULT_STOP_ZERO_THRESH_RAD_S),
                (25.0, 18.0, 0.03, 0.010, DEFAULT_STOP_ZERO_THRESH_RAD_S),
                (12.5, 10.0, 0.08, 0.002, 5e-3),
                (20.0, 30.0, 0.0, 0.001, DEFAULT_STOP_ZERO_THRESH_RAD_S),
            ]
        )
        for max_speed, decel, tau, dt, zt in cases:
            py_val = compute_post_watchdog_stop_bound_s(max_speed, decel, tau, dt, zt)
            cpp_val = _query_cpp_oracle(oracle_bin, max_speed, decel, tau, dt, zt)
            self.assertLessEqual(
                abs(cpp_val - py_val),
                1e-12,
                f"C++/Python mismatch for {(max_speed, decel, tau, dt, zt)}: cpp={cpp_val} py={py_val}",
            )

    def test_xml_readers_refuse_duplicates_ambiguous_physics_and_malformed_files(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stop_bound_xml_", dir=_temp_parent()) as scratch:
            dup_xacro = os.path.join(scratch, "dup.xacro")
            with open(dup_xacro, "w", encoding="utf-8") as fh:
                fh.write(
                    "<robot><gazebo><plugin name='gazebo_sim::DiffDriveFidelityPlugin'>"
                    "<max_wheel_speed_rad_s>25.0</max_wheel_speed_rad_s>"
                    "<decel_limit_rad_s2>18.0</decel_limit_rad_s2>"
                    "<tau_motor_s>0.03</tau_motor_s><tau_motor_s>0.01</tau_motor_s>"
                    "</plugin></gazebo></robot>"
                )
            with self.assertRaises(ValueError):
                parse_diff_drive_xacro(dup_xacro)

            ambig_world = os.path.join(scratch, "ambig_physics.sdf")
            with open(ambig_world, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'>"
                    "<physics name='p1'><max_step_size>0.01</max_step_size></physics>"
                    "<physics name='p2'><max_step_size>0.001</max_step_size></physics>"
                    "</world></sdf>"
                )
            with self.assertRaises(ValueError):
                parse_world_step_dt_s(ambig_world)

            default_world = os.path.join(scratch, "default_physics.sdf")
            with open(default_world, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'>"
                    "<physics name='p1'><max_step_size>0.01</max_step_size></physics>"
                    "<physics name='p2' default='true'><max_step_size>0.001</max_step_size></physics>"
                    "</world></sdf>"
                )
            self.assertAlmostEqual(parse_world_step_dt_s(default_world), 0.001, places=9)

            dup_step_world = os.path.join(scratch, "dup_step.sdf")
            with open(dup_step_world, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><physics name='p1'>"
                    "<max_step_size>0.001</max_step_size><max_step_size>0.01</max_step_size>"
                    "</physics></world></sdf>"
                )
            with self.assertRaises(ValueError):
                parse_world_step_dt_s(dup_step_world)

            bad_xml = os.path.join(scratch, "broken.xacro")
            with open(bad_xml, "w", encoding="utf-8") as fh:
                fh.write("<robot><plugin>")
            with self.assertRaises(ET.ParseError):
                parse_diff_drive_xacro(bad_xml)
            with self.assertRaises(ET.ParseError):
                parse_world_step_dt_s(bad_xml)

    def test_sim_gate_common_malformed_xml_raises_cannot_run(self) -> None:
        try:
            import sim_gate_common
        except ModuleNotFoundError:
            self.skipTest("pyzmq unavailable on host; sim_gate_common tested in container")
        with tempfile.TemporaryDirectory(prefix="stop_bound_bad_", dir=_temp_parent()) as scratch:
            bad_xml = os.path.join(scratch, "broken.xacro")
            with open(bad_xml, "w", encoding="utf-8") as fh:
                fh.write("<robot><plugin>")
            with self.assertRaises(sim_gate_common.CannotRunError):
                sim_gate_common.derive_rig_watchdog_limits(bad_xml, CONFIG["world"])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--cpp-oracle", default="")
    parser.add_argument("--xacro", default=CONFIG["xacro"])
    parser.add_argument("--world", default=CONFIG["world"])
    parser.add_argument("--robot-yaml", default=CONFIG["robot_yaml"])
    parser.add_argument("--skip-robot-yaml", action="store_true")
    known, rest = parser.parse_known_args(argv)
    if known.cpp_oracle:
        CONFIG["cpp_oracle"] = known.cpp_oracle
    CONFIG["xacro"] = known.xacro
    CONFIG["world"] = known.world
    CONFIG["robot_yaml"] = known.robot_yaml
    CONFIG["skip_robot_yaml"] = known.skip_robot_yaml
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(StopBoundConsistencyTests)
    runner = unittest.TextTestRunner(verbosity=2 if "-v" in rest else 1)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
