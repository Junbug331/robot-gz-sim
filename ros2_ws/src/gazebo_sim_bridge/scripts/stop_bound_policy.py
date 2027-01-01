#!/usr/bin/env python3
"""Derived post-watchdog wheel stop-time bound and XML rig/world parameter readers."""

import math
import xml.etree.ElementTree as ET

DEFAULT_STOP_ZERO_THRESH_RAD_S = 1e-3


def _local_tag(tag: str) -> str:
    if "}" in tag:
        return tag.rsplit("}", 1)[1]
    return tag


def compute_post_watchdog_stop_bound_s(
    max_wheel_speed_rad_s: float,
    stop_decel_rad_s2: float,
    tau_motor_s: float,
    step_dt_s: float,
    zero_thresh_rad_s: float = DEFAULT_STOP_ZERO_THRESH_RAD_S,
) -> float:
    """Compute exact discrete-step upper bound on post-watchdog stop time in simulation seconds.

    Includes whole-step rounding for both the linear deceleration ramp and the first-order
    ZOH motor-lag decay tail (alpha = 1 - exp(-step_dt_s / tau_motor_s)).
    """
    vals = (max_wheel_speed_rad_s, stop_decel_rad_s2, tau_motor_s, step_dt_s, zero_thresh_rad_s)
    if any(not math.isfinite(v) for v in vals):
        return 0.0
    if max_wheel_speed_rad_s <= 0.0 or stop_decel_rad_s2 <= 0.0 or step_dt_s <= 0.0 or tau_motor_s < 0.0:
        return 0.0
    if zero_thresh_rad_s <= 0.0:
        return 0.0

    ramp_steps = math.ceil(max_wheel_speed_rad_s / (stop_decel_rad_s2 * step_dt_s))
    ramp_s = ramp_steps * step_dt_s
    tail_s = 0.0
    if tau_motor_s > 0.0:
        tail_start = min(max_wheel_speed_rad_s, stop_decel_rad_s2 * tau_motor_s)
        if tail_start > zero_thresh_rad_s:
            continuous_tail_s = tau_motor_s * math.log(tail_start / zero_thresh_rad_s)
            tail_s = math.ceil(continuous_tail_s / step_dt_s) * step_dt_s
    return ramp_s + tail_s


def parse_diff_drive_xacro(xacro_path: str) -> dict[str, float]:
    """Read DiffDriveFidelityPlugin speed, decel, and motor-lag tags directly from robot xacro."""
    tree = ET.parse(xacro_path)
    root = tree.getroot()
    plugins = [
        elem
        for elem in root.iter()
        if _local_tag(elem.tag) == "plugin" and "DiffDriveFidelityPlugin" in elem.attrib.get("name", "")
    ]
    if len(plugins) != 1:
        raise ValueError(f"expected exactly 1 DiffDriveFidelityPlugin block in '{xacro_path}', found {len(plugins)}")
    plugin_node = plugins[0]

    xacro_arg_defaults: dict[str, str] = {}
    for elem in root.iter():
        if _local_tag(elem.tag) == "arg" and "name" in elem.attrib and "default" in elem.attrib:
            xacro_arg_defaults[elem.attrib["name"]] = elem.attrib["default"]

    required = ("max_wheel_speed_rad_s", "decel_limit_rad_s2", "tau_motor_s")
    out: dict[str, float] = {}
    for child in plugin_node:
        tag = _local_tag(child.tag)
        if tag in required:
            if tag in out:
                raise ValueError(f"duplicate <{tag}> in DiffDriveFidelityPlugin block of '{xacro_path}'")
            text = (child.text or "").strip()
            if text.startswith("$(arg ") and text.endswith(")"):
                arg_name = text[len("$(arg ") : -1].strip()
                if arg_name in xacro_arg_defaults:
                    text = xacro_arg_defaults[arg_name].strip()
            try:
                val = float(text)
            except ValueError as exc:
                raise ValueError(f"non-numeric <{tag}>='{text}' in '{xacro_path}'") from exc
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"invalid <{tag}>={val} in '{xacro_path}'")
            out[tag] = val
    missing = [k for k in required if k not in out]
    if missing:
        raise ValueError(f"missing DiffDriveFidelityPlugin tag(s) {missing} in '{xacro_path}'")
    return out


def parse_world_step_dt_s(world_sdf_path: str) -> float:
    """Read <physics><max_step_size> directly from a Gazebo Harmonic .sdf world file."""
    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    physics_nodes = [elem for elem in root.iter() if _local_tag(elem.tag) == "physics"]
    if not physics_nodes:
        raise ValueError(f"no <physics> element found in '{world_sdf_path}'")
    if len(physics_nodes) == 1:
        selected = physics_nodes[0]
    else:
        defaults = [
            p for p in physics_nodes if (p.attrib.get("default") or "").strip().lower() in ("true", "1")
        ]
        if len(defaults) != 1:
            raise ValueError(
                f"expected exactly 1 default <physics> element in '{world_sdf_path}', "
                f"found {len(defaults)} across {len(physics_nodes)} physics blocks"
            )
        selected = defaults[0]

    step_nodes = [child for child in selected if _local_tag(child.tag) == "max_step_size"]
    if len(step_nodes) != 1:
        raise ValueError(
            f"expected exactly 1 <max_step_size> inside selected <physics> of '{world_sdf_path}', "
            f"found {len(step_nodes)}"
        )
    text = (step_nodes[0].text or "").strip()
    try:
        val = float(text)
    except ValueError as exc:
        raise ValueError(f"non-numeric <max_step_size>='{text}' in '{world_sdf_path}'") from exc
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"invalid <max_step_size>={val} in '{world_sdf_path}'")
    return val


def compute_rig_stop_bound_s(
    xacro_path: str,
    world_sdf_path: str,
    zero_thresh_rad_s: float = DEFAULT_STOP_ZERO_THRESH_RAD_S,
) -> float:
    """Compute post-watchdog stop bound strictly from the active robot xacro and world SDF."""
    cfg = parse_diff_drive_xacro(xacro_path)
    step_dt_s = parse_world_step_dt_s(world_sdf_path)
    return compute_post_watchdog_stop_bound_s(
        max_wheel_speed_rad_s=cfg["max_wheel_speed_rad_s"],
        stop_decel_rad_s2=cfg["decel_limit_rad_s2"],
        tau_motor_s=cfg["tau_motor_s"],
        step_dt_s=step_dt_s,
        zero_thresh_rad_s=zero_thresh_rad_s,
    )
