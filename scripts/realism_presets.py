#!/usr/bin/env python3
"""Loader and resolver for hardware-grounded sensor realism presets."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

_DEFAULT_YAML_CANDIDATES = (
    Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml",
    Path("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/config/realism_presets.yaml"),
)


def find_presets_yaml(explicit_path: Path | None = None) -> Path:
    if explicit_path is not None:
        return explicit_path
    for candidate in _DEFAULT_YAML_CANDIDATES:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "realism_presets.yaml not found in any expected location: "
        + ", ".join(str(p) for p in _DEFAULT_YAML_CANDIDATES)
    )


def load_realism_presets(yaml_path: Path | None = None) -> dict[str, Any]:
    path = find_presets_yaml(yaml_path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "presets" not in data:
        raise RuntimeError(f"invalid realism presets YAML: '{path}'")
    return data


def normalize_realism_level(level: str, presets_doc: dict[str, Any] | None = None) -> str:
    token = (level or "").strip().lower()
    if not token:
        return ""
    doc = presets_doc if presets_doc is not None else load_realism_presets()
    aliases = doc.get("aliases", {}) or {}
    canonical = str(aliases.get(token, token))
    if canonical not in doc["presets"]:
        valid = sorted(set(doc["presets"].keys()) | set(aliases.keys()))
        raise RuntimeError(f"unsupported realism preset '{level}' (expected: {', '.join(valid)})")
    return canonical


def resolve_realism_overrides(
    level: str,
    robot: str = "",
    yaml_path: Path | None = None,
) -> dict[str, str]:
    """Return flat launch-argument overrides for the requested realism level and robot."""
    token = (level or "").strip().lower()
    if not token:
        return {}
    doc = load_realism_presets(yaml_path)
    canonical = normalize_realism_level(token, doc)
    spec = doc["presets"][canonical]
    merged: dict[str, str] = {}
    for section in ("lidar", "imu", "depth"):
        for k, v in (spec.get(section) or {}).items():
            merged[str(k)] = str(v)
    robot_ov = (spec.get("robot_overrides") or {}).get(robot, {}) or {}
    for k, v in robot_ov.items():
        merged[str(k)] = str(v)
    return merged
