"""Central loader for models/common/sensor_registry.yaml."""
from __future__ import annotations

import os
from functools import lru_cache
from typing import Any

import yaml

_EXPECTED_SCHEMA_VERSION = 1


def _find_registry_path(models_dir: str | None = None) -> str:
    candidates: list[str] = []
    if models_dir:
        candidates.append(os.path.join(models_dir, "common", "sensor_registry.yaml"))
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.extend([
        os.path.normpath(os.path.join(here, "..", "..", "..", "..", "..", "models", "common", "sensor_registry.yaml")),
        "/opt/gazebo_sim/models/common/sensor_registry.yaml",
    ])
    for cand in candidates:
        if os.path.isfile(cand):
            return os.path.realpath(cand)
    raise RuntimeError(f"sensor_registry.yaml not found (searched: {', '.join(candidates)})")


@lru_cache(maxsize=8)
def _load_registry_file(resolved_path: str) -> dict[str, Any]:
    with open(resolved_path, encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    if not isinstance(doc, dict):
        raise RuntimeError(f"invalid sensor_registry.yaml at '{resolved_path}': expected mapping")
    ver = doc.get("schema_version")
    if ver != _EXPECTED_SCHEMA_VERSION or isinstance(ver, bool):
        raise RuntimeError(
            f"unsupported sensor_registry.yaml schema_version={ver!r} at '{resolved_path}' (expected {_EXPECTED_SCHEMA_VERSION})"
        )
    if not isinstance(doc.get("depth_cameras"), dict) or not isinstance(doc.get("lidars_2d"), dict):
        raise RuntimeError(f"invalid sensor_registry.yaml at '{resolved_path}': missing depth_cameras or lidars_2d")
    return doc


def load_sensor_registry(models_dir: str | None = None) -> dict[str, Any]:
    """Load and cache the canonical sensor registry."""
    return _load_registry_file(_find_registry_path(models_dir))


def _build_alias_map(entries: dict[str, Any], *, filter_key: str | None = None) -> dict[str, str]:
    alias_map: dict[str, str] = {}
    for canonical, spec in entries.items():
        if not isinstance(spec, dict):
            continue
        if filter_key and not bool(spec.get(filter_key, False)):
            continue
        canon_tok = str(canonical).strip().lower()
        alias_map[canon_tok] = str(canonical)
        for alias in spec.get("aliases") or []:
            tok = str(alias).strip().lower()
            if tok:
                alias_map[tok] = str(canonical)
    return alias_map


def resolve_depth_camera(name: str | None, models_dir: str | None = None) -> dict[str, Any] | None:
    """Resolve a canonical or aliased depth camera name to a copy of its registry spec."""
    tok = (name or "").strip().lower()
    if not tok:
        return None
    cams = load_sensor_registry(models_dir)["depth_cameras"]
    canon = _build_alias_map(cams).get(tok)
    if canon is None:
        return None
    out = dict(cams[canon])
    out["model"] = canon
    return out


def normalize_wrist_camera_model(raw: str, models_dir: str | None = None) -> str:
    """Normalize a swappable wrist camera name/alias via sensor_registry.yaml."""
    tok = (raw or "").strip().lower()
    if not tok:
        return ""
    cams = load_sensor_registry(models_dir)["depth_cameras"]
    aliases = _build_alias_map(cams, filter_key="swappable_wrist")
    if tok not in aliases:
        valid = ", ".join(sorted(aliases.keys()))
        raise RuntimeError(f"invalid wrist_camera_model '{raw}' (expected: {valid})")
    return aliases[tok]


def list_wrist_camera_cli_tokens(models_dir: str | None = None) -> list[str]:
    """Return canonical names first followed by aliases for all swappable wrist cameras."""
    cams = load_sensor_registry(models_dir)["depth_cameras"]
    tokens: list[str] = []
    for canonical, spec in cams.items():
        if not isinstance(spec, dict) or not bool(spec.get("swappable_wrist", False)):
            continue
        tokens.append(str(canonical))
        for alias in spec.get("aliases") or []:
            tok = str(alias).strip().lower()
            if tok and tok not in tokens:
                tokens.append(tok)
    return tokens


def get_swappable_wrist_camera_presets(models_dir: str | None = None) -> dict[str, dict[str, Any]]:
    """Return preset overrides keyed by canonical swappable wrist camera model."""
    cams = load_sensor_registry(models_dir)["depth_cameras"]
    presets: dict[str, dict[str, Any]] = {}
    for canonical, spec in cams.items():
        if not isinstance(spec, dict) or not bool(spec.get("swappable_wrist", False)):
            continue
        presets[str(canonical)] = {
            "model": str(canonical),
            "baseline_m": float(spec["baseline_m"]),
            "min_depth_m": float(spec["min_depth_m"]),
            "max_depth_m": float(spec["max_depth_m"]),
            "t_color_from_depth_opt_m": [float(v) for v in spec["t_color_from_depth_opt_m"]],
            "default_subpixel_rms_px": float(spec.get("default_subpixel_rms_px", 0.08)),
        }
    return presets


def get_depth_camera_display_name(name: str | None, models_dir: str | None = None, default: str = "RealSense D435") -> str:
    spec = resolve_depth_camera(name, models_dir)
    if spec and spec.get("display_name"):
        return str(spec["display_name"])
    return default


def is_gpu_only_depth_camera(name: str | None, models_dir: str | None = None) -> bool:
    spec = resolve_depth_camera(name, models_dir)
    return bool(spec and spec.get("gpu_only_depth", False))


def resolve_depth_camera_min_depth_m(
    name: str | None,
    width: str | int,
    height: str | int,
    fallback_min_m: float,
    models_dir: str | None = None,
) -> float:
    """Resolve resolution-dependent Min-Z from sensor_registry.yaml, keeping fallback_min_m as floor."""
    floor_m = float(fallback_min_m)
    spec = resolve_depth_camera(name, models_dir)
    if not spec:
        return floor_m
    table = spec.get("min_depth_by_resolution_m")
    if not isinstance(table, dict):
        return floor_m
    try:
        key = f"{int(str(width).strip())}x{int(str(height).strip())}"
    except (TypeError, ValueError):
        return floor_m
    if key in table:
        return max(floor_m, float(table[key]))
    return floor_m


def resolve_lidar_2d(name: str | None, models_dir: str | None = None) -> dict[str, Any] | None:
    tok = (name or "").strip().lower()
    if not tok:
        return None
    lidars = load_sensor_registry(models_dir)["lidars_2d"]
    canon = _build_alias_map(lidars).get(tok)
    if canon is None:
        return None
    out = dict(lidars[canon])
    out["model"] = canon
    return out


def get_swappable_lidar_presets(models_dir: str | None = None) -> dict[str, dict[str, Any]]:
    """Return GPU LiDAR composer preset fields for all swappable 2D LiDARs."""
    lidars = load_sensor_registry(models_dir)["lidars_2d"]
    presets: dict[str, dict[str, Any]] = {}
    for canonical, spec in lidars.items():
        if not isinstance(spec, dict) or not bool(spec.get("swappable_tb3", False)):
            continue
        presets[str(canonical)] = {
            "beams": int(spec["beams"]),
            "rate_hz": float(spec["rate_hz"]),
            "min_range_m": float(spec["min_range_m"]),
            "max_range_m": float(spec["max_range_m"]),
            "range_noise_per_m": float(spec["range_noise_per_m"]),
        }
    return presets
