#!/usr/bin/env python3
"""Refuse Gazebo Harmonic SDF worlds with collision shapes invisible to SweptLidarPlugin.

SweptLidarPlugin ray-traces Box, Cylinder, and Sphere collision primitives only.
This guard enforces a strict allowlist on every <collision><geometry> (including
recursively resolved <include><uri> models):
  - Allowed: <box>, <cylinder>, <sphere>, plus a world-horizontal <plane> (world-frame
    unit normal 0 0 +/-1 following SDFormat <include><pose> override semantics and composing
    effective <model>/<link>/<collision> <pose> rotations) inside an effective
    <model name="ground_plane">.
  - Refused: <mesh>, <capsule>, <ellipsoid>, <heightmap>, <polyline>, rotated/tilted
    or non-ground_plane <plane>, invalid/relative <pose>, <placement_frame>, or merge="true"
    on a plane chain, empty/unknown geometry, and unresolved <include> URIs.
"""

import argparse
from dataclasses import dataclass
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

ALLOWED_PRIMITIVES = frozenset({"box", "cylinder", "sphere"})
POSE_OWNER_TAGS = frozenset({"link", "collision"})
IDENTITY_ROT: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_PARENT_1 = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
_PARENT_2 = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
MODULE_ROOT = _PARENT_1 if os.path.isdir(os.path.join(_PARENT_1, "models")) else _PARENT_2
DEFAULT_MODELS_DIR = os.path.abspath(os.path.join(MODULE_ROOT, "models"))
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
SLIP_MAP_COMMENT_RE = re.compile(r"<!--\s*slip_map:\s*(\S+)\s*-->")


@dataclass(frozen=True)
class _IncludeOverride:
    """SDFormat 1.8+ //include overrides applied to the included file's top-level <model>."""

    name_override: str
    has_pose: bool
    pose_rot: tuple[tuple[float, float, float], ...]
    pose_valid: bool
    merged: bool


def _local_tag(tag: str) -> str:
    if "}" in tag:
        return tag.rsplit("}", 1)[1]
    return tag


def _mat3_mul(
    a: tuple[tuple[float, float, float], ...],
    b: tuple[tuple[float, float, float], ...],
) -> tuple[tuple[float, float, float], ...]:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat3_vec(
    m: tuple[tuple[float, float, float], ...],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _rot_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = ((1.0, 0.0, 0.0), (0.0, cr, -sr), (0.0, sr, cr))
    ry = ((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp))
    rz = ((cy, -sy, 0.0), (sy, cy, 0.0), (0.0, 0.0, 1.0))
    return _mat3_mul(_mat3_mul(rz, ry), rx)


def _rot_from_quat_xyzw(
    qx: float, qy: float, qz: float, qw: float
) -> tuple[tuple[float, float, float], ...] | None:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm <= 1e-12:
        return None
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def _parse_element_pose_rot(
    elem: ET.Element,
) -> tuple[tuple[tuple[float, float, float], ...], bool]:
    """Return (rotation_matrix, is_valid) for direct <pose> child of an SDF element."""
    poses = [c for c in elem if _local_tag(c.tag) == "pose"]
    if not poses:
        return IDENTITY_ROT, True
    if len(poses) > 1:
        return IDENTITY_ROT, False
    pose_el = poses[0]
    if (pose_el.attrib.get("relative_to") or "").strip():
        return IDENTITY_ROT, False
    rot_fmt = (pose_el.attrib.get("rotation_format") or "euler_rpy").strip().lower()
    deg_flag = (pose_el.attrib.get("degrees") or "false").strip().lower() in ("true", "1")
    text = (pose_el.text or "").strip()
    if not text:
        return IDENTITY_ROT, True
    parts = text.split()
    try:
        vals = [float(p) for p in parts]
    except ValueError:
        return IDENTITY_ROT, False
    if any(not math.isfinite(v) for v in vals):
        return IDENTITY_ROT, False
    if rot_fmt == "euler_rpy":
        if len(vals) != 6:
            return IDENTITY_ROT, False
        roll, pitch, yaw = vals[3], vals[4], vals[5]
        if deg_flag:
            roll, pitch, yaw = math.radians(roll), math.radians(pitch), math.radians(yaw)
        return _rot_from_rpy(roll, pitch, yaw), True
    if rot_fmt == "quat_xyzw":
        if len(vals) != 7 or deg_flag:
            return IDENTITY_ROT, False
        rot = _rot_from_quat_xyzw(vals[3], vals[4], vals[5], vals[6])
        if rot is None:
            return IDENTITY_ROT, False
        return rot, True
    return IDENTITY_ROT, False


def _is_horizontal_ground_plane(
    plane_elem: ET.Element,
    trail: list[str],
    world_rot: tuple[tuple[float, float, float], ...],
    pose_valid: bool,
) -> bool:
    if not pose_valid:
        return False
    model_labels = [item for item in trail if item.startswith("model")]
    if not model_labels or model_labels[-1] != "model[ground_plane]":
        return False
    normal_text = ""
    for child in plane_elem:
        if _local_tag(child.tag) == "normal" and child.text:
            normal_text = child.text.strip()
            break
    if not normal_text:
        nx, ny, nz = 0.0, 0.0, 1.0
    else:
        parts = normal_text.split()
        if len(parts) != 3:
            return False
        try:
            nx, ny, nz = (float(p) for p in parts)
        except ValueError:
            return False
        if not all(math.isfinite(v) for v in (nx, ny, nz)):
            return False
    n_len = math.sqrt(nx * nx + ny * ny + nz * nz)
    if not math.isfinite(n_len) or n_len <= 1e-12:
        return False
    wx, wy, wz = _mat3_vec(world_rot, (nx / n_len, ny / n_len, nz / n_len))
    return abs(wx) <= 1e-6 and abs(wy) <= 1e-6 and abs(abs(wz) - 1.0) <= 1e-6


def _extract_model_sdf_from_dir(model_dir: str) -> str | None:
    cfg = os.path.join(model_dir, "model.config")
    if os.path.isfile(cfg):
        try:
            root = ET.parse(cfg).getroot()
            for child in root:
                if _local_tag(child.tag) == "sdf" and child.text:
                    cand = os.path.join(model_dir, child.text.strip())
                    if os.path.isfile(cand):
                        return os.path.abspath(cand)
        except (ET.ParseError, OSError):
            pass
    default_sdf = os.path.join(model_dir, "model.sdf")
    if os.path.isfile(default_sdf):
        return os.path.abspath(default_sdf)
    return None


def _resolve_include_uri(uri: str, base_dir: str, search_dirs: list[str]) -> str | None:
    uri = uri.strip()
    if not uri:
        return None
    if uri.startswith("file://"):
        cand = uri[len("file://") :]
        if os.path.isfile(cand):
            return os.path.abspath(cand)
        if os.path.isdir(cand):
            return _extract_model_sdf_from_dir(cand)
        return None
    if uri.startswith("model://"):
        rel = uri[len("model://") :].lstrip("/")
        for root in search_dirs:
            cand = os.path.join(root, rel)
            if os.path.isfile(cand):
                return os.path.abspath(cand)
            if os.path.isdir(cand):
                found = _extract_model_sdf_from_dir(cand)
                if found:
                    return found
        return None
    for root in [base_dir] + search_dirs:
        cand = uri if os.path.isabs(uri) else os.path.join(root, uri)
        if os.path.isfile(cand):
            return os.path.abspath(cand)
        if os.path.isdir(cand):
            found = _extract_model_sdf_from_dir(cand)
            if found:
                return found
    return None


def _build_search_dirs(world_path: str, extra_search_dirs: list[str] | None = None) -> list[str]:
    dirs: list[str] = [os.path.dirname(os.path.abspath(world_path)), DEFAULT_MODELS_DIR]
    env_paths = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    for item in env_paths.split(":"):
        if item and os.path.isdir(item):
            dirs.append(os.path.abspath(item))
    if extra_search_dirs:
        for item in extra_search_dirs:
            if item:
                dirs.append(os.path.abspath(item))
    seen: set[str] = set()
    uniq: list[str] = []
    for d in dirs:
        if d not in seen:
            seen.add(d)
            uniq.append(d)
    return uniq


def _parse_include_override(inc_node: ET.Element) -> _IncludeOverride:
    """Extract SDFormat //include overrides (<name>, <pose>, <placement_frame>, @merge)."""
    name_override = ""
    has_pose = False
    has_placement_frame = False
    for child in inc_node:
        ctag = _local_tag(child.tag)
        if ctag == "name" and child.text and not name_override:
            name_override = child.text.strip()
        elif ctag == "pose":
            has_pose = True
        elif ctag == "placement_frame" and (child.text or "").strip():
            has_placement_frame = True
    merged = (inc_node.attrib.get("merge") or "").strip().lower() in ("true", "1")
    inc_rot, inc_pose_ok = _parse_element_pose_rot(inc_node)
    return _IncludeOverride(
        name_override=name_override,
        has_pose=has_pose,
        pose_rot=inc_rot,
        pose_valid=inc_pose_ok and (not has_placement_frame) and (not merged),
        merged=merged,
    )


def _resolve_slip_map_path(raw_uri: str, base_dir: str) -> str:
    uri = raw_uri.strip()
    if uri.startswith("file://"):
        uri = uri[len("file://") :]
    if uri.startswith("/opt/gazebo_sim/") and not os.path.isfile(uri):
        return os.path.abspath(os.path.join(MODULE_ROOT, uri[len("/opt/gazebo_sim/") :]))
    if os.path.isabs(uri):
        return uri
    return os.path.abspath(os.path.join(base_dir, uri))


def _check_slip_map_png(raw_uri: str, base_dir: str, abs_path: str, loc: str) -> str | None:
    uri = raw_uri.strip()
    if not uri:
        return f"{abs_path}: slip_map '{loc}' is empty (LookupWheelSlip requires a square 8-bit RGB PNG)"
    resolved = _resolve_slip_map_path(uri, base_dir)
    if not os.path.isfile(resolved):
        return f"{abs_path}: slip_map '{loc}' uri='{uri}' not found at '{resolved}'"
    try:
        with open(resolved, "rb") as fh:
            hdr = fh.read(26)
    except OSError as exc:
        return f"{abs_path}: slip_map '{loc}' uri='{uri}' unreadable: {exc}"
    if len(hdr) < 26 or hdr[:8] != PNG_SIGNATURE or hdr[12:16] != b"IHDR":
        return f"{abs_path}: slip_map '{loc}' uri='{uri}' is not a valid PNG file"
    width, height, bit_depth, color_type = struct.unpack(">IIBB", hdr[16:26])
    if width <= 0 or height <= 0 or width != height:
        return f"{abs_path}: slip_map '{loc}' uri='{uri}' is non-square ({width}x{height}); LookupWheelSlip requires width == height"
    if bit_depth != 8 or color_type != 2:
        return f"{abs_path}: slip_map '{loc}' uri='{uri}' has bit_depth={bit_depth} color_type={color_type}; expected 8-bit RGB PNG"
    return None


def _inspect_sdf_recursive(
    sdf_path: str,
    search_dirs: list[str],
    visited: set[str],
    trail_prefix: list[str],
    parent_rot: tuple[tuple[float, float, float], ...] = IDENTITY_ROT,
    parent_pose_valid: bool = True,
    include_override: _IncludeOverride | None = None,
) -> tuple[int, list[str]]:
    abs_path = os.path.abspath(sdf_path)
    if abs_path in visited:
        return 0, [f"{abs_path}: recursive <include> cycle detected"]
    visited = visited | {abs_path}

    tree = ET.parse(abs_path)
    root = tree.getroot()
    collision_count = 0
    violations: list[str] = []
    base_dir = os.path.dirname(abs_path)

    def walk(
        node: ET.Element,
        trail: list[str],
        cur_rot: tuple[tuple[float, float, float], ...],
        cur_pose_valid: bool,
        active_override: _IncludeOverride | None = None,
    ) -> None:
        nonlocal collision_count
        tag = _local_tag(node.tag)
        name = node.attrib.get("name", "")
        next_rot = cur_rot
        next_pose_valid = cur_pose_valid

        if tag == "model":
            has_model_pf = bool((node.attrib.get("placement_frame") or "").strip())
            if active_override is not None:
                effective_name = active_override.name_override or name
                label = "model_merged" if active_override.merged else (
                    f"model[{effective_name}]" if effective_name else "model"
                )
                if active_override.has_pose:
                    # SDFormat 1.8+ Section 1.4.3: //include/pose replaces //model/pose.
                    elem_rot = active_override.pose_rot
                    elem_ok = active_override.pose_valid and (not has_model_pf)
                else:
                    elem_rot, model_pose_ok = _parse_element_pose_rot(node)
                    elem_ok = model_pose_ok and active_override.pose_valid and (not has_model_pf)
            else:
                label = f"model[{name}]" if name else "model"
                elem_rot, model_pose_ok = _parse_element_pose_rot(node)
                elem_ok = model_pose_ok and (not has_model_pf)
            next_trail = trail + [label]
            next_pose_valid = cur_pose_valid and elem_ok
            next_rot = _mat3_mul(cur_rot, elem_rot) if next_pose_valid else IDENTITY_ROT
            for child in node:
                walk(child, next_trail, next_rot, next_pose_valid, None)
            return

        label = f"{tag}[{name}]" if name else tag
        next_trail = trail + [label]

        if tag in POSE_OWNER_TAGS:
            elem_rot, elem_ok = _parse_element_pose_rot(node)
            next_pose_valid = cur_pose_valid and elem_ok
            next_rot = _mat3_mul(cur_rot, elem_rot) if next_pose_valid else IDENTITY_ROT

        if tag == "include":
            uri_text = ""
            for child in node:
                if _local_tag(child.tag) == "uri" and child.text:
                    uri_text = child.text.strip()
                    break
            resolved = _resolve_include_uri(uri_text, base_dir, search_dirs)
            loc = "/".join(next_trail)
            if resolved is None:
                violations.append(
                    f"{abs_path}: include '{loc}' uri='{uri_text}' could not be resolved locally "
                    "(refused fail-closed; SweptLidarPlugin requires primitive collision verification)"
                )
                return
            override = _parse_include_override(node)
            try:
                sub_count, sub_viol = _inspect_sdf_recursive(
                    resolved,
                    search_dirs,
                    visited,
                    next_trail,
                    cur_rot,
                    cur_pose_valid,
                    include_override=override,
                )
            except (ET.ParseError, OSError) as exc:
                violations.append(f"{abs_path}: include '{loc}' failed to parse '{resolved}': {exc}")
                return
            collision_count += sub_count
            violations.extend(sub_viol)
            return

        if tag == "slip_map":
            err = _check_slip_map_png(node.text or "", base_dir, abs_path, "/".join(next_trail))
            if err:
                violations.append(err)
            return

        if tag == "collision":
            collision_count += 1
            loc = "/".join(next_trail)
            geom_nodes = [c for c in node if _local_tag(c.tag) == "geometry"]
            if not geom_nodes:
                violations.append(f"{abs_path}: collision '{loc}' has no <geometry> element")
                return
            for geom in geom_nodes:
                shapes = list(geom)
                if not shapes:
                    violations.append(f"{abs_path}: collision '{loc}' has empty <geometry>")
                    continue
                for shape in shapes:
                    stag = _local_tag(shape.tag)
                    if stag in ALLOWED_PRIMITIVES:
                        continue
                    if stag == "plane" and _is_horizontal_ground_plane(
                        shape, next_trail, next_rot, next_pose_valid
                    ):
                        continue
                    uri_part = ""
                    for sub in shape.iter():
                        if _local_tag(sub.tag) == "uri" and sub.text:
                            uri_part = f" uri='{sub.text.strip()}'"
                            break
                    violations.append(
                        f"{abs_path}: collision '{loc}' uses disallowed <{stag}>{uri_part}; "
                        "SweptLidarPlugin ray-traces <box>/<cylinder>/<sphere> (and horizontal ground_plane) only"
                    )
            return

        child_override = active_override if tag == "sdf" else None
        for child in node:
            walk(child, next_trail, next_rot, next_pose_valid, child_override)

    with open(abs_path, encoding="utf-8") as fh:
        raw_text = fh.read()
    for match in SLIP_MAP_COMMENT_RE.finditer(raw_text):
        err = _check_slip_map_png(match.group(1), base_dir, abs_path, "comment[slip_map]")
        if err:
            violations.append(err)

    walk(root, trail_prefix, parent_rot, parent_pose_valid, include_override)
    return collision_count, violations


def inspect_sdf_collisions(world_path: str, extra_search_dirs: list[str] | None = None) -> tuple[int, list[str]]:
    """Return (collision_count, violations) for a world SDF and all <include>d models."""
    search_dirs = _build_search_dirs(world_path, extra_search_dirs)
    return _inspect_sdf_recursive(world_path, search_dirs, set(), [])


def check_world_file(world_path: str) -> int:
    if not os.path.isfile(world_path):
        print(f"WORLD_PRIMITIVES: CANNOT RUN -- world file not found: '{world_path}'", file=sys.stderr)
        return 2
    try:
        collision_count, violations = inspect_sdf_collisions(world_path)
    except (ET.ParseError, OSError) as exc:
        print(f"WORLD_PRIMITIVES: CANNOT RUN -- failed to parse '{world_path}': {exc}", file=sys.stderr)
        return 2

    if violations:
        for item in violations:
            print(f"WORLD_PRIMITIVES: REFUSED -- {item}", file=sys.stderr)
        print(
            f"WORLD_PRIMITIVES: FAIL world={world_path} collisions={collision_count} "
            f"disallowed_collisions={len(violations)}",
            file=sys.stderr,
        )
        return 1

    print(
        f"WORLD_PRIMITIVES: PASS world={world_path} collisions={collision_count} disallowed_collisions=0",
        flush=True,
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", help="Path to Gazebo Harmonic .sdf world file.")
    args = parser.parse_args(argv)
    return check_world_file(args.world)


if __name__ == "__main__":
    sys.exit(main())
