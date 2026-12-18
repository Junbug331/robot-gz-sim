#!/usr/bin/env python3
"""Export robot URDF/xacro visual geometry into viewer-ready binary STL parts and manifest.json.

Evaluates a model's canonical URDF/xacro at rest pose (zero joint displacement), converts
every visual mesh and primitive (box, cylinder, sphere) into right-handed triangles in the
robot base floor frame (x forward, y left, z up, metres), groups moving lift-deck visuals
under "lift" and all body/wheel/caster visuals under "fixed", merges visuals that share an
exact (group, rgba) pair without decimation, and writes deterministic binary STLs plus
manifest.json.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
import copy
import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

XACRO_NS = "http://www.ros.org/wiki/xacro"
XACRO_PREFIX = f"{{{XACRO_NS}}}"
MODEL_URI_PREFIXES = (
    "file:///opt/gazebo_sim/models/",
    "/opt/gazebo_sim/models/",
)
DEFAULT_RGBA = (0.55, 0.58, 0.62, 1.0)
FRAME_DESCRIPTION = "x forward, y left, z up, origin = the robot base point on the floor"

Vec3 = tuple[float, float, float]
Tri = tuple[Vec3, Vec3, Vec3]
Mat4 = tuple[
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    tuple[float, float, float, float],
]

SAFE_MATH_ENV: dict[str, object] = {
    "pi": math.pi,
    "tau": math.tau,
    "e": math.e,
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "asin": math.asin,
    "acos": math.acos,
    "atan": math.atan,
    "atan2": math.atan2,
    "sqrt": math.sqrt,
    "radians": math.radians,
    "degrees": math.degrees,
    "fabs": math.fabs,
    "floor": math.floor,
    "ceil": math.ceil,
    "pow": math.pow,
    "exp": math.exp,
    "log": math.log,
    "abs": abs,
    "min": min,
    "max": max,
    "round": round,
    "int": int,
    "float": float,
    "str": str,
    "bool": bool,
    "len": len,
    "True": True,
    "False": False,
    "true": True,
    "false": False,
}


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def _git_head_revision(repo_root: Path) -> str:
    try:
        proc = subprocess.run(
            ["git", "-C", str(repo_root), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError:
        return "0" * 40
    if proc.returncode == 0:
        sha = proc.stdout.strip()
        if re.fullmatch(r"[0-9a-fA-F]{40}", sha):
            return sha.lower()
    return "0" * 40


def _resolve_model_path(raw_path: str, current_dir: Path, models_root: Path) -> Path:
    cleaned = raw_path.strip()
    for prefix in MODEL_URI_PREFIXES:
        if cleaned.startswith(prefix):
            rel = cleaned[len(prefix) :].lstrip("/")
            return (models_root / rel).resolve()
    if cleaned.startswith("file://"):
        return Path(cleaned[len("file://") :]).resolve()
    candidate = Path(cleaned)
    if candidate.is_absolute():
        return candidate.resolve()
    return (current_dir / candidate).resolve()


def _coerce_numeric(val: object) -> object:
    if not isinstance(val, str):
        return val
    s = val.strip()
    if not s:
        return val
    low = s.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if re.fullmatch(r"[+-]?\d+", s):
        return int(s)
    if re.fullmatch(r"[+-]?(?:\d+\.\d*|\.\d+|\d+[eE][+-]?\d+|\d+\.\d*[eE][+-]?\d+)", s):
        return float(s)
    return val


def _format_value(val: object) -> str:
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, float):
        return repr(val)
    return str(val)


def _truthy(val: object) -> bool:
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return val != 0
    s = str(val).strip().lower()
    if s in ("", "0", "false", "no", "off"):
        return False
    if s in ("1", "true", "yes", "on"):
        return True
    try:
        return float(s) != 0.0
    except ValueError:
        return bool(s)


def _tokenize_macro_params(params_str: str) -> list[tuple[str, str | None]]:
    """Parse xacro macro params attribute, respecting single/double quoted defaults."""
    tokens: list[str] = []
    buf: list[str] = []
    quote: str | None = None
    for ch in params_str:
        if quote is not None:
            buf.append(ch)
            if ch == quote:
                quote = None
        elif ch in ("'", '"'):
            quote = ch
            buf.append(ch)
        elif ch.isspace():
            if buf:
                tokens.append("".join(buf))
                buf = []
        else:
            buf.append(ch)
    if buf:
        tokens.append("".join(buf))

    parsed: list[tuple[str, str | None]] = []
    for tok in tokens:
        if ":=" in tok:
            name, default = tok.split(":=", 1)
            if len(default) >= 2 and default[0] == default[-1] and default[0] in ("'", '"'):
                default = default[1:-1]
            parsed.append((name.strip(), default))
        else:
            parsed.append((tok.strip(), None))
    return parsed


def _find_matching_brace(text: str, open_idx: int) -> int:
    depth = 0
    quote: str | None = None
    i = open_idx
    while i < len(text):
        ch = text[i]
        if quote is not None:
            if ch == "\\" and i + 1 < len(text):
                i += 2
                continue
            if ch == quote:
                quote = None
        else:
            if ch in ("'", '"'):
                quote = ch
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    return i
        i += 1
    raise ValueError(f"Unmatched '${{' in xacro expression: {text!r}")


class XacroExpander:
    """Minimal, deterministic pure-Python xacro expander for URDF models."""

    def __init__(self, models_root: Path, cli_args: dict[str, str] | None = None) -> None:
        self.models_root = models_root.resolve()
        self.args: dict[str, str] = dict(cli_args or {})
        self.macros: dict[str, tuple[list[tuple[str, str | None]], list[ET.Element], Path]] = {}

    def expand_file(self, xacro_path: Path) -> ET.Element:
        xacro_path = xacro_path.resolve()
        tree = ET.parse(xacro_path)
        root = tree.getroot()
        props: dict[str, object] = {}
        out_root = ET.Element("robot", {k: v for k, v in root.attrib.items() if not k.startswith("{")})
        for child in root:
            out_root.extend(self._expand_element(child, props, xacro_path.parent))
        return out_root

    def _expand_substitutions(self, text: str) -> str:
        """Expand $(arg ...) and $(optenv ...) substitutions deterministically."""
        pattern = re.compile(r"\$\(([^()]+)\)")

        def repl(match: re.Match[str]) -> str:
            body = match.group(1).strip()
            parts = body.split(None, 2)
            cmd = parts[0]
            if cmd == "arg":
                if len(parts) < 2:
                    raise ValueError(f"Malformed $(arg) substitution: {match.group(0)!r}")
                arg_name = parts[1]
                if arg_name not in self.args:
                    raise KeyError(f"Undefined xacro arg: {arg_name!r}")
                return self.args[arg_name]
            if cmd == "optenv":
                if len(parts) < 2:
                    raise ValueError(f"Malformed $(optenv) substitution: {match.group(0)!r}")
                return parts[2] if len(parts) >= 3 else ""
            raise ValueError(f"Unsupported xacro substitution: {match.group(0)!r}")

        prev = None
        cur = text
        while cur != prev:
            prev = cur
            cur = pattern.sub(repl, cur)
        return cur

    def _eval_expr(self, expr: str, props: dict[str, object]) -> object:
        env = dict(SAFE_MATH_ENV)
        for k, v in props.items():
            env[k] = _coerce_numeric(v)
        return eval(expr, {"__builtins__": {}}, env)

    def _eval_value(self, raw: str, props: dict[str, object]) -> object:
        text = self._expand_substitutions(raw)
        stripped = text.strip()
        if stripped.startswith("${") and stripped.endswith("}"):
            end_idx = _find_matching_brace(stripped, 1)
            if end_idx == len(stripped) - 1:
                return self._eval_expr(stripped[2:-1], props)
        return self._eval_text(raw, props)

    def _eval_text(self, raw: str, props: dict[str, object]) -> str:
        text = self._expand_substitutions(raw)
        out: list[str] = []
        i = 0
        while i < len(text):
            if text[i] == "$" and i + 1 < len(text) and text[i + 1] == "$":
                out.append("$")
                i += 2
                continue
            if text[i] == "$" and i + 1 < len(text) and text[i + 1] == "{":
                end_idx = _find_matching_brace(text, i + 1)
                expr = text[i + 2 : end_idx]
                out.append(_format_value(self._eval_expr(expr, props)))
                i = end_idx + 1
                continue
            out.append(text[i])
            i += 1
        return "".join(out)

    def _expand_element(
        self,
        elem: ET.Element,
        props: dict[str, object],
        current_dir: Path,
    ) -> list[ET.Element]:
        tag = elem.tag
        if tag.startswith(XACRO_PREFIX):
            local = tag[len(XACRO_PREFIX) :]
            if local == "arg":
                name = self._eval_text(elem.attrib["name"], props)
                if name not in self.args:
                    self.args[name] = self._eval_text(elem.attrib.get("default", ""), props)
                return []
            if local == "property":
                name = self._eval_text(elem.attrib["name"], props)
                if "value" in elem.attrib:
                    props[name] = self._eval_value(elem.attrib["value"], props)
                else:
                    props[name] = self._eval_value((elem.text or "").strip(), props)
                return []
            if local == "include":
                fname = self._eval_text(elem.attrib["filename"], props)
                inc_path = _resolve_model_path(fname, current_dir, self.models_root)
                inc_root = ET.parse(inc_path).getroot()
                expanded: list[ET.Element] = []
                for child in inc_root:
                    expanded.extend(self._expand_element(child, props, inc_path.parent))
                return expanded
            if local == "macro":
                name = elem.attrib["name"]
                params = _tokenize_macro_params(elem.attrib.get("params", ""))
                body = [copy.deepcopy(c) for c in elem]
                self.macros[name] = (params, body, current_dir)
                return []
            if local == "if":
                cond = _truthy(self._eval_value(elem.attrib["value"], props))
                if not cond:
                    return []
                out: list[ET.Element] = []
                for child in elem:
                    out.extend(self._expand_element(child, props, current_dir))
                return out
            if local == "unless":
                cond = _truthy(self._eval_value(elem.attrib["value"], props))
                if cond:
                    return []
                out = []
                for child in elem:
                    out.extend(self._expand_element(child, props, current_dir))
                return out
            if local in self.macros:
                params, body, macro_dir = self.macros[local]
                local_props = dict(props)
                for pname, default in params:
                    if pname in elem.attrib:
                        local_props[pname] = self._eval_value(elem.attrib[pname], props)
                    elif default is not None:
                        local_props[pname] = self._eval_value(default, local_props)
                    else:
                        raise ValueError(f"Macro {local!r} missing required parameter {pname!r}")
                out = []
                for child in body:
                    out.extend(self._expand_element(child, local_props, macro_dir))
                return out
            raise ValueError(f"Unsupported or unknown xacro tag: {tag!r}")

        if tag == "gazebo":
            return []

        new_attrib = {
            k: self._eval_text(v, props)
            for k, v in elem.attrib.items()
            if not k.startswith("{")
        }
        out_elem = ET.Element(tag, new_attrib)
        if elem.text is not None:
            out_elem.text = self._eval_text(elem.text, props)
        for child in elem:
            for exp_child in self._expand_element(child, props, current_dir):
                out_elem.append(exp_child)
        return [out_elem]


# --- Geometry & linear algebra helpers ---


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(v: Vec3) -> Vec3:
    mag = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if mag <= 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def _identity_mat4() -> Mat4:
    return (
        (1.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 1.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )


def _origin_to_mat4(xyz: Vec3, rpy: Vec3) -> Mat4:
    """URDF Z-Y-X fixed-axis RPY rotation followed by translation xyz."""
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]),
        (-sp, cp * sr, cp * cr, xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _mat4_mul(a: Mat4, b: Mat4) -> Mat4:
    rows = []
    for i in range(4):
        row = []
        for j in range(4):
            row.append(sum(a[i][k] * b[k][j] for k in range(4)))
        rows.append(tuple(row))
    return tuple(rows)  # type: ignore[return-value]


def _transform_tris(tris: list[Tri], mat: Mat4) -> list[Tri]:
    r00, r01, r02, tx = mat[0]
    r10, r11, r12, ty = mat[1]
    r20, r21, r22, tz = mat[2]
    out: list[Tri] = []
    for v0, v1, v2 in tris:
        p0 = (
            r00 * v0[0] + r01 * v0[1] + r02 * v0[2] + tx,
            r10 * v0[0] + r11 * v0[1] + r12 * v0[2] + ty,
            r20 * v0[0] + r21 * v0[1] + r22 * v0[2] + tz,
        )
        p1 = (
            r00 * v1[0] + r01 * v1[1] + r02 * v1[2] + tx,
            r10 * v1[0] + r11 * v1[1] + r12 * v1[2] + ty,
            r20 * v1[0] + r21 * v1[1] + r22 * v1[2] + tz,
        )
        p2 = (
            r00 * v2[0] + r01 * v2[1] + r02 * v2[2] + tx,
            r10 * v2[0] + r11 * v2[1] + r12 * v2[2] + ty,
            r20 * v2[0] + r21 * v2[1] + r22 * v2[2] + tz,
        )
        out.append((p0, p1, p2))
    return out


def _signed_volume(tris: list[Tri]) -> float:
    return sum(_dot(v0, _cross(v1, v2)) for v0, v1, v2 in tris) / 6.0


def _add_quad(tris: list[Tri], a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> None:
    tris.append((a, b, c))
    tris.append((a, c, d))


def _box_tris(sx: float, sy: float, sz: float) -> list[Tri]:
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    p000, p100, p110, p010 = (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz)
    p001, p101, p111, p011 = (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)
    tris: list[Tri] = []
    _add_quad(tris, p001, p101, p111, p011)  # +Z
    _add_quad(tris, p000, p010, p110, p100)  # -Z
    _add_quad(tris, p100, p110, p111, p101)  # +X
    _add_quad(tris, p000, p001, p011, p010)  # -X
    _add_quad(tris, p010, p011, p111, p110)  # +Y
    _add_quad(tris, p000, p100, p101, p001)  # -Y
    return tris


def _cylinder_tris(radius: float, length: float) -> list[Tri]:
    if radius >= 0.015:
        segs = 36
    elif radius >= 0.004:
        segs = 20
    else:
        segs = 12
    hz = length * 0.5
    ring_bot: list[Vec3] = []
    ring_top: list[Vec3] = []
    for k in range(segs):
        ang = 2.0 * math.pi * k / segs
        x = radius * math.cos(ang)
        y = radius * math.sin(ang)
        ring_bot.append((x, y, -hz))
        ring_top.append((x, y, hz))
    c_bot = (0.0, 0.0, -hz)
    c_top = (0.0, 0.0, hz)
    tris: list[Tri] = []
    for k in range(segs):
        kn = (k + 1) % segs
        _add_quad(tris, ring_bot[k], ring_bot[kn], ring_top[kn], ring_top[k])
        tris.append((c_top, ring_top[k], ring_top[kn]))
        tris.append((c_bot, ring_bot[kn], ring_bot[k]))
    return tris


def _sphere_tris(radius: float, lat_segs: int = 12, lon_segs: int = 20) -> list[Tri]:
    rings: list[list[Vec3]] = []
    for i in range(1, lat_segs):
        phi = math.pi * i / lat_segs
        sp, cp = math.sin(phi), math.cos(phi)
        ring: list[Vec3] = []
        for j in range(lon_segs):
            theta = 2.0 * math.pi * j / lon_segs
            ring.append((radius * sp * math.cos(theta), radius * sp * math.sin(theta), radius * cp))
        rings.append(ring)
    north = (0.0, 0.0, radius)
    south = (0.0, 0.0, -radius)
    tris: list[Tri] = []
    top_ring = rings[0]
    for j in range(lon_segs):
        jn = (j + 1) % lon_segs
        tris.append((north, top_ring[j], top_ring[jn]))
    for r_idx in range(len(rings) - 1):
        r0 = rings[r_idx]
        r1 = rings[r_idx + 1]
        for j in range(lon_segs):
            jn = (j + 1) % lon_segs
            _add_quad(tris, r0[j], r1[j], r1[jn], r0[jn])
    bot_ring = rings[-1]
    for j in range(lon_segs):
        jn = (j + 1) % lon_segs
        tris.append((south, bot_ring[jn], bot_ring[j]))
    return tris


def _read_stl(path: Path) -> list[Tri]:
    data = path.read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * tri_count == len(data):
            tris: list[Tri] = []
            for idx in range(tri_count):
                vals = struct.unpack_from("<12fH", data, 84 + 50 * idx)
                v0 = (float(vals[3]), float(vals[4]), float(vals[5]))
                v1 = (float(vals[6]), float(vals[7]), float(vals[8]))
                v2 = (float(vals[9]), float(vals[10]), float(vals[11]))
                tris.append((v0, v1, v2))
            return tris
    # ASCII STL fallback.
    text = data.decode("utf-8", errors="replace")
    verts: list[Vec3] = []
    tris = []
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            if len(verts) == 3:
                tris.append((verts[0], verts[1], verts[2]))
                verts = []
    if not tris:
        raise ValueError(f"Unreadable or empty STL file: {path}")
    return tris


def _read_obj(path: Path) -> list[Tri]:
    verts: list[Vec3] = []
    tris: list[Tri] = []
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if parts[0] == "v" and len(parts) >= 4:
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif parts[0] == "f" and len(parts) >= 4:
            idxs: list[int] = []
            for tok in parts[1:]:
                vi = int(tok.split("/")[0])
                idxs.append(vi - 1 if vi > 0 else len(verts) + vi)
            v0 = verts[idxs[0]]
            for k in range(1, len(idxs) - 1):
                tris.append((v0, verts[idxs[k]], verts[idxs[k + 1]]))
    if not tris:
        raise ValueError(f"Unreadable or empty OBJ file: {path}")
    return tris


def _read_mesh(path: Path, scale: Vec3) -> list[Tri]:
    suffix = path.suffix.lower()
    if suffix == ".stl":
        tris = _read_stl(path)
    elif suffix == ".obj":
        tris = _read_obj(path)
    else:
        raise ValueError(f"Unsupported mesh format {suffix!r}: {path}")
    sx, sy, sz = scale
    if sx == 1.0 and sy == 1.0 and sz == 1.0:
        return tris
    flip = (sx * sy * sz) < 0.0
    scaled: list[Tri] = []
    for v0, v1, v2 in tris:
        p0 = (v0[0] * sx, v0[1] * sy, v0[2] * sz)
        p1 = (v1[0] * sx, v1[1] * sy, v1[2] * sz)
        p2 = (v2[0] * sx, v2[1] * sy, v2[2] * sz)
        scaled.append((p0, p2, p1) if flip else (p0, p1, p2))
    return scaled


def _write_binary_stl(path: Path, tris: list[Tri], header_label: str) -> int:
    if not tris:
        raise ValueError(f"Cannot write empty STL: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    header = header_label.encode("ascii", errors="replace")[:80].ljust(80, b"\x00")
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", len(tris)))
        for v0, v1, v2 in tris:
            n = _norm(_cross(_sub(v1, v0), _sub(v2, v0)))
            fh.write(
                struct.pack(
                    "<12fH",
                    n[0], n[1], n[2],
                    v0[0], v0[1], v0[2],
                    v1[0], v1[1], v1[2],
                    v2[0], v2[1], v2[2],
                    0,
                )
            )
    return path.stat().st_size


# --- URDF visual extraction & part naming ---


def _parse_vec3(raw: str | None, default: Vec3 = (0.0, 0.0, 0.0)) -> Vec3:
    if not raw:
        return default
    parts = [float(tok) for tok in raw.strip().split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got {raw!r}")
    return (parts[0], parts[1], parts[2])


def _parse_rgba(raw: str) -> tuple[float, float, float, float]:
    parts = [float(tok) for tok in raw.strip().split()]
    if len(parts) != 4:
        raise ValueError(f"Expected 4 floats for rgba, got {raw!r}")
    return tuple(round(max(0.0, min(1.0, c)), 4) for c in parts)  # type: ignore[return-value]


def _sanitize_ident(raw: str) -> str:
    s = re.sub(r"[^a-zA-Z0-9]+", "_", raw.strip().lower()).strip("_")
    s = re.sub(r"_+", "_", s)
    return s


def _strip_directional_prefix(name: str) -> str:
    for prefix in (
        "front_left_",
        "front_right_",
        "rear_left_",
        "rear_right_",
        "left_",
        "right_",
        "front_",
        "back_",
        "rear_",
    ):
        if name.startswith(prefix) and len(name) > len(prefix):
            return name[len(prefix) :]
    return name


def _strip_material_affixes(mat: str) -> str:
    s = _sanitize_ident(mat)
    for suffix in ("_finish", "_mat", "_material"):
        if s.endswith(suffix) and len(s) > len(suffix):
            s = s[: -len(suffix)]
    return s


def _strip_visual_affixes(vis: str, *, strip_index: bool = False) -> str:
    s = _sanitize_ident(vis)
    for suffix in ("_vis", "_visual"):
        if s.endswith(suffix) and len(s) > len(suffix):
            s = s[: -len(suffix)]
    if strip_index:
        s = re.sub(r"_\d+(?:_\d+)*$", "", s)
    return s


def _choose_bucket_name(
    items: list[tuple[str, str, int]],
) -> str:
    """Choose a clean, descriptive, deterministic name for a merged (group, rgba) bucket.

    Each item is (visual_name, material_name, tri_count).
    """
    if len(items) == 1:
        vis, mat, _ = items[0]
        cand = _strip_visual_affixes(vis, strip_index=False) or _strip_material_affixes(mat)
        return cand or "part"

    # Prefer a shared meaningful material name when all visuals share it (either verbatim,
    # e.g. rear_shell, or after stripping directional prefixes, e.g. *_caster_fork_mat).
    raw_mats = [
        _strip_material_affixes(mat)
        for _, mat, _ in items
        if mat and not re.match(r"^[a-z0-9_]*rgba_\d+", mat.lower())
    ]
    if len(raw_mats) == len(items):
        if len(set(raw_mats)) == 1 and raw_mats[0]:
            return raw_mats[0]
        dir_stripped_mats = {_strip_directional_prefix(m) for m in raw_mats}
        if len(dir_stripped_mats) == 1:
            stem = next(iter(dir_stripped_mats))
            if stem:
                return stem

    # Collapse directional/indexed visual names (e.g. left_tire + right_tire -> tire,
    # trolley_rib_up_* + trolley_rib_down_* -> trolley_rib).
    vis_stems = [_strip_directional_prefix(_strip_visual_affixes(v, strip_index=True)) for v, _, _ in items if v]
    unique_vis = sorted(set(s for s in vis_stems if s))
    if len(unique_vis) == 1:
        return unique_vis[0]

    # Longest common underscore-delimited prefix across visual stems (e.g. trolley_rib_*).
    split_stems = [s.split("_") for s in unique_vis]
    if split_stems:
        common_parts: list[str] = []
        for parts in zip(*split_stems):
            if len(set(parts)) == 1:
                common_parts.append(parts[0])
            else:
                break
        if len(common_parts) >= 2:
            return "_".join(common_parts)
        if len(common_parts) == 1 and common_parts[0] not in ("trolley", "rig", "lifter", "arm", "compact"):
            return common_parts[0]

    # Otherwise pick the primary visual (highest triangle count, tie-broken alphabetically),
    # stripping directional prefixes only if the same stem appears across multiple directions.
    primary_vis = min(items, key=lambda it: (-it[2], _strip_visual_affixes(it[0], strip_index=True)))[0]
    raw_primary = _strip_visual_affixes(primary_vis, strip_index=True)
    stripped_primary = _strip_directional_prefix(raw_primary)
    if stripped_primary != raw_primary and sum(
        1 for v, _, _ in items if _strip_directional_prefix(_strip_visual_affixes(v, strip_index=True)) == stripped_primary
    ) > 1:
        return stripped_primary
    return raw_primary or "part"


def _is_lift_prismatic_joint(joint_name: str, child_link: str, joint_type: str, axis: Vec3) -> bool:
    if joint_type != "prismatic":
        return False
    low_j = joint_name.lower()
    low_c = child_link.lower()
    return "lift" in low_j or "lift" in low_c or abs(axis[2]) > 0.7


def export_model(
    model_name: str,
    out_dir: Path,
    *,
    repo_root: Path | None = None,
    xacro_args: dict[str, str] | None = None,
) -> dict[str, object]:
    """Export one model under models/<model_name>/<model_name>.urdf.xacro into out_dir."""
    root_dir = (repo_root or _repo_root()).resolve()
    models_root = root_dir / "models"
    xacro_path = models_root / model_name / f"{model_name}.urdf.xacro"
    if not xacro_path.is_file():
        raise FileNotFoundError(f"Model xacro not found: {xacro_path}")

    expander = XacroExpander(models_root=models_root, cli_args=xacro_args)
    urdf_root = expander.expand_file(xacro_path)

    # 1. Collect all named material colors across the expanded URDF.
    material_colors: dict[str, tuple[float, float, float, float]] = {}
    for mat_elem in urdf_root.iter("material"):
        mat_name = mat_elem.attrib.get("name", "").strip()
        color_elem = mat_elem.find("color")
        if mat_name and color_elem is not None and "rgba" in color_elem.attrib:
            material_colors[mat_name] = _parse_rgba(color_elem.attrib["rgba"])

    # 2. Build link and joint graph.
    links: dict[str, ET.Element] = {}
    for link_elem in urdf_root.findall("link"):
        lname = link_elem.attrib["name"]
        links[lname] = link_elem

    children_by_parent: dict[str, list[dict[str, object]]] = defaultdict(list)
    child_links: set[str] = set()
    for joint_elem in urdf_root.findall("joint"):
        jname = joint_elem.attrib["name"]
        jtype = joint_elem.attrib.get("type", "fixed")
        parent_elem = joint_elem.find("parent")
        child_elem = joint_elem.find("child")
        if parent_elem is None or child_elem is None:
            continue
        parent = parent_elem.attrib["link"]
        child = child_elem.attrib["link"]
        orig_elem = joint_elem.find("origin")
        xyz = _parse_vec3(orig_elem.attrib.get("xyz") if orig_elem is not None else None)
        rpy = _parse_vec3(orig_elem.attrib.get("rpy") if orig_elem is not None else None)
        axis_elem = joint_elem.find("axis")
        axis = _parse_vec3(axis_elem.attrib.get("xyz") if axis_elem is not None else None, (1.0, 0.0, 0.0))
        children_by_parent[parent].append(
            {
                "name": jname,
                "type": jtype,
                "child": child,
                "tf": _origin_to_mat4(xyz, rpy),
                "axis": axis,
            }
        )
        child_links.add(child)

    root_links = [lname for lname in links if lname not in child_links]
    if not root_links:
        raise ValueError(f"No root link found in expanded URDF for {model_name}")
    if "base_footprint" in root_links:
        start_link = "base_footprint"
    elif "base_link" in root_links:
        start_link = "base_link"
    else:
        start_link = root_links[0]

    # 3. Traverse kinematic tree at rest pose (q = 0) and collect transformed visuals.
    buckets: dict[tuple[str, tuple[float, float, float, float]], list[Tri]] = defaultdict(list)
    bucket_meta: dict[tuple[str, tuple[float, float, float, float]], list[tuple[str, str, int]]] = defaultdict(list)
    defaulted_visuals: list[str] = []

    stack: list[tuple[str, Mat4, str]] = [(start_link, _identity_mat4(), "fixed")]
    visited: set[str] = set()

    while stack:
        link_name, link_tf, group = stack.pop()
        if link_name in visited:
            continue
        visited.add(link_name)
        link_elem = links.get(link_name)
        if link_elem is not None:
            for vis_idx, vis_elem in enumerate(link_elem.findall("visual")):
                geom_elem = vis_elem.find("geometry")
                if geom_elem is None:
                    continue
                vis_name = vis_elem.attrib.get("name", f"{link_name}_visual_{vis_idx}")
                orig_elem = vis_elem.find("origin")
                v_xyz = _parse_vec3(orig_elem.attrib.get("xyz") if orig_elem is not None else None)
                v_rpy = _parse_vec3(orig_elem.attrib.get("rpy") if orig_elem is not None else None)
                vis_tf = _mat4_mul(link_tf, _origin_to_mat4(v_xyz, v_rpy))

                local_tris: list[Tri] = []
                mesh_elem = geom_elem.find("mesh")
                box_elem = geom_elem.find("box")
                cyl_elem = geom_elem.find("cylinder")
                sph_elem = geom_elem.find("sphere")

                if mesh_elem is not None:
                    raw_fn = mesh_elem.attrib["filename"]
                    scale = _parse_vec3(mesh_elem.attrib.get("scale"), (1.0, 1.0, 1.0))
                    mesh_path = _resolve_model_path(raw_fn, xacro_path.parent, models_root)
                    local_tris = _read_mesh(mesh_path, scale)
                elif box_elem is not None:
                    sx, sy, sz = _parse_vec3(box_elem.attrib["size"])
                    local_tris = _box_tris(sx, sy, sz)
                    assert _signed_volume(local_tris) > 0.0
                elif cyl_elem is not None:
                    r = float(cyl_elem.attrib["radius"])
                    length = float(cyl_elem.attrib["length"])
                    local_tris = _cylinder_tris(r, length)
                    assert _signed_volume(local_tris) > 0.0
                elif sph_elem is not None:
                    r = float(sph_elem.attrib["radius"])
                    local_tris = _sphere_tris(r)
                    assert _signed_volume(local_tris) > 0.0
                else:
                    continue

                world_tris = _transform_tris(local_tris, vis_tf)

                mat_elem = vis_elem.find("material")
                mat_name = mat_elem.attrib.get("name", "").strip() if mat_elem is not None else ""
                rgba: tuple[float, float, float, float] | None = None
                if mat_elem is not None:
                    color_elem = mat_elem.find("color")
                    if color_elem is not None and "rgba" in color_elem.attrib:
                        rgba = _parse_rgba(color_elem.attrib["rgba"])
                    elif mat_name in material_colors:
                        rgba = material_colors[mat_name]
                if rgba is None:
                    rgba = DEFAULT_RGBA
                    defaulted_visuals.append(f"{link_name}/{vis_name}")

                key = (group, rgba)
                buckets[key].extend(world_tris)
                bucket_meta[key].append((vis_name, mat_name, len(world_tris)))

        # Push children in reverse order so traversal is deterministic in URDF declaration order.
        for jinfo in reversed(children_by_parent.get(link_name, [])):
            child_name = str(jinfo["child"])
            child_tf = _mat4_mul(link_tf, jinfo["tf"])  # type: ignore[arg-type]
            if group == "lift" or _is_lift_prismatic_joint(
                str(jinfo["name"]),
                child_name,
                str(jinfo["type"]),
                jinfo["axis"],  # type: ignore[arg-type]
            ):
                child_group = "lift"
            else:
                child_group = "fixed"
            stack.append((child_name, child_tf, child_group))

    if not buckets:
        raise ValueError(f"No visual geometry exported for model {model_name!r}")

    # 4. Assign deterministic, collision-free part names and write binary STLs + manifest.json.
    out_dir = out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    raw_entries: list[tuple[str, tuple[float, float, float, float], str, list[Tri]]] = []
    for (group, rgba) in sorted(buckets.keys(), key=lambda k: (0 if k[0] == "fixed" else 1, k[1])):
        base_name = _choose_bucket_name(bucket_meta[(group, rgba)])
        raw_entries.append((group, rgba, base_name, buckets[(group, rgba)]))

    # Ensure unique part names deterministically.
    name_counts: dict[str, int] = defaultdict(int)
    for _, _, base_name, _ in raw_entries:
        name_counts[base_name] += 1

    used_names: set[str] = set()
    named_entries: list[tuple[str, str, tuple[float, float, float, float], list[Tri]]] = []
    for group, rgba, base_name, tris in raw_entries:
        cand = base_name
        if name_counts[base_name] > 1:
            if f"{group}_{base_name}" not in used_names:
                cand = f"{group}_{base_name}"
        if cand in used_names:
            idx = 2
            while f"{cand}_{idx}" in used_names:
                idx += 1
            cand = f"{cand}_{idx}"
        used_names.add(cand)
        named_entries.append((cand, group, rgba, tris))

    # Deterministic part order: fixed first, then lift, sorted by part name.
    named_entries.sort(key=lambda item: (0 if item[1] == "fixed" else 1, item[0]))

    parts_manifest: list[dict[str, object]] = []
    total_tris = 0
    total_bytes = 0
    bbox_min = [math.inf, math.inf, math.inf]
    bbox_max = [-math.inf, -math.inf, -math.inf]

    for part_name, group, rgba, tris in named_entries:
        filename = f"{part_name}.stl"
        stl_path = out_dir / filename
        nbytes = _write_binary_stl(stl_path, tris, f"robot-gz-sim viewer part: {model_name}/{part_name}")
        total_tris += len(tris)
        total_bytes += nbytes
        for v0, v1, v2 in tris:
            for v in (v0, v1, v2):
                for axis in range(3):
                    if v[axis] < bbox_min[axis]:
                        bbox_min[axis] = v[axis]
                    if v[axis] > bbox_max[axis]:
                        bbox_max[axis] = v[axis]
        parts_manifest.append(
            {
                "file": filename,
                "group": group,
                "name": part_name,
                "rgba": [rgba[0], rgba[1], rgba[2], rgba[3]],
            }
        )

    manifest = {
        "frame": FRAME_DESCRIPTION,
        "model": model_name,
        "parts": parts_manifest,
        "source_revision": _git_head_revision(root_dir),
        "units": "m",
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    return {
        "model": model_name,
        "out_dir": str(out_dir),
        "parts": len(parts_manifest),
        "total_tris": total_tris,
        "total_bytes": total_bytes,
        "bbox_min": [round(x, 6) for x in bbox_min],
        "bbox_max": [round(x, 6) for x in bbox_max],
        "lift_parts": [p["name"] for p in parts_manifest if p["group"] == "lift"],
        "defaulted_visuals": defaulted_visuals,
        "source_revision": manifest["source_revision"],
    }


def _discover_models(repo_root: Path) -> list[str]:
    models_root = repo_root / "models"
    found: list[str] = []
    if not models_root.is_dir():
        return found
    for child in sorted(models_root.iterdir()):
        if child.is_dir() and (child / f"{child.name}.urdf.xacro").is_file():
            found.append(child.name)
    return found


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export canonical robot URDF/xacro visuals as binary STL parts and manifest.json.",
    )
    parser.add_argument(
        "model",
        nargs="?",
        help="Model folder name under models/ (omit when using --all or --list-models).",
    )
    parser.add_argument(
        "--out",
        help="Output directory (for single model: target dir; for --all: parent dir receiving <model>/ subdirs).",
    )
    parser.add_argument(
        "--all",
        action="store_true",
        help="Export every robot model under models/ that has a <model>.urdf.xacro.",
    )
    parser.add_argument(
        "--list-models",
        action="store_true",
        help="Print available robot model names and exit.",
    )
    parser.add_argument(
        "--xacro-arg",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="Override a xacro argument (repeatable).",
    )
    parser.add_argument(
        "--render-out",
        default=None,
        help="Optional directory to render 3 reference PNGs from the exported manifest and STLs.",
    )
    args = parser.parse_args(argv)

    repo_root = _repo_root()
    available = _discover_models(repo_root)

    if args.list_models:
        for name in available:
            print(name)
        return 0

    if not args.all and not args.model:
        parser.error("specify a <model> name or --all (use --list-models to see available models)")
    if args.all and args.model:
        parser.error("cannot combine a specific <model> with --all")
    if not args.out:
        parser.error("--out is required")

    cli_xacro_args: dict[str, str] = {}
    for item in args.xacro_arg:
        if "=" not in item:
            parser.error(f"--xacro-arg must be KEY=VALUE, got {item!r}")
        k, v = item.split("=", 1)
        cli_xacro_args[k.strip()] = v.strip()

    targets = available if args.all else [args.model]
    out_base = Path(args.out).resolve()

    for model_name in targets:
        if model_name not in available:
            print(f"ERROR: unknown model {model_name!r}; available: {', '.join(available)}", file=sys.stderr)
            return 2
        target_out = out_base / model_name if args.all else out_base
        summary = export_model(model_name, target_out, repo_root=repo_root, xacro_args=cli_xacro_args)
        print(json.dumps(summary, sort_keys=True))
        if summary["defaulted_visuals"]:
            print(
                f"NOTE: {model_name} defaulted RGBA for visuals: {', '.join(summary['defaulted_visuals'])}",
                file=sys.stderr,
            )
        if args.render_out:
            render_script = Path(__file__).resolve().parent / "render_viewer_parts.py"
            render_dir = Path(args.render_out).resolve()
            if args.all:
                render_dir = render_dir / model_name
            proc = subprocess.run(
                [sys.executable, "-IB", str(render_script), "--in", str(target_out), "--out", str(render_dir)],
                check=False,
            )
            if proc.returncode != 0:
                return proc.returncode
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
