#!/usr/bin/env python3
"""Render 3 studio reference views from an exported viewer parts directory (manifest.json + *.stl).

Reads ONLY manifest.json and its binary STL files (never URDF/xacro), verifying exported
geometry, transforms, outward normals (front-face culling), floor alignment (z = 0), and
linear-to-sRGB RGBA appearance.

Outputs:
  - reference_front_left.png  (front-left 3/4 view)
  - reference_rear_right.png  (rear-right 3/4 view)
  - reference_top.png         (top-down view, +X right, +Y up)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np
from PIL import Image, ImageFilter

STL_DTYPE = np.dtype([("n", "<3f4"), ("v", "<3f4", (3,)), ("attr", "<u2")])


def _load_binary_stl(path: Path) -> np.ndarray:
    """Return float32 vertex array of shape (N, 3, 3)."""
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL too small: {path}")
    tri_count = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * tri_count != len(data):
        raise ValueError(f"Invalid binary STL byte length: {path}")
    arr = np.frombuffer(data, dtype=STL_DTYPE, offset=84, count=tri_count)
    return arr["v"].astype(np.float64, copy=True)


def _load_export(in_dir: Path) -> tuple[dict[str, object], list[tuple[np.ndarray, tuple[float, float, float, float], str]]]:
    manifest_path = in_dir / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"manifest.json not found in {in_dir}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    parts: list[tuple[np.ndarray, tuple[float, float, float, float], str]] = []
    for entry in manifest["parts"]:
        stl_path = in_dir / entry["file"]
        verts = _load_binary_stl(stl_path)
        rgba = tuple(float(c) for c in entry["rgba"])
        parts.append((verts, rgba, str(entry["group"])))  # type: ignore[arg-type]
    return manifest, parts


def _normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def _look_at(cam_pos: np.ndarray, target: np.ndarray, up_hint: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return camera basis (right, up, forward) where forward points from cam toward target."""
    fwd = _normalize(target - cam_pos)
    right = _normalize(np.cross(fwd, up_hint))
    up = _normalize(np.cross(right, fwd))
    return right, up, fwd


def _fit_camera(
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    view_dir: np.ndarray,
    up_hint: np.ndarray,
    width: int,
    height: int,
    fov_y_deg: float,
    fill_ratio: float = 0.78,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
    """Place camera along view_dir from target so the 3D bounding box fits nicely."""
    target = 0.5 * (bbox_min + bbox_max)
    direction = _normalize(view_dir)
    # Build orthonormal camera frame looking from target + d * direction toward target.
    fwd = -direction
    right = _normalize(np.cross(fwd, up_hint))
    up = _normalize(np.cross(right, fwd))

    corners = np.array(
        [
            [x, y, z]
            for x in (bbox_min[0], bbox_max[0])
            for y in (bbox_min[1], bbox_max[1])
            for z in (bbox_min[2], bbox_max[2])
        ],
        dtype=np.float64,
    )
    rel = corners - target[None, :]
    cx = rel @ right
    cy = rel @ up
    cz = rel @ fwd  # positive when corner is farther from camera along fwd

    aspect = width / float(height)
    tan_half_y = math.tan(math.radians(fov_y_deg) * 0.5)
    tan_half_x = tan_half_y * aspect

    # Find minimum distance d so every corner projects inside [-fill_ratio, +fill_ratio].
    dist_x = np.max(np.abs(cx) / (fill_ratio * tan_half_x) - cz)
    dist_y = np.max(np.abs(cy) / (fill_ratio * tan_half_y) - cz)
    dist = float(max(dist_x, dist_y, 0.4))
    cam_pos = target + direction * dist
    focal = (height * 0.5) / tan_half_y
    return cam_pos, right, up, fwd, focal


def _linear_to_srgb(rgb: np.ndarray) -> np.ndarray:
    c = np.clip(rgb, 0.0, 1.0)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * np.power(c, 1.0 / 2.4) - 0.055)


def _rasterize_triangles(
    cbuf: np.ndarray,
    zbuf: np.ndarray,
    sx: np.ndarray,
    sy: np.ndarray,
    sz: np.ndarray,
    colors: np.ndarray,
    alpha: np.ndarray | None = None,
) -> None:
    """Exact depth-buffered triangle rasterizer over (M, 3) projected triangles."""
    h, w = zbuf.shape
    if len(sx) == 0:
        return

    x0 = sx[:, 0]
    y0 = sy[:, 0]
    z0 = sz[:, 0]
    x1 = sx[:, 1]
    y1 = sy[:, 1]
    z1 = sz[:, 1]
    x2 = sx[:, 2]
    y2 = sy[:, 2]
    z2 = sz[:, 2]

    # Signed 2x screen-space area (y increases downward in image coords).
    area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
    valid = np.abs(area) > 1e-6
    if not np.any(valid):
        return

    x0, y0, z0 = x0[valid], y0[valid], z0[valid]
    x1, y1, z1 = x1[valid], y1[valid], z1[valid]
    x2, y2, z2 = x2[valid], y2[valid], z2[valid]
    area = area[valid]
    colors = colors[valid]
    if alpha is not None:
        alpha = alpha[valid]

    min_x = np.maximum(0, np.floor(np.minimum(np.minimum(x0, x1), x2)).astype(np.int32))
    max_x = np.minimum(w - 1, np.ceil(np.maximum(np.maximum(x0, x1), x2)).astype(np.int32))
    min_y = np.maximum(0, np.floor(np.minimum(np.minimum(y0, y1), y2)).astype(np.int32))
    max_y = np.minimum(h - 1, np.ceil(np.maximum(np.maximum(y0, y1), y2)).astype(np.int32))

    in_bounds = (min_x <= max_x) & (min_y <= max_y)
    indices = np.nonzero(in_bounds)[0]

    for idx in indices:
        ix0 = int(min_x[idx])
        ix1 = int(max_x[idx])
        iy0 = int(min_y[idx])
        iy1 = int(max_y[idx])

        px = np.arange(ix0, ix1 + 1, dtype=np.float64)[None, :] + 0.5
        py = np.arange(iy0, iy1 + 1, dtype=np.float64)[:, None] + 0.5

        ax, ay, az = x0[idx], y0[idx], z0[idx]
        bx, by, bz = x1[idx], y1[idx], z1[idx]
        cx, cy, cz = x2[idx], y2[idx], z2[idx]
        inv_a = 1.0 / area[idx]

        w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) * inv_a
        w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) * inv_a
        w2 = 1.0 - w0 - w1

        mask = (w0 >= -1e-5) & (w1 >= -1e-5) & (w2 >= -1e-5)
        if not np.any(mask):
            continue

        # Perspective-correct-like linear inverse-z interpolation.
        inv_z = w0 / az + w1 / bz + w2 / cz
        z_interp = 1.0 / np.maximum(inv_z, 1e-9)

        z_slice = zbuf[iy0 : iy1 + 1, ix0 : ix1 + 1]
        hit = mask & (z_interp < z_slice)
        if not np.any(hit):
            continue

        c_slice = cbuf[iy0 : iy1 + 1, ix0 : ix1 + 1]
        if alpha is None:
            z_slice[hit] = z_interp[hit]
            c_slice[hit] = colors[idx]
        else:
            a = float(alpha[idx])
            c_slice[hit] = a * colors[idx] + (1.0 - a) * c_slice[hit]


def _render_floor_and_shadow(
    cbuf: np.ndarray,
    zbuf: np.ndarray,
    cam_pos: np.ndarray,
    right: np.ndarray,
    up: np.ndarray,
    fwd: np.ndarray,
    focal: float,
    all_verts: np.ndarray,
    light_dir: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
) -> None:
    """Draw clean studio floor at z = 0 with subtle grid and soft projected robot shadow."""
    h, w = zbuf.shape
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    # Studio vertical gradient background (linear RGB).
    grad_t = yy / max(1.0, float(h - 1))
    bg_top = np.array([0.88, 0.90, 0.93], dtype=np.float64)
    bg_bot = np.array([0.78, 0.81, 0.85], dtype=np.float64)
    cbuf[:] = bg_top[None, None, :] * (1.0 - grad_t[:, :, None]) + bg_bot[None, None, :] * grad_t[:, :, None]

    # Ray-plane intersection with z = 0 floor.
    u = (xx + 0.5 - w * 0.5) / focal
    v = (h * 0.5 - (yy + 0.5)) / focal
    ray_x = fwd[0] + u * right[0] + v * up[0]
    ray_y = fwd[1] + u * right[1] + v * up[1]
    ray_z = fwd[2] + u * right[2] + v * up[2]

    hits_floor = ray_z < -1e-4
    if not np.any(hits_floor):
        return

    t = np.where(hits_floor, -cam_pos[2] / np.where(hits_floor, ray_z, -1.0), np.inf)
    valid_t = hits_floor & (t > 0.0) & (t < 40.0)
    fx = cam_pos[0] + t * ray_x
    fy = cam_pos[1] + t * ray_y

    cx = 0.5 * (bbox_min[0] + bbox_max[0])
    cy = 0.5 * (bbox_min[1] + bbox_max[1])
    span = max(float(np.linalg.norm(bbox_max[:2] - bbox_min[:2])), 0.8)
    dist_c = np.hypot(fx - cx, fy - cy)
    fade = np.clip(1.0 - (dist_c / (span * 2.4)) ** 2, 0.0, 1.0)

    # Subtle 0.25 m studio grid lines on z = 0.
    grid_step = 0.25
    gx = np.abs(np.mod(fx + grid_step * 0.5, grid_step) - grid_step * 0.5)
    gy = np.abs(np.mod(fy + grid_step * 0.5, grid_step) - grid_step * 0.5)
    line_w = 0.0028 * np.maximum(1.0, t * 0.45)
    on_grid = (gx < line_w) | (gy < line_w)
    on_axis_x = (np.abs(fy) < line_w * 1.4) & (fx >= 0.0) & (fx <= span * 0.85)
    on_axis_y = (np.abs(fx) < line_w * 1.4) & (fy >= 0.0) & (fy <= span * 0.85)

    floor_col = np.array([0.84, 0.86, 0.89], dtype=np.float64)
    grid_col = np.array([0.66, 0.69, 0.74], dtype=np.float64)
    axis_x_col = np.array([0.75, 0.24, 0.24], dtype=np.float64)
    axis_y_col = np.array([0.22, 0.62, 0.30], dtype=np.float64)

    fl = np.broadcast_to(floor_col, cbuf.shape).copy()
    fl = np.where(on_grid[:, :, None], 0.55 * grid_col + 0.45 * floor_col, fl)
    fl = np.where(on_axis_x[:, :, None], 0.55 * axis_x_col + 0.45 * floor_col, fl)
    fl = np.where(on_axis_y[:, :, None], 0.55 * axis_y_col + 0.45 * floor_col, fl)

    # Project triangles onto z = 0 along light_dir to build soft contact shadow mask.
    if len(all_verts) > 0 and light_dir[2] > 0.15:
        v_flat = all_verts.reshape(-1, 3)
        z_pos = np.maximum(v_flat[:, 2], 0.0)
        scale_l = z_pos / light_dir[2]
        sh_pts = np.empty_like(v_flat)
        sh_pts[:, 0] = v_flat[:, 0] - light_dir[0] * scale_l
        sh_pts[:, 1] = v_flat[:, 1] - light_dir[1] * scale_l
        sh_pts[:, 2] = 0.0
        sh_tris = sh_pts.reshape(-1, 3, 3)

        rel = sh_tris - cam_pos[None, None, :]
        cz = np.einsum("ijk,k->ij", rel, fwd)
        in_front = np.all(cz > 0.05, axis=1)
        if np.any(in_front):
            rel = rel[in_front]
            cz = cz[in_front]
            cx_s = np.einsum("ijk,k->ij", rel, right)
            cy_s = np.einsum("ijk,k->ij", rel, up)
            px = w * 0.5 + focal * (cx_s / cz)
            py = h * 0.5 - focal * (cy_s / cz)
            sh_cbuf = np.zeros((h, w, 3), dtype=np.float64)
            sh_zbuf = np.full((h, w), np.inf, dtype=np.float64)
            ones = np.ones((len(px), 3), dtype=np.float64)
            _rasterize_triangles(sh_cbuf, sh_zbuf, px, py, cz, ones)
            sh_img = Image.fromarray((np.clip(sh_cbuf[:, :, 0], 0.0, 1.0) * 255.0).astype(np.uint8), mode="L")
            sh_blur = np.asarray(sh_img.filter(ImageFilter.GaussianBlur(radius=max(3, w // 180))), dtype=np.float64) / 255.0
            shadow_factor = 1.0 - 0.24 * sh_blur
            fl = fl * shadow_factor[:, :, None]

    blend = np.where(valid_t, fade, 0.0)[:, :, None]
    cbuf[:] = blend * fl + (1.0 - blend) * cbuf
    # Set floor depth slightly behind z = 0 contact so tires/casters cleanly sit on top.
    zbuf[:] = np.where(valid_t, t + 1e-3, np.inf)


def render_view(
    parts: list[tuple[np.ndarray, tuple[float, float, float, float], str]],
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    view_dir: np.ndarray,
    up_hint: np.ndarray,
    *,
    width: int = 900,
    height: int = 560,
    fov_y_deg: float = 32.0,
    ssaa: int = 2,
    fill_ratio: float = 0.78,
) -> Image.Image:
    rw = width * ssaa
    rh = height * ssaa

    cam_pos, right, up, fwd, focal = _fit_camera(
        bbox_min, bbox_max, view_dir, up_hint, rw, rh, fov_y_deg, fill_ratio=fill_ratio
    )

    # 3-point studio lighting anchored relative to camera + world up.
    key_dir = _normalize(0.55 * (-fwd) + 0.45 * right + 0.75 * np.array([0.0, 0.0, 1.0]))
    fill_dir = _normalize(0.45 * (-fwd) - 0.70 * right + 0.35 * np.array([0.0, 0.0, 1.0]))
    rim_dir = _normalize(-0.65 * (-fwd) + 0.20 * right + 0.72 * np.array([0.0, 0.0, 1.0]))

    cbuf = np.zeros((rh, rw, 3), dtype=np.float64)
    zbuf = np.full((rh, rw), np.inf, dtype=np.float64)

    all_verts = np.concatenate([v for v, _, _ in parts], axis=0)
    _render_floor_and_shadow(cbuf, zbuf, cam_pos, right, up, fwd, focal, all_verts, key_dir, bbox_min, bbox_max)

    opaque_sx: list[np.ndarray] = []
    opaque_sy: list[np.ndarray] = []
    opaque_sz: list[np.ndarray] = []
    opaque_col: list[np.ndarray] = []

    trans_sx: list[np.ndarray] = []
    trans_sy: list[np.ndarray] = []
    trans_sz: list[np.ndarray] = []
    trans_col: list[np.ndarray] = []
    trans_alpha: list[np.ndarray] = []

    for verts, rgba, _group in parts:
        v0 = verts[:, 0, :]
        v1 = verts[:, 1, :]
        v2 = verts[:, 2, :]
        normals = np.cross(v1 - v0, v2 - v0)
        nlen = np.linalg.norm(normals, axis=1, keepdims=True)
        good = nlen[:, 0] > 1e-12
        if not np.any(good):
            continue
        verts = verts[good]
        normals = normals[good] / nlen[good]

        centers = verts.mean(axis=1)
        view_vec = cam_pos[None, :] - centers
        vlen = np.linalg.norm(view_vec, axis=1, keepdims=True)
        view_unit = view_vec / np.maximum(vlen, 1e-12)

        # Strict front-face culling verifies outward triangle orientation.
        facing = np.einsum("ij,ij->i", normals, view_unit) > -1e-4
        if not np.any(facing):
            continue
        verts = verts[facing]
        normals = normals[facing]
        view_unit = view_unit[facing]

        rel = verts - cam_pos[None, None, :]
        cz = np.einsum("ijk,k->ij", rel, fwd)
        in_front = np.all(cz > 0.02, axis=1)
        if not np.any(in_front):
            continue
        rel = rel[in_front]
        cz = cz[in_front]
        normals = normals[in_front]
        view_unit = view_unit[in_front]

        cx_s = np.einsum("ijk,k->ij", rel, right)
        cy_s = np.einsum("ijk,k->ij", rel, up)
        px = rw * 0.5 + focal * (cx_s / cz)
        py = rh * 0.5 - focal * (cy_s / cz)

        base_rgb = np.array(rgba[:3], dtype=np.float64)[None, :]
        alpha_val = float(rgba[3])

        # Hemisphere ambient + 3-point Lambert + subtle Blinn-Phong specular (linear RGB).
        hemi = 0.5 * (normals[:, 2] + 1.0)
        amb = (0.14 + 0.14 * hemi)[:, None]
        diff_key = np.maximum(0.0, normals @ key_dir)[:, None] * 0.78
        diff_fill = np.maximum(0.0, normals @ fill_dir)[:, None] * 0.28
        diff_rim = np.maximum(0.0, normals @ rim_dir)[:, None] * 0.16

        hnorm = np.linalg.norm(key_dir[None, :] + view_unit, axis=1, keepdims=True)
        half_key = (key_dir[None, :] + view_unit) / np.maximum(hnorm, 1e-12)
        spec = np.power(np.maximum(0.0, np.einsum("ij,ij->i", normals, half_key)), 28.0)[:, None] * 0.14

        shaded = base_rgb * (amb + diff_key + diff_fill + diff_rim) + spec
        shaded = np.clip(shaded, 0.0, 1.0)

        if alpha_val >= 0.999:
            opaque_sx.append(px)
            opaque_sy.append(py)
            opaque_sz.append(cz)
            opaque_col.append(shaded)
        else:
            trans_sx.append(px)
            trans_sy.append(py)
            trans_sz.append(cz)
            trans_col.append(shaded)
            trans_alpha.append(np.full(len(px), alpha_val, dtype=np.float64))

    if opaque_sx:
        _rasterize_triangles(
            cbuf,
            zbuf,
            np.concatenate(opaque_sx, axis=0),
            np.concatenate(opaque_sy, axis=0),
            np.concatenate(opaque_sz, axis=0),
            np.concatenate(opaque_col, axis=0),
        )

    if trans_sx:
        tsx = np.concatenate(trans_sx, axis=0)
        tsy = np.concatenate(trans_sy, axis=0)
        tsz = np.concatenate(trans_sz, axis=0)
        tcol = np.concatenate(trans_col, axis=0)
        talpha = np.concatenate(trans_alpha, axis=0)
        order = np.argsort(-tsz.mean(axis=1))
        _rasterize_triangles(cbuf, zbuf, tsx[order], tsy[order], tsz[order], tcol[order], talpha[order])

    srgb = np.clip(_linear_to_srgb(cbuf) * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)
    img = Image.fromarray(srgb, mode="RGB")
    if ssaa > 1:
        img = img.resize((width, height), Image.Resampling.LANCZOS)
    return img


def render_export_dir(in_dir: Path, out_dir: Path, width: int = 900, height: int = 560) -> list[Path]:
    _manifest, parts = _load_export(in_dir)
    all_pts = np.concatenate([v.reshape(-1, 3) for v, _, _ in parts], axis=0)
    bbox_min = all_pts.min(axis=0)
    bbox_max = all_pts.max(axis=0)

    out_dir.mkdir(parents=True, exist_ok=True)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    def _dir_az_el(az_deg: float, el_deg: float) -> np.ndarray:
        az = math.radians(az_deg)
        el = math.radians(el_deg)
        return np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=np.float64)

    views = [
        ("reference_front_left.png", _dir_az_el(38.0, 24.0), world_up, 32.0, 0.78),
        ("reference_rear_right.png", _dir_az_el(-142.0, 24.0), world_up, 32.0, 0.78),
        ("reference_top.png", np.array([0.0, 0.0, 1.0], dtype=np.float64), np.array([0.0, 1.0, 0.0], dtype=np.float64), 22.0, 0.80),
    ]

    written: list[Path] = []
    for fname, vdir, uhint, fov_y, fill in views:
        img = render_view(
            parts,
            bbox_min,
            bbox_max,
            vdir,
            uhint,
            width=width,
            height=height,
            fov_y_deg=fov_y,
            ssaa=2,
            fill_ratio=fill,
        )
        out_path = out_dir / fname
        img.save(out_path, format="PNG", optimize=True)
        written.append(out_path)
    return written


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Render 3 reference PNGs from an exported viewer parts directory (manifest.json + *.stl).",
    )
    parser.add_argument("--in", dest="in_dir", required=True, help="Input directory containing manifest.json and *.stl.")
    parser.add_argument("--out", dest="out_dir", default=None, help="Output directory for PNGs (defaults to --in).")
    parser.add_argument("--width", type=int, default=900, help="Output image width in pixels (default: 900).")
    parser.add_argument("--height", type=int, default=560, help="Output image height in pixels (default: 560).")
    args = parser.parse_args(argv)

    in_dir = Path(args.in_dir).resolve()
    out_dir = Path(args.out_dir).resolve() if args.out_dir else in_dir
    written = render_export_dir(in_dir, out_dir, width=args.width, height=args.height)
    for path in written:
        print(f"WROTE {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
