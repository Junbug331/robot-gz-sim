#!/usr/bin/env python3
"""Convert a leveled 3D XYZI .pcd point cloud into a realistic, primitive-only Gazebo Jetty SDF world.

General, reusable architectural reconstruction pipeline:
  1. Loads ASCII or binary PCD v0.7 (x, y, z, optional intensity) and filters non-finite points.
  2. Estimates a local floor height grid (handling subtle floor tilt without floor bleed into low LiDAR slices).
  3. Detects the dominant Manhattan wall orientation so long corridors merge into crisp oriented <box> walls.
  4. Partitions occupied cells into disjoint multi-height architectural tiers:
       - full_walls      (floor -> ceiling: walls, structural columns, with baseboard visual trim)
       - floor_furniture (floor -> per-box measured top in [0.70, 1.65] m: cabinets, racks, desks)
       - low_obstacles   (low LiDAR band & elevated base band: exact Smart-Cart / TB3 / Lifter LiDAR fidelity)
       - mid_overhangs   (per-box [0.50, 1.65] m: overhanging desk tops, shelves, rails)
       - upper_headers   (per-box [1.65 or 0.90, ceiling]: door headers, soffits, hanging bulkheads)
     Merges each tier via exact largest-maximal-rectangle decomposition to keep collision counts compact (~400-1200)
     for >= 1x RTF in Gazebo DART + SweptLidarPlugin.
  5. Extracts retro-reflective markers using the standard MarkerExtract algorithm (0-255 intensity gate,
     27-neighbor grid-hashed Euclidean clustering, bounding-box diameter & side-ratio gate) and renders a flat
     realistic lit industrial ceiling + retro-reflective stickers + IR bloom halos via ceiling_blobs_lib.py.
  6. Keeps all non-blob visuals strictly non-emissive (< 175/255 luma) for camera_0 IR fidelity and 100% offline.
  7. Verifies 2D LiDAR slice fidelity (cKDTree recall/precision/Chamfer), corridor connectivity, and free-space spawns.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import struct
import sys
from typing import Sequence

import numpy as np
from scipy.ndimage import binary_closing, binary_dilation, binary_fill_holes, distance_transform_edt, label
from scipy.spatial import cKDTree

_GEN_DIR = str(Path(__file__).resolve().parent)
if _GEN_DIR not in sys.path:
    sys.path.insert(0, _GEN_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    DEFAULT_BLOB_DIAMETER_M,
    REALISTIC_LIT_CEILING_AMBIENT,
    REALISTIC_LIT_CEILING_DIFFUSE,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from warehouse_props_lib import (  # noqa: E402
    render_gui_block_xml,
    vis_box_xml,
)

INTENSITY_FIELD_NAMES = frozenset({"intensity", "i", "intensities", "scalar_intensity", "reflectivity"})
_PCD_DTYPE_MAP: dict[tuple[str, int], str] = {
    ("F", 4): "<f4",
    ("F", 8): "<f8",
    ("I", 1): "i1",
    ("I", 2): "<i2",
    ("I", 4): "<i4",
    ("I", 8): "<i8",
    ("U", 1): "u1",
    ("U", 2): "<u2",
    ("U", 4): "<u4",
    ("U", 8): "<u8",
}


@dataclass(frozen=True)
class ArchBox:
    """Single oriented primitive collision/visual box in world frame."""

    name: str
    tier: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    yaw: float
    z_bot: float
    z_top: float


@dataclass(frozen=True)
class ExtractedMarker:
    """Retro-reflective marker extracted via standard intensity + Euclidean cluster MarkerExtract rules."""

    id: int
    x: float
    y: float
    z: float
    n_points: int
    diameter_m: float
    side_ratio: float
    mean_intensity: float
    is_ceiling: bool


@dataclass(frozen=True)
class MarkerExtractionSummary:
    markers: list[ExtractedMarker]
    n_input: int
    n_above_threshold: int
    n_clusters: int
    n_rejected_shape: int
    intensity_used: float
    intensity_field: str | None


@dataclass(frozen=True)
class SpawnPose:
    name: str
    x: float
    y: float
    z: float
    yaw: float
    clearance_m: float
    visible_ceiling_blobs_10m: int


def load_pcd_xyzi(pcd_path: Path) -> tuple[np.ndarray, np.ndarray | None, str | None]:
    """Read finite (x, y, z) and optional intensity from an ASCII or binary PCD v0.7 file."""
    if not pcd_path.is_file():
        raise FileNotFoundError(f"PCD file not found: {pcd_path}")
    file_size = pcd_path.stat().st_size
    if file_size == 0:
        raise ValueError(f"PCD file is empty: {pcd_path}")

    header_lines: list[str] = []
    with pcd_path.open("rb") as fh:
        while True:
            raw_line = fh.readline()
            if not raw_line:
                raise ValueError(f"PCD header missing DATA line: {pcd_path}")
            line = raw_line.decode("ascii", errors="replace").strip()
            header_lines.append(line)
            if line.upper().startswith("DATA "):
                data_offset = fh.tell()
                break

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_n: int | None = None
    data_mode = ""

    for ln in header_lines:
        if not ln or ln.startswith("#"):
            continue
        parts = ln.split()
        key = parts[0].upper()
        if key == "FIELDS":
            fields = parts[1:]
        elif key == "SIZE":
            sizes = [int(p) for p in parts[1:]]
        elif key == "TYPE":
            types = [p.upper() for p in parts[1:]]
        elif key == "COUNT":
            counts = [int(p) for p in parts[1:]]
        elif key == "POINTS":
            points_n = int(parts[1])
        elif key == "DATA":
            data_mode = parts[1].lower() if len(parts) > 1 else ""

    fields_low = [f.lower() for f in fields]
    if not all(axis in fields_low for axis in ("x", "y", "z")):
        raise ValueError(f"PCD missing x/y/z fields (found {fields}): {pcd_path}")
    ix = fields_low.index("x")
    iy = fields_low.index("y")
    iz = fields_low.index("z")

    # Last intensity-like field wins (standard calibrated reflectivity priority).
    ii: int | None = None
    intensity_field: str | None = None
    for idx, fl in enumerate(fields_low):
        if fl in INTENSITY_FIELD_NAMES:
            ii = idx
            intensity_field = fields[idx]

    if data_mode == "binary":
        if not counts:
            counts = [1] * len(fields)
        if not (len(fields) == len(sizes) == len(types) == len(counts)):
            raise ValueError(f"PCD binary header metadata mismatch: {pcd_path}")
        dtype_fields: list[tuple[str, str] | tuple[str, str, tuple[int]]] = []
        used_names: set[str] = set()
        for f_idx, (fname, ftype, fsize, fcnt) in enumerate(zip(fields_low, types, sizes, counts)):
            dt_str = _PCD_DTYPE_MAP.get((ftype, fsize))
            if dt_str is None:
                dt_str = f"V{fsize}"
            uniq = fname if fname not in used_names else f"{fname}_{f_idx}"
            used_names.add(uniq)
            if fcnt == 1:
                dtype_fields.append((uniq, dt_str))
            else:
                dtype_fields.append((uniq, dt_str, (fcnt,)))
        dt = np.dtype(dtype_fields)
        avail_pts = (file_size - data_offset) // dt.itemsize
        n_read = min(points_n, avail_pts) if points_n is not None else avail_pts
        with pcd_path.open("rb") as fh:
            fh.seek(data_offset)
            arr = np.fromfile(fh, dtype=dt, count=n_read)
        name_by_idx = [spec[0] for spec in dtype_fields]
        x = arr[name_by_idx[ix]].astype(np.float32, copy=False)
        y = arr[name_by_idx[iy]].astype(np.float32, copy=False)
        z = arr[name_by_idx[iz]].astype(np.float32, copy=False)
        inten = arr[name_by_idx[ii]].astype(np.float32, copy=False) if ii is not None else None
    elif data_mode == "ascii":
        xs: list[float] = []
        ys: list[float] = []
        zs: list[float] = []
        is_list: list[float] = []
        req_max = max([ix, iy, iz] + ([ii] if ii is not None else []))
        with pcd_path.open("rb") as fh:
            fh.seek(data_offset)
            for raw_ln in fh:
                parts = raw_ln.decode("ascii", errors="replace").split()
                if len(parts) <= req_max:
                    continue
                try:
                    vx = float(parts[ix])
                    vy = float(parts[iy])
                    vz = float(parts[iz])
                    vi = float(parts[ii]) if ii is not None else 0.0
                except ValueError:
                    continue
                xs.append(vx)
                ys.append(vy)
                zs.append(vz)
                if ii is not None:
                    is_list.append(vi)
        x = np.asarray(xs, dtype=np.float32)
        y = np.asarray(ys, dtype=np.float32)
        z = np.asarray(zs, dtype=np.float32)
        inten = np.asarray(is_list, dtype=np.float32) if ii is not None else None
    else:
        raise ValueError(f"Unsupported PCD DATA mode '{data_mode}': {pcd_path}")

    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if inten is not None:
        finite &= np.isfinite(inten)
    if not np.any(finite):
        raise ValueError(f"PCD contains zero finite points: {pcd_path}")
    xyz = np.column_stack([x[finite], y[finite], z[finite]]).astype(np.float32, copy=False)
    inten_out = inten[finite].astype(np.float32, copy=False) if inten is not None else None
    return xyz, inten_out, intensity_field


def on_byte_intensity_scale(max_intensity: float) -> bool:
    """Return True when max_intensity lies on a 0-255 calibrated reflectivity scale."""
    return max_intensity <= 255.0 and not (0.0 < max_intensity <= 1.0)


def extract_markers_exact(
    xyz: np.ndarray,
    intensity: np.ndarray | None,
    *,
    intensity_field: str | None = None,
    min_intensity: float = 160.0,
    auto_intensity: bool = False,
    intensity_pct: float = 99.5,
    cluster_tolerance_m: float = 0.14,
    min_points: int = 5,
    max_points: int = 1000,
    min_diameter_m: float = 0.02,
    max_diameter_m: float = 0.50,
    min_side_ratio: float = 0.6,
    ceiling_z_threshold_m: float = 2.50,
) -> MarkerExtractionSummary:
    """Extract retro-reflective markers (0-255 intensity gate -> 27-neighbor BFS clustering -> bbox shape gate)."""
    n_in = int(len(xyz))
    if intensity is None or n_in == 0:
        return MarkerExtractionSummary([], n_in, 0, 0, 0, float(min_intensity), intensity_field)
    if cluster_tolerance_m <= 0.0:
        raise ValueError(f"cluster_tolerance_m must be > 0, got {cluster_tolerance_m}")

    lo = float(intensity.min())
    hi = float(intensity.max())
    by_percentile = bool(auto_intensity) or (not on_byte_intensity_scale(hi))
    cut = float(min_intensity)
    if by_percentile:
        k_bins = 64
        span = (hi - lo) if hi > lo else 1.0
        scaled = np.clip(((intensity.astype(np.float64) - lo) / span * k_bins).astype(np.int64), 0, k_bins - 1)
        hist = np.bincount(scaled, minlength=k_bins)
        pct = min(100.0, max(0.0, float(intensity_pct)))
        want = float(n_in) * (pct / 100.0)
        run = 0
        b_idx = 0
        for b_idx in range(k_bins):
            run += int(hist[b_idx])
            if float(run) >= want:
                break
        cut = float(lo + span * (float(min(b_idx, k_bins - 1)) / float(k_bins)))

    mask = intensity >= np.float32(cut)
    n_above = int(mask.sum())
    if n_above == 0:
        return MarkerExtractionSummary([], n_in, 0, 0, 0, cut, intensity_field)

    pts = xyz[mask]
    pi = intensity[mask]
    px = pts[:, 0].astype(np.float64)
    py = pts[:, 1].astype(np.float64)
    pz = pts[:, 2].astype(np.float64)

    inv = 1.0 / float(cluster_tolerance_m)
    minx, miny, minz = float(px.min()), float(py.min()), float(pz.min())
    cx = np.floor((px - minx) * inv).astype(np.int64)
    cy = np.floor((py - miny) * inv).astype(np.int64)
    cz = np.floor((pz - minz) * inv).astype(np.int64)

    grid: dict[tuple[int, int, int], list[int]] = {}
    for k in range(n_above):
        grid.setdefault((int(cx[k]), int(cy[k]), int(cz[k])), []).append(k)

    tol2 = float(cluster_tolerance_m) * float(cluster_tolerance_m)
    seen = bytearray(n_above)
    clusters: list[list[int]] = []
    min_pts_eff = max(1, int(min_points))
    max_pts_eff = int(max_points) if max_points >= min_pts_eff else (1 << 30)

    for s in range(n_above):
        if seen[s]:
            continue
        seen[s] = 1
        q: deque[int] = deque([s])
        comp = [s]
        while q:
            c = q.popleft()
            ccx, ccy, ccz = int(cx[c]), int(cy[c]), int(cz[c])
            xc, yc, zc = float(px[c]), float(py[c]), float(pz[c])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        nbs = grid.get((ccx + dx, ccy + dy, ccz + dz))
                        if not nbs:
                            continue
                        for j in nbs:
                            if seen[j]:
                                continue
                            ddx = xc - float(px[j])
                            ddy = yc - float(py[j])
                            ddz = zc - float(pz[j])
                            if ddx * ddx + ddy * ddy + ddz * ddz <= tol2:
                                seen[j] = 1
                                q.append(j)
                                comp.append(j)
        if min_pts_eff <= len(comp) <= max_pts_eff:
            clusters.append(comp)

    raw_markers: list[tuple[float, float, float, int, float, float, float]] = []
    n_rejected_shape = 0
    for comp in clusters:
        idx = np.asarray(comp, dtype=np.int64)
        dx = float(px[idx].max() - px[idx].min())
        dy = float(py[idx].max() - py[idx].min())
        dz = float(pz[idx].max() - pz[idx].min())
        dims = sorted((dx, dy, dz))
        longest = dims[2]
        ratio = (dims[1] / longest) if longest > 0.0 else 0.0
        if ratio < min_side_ratio or longest < min_diameter_m or longest > max_diameter_m:
            n_rejected_shape += 1
            continue
        raw_markers.append(
            (
                float(px[idx].mean()),
                float(py[idx].mean()),
                float(pz[idx].mean()),
                len(comp),
                longest,
                ratio,
                float(pi[idx].mean()),
            )
        )

    # Exact operator order: largest point count descending.
    raw_markers.sort(key=lambda r: (-r[3], r[0], r[1]))
    markers = [
        ExtractedMarker(
            id=i,
            x=r[0],
            y=r[1],
            z=r[2],
            n_points=r[3],
            diameter_m=r[4],
            side_ratio=r[5],
            mean_intensity=r[6],
            is_ceiling=(r[2] >= ceiling_z_threshold_m),
        )
        for i, r in enumerate(raw_markers)
    ]
    return MarkerExtractionSummary(
        markers=markers,
        n_input=n_in,
        n_above_threshold=n_above,
        n_clusters=len(clusters),
        n_rejected_shape=n_rejected_shape,
        intensity_used=cut,
        intensity_field=intensity_field,
    )


def estimate_local_floor_grid(
    xyz: np.ndarray,
    *,
    cell_m: float = 0.50,
    band_half_m: float = 0.12,
) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float, float, float], float]:
    """Estimate local floor elevation z_floor(x, y) and observed-floor mask on a coarse grid.

    Returns (z_floor_grid[H, W], floor_observed[H, W], (xmin, ymin, cell_m, W, H), global_floor_z).
    """
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    z_lo = float(z.min())
    z_hi = min(float(z.max()), 0.35)
    if z_hi <= z_lo + 0.02:
        global_floor_z = float(np.percentile(z, 5))
    else:
        edges = np.arange(z_lo, z_hi + 0.025, 0.02)
        if len(edges) < 2:
            global_floor_z = float(np.median(z))
        else:
            hist, edges = np.histogram(z[(z >= z_lo) & (z <= z_hi)], bins=edges)
            peak = int(hist.max()) if len(hist) else 0
            if peak == 0:
                global_floor_z = 0.0
            else:
                # Lowest band with >= 25% of peak support avoids desks/platforms while picking the true floor.
                cands = np.nonzero(hist >= max(1, int(0.25 * peak)))[0]
                b = int(cands[0]) if len(cands) else int(np.argmax(hist))
                global_floor_z = float(0.5 * (edges[b] + edges[b + 1]))

    xmin = float(x.min()) - cell_m
    xmax = float(x.max()) + cell_m
    ymin = float(y.min()) - cell_m
    ymax = float(y.max()) + cell_m
    w = max(2, int(math.ceil((xmax - xmin) / cell_m)))
    h = max(2, int(math.ceil((ymax - ymin) / cell_m)))

    fm = (z >= global_floor_z - band_half_m) & (z <= global_floor_z + band_half_m)
    if not np.any(fm):
        return (
            np.full((h, w), global_floor_z, dtype=np.float32),
            np.ones((h, w), dtype=bool),
            (xmin, ymin, cell_m, float(w), float(h)),
            global_floor_z,
        )

    ix = np.clip(((x[fm] - xmin) / cell_m).astype(np.int32), 0, w - 1)
    iy = np.clip(((y[fm] - ymin) / cell_m).astype(np.int32), 0, h - 1)
    fsum = np.zeros((h, w), dtype=np.float64)
    fcnt = np.zeros((h, w), dtype=np.int32)
    np.add.at(fsum, (iy, ix), z[fm])
    np.add.at(fcnt, (iy, ix), 1)

    min_pts_cell = 10 if int((fcnt >= 10).sum()) >= 16 else 1
    valid = fcnt >= min_pts_cell
    fmean = np.where(valid, fsum / np.maximum(fcnt, 1), np.nan)
    if np.all(valid):
        filled = fmean
    elif np.any(valid):
        _, nn = distance_transform_edt(~valid, return_indices=True)
        filled = fmean[nn[0], nn[1]]
    else:
        filled = np.full((h, w), global_floor_z, dtype=np.float64)

    return (
        filled.astype(np.float32),
        valid,
        (xmin, ymin, cell_m, float(w), float(h)),
        global_floor_z,
    )


def estimate_ceiling_z(xyz: np.ndarray, haf: np.ndarray) -> tuple[float | None, float | None]:
    """Detect dominant flat ceiling elevation (raw median z, HAF median z) above 2.0 m."""
    high = haf >= 2.0
    if int(high.sum()) < max(50, int(0.005 * len(haf))):
        return None, None
    z_hi = xyz[high, 2]
    edges = np.arange(float(z_hi.min()), float(z_hi.max()) + 0.03, 0.02)
    if len(edges) < 2:
        return float(np.median(z_hi)), float(np.median(haf[high]))
    hist, edges = np.histogram(z_hi, bins=edges)
    peak_idx = int(np.argmax(hist))
    if int(hist[peak_idx]) < max(30, int(0.003 * len(haf))):
        return None, None
    peak_z = float(0.5 * (edges[peak_idx] + edges[peak_idx + 1]))
    band = np.abs(xyz[:, 2] - peak_z) <= 0.12
    if int(band.sum()) < 30:
        return peak_z, peak_z
    return float(np.median(xyz[band, 2])), float(np.median(haf[band]))


def detect_manhattan_align_rad(xyz: np.ndarray, haf: np.ndarray) -> float:
    """Find rotation theta_align in [-pi/4, +pi/4] that aligns dominant building walls to U/V axes."""
    wm = (haf >= 1.0) & (haf <= 2.3)
    if int(wm.sum()) < 500:
        wm = haf >= 0.10
    if int(wm.sum()) < 100:
        return 0.0
    pts = xyz[wm, :2]
    stride = max(1, len(pts) // 300000)
    wx = pts[::stride, 0].astype(np.float64)
    wy = pts[::stride, 1].astype(np.float64)
    # Center to keep histogram bounds tight regardless of world offset.
    wx = wx - float(wx.mean())
    wy = wy - float(wy.mean())
    span = float(max(np.hypot(wx, wy).max(), 1.0)) + 1.0

    def score_deg(deg: float, bin_m: float) -> float:
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        u = c * wx - s * wy
        v = s * wx + c * wy
        nb = max(16, int(math.ceil(2.0 * span / bin_m)))
        hu, _ = np.histogram(u, bins=nb, range=(-span, span))
        hv, _ = np.histogram(v, bins=nb, range=(-span, span))
        return float(np.dot(hu.astype(np.float64), hu) + np.dot(hv.astype(np.float64), hv))

    best_deg = 0.0
    best_sc = -1.0
    for deg in np.linspace(-45.0, 44.0, 90):
        sc = score_deg(float(deg), 0.06)
        if sc > best_sc:
            best_sc = sc
            best_deg = float(deg)

    fine_best = best_deg
    fine_sc = -1.0
    for deg in np.linspace(best_deg - 1.5, best_deg + 1.5, 61):
        sc = score_deg(float(deg), 0.025)
        if sc > fine_sc:
            fine_sc = sc
            fine_best = float(deg)

    # Fold into [-45, +45] degrees.
    while fine_best > 45.0:
        fine_best -= 90.0
    while fine_best < -45.0:
        fine_best += 90.0
    return math.radians(fine_best)


def _clean_binary_mask(counts: np.ndarray, min_pts: int, min_cc_cells: int, dense_keep_pts: int) -> np.ndarray:
    occ = counts >= max(1, min_pts)
    if min_cc_cells <= 1 or not np.any(occ):
        return occ
    lbl, n_cc = label(occ, structure=np.ones((3, 3), dtype=np.int8))
    if n_cc == 0:
        return occ
    sizes = np.bincount(lbl.ravel())
    keep = sizes >= min_cc_cells
    keep[0] = False
    return keep[lbl] | (counts >= max(min_pts * 4, dense_keep_pts))


def _fill_small_closed_holes(occ: np.ndarray, max_hole_cells: int) -> np.ndarray:
    if max_hole_cells <= 0 or not np.any(occ):
        return occ
    filled = binary_fill_holes(occ)
    holes = filled & ~occ
    if not np.any(holes):
        return occ
    lbl, n_cc = label(holes)
    if n_cc == 0:
        return occ
    sizes = np.bincount(lbl.ravel())
    small = sizes <= max_hole_cells
    small[0] = False
    return occ | small[lbl]


def decompose_mask_largest_rects(mask: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Decompose a 2D boolean mask into disjoint rectangles via exact largest-rectangle peeling.

    Returns list of (x0, x1_excl, y0, y1_excl) tuples covering mask identically with minimal box count.
    """
    if not np.any(mask):
        return []
    rects: list[tuple[int, int, int, int]] = []
    lbl, n_cc = label(mask, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int8))
    for cid in range(1, n_cc + 1):
        ys, xs = np.nonzero(lbl == cid)
        y_lo, y_hi = int(ys.min()), int(ys.max()) + 1
        x_lo, x_hi = int(xs.min()), int(xs.max()) + 1
        sub = (lbl[y_lo:y_hi, x_lo:x_hi] == cid).copy()
        s_h, s_w = sub.shape
        while np.any(sub):
            heights = np.zeros(s_w, dtype=np.int32)
            best_area = 0
            best_rect = (0, 1, 0, 1)
            for r in range(s_h):
                heights = np.where(sub[r], heights + 1, 0)
                stack: list[tuple[int, int]] = []
                for col in range(s_w + 1):
                    h_val = int(heights[col]) if col < s_w else 0
                    start = col
                    while stack and stack[-1][1] > h_val:
                        sc, sh = stack.pop()
                        area = sh * (col - sc)
                        if area > best_area:
                            best_area = area
                            best_rect = (sc, col, r - sh + 1, r + 1)
                        start = sc
                    stack.append((start, h_val))
            rx0, rx1, ry0, ry1 = best_rect
            sub[ry0:ry1, rx0:rx1] = False
            rects.append((x_lo + rx0, x_lo + rx1, y_lo + ry0, y_lo + ry1))
    return rects


def _rect_to_world_box(
    name: str,
    tier: str,
    rect: tuple[int, int, int, int],
    u0: float,
    v0: float,
    cell_m: float,
    theta_align_rad: float,
    z_bot: float,
    z_top: float,
) -> ArchBox:
    x0, x1, y0, y1 = rect
    sx = (x1 - x0) * cell_m
    sy = (y1 - y0) * cell_m
    cu = u0 + 0.5 * (x0 + x1) * cell_m
    cv = v0 + 0.5 * (y0 + y1) * cell_m
    c = math.cos(theta_align_rad)
    s = math.sin(theta_align_rad)
    cx = c * cu + s * cv
    cy = -s * cu + c * cv
    sz = max(0.02, z_top - z_bot)
    cz = 0.5 * (z_bot + z_top)
    return ArchBox(
        name=name,
        tier=tier,
        cx=cx,
        cy=cy,
        cz=cz,
        sx=sx,
        sy=sy,
        sz=sz,
        yaw=-theta_align_rad,
        z_bot=z_bot,
        z_top=z_top,
    )


def _cell_height_stats(
    iu: np.ndarray,
    iv: np.ndarray,
    haf: np.ndarray,
    mask_pts: np.ndarray,
    h_grid: int,
    w_grid: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute per-cell min and max height-above-floor (fast vectorized ufunc.at)."""
    z_min = np.full((h_grid, w_grid), np.inf, dtype=np.float32)
    z_max = np.full((h_grid, w_grid), -np.inf, dtype=np.float32)
    if np.any(mask_pts):
        sel_u = iu[mask_pts]
        sel_v = iv[mask_pts]
        sel_h = haf[mask_pts]
        np.minimum.at(z_min, (sel_v, sel_u), sel_h)
        np.maximum.at(z_max, (sel_v, sel_u), sel_h)
    return z_min, z_max


def _quantize_05(val: float) -> float:
    return round(val * 20.0) / 20.0


def reconstruct_multiheight_boxes(
    xyz: np.ndarray,
    haf: np.ndarray,
    *,
    cell_m: float = 0.10,
    lidar_height_m: float = 0.135,
    half_slab_m: float = 0.10,
    ceiling_slab_z_m: float = 2.74,
    theta_align_rad: float = 0.0,
    min_points_low: int = 4,
    min_points_mid: int = 10,
    min_points_upper: int = 10,
    min_cc_low: int = 2,
    min_cc_mid_upper: int = 4,
    ceiling_blobs_xy: Sequence[tuple[float, float]] = (),
    blob_clearance_m: float = 0.14,
) -> tuple[list[ArchBox], dict[str, object]]:
    """Build disjoint multi-height architectural boxes in rotated Manhattan frame."""
    if cell_m <= 0.0:
        raise ValueError(f"cell_m must be > 0, got {cell_m}")

    c = math.cos(theta_align_rad)
    s = math.sin(theta_align_rad)
    u = c * xyz[:, 0] - s * xyz[:, 1]
    v = s * xyz[:, 0] + c * xyz[:, 1]

    pad = max(0.5, 3.0 * cell_m)
    u0 = float(u.min()) - pad
    u1 = float(u.max()) + pad
    v0 = float(v.min()) - pad
    v1 = float(v.max()) + pad
    w_grid = max(4, int(math.ceil((u1 - u0) / cell_m)))
    h_grid = max(4, int(math.ceil((v1 - v0) / cell_m)))

    iu = np.clip(((u - u0) / cell_m).astype(np.int32), 0, w_grid - 1)
    iv = np.clip(((v - v0) / cell_m).astype(np.int32), 0, h_grid - 1)

    lidar_lo = max(0.030, lidar_height_m - half_slab_m)
    lidar_hi = lidar_height_m + half_slab_m
    low_hi = max(lidar_hi + 0.02, 0.45)
    mid_hi = min(1.65, max(low_hi + 0.30, ceiling_slab_z_m - 0.55))
    upp_hi = max(mid_hi + 0.15, ceiling_slab_z_m - 0.18)

    def make_count_grid(zlo: float, zhi: float) -> tuple[np.ndarray, np.ndarray]:
        pm = (haf >= zlo) & (haf <= zhi)
        g = np.zeros((h_grid, w_grid), dtype=np.int32)
        if np.any(pm):
            np.add.at(g, (iv[pm], iu[pm]), 1)
        return g, pm

    g_lidar, pm_lidar = make_count_grid(lidar_lo, lidar_hi)
    g_low2, pm_low2 = make_count_grid(lidar_hi, low_hi)
    g_mid, pm_mid = make_count_grid(low_hi, mid_hi)
    g_upp, pm_upp = make_count_grid(mid_hi, upp_hi)

    scale = (cell_m / 0.10) ** 2
    thr_lidar = max(1, int(round(min_points_low * scale))) if min_points_low > 1 else 1
    thr_low = max(1, int(round((min_points_low + 1) * scale))) if min_points_low > 1 else 1
    thr_mid = max(1, int(round(min_points_mid * scale))) if min_points_mid > 1 else 1
    thr_upp = max(1, int(round(min_points_upper * scale))) if min_points_upper > 1 else 1

    m_lidar = _clean_binary_mask(g_lidar, thr_lidar, min_cc_low, 16)
    m_low = _clean_binary_mask(g_lidar + g_low2, thr_low, min_cc_low, 20) | m_lidar
    m_mid = _clean_binary_mask(g_mid, thr_mid, min_cc_low, 24)
    m_upp = _clean_binary_mask(g_upp, thr_upp, min_cc_low, 24)

    # Disjoint 5-tier architectural classification.
    m_any = m_low | m_mid | m_upp
    cross3 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int8)

    # Tier 1: Full-height walls & structural columns (floor -> ceiling).
    m_full = m_low & m_upp
    # Bridge 1-cell notches strictly where points already exist in some tier (never narrows open aisles).
    m_full = m_full | (binary_closing(m_full, structure=cross3) & m_any)
    max_pillar_cells = max(1, int(round(1.10 / (cell_m * cell_m))))
    m_full = _fill_small_closed_holes(m_full, max_pillar_cells)

    # Tier 2: Floor-standing furniture / cabinets / racks (floor -> measured mid top).
    m_floor_furn = (m_low & m_mid) & ~m_full

    # Tier 3a: Low LiDAR-band obstacles (intersect smart-cart lidar_height +/- half_slab).
    m_low_lidar = m_lidar & ~m_full & ~m_floor_furn
    # Tier 3b: Elevated low obstacles (above smart-cart slice, visible to Lifter 0.30 m LiDAR).
    m_low_elev = (m_low & ~m_lidar) & ~m_full & ~m_floor_furn
    m_low_elev = _clean_binary_mask(m_low_elev.astype(np.int32), 1, min_cc_mid_upper, 999)

    # Tier 4: Mid-height overhangs (desks, shelves, handrails; robots clear beneath).
    m_mid_only = m_mid & ~m_low & ~m_full & ~m_upp
    m_mid_only = _clean_binary_mask(m_mid_only.astype(np.int32), 1, min_cc_mid_upper, 999)
    # Denoise transient moving/standing people in open corridors:
    #   (a) small floating mid-air blobs detached from any floor/wall support, or
    #   (b) isolated human silhouettes away from walls (no ceiling contact, tiny <=4-cell leg footprint, wider mid torso).
    if min_cc_mid_upper > 1 and (np.any(m_mid_only) or np.any(m_floor_furn)):
        wall_near = binary_dilation(m_full | m_upp, iterations=max(1, int(round(0.45 / cell_m))))
        human_cand = (m_mid_only | m_floor_furn) & (~m_full) & (~m_upp)
        max_person_cells = max(1, int(round(0.50 / (cell_m * cell_m))))
        max_leg_cells = max(1, int(round(0.04 / (cell_m * cell_m))))
        hlbl, hn_cc = label(human_cand, structure=np.ones((3, 3), dtype=np.int8))
        for cid in range(1, hn_cc + 1):
            cmask = hlbl == cid
            n_tot = int(cmask.sum())
            if n_tot > max_person_cells or np.any(cmask & wall_near):
                continue
            n_legs = int((cmask & m_low).sum())
            if n_legs == 0 or (n_legs <= max_leg_cells and n_tot >= 3 * n_legs):
                m_mid_only[cmask] = False
                m_floor_furn[cmask] = False
                m_low_lidar[cmask] = False
                m_low_elev[cmask] = False

    # Tier 5: Upper headers / doorframes / soffits (robots clear beneath).
    m_upp_raw = m_upp & ~m_low & ~m_full
    # Keep upper headers crisp & merged without leaking onto ceiling blobs or tiny isolated ceiling specks.
    m_upp_only = _clean_binary_mask(m_upp_raw.astype(np.int32), 1, min_cc_mid_upper, 999)
    m_upp_only = binary_closing(m_upp_only, structure=cross3) & ~m_full & ~m_low
    m_upp_mid = m_upp_only & m_mid
    m_upp_pure = m_upp_only & ~m_mid

    # Ceiling-blob visibility guard: never let an upper header box occlude any ceiling blob's XY disk.
    blob_cleared_cells = 0
    if ceiling_blobs_xy and blob_clearance_m > 0.0:
        rad_cells = int(math.ceil(blob_clearance_m / cell_m))
        for bx, by in ceiling_blobs_xy:
            bu = c * bx - s * by
            bv = s * bx + c * by
            giu = int(math.floor((bu - u0) / cell_m))
            giv = int(math.floor((bv - v0) / cell_m))
            for dv in range(-rad_cells, rad_cells + 1):
                nv = giv + dv
                if not (0 <= nv < h_grid):
                    continue
                for du in range(-rad_cells, rad_cells + 1):
                    nu = giu + du
                    if not (0 <= nu < w_grid):
                        continue
                    cu_c = u0 + (nu + 0.5) * cell_m
                    cv_c = v0 + (nv + 0.5) * cell_m
                    if math.hypot(cu_c - bu, cv_c - bv) <= blob_clearance_m:
                        if m_upp_pure[nv, nu] or m_upp_mid[nv, nu]:
                            m_upp_pure[nv, nu] = False
                            m_upp_mid[nv, nu] = False
                            blob_cleared_cells += 1

    # Per-cell height bounds for realistic varied furniture/header elevations.
    _, zmax_low = _cell_height_stats(iu, iv, haf, pm_lidar | pm_low2, h_grid, w_grid)
    zmin_mid, zmax_mid = _cell_height_stats(iu, iv, haf, pm_mid, h_grid, w_grid)
    zmin_upp, _ = _cell_height_stats(iu, iv, haf, pm_upp, h_grid, w_grid)

    boxes: list[ArchBox] = []
    tier_counts: dict[str, int] = {}

    def emit_tier(
        tier_name: str,
        mask: np.ndarray,
        z_bounds_fn,
    ) -> None:
        rects = decompose_mask_largest_rects(mask)
        tier_counts[tier_name] = len(rects)
        for idx, rect in enumerate(rects, start=1):
            z_bot, z_top = z_bounds_fn(rect)
            boxes.append(
                _rect_to_world_box(
                    name=f"{tier_name}_{idx:04d}",
                    tier=tier_name,
                    rect=rect,
                    u0=u0,
                    v0=v0,
                    cell_m=cell_m,
                    theta_align_rad=theta_align_rad,
                    z_bot=z_bot,
                    z_top=z_top,
                )
            )

    emit_tier("full_wall", m_full, lambda _r: (0.0, ceiling_slab_z_m))

    def _bounds_floor_furn(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        vals = zmax_mid[y0:y1, x0:x1]
        fin = vals[np.isfinite(vals)]
        top = float(np.percentile(fin, 85)) if len(fin) else 1.20
        return (0.0, _quantize_05(max(0.70, min(mid_hi, top))))

    emit_tier("floor_furniture", m_floor_furn, _bounds_floor_furn)

    def _bounds_low_lidar(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        vals = zmax_low[y0:y1, x0:x1]
        fin = vals[np.isfinite(vals)]
        top = float(np.percentile(fin, 85)) if len(fin) else low_hi
        return (0.02, _quantize_05(max(lidar_hi + 0.03, min(low_hi, top))))

    emit_tier("low_obstacle", m_low_lidar, _bounds_low_lidar)
    emit_tier("low_elevated", m_low_elev, lambda _r: (round(lidar_hi + 0.005, 3), round(low_hi, 3)))

    def _bounds_mid_overhang(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        lo_vals = zmin_mid[y0:y1, x0:x1]
        hi_vals = zmax_mid[y0:y1, x0:x1]
        fin_lo = lo_vals[np.isfinite(lo_vals)]
        fin_hi = hi_vals[np.isfinite(hi_vals)]
        zb = float(np.percentile(fin_lo, 20)) if len(fin_lo) else 0.70
        zt = float(np.percentile(fin_hi, 85)) if len(fin_hi) else 1.35
        zb = _quantize_05(max(low_hi + 0.05, min(1.30, zb)))
        zt = _quantize_05(max(zb + 0.15, min(mid_hi, zt)))
        return (zb, zt)

    emit_tier("mid_overhang", m_mid_only, _bounds_mid_overhang)

    def _bounds_upp_mid(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        lo_vals = zmin_mid[y0:y1, x0:x1]
        fin_lo = lo_vals[np.isfinite(lo_vals)]
        zb = float(np.percentile(fin_lo, 20)) if len(fin_lo) else 1.00
        zb = _quantize_05(max(0.75, min(mid_hi, zb)))
        return (zb, ceiling_slab_z_m)

    emit_tier("upper_wall_hang", m_upp_mid, _bounds_upp_mid)

    def _bounds_upp_pure(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        lo_vals = zmin_upp[y0:y1, x0:x1]
        fin_lo = lo_vals[np.isfinite(lo_vals)]
        zb = float(np.percentile(fin_lo, 15)) if len(fin_lo) else 2.00
        zb = _quantize_05(max(mid_hi, min(ceiling_slab_z_m - 0.18, zb)))
        return (zb, ceiling_slab_z_m)

    emit_tier("upper_header", m_upp_pure, _bounds_upp_pure)

    grid_info = {
        "u0": u0,
        "v0": v0,
        "w_grid": w_grid,
        "h_grid": h_grid,
        "cell_m": cell_m,
        "theta_align_rad": theta_align_rad,
        "tier_counts": tier_counts,
        "blob_cleared_cells": blob_cleared_cells,
        "m_robot_blocked": (m_full | m_floor_furn | m_low_lidar | m_low_elev | m_mid_only | m_upp_mid),
        "m_full_or_upp": (m_full | m_upp_mid | m_upp_pure),
    }
    return boxes, grid_info


def _sample_boxes_2d_perimeter(
    boxes: Sequence[ArchBox],
    slice_z_m: float,
    step_m: float = 0.03,
) -> np.ndarray:
    """Sample world-frame 2D perimeter points of boxes intersecting slice_z_m."""
    pts: list[tuple[float, float]] = []
    for b in boxes:
        if not (b.z_bot <= slice_z_m <= b.z_top):
            continue
        hx = 0.5 * b.sx
        hy = 0.5 * b.sy
        c = math.cos(b.yaw)
        s = math.sin(b.yaw)
        corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        for k in range(4):
            x0, y0 = corners[k]
            x1, y1 = corners[(k + 1) % 4]
            dist = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(math.ceil(dist / step_m)))
            for j in range(n):
                t = j / float(n)
                lx = x0 + t * (x1 - x0)
                ly = y0 + t * (y1 - y0)
                pts.append((b.cx + c * lx - s * ly, b.cy + s * lx + c * ly))
    if not pts:
        return np.zeros((0, 2), dtype=np.float64)
    return np.asarray(pts, dtype=np.float64)


def evaluate_lidar_slice_fidelity(
    xyz: np.ndarray,
    haf: np.ndarray,
    boxes: Sequence[ArchBox],
    *,
    lidar_height_m: float = 0.135,
    half_slab_m: float = 0.10,
    voxel_m: float = 0.03,
) -> dict[str, float | int]:
    """Compare Gazebo boxes at z=lidar_height_m against real PCD slice [lidar_h - half_slab, lidar_h + half_slab] HAF."""
    lo = max(0.030, lidar_height_m - half_slab_m)
    hi = lidar_height_m + half_slab_m
    pm = (haf >= lo) & (haf <= hi)
    raw_xy = xyz[pm, :2].astype(np.float64)
    if len(raw_xy) == 0:
        return {"ref_voxels": 0, "sim_pts": 0, "recall_10cm": 0.0, "recall_15cm": 0.0, "precision_10cm": 0.0, "precision_15cm": 0.0}

    # Voxel-downsample reference slice to remove scan-density bias while keeping exact geometry.
    qx = np.floor(raw_xy[:, 0] / voxel_m).astype(np.int64)
    qy = np.floor(raw_xy[:, 1] / voxel_m).astype(np.int64)
    # Require >= 2 points per 3 cm voxel on large clouds to suppress isolated transient floor/dust returns.
    keys = qx * np.int64(1000003) + qy
    uniq_keys, first_idx, counts = np.unique(keys, return_index=True, return_counts=True)
    min_vox = 2 if len(raw_xy) > 20000 else 1
    keep = counts >= min_vox
    ref_xy = raw_xy[first_idx[keep]]
    if len(ref_xy) == 0:
        ref_xy = raw_xy[first_idx]

    sim_xy = _sample_boxes_2d_perimeter(boxes, lidar_height_m, step_m=voxel_m)
    if len(sim_xy) == 0:
        return {"ref_voxels": int(len(ref_xy)), "sim_pts": 0, "recall_10cm": 0.0, "recall_15cm": 0.0, "precision_10cm": 0.0, "precision_15cm": 0.0}

    tree_sim = cKDTree(sim_xy)
    tree_ref = cKDTree(ref_xy)
    d_perim, _ = tree_sim.query(ref_xy, k=1)
    d_sim_to_ref, _ = tree_ref.query(sim_xy, k=1)

    # Exact solid-box Euclidean distance: 0.0 when a real PCD point lies inside a solid obstacle box.
    active_boxes = [b for b in boxes if b.z_bot <= lidar_height_m <= b.z_top]
    inside = np.zeros(len(ref_xy), dtype=bool)
    rx = ref_xy[:, 0]
    ry = ref_xy[:, 1]
    for b in active_boxes:
        rad = 0.5 * math.hypot(b.sx, b.sy) + 1e-4
        cand = (np.abs(rx - b.cx) <= rad) & (np.abs(ry - b.cy) <= rad)
        if not np.any(cand):
            continue
        dx = rx[cand] - b.cx
        dy = ry[cand] - b.cy
        c_b, s_b = math.cos(-b.yaw), math.sin(-b.yaw)
        lx = c_b * dx - s_b * dy
        ly = s_b * dx + c_b * dy
        in_b = (np.abs(lx) <= 0.5 * b.sx + 1e-6) & (np.abs(ly) <= 0.5 * b.sy + 1e-6)
        if np.any(in_b):
            idx_c = np.nonzero(cand)[0]
            inside[idx_c[in_b]] = True

    d_ref_to_sim = np.where(inside, 0.0, d_perim)

    return {
        "lidar_height_m": round(lidar_height_m, 4),
        "half_slab_m": round(half_slab_m, 4),
        "ref_voxels": int(len(ref_xy)),
        "sim_surface_pts": int(len(sim_xy)),
        "recall_10cm": round(float((d_ref_to_sim <= 0.10).mean()), 4),
        "recall_15cm": round(float((d_ref_to_sim <= 0.15).mean()), 4),
        "perim_recall_10cm": round(float((d_perim <= 0.10).mean()), 4),
        "precision_10cm": round(float((d_sim_to_ref <= 0.10).mean()), 4),
        "precision_15cm": round(float((d_sim_to_ref <= 0.15).mean()), 4),
        "median_ref_to_sim_m": round(float(np.median(d_ref_to_sim)), 4),
        "p90_ref_to_sim_m": round(float(np.percentile(d_ref_to_sim, 90)), 4),
        "median_sim_to_ref_m": round(float(np.median(d_sim_to_ref)), 4),
        "symmetric_chamfer_m": round(float(0.5 * (d_ref_to_sim.mean() + d_sim_to_ref.mean())), 4),
    }


def _point_to_oriented_box_dist_2d(px: float, py: float, b: ArchBox) -> float:
    dx = px - b.cx
    dy = py - b.cy
    c = math.cos(-b.yaw)
    s = math.sin(-b.yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    ex = max(0.0, abs(lx) - 0.5 * b.sx)
    ey = max(0.0, abs(ly) - 0.5 * b.sy)
    return math.hypot(ex, ey)


def _min_clearance_to_boxes(px: float, py: float, boxes: Sequence[ArchBox], max_z_m: float = 1.85) -> float:
    best = float("inf")
    for b in boxes:
        if b.z_bot >= max_z_m:
            continue
        d = _point_to_oriented_box_dist_2d(px, py, b)
        if d < best:
            best = d
    return best


def find_verified_free_space_spawns_and_lights(
    boxes: Sequence[ArchBox],
    grid_info: dict[str, object],
    floor_observed: np.ndarray,
    floor_meta: tuple[float, float, float, float, float],
    ceiling_blobs: Sequence[ExtractedMarker],
    *,
    min_clearance_m: float = 0.65,
    max_spawns: int = 5,
) -> tuple[list[SpawnPose], list[tuple[float, float]], list[tuple[float, float]], dict[str, object]]:
    """Verify corridor connectivity, pick collision-free spawn poses, and place ceiling lights/panels."""
    u0 = float(grid_info["u0"])
    v0 = float(grid_info["v0"])
    w_grid = int(grid_info["w_grid"])
    h_grid = int(grid_info["h_grid"])
    cell_m = float(grid_info["cell_m"])
    theta = float(grid_info["theta_align_rad"])
    m_blocked: np.ndarray = grid_info["m_robot_blocked"]  # type: ignore[assignment]
    m_full_upp: np.ndarray = grid_info["m_full_or_upp"]  # type: ignore[assignment]

    fxmin, fymin, fcell, fw_f, fh_f = floor_meta
    fw, fh = int(fw_f), int(fh_f)

    # Map every (iu, iv) cell center back to world (x, y) to query floor_observed.
    us = u0 + (np.arange(w_grid, dtype=np.float64) + 0.5) * cell_m
    vs = v0 + (np.arange(h_grid, dtype=np.float64) + 0.5) * cell_m
    uu, vv = np.meshgrid(us, vs)
    c, s = math.cos(theta), math.sin(theta)
    wx = c * uu + s * vv
    wy = -s * uu + c * vv

    fix = np.floor((wx - fxmin) / fcell).astype(np.int32)
    fiy = np.floor((wy - fymin) / fcell).astype(np.int32)
    in_f = (fix >= 0) & (fix < fw) & (fiy >= 0) & (fiy < fh)
    on_floor = np.zeros((h_grid, w_grid), dtype=bool)
    on_floor[in_f] = floor_observed[fiy[in_f], fix[in_f]]

    free = on_floor & (~m_blocked)
    dt_m = distance_transform_edt(free) * cell_m

    # Main drivable connected component for Smart-Cart (width 0.62 m -> radius 0.31 m + 0.14 m margin = 0.45 m).
    passable_r = 0.45
    passable = dt_m >= passable_r
    lbl, n_cc = label(passable)
    main_comp_area_m2 = 0.0
    main_mask = np.zeros_like(passable)
    if n_cc > 0:
        sizes = np.bincount(lbl.ravel())
        sizes[0] = 0
        best_cc = int(np.argmax(sizes))
        main_mask = lbl == best_cc
        main_comp_area_m2 = float(sizes[best_cc]) * cell_m * cell_m

    # Candidate spawn poses: prioritize near (0,0) if safe, then highest-clearance well-spaced spots in main_mask.
    blob_xy = np.array([[m.x, m.y] for m in ceiling_blobs if m.is_ceiling], dtype=np.float64) if ceiling_blobs else np.zeros((0, 2))
    spawns: list[SpawnPose] = []
    cand_mask = main_mask & (dt_m >= min_clearance_m)
    if not np.any(cand_mask):
        cand_mask = free & (dt_m >= 0.40)

    def _count_blobs_10m(px: float, py: float) -> int:
        if len(blob_xy) == 0:
            return 0
        return int((np.hypot(blob_xy[:, 0] - px, blob_xy[:, 1] - py) <= 10.0).sum())

    if np.any(cand_mask):
        ys, xs = np.nonzero(cand_mask)
        cxs = wx[ys, xs]
        cys = wy[ys, xs]
        cds = dt_m[ys, xs]

        # First spawn: closest safe cell to (0, 0) within 3.5 m with clearance >= min_clearance_m.
        d_origin = np.hypot(cxs, cys)
        near_o = np.nonzero(d_origin <= 3.5)[0]
        if len(near_o) > 0:
            # Prefer clearance >= 0.75 m near origin, else max clearance near origin.
            best_i = int(near_o[np.argmax(cds[near_o] - 0.15 * d_origin[near_o])])
            px, py = float(cxs[best_i]), float(cys[best_i])
            exact_clr = _min_clearance_to_boxes(px, py, boxes)
            if exact_clr >= 0.45:
                spawns.append(
                    SpawnPose(
                        name="origin_corridor_spawn",
                        x=round(px, 3),
                        y=round(py, 3),
                        z=0.02,
                        yaw=round(math.pi / 2.0 - theta, 4),
                        clearance_m=round(exact_clr, 3),
                        visible_ceiling_blobs_10m=_count_blobs_10m(px, py),
                    )
                )

        # Remaining spawns: greedy farthest-first / clearance-weighted across the map (>= 5.5 m apart).
        order = np.argsort(-(cds + 0.05 * np.minimum(10.0, np.array([_count_blobs_10m(float(x_), float(y_)) for x_, y_ in zip(cxs, cys)]))))
        for idx in order:
            if len(spawns) >= max_spawns:
                break
            px, py = float(cxs[idx]), float(cys[idx])
            if any(math.hypot(px - sp.x, py - sp.y) < 5.5 for sp in spawns):
                continue
            exact_clr = _min_clearance_to_boxes(px, py, boxes)
            if exact_clr < min_clearance_m:
                continue
            spawns.append(
                SpawnPose(
                    name=f"corridor_spawn_{len(spawns)}",
                    x=round(px, 3),
                    y=round(py, 3),
                    z=0.02,
                    yaw=round(-theta, 4),
                    clearance_m=round(exact_clr, 3),
                    visible_ceiling_blobs_10m=_count_blobs_10m(px, py),
                )
            )

    # Indoor point lights (<= 10) spaced ~7.5 m apart over clear floor.
    dt_ceil_clear = distance_transform_edt(on_floor & (~m_full_upp)) * cell_m
    lights_xy: list[tuple[float, float]] = []
    if np.any(dt_ceil_clear >= 0.60):
        lys, lxs = np.nonzero(dt_ceil_clear >= 0.60)
        l_order = np.argsort(-dt_ceil_clear[lys, lxs])
        for idx in l_order:
            if len(lights_xy) >= 10:
                break
            px, py = float(wx[lys[idx], lxs[idx]]), float(wy[lys[idx], lxs[idx]])
            if any(math.hypot(px - lx, py - ly) < 7.5 for lx, ly in lights_xy):
                continue
            lights_xy.append((round(px, 2), round(py, 2)))

    # Non-emissive matte recessed ceiling fixture panels spaced ~4.5 m apart, strictly clear of all ceiling blobs.
    panels_xy: list[tuple[float, float]] = []
    if np.any(dt_ceil_clear >= 0.70):
        pys, pxs = np.nonzero(dt_ceil_clear >= 0.70)
        # Regular grid in rotated frame for architectural symmetry.
        for r in range(0, h_grid, max(1, int(round(4.5 / cell_m)))):
            for col in range(0, w_grid, max(1, int(round(4.5 / cell_m)))):
                if dt_ceil_clear[r, col] < 0.70:
                    continue
                px, py = float(wx[r, col]), float(wy[r, col])
                if len(blob_xy) > 0 and float(np.hypot(blob_xy[:, 0] - px, blob_xy[:, 1] - py).min()) < 0.85:
                    continue
                panels_xy.append((round(px, 2), round(py, 2)))

    passability = {
        "passable_radius_m": passable_r,
        "main_drivable_area_m2": round(main_comp_area_m2, 2),
        "max_corridor_clearance_m": round(float(dt_m.max()) if dt_m.size else 0.0, 3),
        "drivable_bbox_xy": (
            [
                round(float(wx[main_mask].min()), 2),
                round(float(wx[main_mask].max()), 2),
                round(float(wy[main_mask].min()), 2),
                round(float(wy[main_mask].max()), 2),
            ]
            if np.any(main_mask)
            else []
        ),
    }
    return spawns, lights_xy, panels_xy, passability


def _render_tier_model_xml(
    model_name: str,
    boxes: Sequence[ArchBox],
    rgba: str,
    *,
    specular: str = "0.08 0.08 0.08 1",
    add_baseboard: bool = False,
) -> str:
    if not boxes:
        return ""
    parts: list[str] = []
    baseboard_rgba = "0.22 0.24 0.27 1"
    for b in boxes:
        parts.append(
            f'        <collision name="{b.name}_col">'
            f"<pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} 0 0 {b.yaw:.5f}</pose>"
            f"<geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>"
            f"</collision>"
        )
        parts.append(
            f'        <visual name="{b.name}_vis">'
            f"<pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} 0 0 {b.yaw:.5f}</pose>"
            f"<geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>"
            f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>{specular}</specular></material>"
            f"</visual>"
        )
        if add_baseboard and max(b.sx, b.sy) >= 0.80 and b.z_bot <= 0.05 and b.sz >= 1.50:
            bb_h = 0.10
            parts.append(
                f'        <visual name="{b.name}_baseboard">'
                f"<pose>{b.cx:.4f} {b.cy:.4f} {0.5 * bb_h:.4f} 0 0 {b.yaw:.5f}</pose>"
                f"<geometry><box><size>{b.sx + 0.008:.4f} {b.sy + 0.008:.4f} {bb_h:.4f}</size></box></geometry>"
                f"<material><ambient>{baseboard_rgba}</ambient><diffuse>{baseboard_rgba}</diffuse>"
                f"<specular>0.06 0.06 0.06 1</specular></material>"
                f"</visual>"
            )
    body = "\n".join(parts)
    return (
        f'    <model name="{model_name}">\n'
        f"      <static>true</static>\n"
        f'      <link name="link">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def _render_floor_tiles_xml(bounds_xy: tuple[float, float, float, float], tile_m: float = 6.0) -> str:
    """Visual-only tiled polished concrete floor finish (model name 'floor_markings' is ignored by map generator)."""
    x0, x1, y0, y1 = bounds_xy
    nx = max(1, int(math.ceil((x1 - x0) / tile_m)))
    ny = max(1, int(math.ceil((y1 - y0) / tile_m)))
    dx = (x1 - x0) / float(nx)
    dy = (y1 - y0) / float(ny)
    parts: list[str] = []
    idx = 0
    for ix in range(nx):
        tx = x0 + (ix + 0.5) * dx
        for iy in range(ny):
            ty = y0 + (iy + 0.5) * dy
            idx += 1
            parts.append(
                vis_box_xml(
                    f"floor_tile_{idx:03d}",
                    tx,
                    ty,
                    0.0005,
                    dx,
                    dy,
                    0.001,
                    "0.78 0.80 0.82 1",
                    tex="concrete_polished_floor.png",
                    roughness=0.58,
                    metalness=0.04,
                    spec="0.14 0.14 0.15 1",
                )
            )
    body = "\n".join(parts)
    return (
        f'    <model name="floor_markings">\n'
        f"      <static>true</static>\n"
        f'      <link name="tiles">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def _render_ceiling_fixtures_xml(
    panels_xy: Sequence[tuple[float, float]],
    ceiling_slab_z_m: float,
    yaw_rad: float,
) -> str:
    """Visual-only non-emissive recessed ceiling panel frames (strictly < 175/255 luma for camera_0 IR safety)."""
    if not panels_xy:
        return ""
    frame_rgba = "0.45 0.47 0.50 1"
    diffuser_rgba = "0.60 0.62 0.64 1"
    parts: list[str] = []
    cz_frame = ceiling_slab_z_m - 0.006
    cz_diff = ceiling_slab_z_m - 0.009
    for idx, (px, py) in enumerate(panels_xy, start=1):
        parts.append(
            vis_box_xml(
                f"panel_frame_{idx:03d}",
                px,
                py,
                cz_frame,
                0.62,
                1.22,
                0.012,
                frame_rgba,
                yaw=yaw_rad,
                spec="0.06 0.06 0.06 1",
            )
        )
        parts.append(
            vis_box_xml(
                f"panel_diffuser_{idx:03d}",
                px,
                py,
                cz_diff,
                0.56,
                1.16,
                0.006,
                diffuser_rgba,
                yaw=yaw_rad,
                spec="0.04 0.04 0.04 1",
            )
        )
    body = "\n".join(parts)
    return (
        f'    <model name="ceiling_fixtures">\n'
        f"      <static>true</static>\n"
        f'      <link name="fixtures">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def render_world_sdf(
    world_name: str,
    boxes: Sequence[ArchBox],
    markers: Sequence[ExtractedMarker],
    bounds_xy: tuple[float, float, float, float],
    *,
    ceiling_slab_z_m: float | None,
    lights_xy: Sequence[tuple[float, float]],
    panels_xy: Sequence[tuple[float, float]],
    building_yaw_rad: float,
    source_pcd_name: str,
    use_floor_texture: bool = True,
) -> str:
    """Assemble complete primitive-only Gazebo Jetty SDF 1.9 world XML."""
    x0, x1, y0, y1 = bounds_xy
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    ground_sx = max(40.0, (x1 - x0) + 16.0)
    ground_sy = max(40.0, (y1 - y0) + 16.0)

    gui_xml = render_gui_block_xml(
        camera_pose=f"{cx + 6.0:.2f} {cy - 18.0:.2f} 16.0 0 0.65 1.75",
        ambient_light="0.46 0.47 0.49",
        background_color="0.20 0.23 0.27",
    )

    light_z = (ceiling_slab_z_m - 0.16) if ceiling_slab_z_m is not None else 2.55
    point_lights = "\n".join(
        f"""    <light type="point" name="indoor_light_{idx:02d}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} {light_z:.2f} 0 0 0</pose>
      <diffuse>0.36 0.37 0.38 1</diffuse>
      <specular>0.06 0.06 0.06 1</specular>
      <attenuation><range>18</range><constant>0.55</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(lights_xy, start=1)
    )

    by_tier: dict[str, list[ArchBox]] = {}
    for b in boxes:
        by_tier.setdefault(b.tier, []).append(b)

    models_xml: list[str] = []
    if use_floor_texture:
        models_xml.append(_render_floor_tiles_xml((x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5)))

    tier_styles = [
        ("site_full_walls", "full_wall", "0.54 0.56 0.58 1", "0.06 0.06 0.06 1", True),
        ("site_floor_furniture", "floor_furniture", "0.50 0.42 0.34 1", "0.10 0.10 0.10 1", False),
        ("site_low_obstacles", "low_obstacle", "0.36 0.39 0.43 1", "0.12 0.12 0.12 1", False),
        ("site_low_elevated", "low_elevated", "0.42 0.45 0.49 1", "0.10 0.10 0.10 1", False),
        ("site_mid_overhangs", "mid_overhang", "0.56 0.49 0.40 1", "0.10 0.10 0.10 1", False),
        ("site_upper_wall_hang", "upper_wall_hang", "0.52 0.54 0.57 1", "0.06 0.06 0.06 1", False),
        ("site_upper_headers", "upper_header", "0.55 0.57 0.59 1", "0.04 0.04 0.04 1", False),
    ]
    for model_name, tier_key, rgba, spec, baseboard in tier_styles:
        blk = _render_tier_model_xml(
            model_name,
            by_tier.get(tier_key, ()),
            rgba,
            specular=spec,
            add_baseboard=baseboard,
        )
        if blk:
            models_xml.append(blk)

    if ceiling_slab_z_m is not None:
        models_xml.append(
            render_warehouse_ceiling_xml(
                x0 - 0.5,
                x1 + 0.5,
                y0 - 0.5,
                y1 + 0.5,
                ceiling_slab_z_m,
                ambient_rgba=REALISTIC_LIT_CEILING_AMBIENT,
                diffuse_rgba=REALISTIC_LIT_CEILING_DIFFUSE,
            )
        )
        fixtures_blk = _render_ceiling_fixtures_xml(panels_xy, ceiling_slab_z_m, building_yaw_rad)
        if fixtures_blk:
            models_xml.append(fixtures_blk)

    if markers:
        blob_tuples = [(m.x, m.y, m.z) for m in markers]
        models_xml.append(
            render_ceiling_blobs_xml(
                blob_tuples,
                diameter_m=DEFAULT_BLOB_DIAMETER_M,
            )
        )

    models_block = "\n\n".join(models_xml)
    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/pcd_to_gazebo_world_gen.py from {source_pcd_name} -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.46 0.47 0.49 1</ambient>
      <background>0.20 0.23 0.27 1</background>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>{cx:.2f} {cy:.2f} 14 0 0 0</pose>
      <diffuse>0.52 0.52 0.50 1</diffuse>
      <specular>0.08 0.08 0.08 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{point_lights}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{ground_sx:.1f} {ground_sy:.1f}</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>1.2</mu><mu2>1.2</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{ground_sx:.1f} {ground_sy:.1f}</size></plane></geometry>
          <material>
            <ambient>0.48 0.50 0.52 1</ambient>
            <diffuse>0.52 0.54 0.56 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

{models_block}
  </world>
</sdf>
"""


def build_world_from_pcd(
    pcd_path: Path,
    *,
    world_name: str,
    cell_m: float = 0.10,
    lidar_height_m: float = 0.135,
    half_slab_m: float = 0.10,
    blob_min_intensity: float = 160.0,
    blob_auto_intensity: bool = False,
    blob_intensity_pct: float = 99.5,
    blob_cluster_tol_m: float = 0.14,
    blob_min_points: int = 5,
    blob_max_points: int = 1000,
    blob_min_diameter_m: float = 0.02,
    blob_max_diameter_m: float = 0.50,
    blob_min_side_ratio: float = 0.60,
    ceiling_z_override_m: float | None = None,
    auto_align_manhattan: bool = True,
    min_points_low: int = 4,
    min_points_mid: int = 10,
    min_points_upper: int = 10,
    min_cc_low: int = 2,
    min_cc_mid_upper: int = 4,
    use_floor_texture: bool = True,
) -> tuple[str, dict[str, object], list[ArchBox], MarkerExtractionSummary]:
    """Full end-to-end 3D PCD -> Gazebo SDF reconstruction and quantitative evaluation."""
    xyz, intensity, intensity_field = load_pcd_xyzi(pcd_path)
    z_floor_grid, floor_obs, floor_meta, global_floor_z = estimate_local_floor_grid(xyz)
    fxmin, fymin, fcell, fw_f, fh_f = floor_meta
    fw, fh = int(fw_f), int(fh_f)
    pix_f = np.clip(((xyz[:, 0] - fxmin) / fcell).astype(np.int32), 0, fw - 1)
    piy_f = np.clip(((xyz[:, 1] - fymin) / fcell).astype(np.int32), 0, fh - 1)
    haf = xyz[:, 2] - z_floor_grid[piy_f, pix_f]

    det_ceil_raw, det_ceil_haf = estimate_ceiling_z(xyz, haf)
    nominal_ceiling_z = ceiling_z_override_m if ceiling_z_override_m is not None else det_ceil_raw
    ceil_thresh = (nominal_ceiling_z - 0.18) if nominal_ceiling_z is not None else 2.50

    marker_summary = extract_markers_exact(
        xyz,
        intensity,
        intensity_field=intensity_field,
        min_intensity=blob_min_intensity,
        auto_intensity=blob_auto_intensity,
        intensity_pct=blob_intensity_pct,
        cluster_tolerance_m=blob_cluster_tol_m,
        min_points=blob_min_points,
        max_points=blob_max_points,
        min_diameter_m=blob_min_diameter_m,
        max_diameter_m=blob_max_diameter_m,
        min_side_ratio=blob_min_side_ratio,
        ceiling_z_threshold_m=ceil_thresh,
    )

    ceiling_markers = [m for m in marker_summary.markers if m.is_ceiling]
    if nominal_ceiling_z is not None:
        max_cblob_z = max((m.z for m in ceiling_markers), default=nominal_ceiling_z)
        # Keep ceiling slab underside strictly above every ceiling marker so zero stickers are buried/occluded.
        ceiling_slab_z_m: float | None = round(max(nominal_ceiling_z, max_cblob_z + 0.004), 4)
        wall_top_z = ceiling_slab_z_m
    else:
        ceiling_slab_z_m = None
        wall_top_z = max(2.40, float(np.percentile(haf, 99)))

    theta_align = detect_manhattan_align_rad(xyz, haf) if auto_align_manhattan else 0.0

    boxes, grid_info = reconstruct_multiheight_boxes(
        xyz,
        haf,
        cell_m=cell_m,
        lidar_height_m=lidar_height_m,
        half_slab_m=half_slab_m,
        ceiling_slab_z_m=wall_top_z,
        theta_align_rad=theta_align,
        min_points_low=min_points_low,
        min_points_mid=min_points_mid,
        min_points_upper=min_points_upper,
        min_cc_low=min_cc_low,
        min_cc_mid_upper=min_cc_mid_upper,
        ceiling_blobs_xy=[(m.x, m.y) for m in ceiling_markers],
    )

    bounds_xy = (
        float(xyz[:, 0].min()),
        float(xyz[:, 0].max()),
        float(xyz[:, 1].min()),
        float(xyz[:, 1].max()),
    )

    fidelity_primary = evaluate_lidar_slice_fidelity(
        xyz, haf, boxes, lidar_height_m=lidar_height_m, half_slab_m=half_slab_m
    )
    fidelity_lifter = evaluate_lidar_slice_fidelity(
        xyz, haf, boxes, lidar_height_m=0.30, half_slab_m=0.10
    )

    spawns, lights_xy, panels_xy, passability = find_verified_free_space_spawns_and_lights(
        boxes,
        grid_info,
        floor_obs,
        floor_meta,
        marker_summary.markers,
    )

    sdf_text = render_world_sdf(
        world_name=world_name,
        boxes=boxes,
        markers=marker_summary.markers,
        bounds_xy=bounds_xy,
        ceiling_slab_z_m=ceiling_slab_z_m,
        lights_xy=lights_xy,
        panels_xy=panels_xy,
        building_yaw_rad=-theta_align,
        source_pcd_name=pcd_path.name,
        use_floor_texture=use_floor_texture,
    )

    # Verify zero ceiling blobs are occluded by ceiling slab or wall/upper boxes.
    occluded_ceiling_blobs = 0
    for m in ceiling_markers:
        if ceiling_slab_z_m is not None and m.z > ceiling_slab_z_m:
            occluded_ceiling_blobs += 1
            continue
        for b in boxes:
            if b.z_top >= m.z - 0.05 and b.z_bot <= m.z and _point_to_oriented_box_dist_2d(m.x, m.y, b) < 0.01:
                occluded_ceiling_blobs += 1
                break

    meta: dict[str, object] = {
        "world_name": world_name,
        "source_pcd": str(pcd_path.name),
        "source_points_finite": int(len(xyz)),
        "bounds_xy_m": [round(v, 4) for v in bounds_xy],
        "floor_global_z_m": round(global_floor_z, 4),
        "detected_ceiling_raw_z_m": round(det_ceil_raw, 4) if det_ceil_raw is not None else None,
        "detected_ceiling_haf_m": round(det_ceil_haf, 4) if det_ceil_haf is not None else None,
        "ceiling_slab_z_m": ceiling_slab_z_m,
        "manhattan_align_deg": round(math.degrees(theta_align), 3),
        "building_yaw_deg": round(-math.degrees(theta_align), 3),
        "grid_cell_m": cell_m,
        "lidar_slice_params": {"lidar_height_m": lidar_height_m, "half_slab_m": half_slab_m},
        "collision_box_count": len(boxes),
        "total_collision_count": len(boxes) + 1 + (1 if ceiling_slab_z_m is not None else 0),
        "tier_box_counts": grid_info["tier_counts"],
        "blob_cleared_upper_cells": grid_info["blob_cleared_cells"],
        "lidar_fidelity_primary": fidelity_primary,
        "lidar_fidelity_lifter_030m": fidelity_lifter,
        "corridor_passability": passability,
        "spawn_poses": [asdict(sp) for sp in spawns],
        "marker_extraction": {
            "algorithm": "marker_extract_intensity_euclidean_v1",
            "intensity_field": marker_summary.intensity_field,
            "intensity_used": marker_summary.intensity_used,
            "n_above_threshold": marker_summary.n_above_threshold,
            "n_clusters": marker_summary.n_clusters,
            "n_rejected_shape": marker_summary.n_rejected_shape,
            "total_markers": len(marker_summary.markers),
            "ceiling_markers": len(ceiling_markers),
            "non_ceiling_markers": len(marker_summary.markers) - len(ceiling_markers),
            "occluded_ceiling_blobs": occluded_ceiling_blobs,
            "markers": [asdict(m) for m in marker_summary.markers],
        },
    }
    return sdf_text, meta, boxes, marker_summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pcd", required=True, type=Path, help="Input 3D .pcd point cloud (read-only)")
    ap.add_argument("--out-sdf", required=True, type=Path, help="Output Gazebo Jetty .sdf world path")
    ap.add_argument("--out-meta", type=Path, default=None, help="Optional companion JSON metadata output path")
    ap.add_argument("--world-name", default="pcd_reconstructed_world", help="SDF <world name=...> identifier")
    ap.add_argument("--cell-m", type=float, default=0.10, help="Horizontal reconstruction grid resolution [m] (default: 0.10)")
    ap.add_argument("--lidar-height-m", type=float, default=0.135, help="Primary 2D LiDAR slice height above local floor [m]")
    ap.add_argument("--half-slab-m", type=float, default=0.10, help="Primary 2D LiDAR half-slab thickness [m]")
    ap.add_argument("--blob-min-intensity", type=float, default=160.0, help="MarkerExtract minimum intensity on 0..255 scale")
    ap.add_argument("--blob-auto-intensity", action="store_true", help="Use percentile intensity cut instead of absolute 0..255 gate")
    ap.add_argument("--blob-intensity-pct", type=float, default=99.5, help="Percentile cut when --blob-auto-intensity is set")
    ap.add_argument("--blob-cluster-tol-m", type=float, default=0.14, help="MarkerExtract Euclidean clustering tolerance [m]")
    ap.add_argument("--ceiling-z-m", type=float, default=None, help="Optional explicit ceiling underside height [m]")
    ap.add_argument("--no-manhattan-align", action="store_true", help="Disable automatic Manhattan orientation alignment")
    ap.add_argument("--min-points-low", type=int, default=4, help="Min points per 10cm cell for low/LiDAR tier")
    ap.add_argument("--min-points-mid", type=int, default=10, help="Min points per 10cm cell for mid furniture tier")
    ap.add_argument("--min-points-upper", type=int, default=10, help="Min points per 10cm cell for upper header tier")
    ap.add_argument("--min-cc-low", type=int, default=2, help="Min connected cells for low/wall denoising")
    ap.add_argument("--min-cc-mid-upper", type=int, default=4, help="Min connected cells for mid/upper denoising")
    ap.add_argument("--no-floor-texture", action="store_true", help="Omit visual tiled concrete floor finish")
    args = ap.parse_args(argv)

    sdf_text, meta, _, _ = build_world_from_pcd(
        args.pcd,
        world_name=args.world_name,
        cell_m=args.cell_m,
        lidar_height_m=args.lidar_height_m,
        half_slab_m=args.half_slab_m,
        blob_min_intensity=args.blob_min_intensity,
        blob_auto_intensity=args.blob_auto_intensity,
        blob_intensity_pct=args.blob_intensity_pct,
        blob_cluster_tol_m=args.blob_cluster_tol_m,
        ceiling_z_override_m=args.ceiling_z_m,
        auto_align_manhattan=not args.no_manhattan_align,
        min_points_low=args.min_points_low,
        min_points_mid=args.min_points_mid,
        min_points_upper=args.min_points_upper,
        min_cc_low=args.min_cc_low,
        min_cc_mid_upper=args.min_cc_mid_upper,
        use_floor_texture=not args.no_floor_texture,
    )

    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(sdf_text, encoding="utf-8")

    if args.out_meta is not None:
        args.out_meta.parent.mkdir(parents=True, exist_ok=True)
        args.out_meta.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    fid = meta["lidar_fidelity_primary"]
    mk = meta["marker_extraction"]
    print(
        f"[pcd_to_gazebo] wrote {args.out_sdf} "
        f"(boxes={meta['collision_box_count']} total_cols={meta['total_collision_count']} "
        f"yaw={meta['building_yaw_deg']}deg ceil_z={meta['ceiling_slab_z_m']} "
        f"blobs={mk['total_markers']} [ceil={mk['ceiling_markers']}, occl={mk['occluded_ceiling_blobs']}] "
        f"lidar_rec10={fid['recall_10cm']:.3f} prec10={fid['precision_10cm']:.3f} "
        f"chamfer={fid['symmetric_chamfer_m']*100:.2f}cm)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
