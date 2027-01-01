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
from scipy.ndimage import (
    binary_closing,
    binary_dilation,
    binary_erosion,
    binary_fill_holes,
    binary_opening,
    distance_transform_edt,
    label,
    median_filter,
)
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
    low_remission: bool = False
    median_intensity: float | None = None


@dataclass(frozen=True)
class GlassPane:
    """Visual-only translucent glass partition or glass door panel (ZERO collision)."""

    name: str
    kind: str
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
class CeilingGlarePanel:
    """Visual-only emissive overhead ceiling light fixture panel (ZERO collision)."""

    name: str
    kind: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    yaw: float
    mean_intensity: float
    min_blob_dist_m: float


@dataclass(frozen=True)
class FloorPlaneFit:
    """Fitted planar floor z(x, y) = a*x + b*y + c and exact SDFormat box roll/pitch."""

    a: float
    b: float
    c: float
    slope_deg: float
    roll_rad: float
    pitch_rad: float
    min_z_obs_m: float
    max_z_obs_m: float
    span_obs_m: float
    min_z_bounds_m: float
    max_z_bounds_m: float
    rms_resid_m: float
    inlier_fraction: float

    def z_at(self, x: float, y: float) -> float:
        return self.a * x + self.b * y + self.c

    def normal(self) -> tuple[float, float, float]:
        inv = 1.0 / math.sqrt(self.a * self.a + self.b * self.b + 1.0)
        return (-self.a * inv, -self.b * inv, inv)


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
    floor_z_m: float = 0.0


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


def fit_floor_plane(
    z_floor_grid: np.ndarray,
    floor_observed: np.ndarray,
    floor_meta: tuple[float, float, float, float, float],
    bounds_xy: tuple[float, float, float, float],
    *,
    xyz: np.ndarray | None = None,
    global_floor_z: float | None = None,
    band_half_m: float = 0.12,
) -> FloorPlaneFit:
    """Fit z(x, y) = a*x + b*y + c via IRLS trimmed least-squares on per-cell lower-quantile floor elevations."""
    fxmin, fymin, fcell, fw_f, fh_f = floor_meta
    fw, fh = int(fw_f), int(fh_f)

    cx = np.empty(0, dtype=np.float64)
    cy = np.empty(0, dtype=np.float64)
    cz_fit = np.empty(0, dtype=np.float64)
    cz_med = np.empty(0, dtype=np.float64)

    if xyz is not None and len(xyz) >= 10:
        gfz = float(global_floor_z) if global_floor_z is not None else float(np.median(z_floor_grid))
        fm = (xyz[:, 2] >= gfz - band_half_m) & (xyz[:, 2] <= gfz + band_half_m)
        if np.any(fm):
            fx, fy, fz = xyz[fm, 0], xyz[fm, 1], xyz[fm, 2]
            ix = np.clip(((fx - fxmin) / fcell).astype(np.int32), 0, fw - 1)
            iy = np.clip(((fy - fymin) / fcell).astype(np.int32), 0, fh - 1)
            cell_id = iy.astype(np.int64) * fw + ix.astype(np.int64)
            order = np.lexsort((fz, cell_id))
            cid_s = cell_id[order]
            fz_s = fz[order]
            uniq, start, counts = np.unique(cid_s, return_index=True, return_counts=True)
            min_pts = 10 if int((counts >= 10).sum()) >= 16 else 1
            keep = counts >= min_pts
            if int(keep.sum()) >= 3:
                u_k = uniq[keep]
                st_k = start[keep]
                ct_k = counts[keep]
                p20_idx = st_k + np.minimum(ct_k - 1, (0.20 * ct_k).astype(np.int64))
                p50_idx = st_k + np.minimum(ct_k - 1, (0.50 * ct_k).astype(np.int64))
                cz_fit = fz_s[p20_idx].astype(np.float64)
                cz_med = fz_s[p50_idx].astype(np.float64)
                cy = fymin + ((u_k // fw).astype(np.float64) + 0.5) * fcell
                cx = fxmin + ((u_k % fw).astype(np.float64) + 0.5) * fcell

    if len(cx) < 3:
        eroded = binary_erosion(floor_observed, structure=np.ones((3, 3), dtype=np.int8))
        fit_mask = eroded if int(eroded.sum()) >= 12 else floor_observed
        ys, xs = np.nonzero(fit_mask)
        if len(xs) < 3:
            z0 = float(np.median(z_floor_grid))
            return FloorPlaneFit(
                a=0.0,
                b=0.0,
                c=z0,
                slope_deg=0.0,
                roll_rad=0.0,
                pitch_rad=0.0,
                min_z_obs_m=z0,
                max_z_obs_m=z0,
                span_obs_m=0.0,
                min_z_bounds_m=z0,
                max_z_bounds_m=z0,
                rms_resid_m=0.0,
                inlier_fraction=1.0,
            )
        cx = fxmin + (xs.astype(np.float64) + 0.5) * fcell
        cy = fymin + (ys.astype(np.float64) + 0.5) * fcell
        cz_fit = z_floor_grid[ys, xs].astype(np.float64)
        cz_med = cz_fit

    a_mat = np.column_stack([cx, cy, np.ones_like(cx)])
    weights = np.ones_like(cz_fit)
    coef = np.array([0.0, 0.0, float(np.median(cz_fit))], dtype=np.float64)
    for _ in range(3):
        aw = a_mat * weights[:, None]
        coef, _, _, _ = np.linalg.lstsq(aw, cz_fit * weights, rcond=None)
        resid = cz_fit - (a_mat @ coef)
        inliers = np.abs(resid) <= 0.025
        if int(inliers.sum()) >= 10:
            weights = inliers.astype(np.float64)
        else:
            break

    a, b, c_raw = float(coef[0]), float(coef[1]), float(coef[2])
    # Re-center vertical offset c using median floor elevation of clean cells (removes lower-quantile noise bias).
    med_diff = cz_med - (a * cx + b * cy + c_raw)
    clean_c = np.abs(med_diff) <= 0.025
    c0 = float(np.median(cz_med[clean_c] - (a * cx[clean_c] + b * cy[clean_c]))) if np.any(clean_c) else c_raw

    resid = cz_fit - (a * cx + b * cy + c0)
    inlier_frac = float((np.abs(resid) <= 0.025).mean())
    rms_resid = float(np.sqrt(np.mean(resid * resid)))
    obs_ys, obs_xs = np.nonzero(floor_observed)
    obs_cx = fxmin + (obs_xs.astype(np.float64) + 0.5) * fcell
    obs_cy = fymin + (obs_ys.astype(np.float64) + 0.5) * fcell
    z_obs_pred = a * obs_cx + b * obs_cy + c0
    inv_n = 1.0 / math.sqrt(a * a + b * b + 1.0)
    nx, ny, nz = -a * inv_n, -b * inv_n, inv_n
    roll_rad = math.asin(max(-1.0, min(1.0, -ny)))
    pitch_rad = math.atan2(nx, nz)
    slope_deg = math.degrees(math.atan(math.hypot(a, b)))

    x0, x1, y0, y1 = bounds_xy
    corner_zs = [a * x + b * y + c0 for x in (x0, x1) for y in (y0, y1)]
    return FloorPlaneFit(
        a=a,
        b=b,
        c=c0,
        slope_deg=slope_deg,
        roll_rad=roll_rad,
        pitch_rad=pitch_rad,
        min_z_obs_m=float(z_obs_pred.min()),
        max_z_obs_m=float(z_obs_pred.max()),
        span_obs_m=float(z_obs_pred.max() - z_obs_pred.min()),
        min_z_bounds_m=float(min(corner_zs)),
        max_z_bounds_m=float(max(corner_zs)),
        rms_resid_m=rms_resid,
        inlier_fraction=inlier_frac,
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
    uv_bounds: tuple[float, float, float, float] | None = None,
) -> ArchBox:
    x0, x1, y0, y1 = rect
    if uv_bounds is not None:
        u_lo, u_hi, v_lo, v_hi = uv_bounds
    else:
        u_lo = u0 + x0 * cell_m
        u_hi = u0 + x1 * cell_m
        v_lo = v0 + y0 * cell_m
        v_hi = v0 + y1 * cell_m
    sx = max(0.02, u_hi - u_lo)
    sy = max(0.02, v_hi - v_lo)
    cu = 0.5 * (u_lo + u_hi)
    cv = 0.5 * (v_lo + v_hi)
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


def _build_cell_point_index(
    iu: np.ndarray,
    iv: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    pm: np.ndarray,
    w_grid: int,
    h_grid: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Index (u, v) points into flat cell CSR offsets for O(1) per-cell boundary-strip queries."""
    n_cells = h_grid * w_grid
    sel = np.nonzero(pm)[0]
    if len(sel) == 0:
        empty = np.zeros(0, dtype=np.float32)
        return np.zeros(n_cells + 1, dtype=np.int64), empty, empty
    keys = iv[sel].astype(np.int64) * w_grid + iu[sel].astype(np.int64)
    order = np.argsort(keys, kind="mergesort")
    sorted_keys = keys[order]
    sel_ord = sel[order]
    sorted_u = u[sel_ord].astype(np.float32, copy=False)
    sorted_v = v[sel_ord].astype(np.float32, copy=False)
    counts = np.bincount(sorted_keys, minlength=n_cells)
    offs = np.zeros(n_cells + 1, dtype=np.int64)
    np.cumsum(counts, out=offs[1:])
    return offs, sorted_u, sorted_v


def _gather_free_strip_coords(
    index: tuple[np.ndarray, np.ndarray, np.ndarray],
    w_grid: int,
    axis: int,
    x0: int,
    x1: int,
    y0: int,
    y1: int,
    keep_mask_1d: np.ndarray | None = None,
) -> np.ndarray:
    """Gather u (axis=0) or v (axis=1) point coords in [x0:x1, y0:y1], optionally filtered along the strip."""
    offs, su, sv = index
    coords = su if axis == 0 else sv
    parts: list[np.ndarray] = []
    if axis == 0:
        for idx_r, row in enumerate(range(y0, y1)):
            if keep_mask_1d is not None and not keep_mask_1d[idx_r]:
                continue
            base = row * w_grid
            a = int(offs[base + x0])
            b = int(offs[base + x1])
            if b > a:
                parts.append(coords[a:b])
    else:
        for row in range(y0, y1):
            base = row * w_grid
            if keep_mask_1d is None:
                a = int(offs[base + x0])
                b = int(offs[base + x1])
                if b > a:
                    parts.append(coords[a:b])
            else:
                for idx_c, col in enumerate(range(x0, x1)):
                    if not keep_mask_1d[idx_c]:
                        continue
                    a = int(offs[base + col])
                    b = int(offs[base + col + 1])
                    if b > a:
                        parts.append(coords[a:b])
    if not parts:
        return np.zeros(0, dtype=np.float32)
    return parts[0] if len(parts) == 1 else np.concatenate(parts)


def _trim_axis_subcell(
    c0: int,
    c1: int,
    o0: int,
    o1: int,
    origin_m: float,
    cell_m: float,
    axis: int,
    w_grid: int,
    limit_cells: int,
    m_neighbor: np.ndarray,
    on_floor: np.ndarray | None,
    primary_idx: tuple[np.ndarray, np.ndarray, np.ndarray],
    fallback_idx: tuple[np.ndarray, np.ndarray, np.ndarray],
    min_thick_m: float,
    max_adj_frac_free: float = 0.35,
) -> tuple[float, float, bool, bool]:
    """Fit free-space-facing box faces to real sub-cell point surfaces.

    Returns (lo, hi, is_butt_lo, is_butt_hi) where is_butt_* marks faces that stayed locked to
    an adjacent occupied neighbor (for Pass-2 T-junction sealing).
    """
    lo = origin_m + c0 * cell_m
    hi = origin_m + c1 * cell_m
    span_o = max(1, o1 - o0)
    if axis == 0:
        nb_lo = m_neighbor[o0:o1, c0 - 1] if c0 > 0 else np.zeros(span_o, dtype=bool)
        nb_hi = m_neighbor[o0:o1, c1] if c1 < limit_cells else np.zeros(span_o, dtype=bool)
        fl_lo = on_floor[o0:o1, c0 - 1] if (on_floor is not None and c0 > 0) else None
        fl_hi = on_floor[o0:o1, c1] if (on_floor is not None and c1 < limit_cells) else None
    else:
        nb_lo = m_neighbor[c0 - 1, o0:o1] if c0 > 0 else np.zeros(span_o, dtype=bool)
        nb_hi = m_neighbor[c1, o0:o1] if c1 < limit_cells else np.zeros(span_o, dtype=bool)
        fl_lo = on_floor[c0 - 1, o0:o1] if (on_floor is not None and c0 > 0) else None
        fl_hi = on_floor[c1, o0:o1] if (on_floor is not None and c1 < limit_cells) else None

    adj_lo = float(nb_lo.mean()) >= max_adj_frac_free
    adj_hi = float(nb_hi.mean()) >= max_adj_frac_free
    free_lo = ~nb_lo
    free_hi = ~nb_hi

    obs_lo = (fl_lo is not None) and bool(np.any(free_lo)) and (float(fl_lo[free_lo].mean()) >= 0.4)
    obs_hi = (fl_hi is not None) and bool(np.any(free_hi)) and (float(fl_hi[free_hi].mean()) >= 0.4)

    if adj_lo and adj_hi:
        return lo, hi, True, True

    def _strip(s0: int, s1: int, keep_1d: np.ndarray | None = None) -> np.ndarray:
        if axis == 0:
            pts = _gather_free_strip_coords(primary_idx, w_grid, 0, s0, s1, o0, o1, keep_1d)
            if len(pts) < 4:
                pts = _gather_free_strip_coords(fallback_idx, w_grid, 0, s0, s1, o0, o1, keep_1d)
            if len(pts) < 4 and keep_1d is not None:
                pts = _gather_free_strip_coords(primary_idx, w_grid, 0, s0, s1, o0, o1, None)
        else:
            pts = _gather_free_strip_coords(primary_idx, w_grid, 1, o0, o1, s0, s1, keep_1d)
            if len(pts) < 4:
                pts = _gather_free_strip_coords(fallback_idx, w_grid, 1, o0, o1, s0, s1, keep_1d)
            if len(pts) < 4 and keep_1d is not None:
                pts = _gather_free_strip_coords(primary_idx, w_grid, 1, o0, o1, s0, s1, None)
        return pts

    if c1 - c0 >= 2:
        if not adj_lo:
            pts_lo = _strip(c0, c0 + 1, free_lo if np.any(free_lo) else None)
            if len(pts_lo) >= 4:
                lo = float(np.clip(np.median(pts_lo), lo, lo + cell_m))
        if not adj_hi:
            pts_hi = _strip(c1 - 1, c1, free_hi if np.any(free_hi) else None)
            if len(pts_hi) >= 4:
                hi = float(np.clip(np.median(pts_hi), hi - cell_m, hi))
        if hi - lo < min_thick_m:
            mid = 0.5 * (lo + hi)
            lo = mid - 0.5 * min_thick_m
            hi = mid + 0.5 * min_thick_m
        return lo, hi, adj_lo, adj_hi

    # Single-cell strip (c1 - c0 == 1): place free corridor-facing face directly on p50 while
    # keeping solid thickness >= min_thick_m extending away from observed free space / into backed wall.
    if adj_lo and not adj_hi:
        pts = _strip(c0, c1, free_hi if np.any(free_hi) else None)
    elif adj_hi and not adj_lo:
        pts = _strip(c0, c1, free_lo if np.any(free_lo) else None)
    elif obs_hi and not obs_lo:
        pts = _strip(c0, c1, free_hi if np.any(free_hi) else None)
    elif obs_lo and not obs_hi:
        pts = _strip(c0, c1, free_lo if np.any(free_lo) else None)
    else:
        both_free = free_lo & free_hi
        pts = _strip(c0, c1, both_free if np.any(both_free) else None)

    if len(pts) < 4:
        return lo, hi, adj_lo, adj_hi
    p15, p50, p85 = (float(v) for v in np.percentile(pts, [15.0, 50.0, 85.0]))
    p15 = float(np.clip(p15, lo, hi))
    p50 = float(np.clip(p50, lo, hi))
    p85 = float(np.clip(p85, lo, hi))

    if adj_lo and not adj_hi:
        new_hi = p50
        new_lo = min(lo, new_hi - min_thick_m)
        return new_lo, new_hi, True, False
    if adj_hi and not adj_lo:
        new_lo = p50
        new_hi = max(hi, new_lo + min_thick_m)
        return new_lo, new_hi, False, True

    if obs_hi and not obs_lo:
        new_hi = p50
        new_lo = min(p15, new_hi - min_thick_m)
        return new_lo, new_hi, False, False
    if obs_lo and not obs_hi:
        new_lo = p50
        new_hi = max(p85, new_lo + min_thick_m)
        return new_lo, new_hi, False, False
    if p85 - p15 >= min_thick_m:
        return p15, p85, False, False
    return p50 - 0.5 * min_thick_m, p50 + 0.5 * min_thick_m, False, False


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
    floor_plane: FloorPlaneFit | None = None,
    subcell_trim: bool = True,
    min_box_thick_m: float = 0.030,
    floor_observed: np.ndarray | None = None,
    floor_meta: tuple[float, float, float, float, float] | None = None,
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
    wall_floor_anchor_z = (
        round(min(floor_plane.min_z_obs_m, floor_plane.min_z_bounds_m) - 0.05, 4)
        if floor_plane is not None
        else 0.0
    )

    def _rect_floor_z(rect: tuple[int, int, int, int]) -> float:
        if floor_plane is None:
            return 0.0
        x0, x1, y0, y1 = rect
        cu = u0 + 0.5 * (x0 + x1) * cell_m
        cv = v0 + 0.5 * (y0 + y1) * cell_m
        wx_r = c * cu + s * cv
        wy_r = -s * cu + c * cv
        return floor_plane.z_at(wx_r, wy_r)

    # Sub-cell surface-face indices so free-space-facing walls match the actual 3D point cloud
    # within ~1 cm instead of bulging inward to the 10 cm voxel cell boundary.
    on_floor_uv: np.ndarray | None = None
    if subcell_trim and floor_observed is not None and floor_meta is not None:
        on_floor_uv, _, _ = _grid_on_floor_mask(
            u0, v0, w_grid, h_grid, cell_m, theta_align_rad, floor_observed, floor_meta
        )
    idx_lidar = _build_cell_point_index(iu, iv, u, v, pm_lidar, w_grid, h_grid) if subcell_trim else None
    idx_low_all = _build_cell_point_index(iu, iv, u, v, pm_lidar | pm_low2, w_grid, h_grid) if subcell_trim else None
    idx_mid = _build_cell_point_index(iu, iv, u, v, pm_mid, w_grid, h_grid) if subcell_trim else None
    idx_upp = _build_cell_point_index(iu, iv, u, v, pm_upp, w_grid, h_grid) if subcell_trim else None
    idx_any = (
        _build_cell_point_index(iu, iv, u, v, pm_lidar | pm_low2 | pm_mid | pm_upp, w_grid, h_grid)
        if subcell_trim
        else None
    )

    m_nb_lidar = m_full | m_floor_furn | m_low_lidar
    m_nb_low_elev = m_full | m_floor_furn | m_low_elev
    m_nb_mid = m_full | m_floor_furn | m_mid_only | m_upp_mid
    m_nb_upp = m_full | m_upp_mid | m_upp_pure

    # Pass 1: collect rectangles across tiers & compute per-face sub-cell bounds + cell-face maps.
    # Pass 2: seal any internal butt-joint / T-junction face flush onto its trimmed neighbor wall.
    pending_boxes: list[tuple[str, str, tuple[int, int, int, int], float, float, str, float, float, float, float, bool, bool, bool, bool]] = []
    band_cell_faces: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}

    def _get_band_maps(band_key: str) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        maps = band_cell_faces.get(band_key)
        if maps is None:
            maps = (
                np.full((h_grid, w_grid), np.nan, dtype=np.float64),
                np.full((h_grid, w_grid), np.nan, dtype=np.float64),
                np.full((h_grid, w_grid), np.nan, dtype=np.float64),
                np.full((h_grid, w_grid), np.nan, dtype=np.float64),
            )
            band_cell_faces[band_key] = maps
        return maps

    def emit_tier(
        tier_name: str,
        mask: np.ndarray,
        z_bounds_fn,
        band_key: str,
        m_neighbor: np.ndarray,
        primary_idx: tuple[np.ndarray, np.ndarray, np.ndarray] | None,
        fallback_idx: tuple[np.ndarray, np.ndarray, np.ndarray] | None,
    ) -> None:
        rects = decompose_mask_largest_rects(mask)
        tier_counts[tier_name] = len(rects)
        c_ulo, c_uhi, c_vlo, c_vhi = _get_band_maps(band_key)
        for idx, rect in enumerate(rects, start=1):
            z_bot, z_top = z_bounds_fn(rect)
            x0, x1, y0, y1 = rect
            if subcell_trim and primary_idx is not None and fallback_idx is not None:
                u_lo, u_hi, bu_lo, bu_hi = _trim_axis_subcell(
                    x0, x1, y0, y1, u0, cell_m, 0, w_grid, w_grid,
                    m_neighbor, on_floor_uv, primary_idx, fallback_idx, min_box_thick_m,
                )
                v_lo, v_hi, bv_lo, bv_hi = _trim_axis_subcell(
                    y0, y1, x0, x1, v0, cell_m, 1, w_grid, h_grid,
                    m_neighbor, on_floor_uv, primary_idx, fallback_idx, min_box_thick_m,
                )
                c_ulo[y0:y1, x0:x1] = u_lo
                c_uhi[y0:y1, x0:x1] = u_hi
                c_vlo[y0:y1, x0:x1] = v_lo
                c_vhi[y0:y1, x0:x1] = v_hi
            else:
                u_lo = u0 + x0 * cell_m
                u_hi = u0 + x1 * cell_m
                v_lo = v0 + y0 * cell_m
                v_hi = v0 + y1 * cell_m
                bu_lo = bu_hi = bv_lo = bv_hi = False
            pending_boxes.append(
                (f"{tier_name}_{idx:04d}", tier_name, rect, z_bot, z_top, band_key, u_lo, u_hi, v_lo, v_hi, bu_lo, bu_hi, bv_lo, bv_hi)
            )

    emit_tier("full_wall", m_full, lambda _r: (wall_floor_anchor_z, ceiling_slab_z_m), "lidar", m_nb_lidar, idx_lidar, idx_any)

    def _ceil_4(val: float) -> float:
        return math.ceil(val * 10000.0) / 10000.0

    def _bounds_floor_furn(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        vals = zmax_mid[y0:y1, x0:x1]
        fin = vals[np.isfinite(vals)]
        top = float(np.percentile(fin, 85)) if len(fin) else 1.20
        top_q = _quantize_05(max(0.70, min(mid_hi, top)))
        fz = _rect_floor_z(r)
        return (wall_floor_anchor_z, _ceil_4(fz + top_q))

    emit_tier("floor_furniture", m_floor_furn, _bounds_floor_furn, "lidar", m_nb_lidar, idx_lidar, idx_low_all)

    def _bounds_low_lidar(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        vals = zmax_low[y0:y1, x0:x1]
        fin = vals[np.isfinite(vals)]
        top = float(np.percentile(fin, 85)) if len(fin) else low_hi
        top_q = _quantize_05(max(lidar_hi + 0.03, min(low_hi, top)))
        fz = _rect_floor_z(r)
        zb = wall_floor_anchor_z if floor_plane is not None else 0.02
        return (zb, _ceil_4(fz + top_q))

    emit_tier("low_obstacle", m_low_lidar, _bounds_low_lidar, "lidar", m_nb_lidar, idx_lidar, idx_low_all)

    def _bounds_low_elev(r: tuple[int, int, int, int]) -> tuple[float, float]:
        fz = _rect_floor_z(r)
        return (round(fz + lidar_hi + 0.005, 4), _ceil_4(fz + low_hi))

    emit_tier("low_elevated", m_low_elev, _bounds_low_elev, "low_elev", m_nb_low_elev, idx_low_all, idx_any)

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
        fz = _rect_floor_z(r)
        return (round(fz + zb, 4), round(fz + zt, 4))

    emit_tier("mid_overhang", m_mid_only, _bounds_mid_overhang, "mid", m_nb_mid, idx_mid, idx_any)

    def _bounds_upp_mid(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        lo_vals = zmin_mid[y0:y1, x0:x1]
        fin_lo = lo_vals[np.isfinite(lo_vals)]
        zb = float(np.percentile(fin_lo, 20)) if len(fin_lo) else 1.00
        zb = _quantize_05(max(0.75, min(mid_hi, zb)))
        fz = _rect_floor_z(r)
        return (min(ceiling_slab_z_m - 0.10, round(fz + zb, 4)), ceiling_slab_z_m)

    emit_tier("upper_wall_hang", m_upp_mid, _bounds_upp_mid, "upp", m_nb_upp, idx_upp, idx_any)

    def _bounds_upp_pure(r: tuple[int, int, int, int]) -> tuple[float, float]:
        x0, x1, y0, y1 = r
        lo_vals = zmin_upp[y0:y1, x0:x1]
        fin_lo = lo_vals[np.isfinite(lo_vals)]
        zb = float(np.percentile(fin_lo, 15)) if len(fin_lo) else 2.00
        zb = _quantize_05(max(mid_hi, min(ceiling_slab_z_m - 0.18, zb)))
        fz = _rect_floor_z(r)
        return (min(ceiling_slab_z_m - 0.12, round(fz + zb, 4)), ceiling_slab_z_m)

    emit_tier("upper_header", m_upp_pure, _bounds_upp_pure, "upp", m_nb_upp, idx_upp, idx_any)

    # Pass 2: seal internal butt-joints flush onto trimmed adjacent wall faces (zero T-junction gaps).
    for name, tier_name, rect, z_bot, z_top, band_key, u_lo, u_hi, v_lo, v_hi, bu_lo, bu_hi, bv_lo, bv_hi in pending_boxes:
        if subcell_trim:
            x0, x1, y0, y1 = rect
            c_ulo, c_uhi, c_vlo, c_vhi = band_cell_faces[band_key]
            if bu_lo and x0 > 0:
                nb = c_uhi[y0:y1, x0 - 1]
                fin = nb[np.isfinite(nb)]
                if len(fin) and float(fin.max()) < u_lo:
                    u_lo = max(u_lo - cell_m, float(fin.min()))
            if bu_hi and x1 < w_grid:
                nb = c_ulo[y0:y1, x1]
                fin = nb[np.isfinite(nb)]
                if len(fin) and float(fin.min()) > u_hi:
                    u_hi = min(u_hi + cell_m, float(fin.max()))
            if bv_lo and y0 > 0:
                nb = c_vhi[y0 - 1, x0:x1]
                fin = nb[np.isfinite(nb)]
                if len(fin) and float(fin.max()) < v_lo:
                    v_lo = max(v_lo - cell_m, float(fin.min()))
            if bv_hi and y1 < h_grid:
                nb = c_vlo[y1, x0:x1]
                fin = nb[np.isfinite(nb)]
                if len(fin) and float(fin.min()) > v_hi:
                    v_hi = min(v_hi + cell_m, float(fin.max()))
            uv_bounds: tuple[float, float, float, float] | None = (u_lo, u_hi, v_lo, v_hi)
        else:
            uv_bounds = None
        boxes.append(
            _rect_to_world_box(
                name=name,
                tier=tier_name,
                rect=rect,
                u0=u0,
                v0=v0,
                cell_m=cell_m,
                theta_align_rad=theta_align_rad,
                z_bot=z_bot,
                z_top=z_top,
                uv_bounds=uv_bounds,
            )
        )

    grid_info = {
        "u0": u0,
        "v0": v0,
        "w_grid": w_grid,
        "h_grid": h_grid,
        "cell_m": cell_m,
        "theta_align_rad": theta_align_rad,
        "tier_counts": tier_counts,
        "blob_cleared_cells": blob_cleared_cells,
        "wall_floor_anchor_z": wall_floor_anchor_z,
        "m_full": m_full,
        "m_floor_furn": m_floor_furn,
        "m_low_lidar": m_low_lidar,
        "m_low_elev": m_low_elev,
        "m_mid_only": m_mid_only,
        "m_upp_mid": m_upp_mid,
        "m_upp_pure": m_upp_pure,
        "m_robot_blocked": (m_full | m_floor_furn | m_low_lidar | m_low_elev | m_mid_only | m_upp_mid),
        "m_full_or_upp": (m_full | m_upp_mid | m_upp_pure),
    }
    return boxes, grid_info


def tag_low_remission_boxes(
    boxes: Sequence[ArchBox],
    xyz: np.ndarray,
    haf: np.ndarray,
    intensity: np.ndarray | None,
    grid_info: dict[str, object],
    *,
    low_remission_intensity_max: float = 5.0,
    min_points: int = 15,
) -> tuple[list[ArchBox], dict[str, object]]:
    """Tag solid boxes with low measured LiDAR reflectivity for SweptLidarRaycaster low-remission matching."""
    if intensity is None or len(xyz) == 0 or not boxes:
        return list(boxes), {"enabled": True, "tagged_boxes": 0, "threshold_used": None, "by_tier": {}}

    hi = float(intensity.max())
    if hi <= 0.0:
        return list(boxes), {"enabled": True, "tagged_boxes": 0, "threshold_used": None, "by_tier": {}}
    thr = (
        float(low_remission_intensity_max)
        if on_byte_intensity_scale(hi)
        else float(low_remission_intensity_max) / 255.0
    )

    u0 = float(grid_info["u0"])
    v0 = float(grid_info["v0"])
    w_grid = int(grid_info["w_grid"])
    h_grid = int(grid_info["h_grid"])
    cell_m = float(grid_info["cell_m"])
    theta = float(grid_info["theta_align_rad"])
    ct, st = math.cos(theta), math.sin(theta)

    wm = (haf >= 0.05) & (haf <= 2.30)
    wcnt = np.zeros((h_grid, w_grid), dtype=np.int32)
    wisum = np.zeros((h_grid, w_grid), dtype=np.float64)
    if np.any(wm):
        wu = ct * xyz[wm, 0] - st * xyz[wm, 1]
        wv = st * xyz[wm, 0] + ct * xyz[wm, 1]
        iu = np.clip(((wu - u0) / cell_m).astype(np.int32), 0, w_grid - 1)
        iv = np.clip(((wv - v0) / cell_m).astype(np.int32), 0, h_grid - 1)
        np.add.at(wcnt, (iv, iu), 1)
        np.add.at(wisum, (iv, iu), intensity[wm])
    wimean = np.where(wcnt >= 2, wisum / np.maximum(wcnt, 1), np.nan)

    out: list[ArchBox] = []
    by_tier: dict[str, int] = {}
    tagged_total = 0
    for b in boxes:
        bu_b = ct * b.cx - st * b.cy
        bv_b = st * b.cx + ct * b.cy
        x0 = max(0, int(math.floor((bu_b - 0.5 * b.sx - u0) / cell_m)))
        x1 = min(w_grid, int(math.ceil((bu_b + 0.5 * b.sx - u0) / cell_m)))
        y0 = max(0, int(math.floor((bv_b - 0.5 * b.sy - v0) / cell_m)))
        y1 = min(h_grid, int(math.ceil((bv_b + 0.5 * b.sy - v0) / cell_m)))
        n_pts = int(wcnt[y0:y1, x0:x1].sum())
        sub = wimean[y0:y1, x0:x1]
        fin = sub[np.isfinite(sub)]
        med_i = float(np.median(fin)) if len(fin) else None
        is_low = (med_i is not None) and (n_pts >= min_points) and (med_i <= thr)
        if is_low:
            tagged_total += 1
            by_tier[b.tier] = by_tier.get(b.tier, 0) + 1
        out.append(
            ArchBox(
                name=b.name,
                tier=b.tier,
                cx=b.cx,
                cy=b.cy,
                cz=b.cz,
                sx=b.sx,
                sy=b.sy,
                sz=b.sz,
                yaw=b.yaw,
                z_bot=b.z_bot,
                z_top=b.z_top,
                low_remission=is_low,
                median_intensity=round(med_i, 2) if med_i is not None else None,
            )
        )
    return out, {
        "enabled": True,
        "swept_lidar_token": "dark",
        "threshold_used": round(thr, 4),
        "min_points": int(min_points),
        "tagged_boxes": tagged_total,
        "by_tier": by_tier,
    }


def _grid_on_floor_mask(
    u0: float,
    v0: float,
    w_grid: int,
    h_grid: int,
    cell_m: float,
    theta_align_rad: float,
    floor_observed: np.ndarray,
    floor_meta: tuple[float, float, float, float, float],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (on_floor[H, W], wx[H, W], wy[H, W]) in world coordinates for a Manhattan (u, v) grid."""
    fxmin, fymin, fcell, fw_f, fh_f = floor_meta
    fw, fh = int(fw_f), int(fh_f)
    us = u0 + (np.arange(w_grid, dtype=np.float64) + 0.5) * cell_m
    vs = v0 + (np.arange(h_grid, dtype=np.float64) + 0.5) * cell_m
    uu, vv = np.meshgrid(us, vs)
    ct, st = math.cos(theta_align_rad), math.sin(theta_align_rad)
    wx = ct * uu + st * vv
    wy = -st * uu + ct * vv
    fix = np.floor((wx - fxmin) / fcell).astype(np.int32)
    fiy = np.floor((wy - fymin) / fcell).astype(np.int32)
    in_f = (fix >= 0) & (fix < fw) & (fiy >= 0) & (fiy < fh)
    on_floor = np.zeros((h_grid, w_grid), dtype=bool)
    on_floor[in_f] = floor_observed[fiy[in_f], fix[in_f]]
    return on_floor, wx, wy


def detect_glass_panes(
    boxes: Sequence[ArchBox],
    xyz: np.ndarray,
    haf: np.ndarray,
    intensity: np.ndarray | None,
    grid_info: dict[str, object],
    floor_observed: np.ndarray,
    floor_meta: tuple[float, float, float, float, float],
    ceiling_slab_z_m: float,
    *,
    floor_plane: FloorPlaneFit | None = None,
    pane_thickness_m: float = 0.014,
) -> list[GlassPane]:
    """Detect visual-only translucent glass doors and floor-to-ceiling glass partitions.

    Pass 1 (header/lintel openings): thin upper_header spans flanked on both ends by solid framing
      and open at mid-height (not backed immediately by a solid wall/elevator shaft).
    Pass 2 (full-height glass partitions): straight wall-aligned frontiers where robot-traversed
      corridors directly meet attenuated low-intensity ceiling returns transmitted through glass.
    """
    u0 = float(grid_info["u0"])
    v0 = float(grid_info["v0"])
    w_grid = int(grid_info["w_grid"])
    h_grid = int(grid_info["h_grid"])
    cell_m = float(grid_info["cell_m"])
    theta = float(grid_info["theta_align_rad"])
    ct, st = math.cos(theta), math.sin(theta)
    m_full: np.ndarray = grid_info["m_full"]  # type: ignore[assignment]
    m_furn: np.ndarray = grid_info["m_floor_furn"]  # type: ignore[assignment]
    m_uwh: np.ndarray = grid_info["m_upp_mid"]  # type: ignore[assignment]
    m_blocked: np.ndarray = grid_info["m_robot_blocked"]  # type: ignore[assignment]

    on_floor, _, _ = _grid_on_floor_mask(
        u0, v0, w_grid, h_grid, cell_m, theta, floor_observed, floor_meta
    )
    free = on_floor & (~m_blocked)
    dt_free = distance_transform_edt(free) * cell_m
    lbl_d, n_d = label(dt_free >= 0.45)
    main_drivable = np.zeros_like(free)
    if n_d > 0:
        sz_d = np.bincount(lbl_d.ravel())
        sz_d[0] = 0
        main_drivable = lbl_d == int(np.argmax(sz_d))
    else:
        main_drivable = free
    corridor_near = binary_dilation(main_drivable, iterations=max(2, int(round(0.65 / cell_m))))

    panes: list[GlassPane] = []
    pane_occupancy = np.zeros((h_grid, w_grid), dtype=bool)
    solid_frame = m_full | m_furn | m_uwh

    def _emit_pane(
        kind: str,
        cu: float,
        cv: float,
        su: float,
        sv: float,
        z_bot: float,
        z_top: float,
    ) -> None:
        if z_top - z_bot < 0.80:
            return
        wx_p = ct * cu + st * cv
        wy_p = -st * cu + ct * cv
        idx = len(panes) + 1
        panes.append(
            GlassPane(
                name=f"glass_{kind}_{idx:03d}",
                kind=kind,
                cx=round(wx_p, 4),
                cy=round(wy_p, 4),
                cz=round(0.5 * (z_bot + z_top), 4),
                sx=round(su, 4),
                sy=round(sv, 4),
                sz=round(z_top - z_bot, 4),
                yaw=round(-theta, 5),
                z_bot=round(z_bot, 4),
                z_top=round(z_top, 4),
            )
        )

    # Pass 1: Framed doorway/window openings beneath thin upper_header lintels.
    back_cells = max(2, int(round(0.30 / cell_m)))
    for b in boxes:
        if b.tier != "upper_header":
            continue
        length = max(b.sx, b.sy)
        thick = min(b.sx, b.sy)
        if length < 0.45 or thick > 0.35:
            continue
        fz_b = floor_plane.z_at(b.cx, b.cy) if floor_plane is not None else 0.0
        if (b.z_bot - fz_b) < 1.50:
            continue
        bu_b = ct * b.cx - st * b.cy
        bv_b = st * b.cx + ct * b.cy
        x0 = max(0, int(math.floor((bu_b - 0.5 * b.sx - u0) / cell_m)))
        x1 = min(w_grid, max(x0 + 1, int(math.ceil((bu_b + 0.5 * b.sx - u0) / cell_m))))
        y0 = max(0, int(math.floor((bv_b - 0.5 * b.sy - v0) / cell_m)))
        y1 = min(h_grid, max(y0 + 1, int(math.ceil((bv_b + 0.5 * b.sy - v0) / cell_m))))
        if x1 <= x0 or y1 <= y0:
            continue
        if not np.any(corridor_near[max(0, y0 - 2) : min(h_grid, y1 + 2), max(0, x0 - 2) : min(w_grid, x1 + 2)]):
            continue
        if b.sx >= b.sy:
            end_l = np.any(solid_frame[max(0, y0 - 1) : min(h_grid, y1 + 1), max(0, x0 - 2) : x0])
            end_r = np.any(solid_frame[max(0, y0 - 1) : min(h_grid, y1 + 1), x1 : min(w_grid, x1 + 2)])
            back_lo = float(m_full[max(0, y0 - back_cells) : y0, x0:x1].mean()) if y0 > 0 else 0.0
            back_hi = float(m_full[y1 : min(h_grid, y1 + back_cells), x0:x1].mean()) if y1 < h_grid else 0.0
            su, sv = b.sx, pane_thickness_m
        else:
            end_l = np.any(solid_frame[max(0, y0 - 2) : y0, max(0, x0 - 1) : min(w_grid, x1 + 1)])
            end_r = np.any(solid_frame[y1 : min(h_grid, y1 + 2), max(0, x0 - 1) : min(w_grid, x1 + 1)])
            back_lo = float(m_full[y0:y1, max(0, x0 - back_cells) : x0].mean()) if x0 > 0 else 0.0
            back_hi = float(m_full[y0:y1, x1 : min(w_grid, x1 + back_cells)].mean()) if x1 < w_grid else 0.0
            su, sv = pane_thickness_m, b.sy

        if not (end_l and end_r):
            continue
        # Exclude closed recessed wall alcoves (e.g., solid metal elevator shafts right behind a lintel).
        if max(back_lo, back_hi) >= 0.48:
            continue
        if b.low_remission and max(back_lo, back_hi) >= 0.30:
            continue
        # Skip open pass-through corridor archways whose footprint crosses main_drivable.
        if float(main_drivable[y0:y1, x0:x1].mean()) >= 0.15:
            continue
        if b.sx >= b.sy:
            in_lo = float(main_drivable[max(0, y0 - 3) : y0, x0:x1].mean()) if y0 > 0 else 0.0
            in_hi = float(main_drivable[y1 : min(h_grid, y1 + 3), x0:x1].mean()) if y1 < h_grid else 0.0
            if in_lo >= 0.25 and in_hi >= 0.25:
                continue
        else:
            in_lo = float(main_drivable[y0:y1, max(0, x0 - 3) : x0].mean()) if x0 > 0 else 0.0
            in_hi = float(main_drivable[y0:y1, x1 : min(w_grid, x1 + 3)].mean()) if x1 < w_grid else 0.0
            if in_lo >= 0.25 and in_hi >= 0.25:
                continue
        _emit_pane("doorway", bu_b, bv_b, su, sv, fz_b + 0.02, b.z_bot)
        pane_occupancy[y0:y1, x0:x1] = True

    # Pass 2: Full-height glass partition walls from ceiling-intensity attenuation frontier.
    # Direct-view interior ceiling has high LiDAR intensity; ceiling points seen through clear glass
    # are strongly attenuated (<= att_thr). Even when MID360 sees floor points through glass, the
    # ceiling intensity discontinuity traces the exact continuous glass-wall boundary cleanly.
    if intensity is not None and len(xyz) > 0 and on_byte_intensity_scale(float(intensity.max())):
        cm = (haf >= 2.45) & (haf <= 2.95)
        if int(cm.sum()) >= 500:
            cu_c = ct * xyz[cm, 0] - st * xyz[cm, 1]
            cv_c = st * xyz[cm, 0] + ct * xyz[cm, 1]
            iuc = np.clip(((cu_c - u0) / cell_m).astype(np.int32), 0, w_grid - 1)
            ivc = np.clip(((cv_c - v0) / cell_m).astype(np.int32), 0, h_grid - 1)
            ccnt = np.zeros((h_grid, w_grid), dtype=np.int32)
            cisum = np.zeros((h_grid, w_grid), dtype=np.float64)
            np.add.at(ccnt, (ivc, iuc), 1)
            np.add.at(cisum, (ivc, iuc), intensity[cm])
            cmean = np.where(ccnt >= 3, cisum / np.maximum(ccnt, 1), np.nan)

            int_vals = cmean[(ccnt >= 4) & main_drivable]
            if len(int_vals) > 0:
                att_thr = min(13.5, max(8.5, 0.52 * float(np.median(int_vals))))
                has_ceil = (ccnt >= 3) & np.isfinite(cmean)
                # Interior direct-view ceiling: bright cells connected to the corridor interior.
                raw_bright = has_ceil & (cmean > att_thr)
                bright_closed = binary_closing(raw_bright, structure=np.ones((5, 5), dtype=np.int8))
                lbl_br, n_br = label(bright_closed, structure=np.ones((3, 3), dtype=np.int8))
                bright_clean = np.zeros_like(raw_bright)
                if n_br > 0:
                    sz_br = np.bincount(lbl_br.ravel())
                    sz_br[0] = 0
                    min_br = max(30, int(round(0.60 / (cell_m * cell_m))))
                    for cid in range(1, n_br + 1):
                        if sz_br[cid] >= min_br and np.any((lbl_br == cid) & main_drivable):
                            bright_clean |= lbl_br == cid
                bright_clean = binary_closing(bright_clean, structure=np.ones((5, 5), dtype=np.int8))

                # Beyond-glass attenuated ceiling: large connected dim regions outside bright_clean.
                # Require area >= 1.2 m^2 so small indoor dark ceiling patches are never mistaken for rooms.
                raw_bg = has_ceil & (cmean <= att_thr) & (~bright_clean)
                raw_bg_closed = binary_closing(raw_bg, structure=np.ones((5, 5), dtype=np.int8)) & (~bright_clean)
                lbl_bg, n_bg = label(raw_bg_closed, structure=np.ones((3, 3), dtype=np.int8))
                bg_clean = np.zeros_like(raw_bg)
                if n_bg > 0:
                    sz_bg = np.bincount(lbl_bg.ravel())
                    sz_bg[0] = 0
                    min_bg_cells = max(120, int(round(1.20 / (cell_m * cell_m))))
                    keep_bg = sz_bg >= min_bg_cells
                    keep_bg[0] = False
                    bg_clean = keep_bg[lbl_bg]

                if np.any(bright_clean) and np.any(bg_clean):
                    # Ensure bright_clean and bg_clean are strictly disjoint and closed cleanly.
                    bg_clean = binary_closing(bg_clean, structure=np.ones((5, 5), dtype=np.int8)) & (~bright_clean)
                    # Do not let a glass partition cut through a verified open corridor interior
                    # where bright direct-view ceiling exists on BOTH sides.
                    wall_or_pane = m_full | binary_dilation(pane_occupancy, iterations=2)
                    dedup_band = max(4, int(round(0.60 / cell_m)))

                    def _extract_runs_along_v(frontier_mask: np.ndarray, u_shift_cells: float, bg_dir: int) -> None:
                        min_run = max(7, int(round(0.80 / cell_m)))
                        max_bay = max(min_run, int(round(2.40 / cell_m)))
                        max_bridge = max(6, int(round(2.50 / cell_m)))
                        probe = max(4, int(round(0.80 / cell_m)))
                        col_counts = frontier_mask.sum(axis=0)
                        used_cols = np.zeros(w_grid, dtype=bool)
                        for col in np.argsort(-col_counts):
                            col = int(col)
                            if col_counts[col] < 4 or used_cols[col]:
                                continue
                            c_lo = max(0, col - 2)
                            c_hi = min(w_grid, col + 3)
                            band = frontier_mask[:, c_lo:c_hi].any(axis=1)
                            rows = np.nonzero(band)[0]
                            if len(rows) < min_run:
                                continue
                            # Dedup nearby parallel wall lines within +-0.60 m so a glass wall is never doubled.
                            used_cols[max(0, col - dedup_band) : min(w_grid, col + dedup_band + 1)] = True
                            start = int(rows[0])
                            prev = start
                            groups: list[tuple[int, int]] = []
                            for r in rows[1:]:
                                ri = int(r)
                                gap = ri - prev
                                can_bridge = gap <= 3
                                if not can_bridge and gap <= max_bridge:
                                    b0 = max(0, min(w_grid, col + (1 if bg_dir > 0 else -probe)))
                                    b1 = max(0, min(w_grid, col + (probe + 1 if bg_dir > 0 else 0)))
                                    i0 = max(0, min(w_grid, col + (-probe if bg_dir > 0 else 1)))
                                    i1 = max(0, min(w_grid, col + (0 if bg_dir > 0 else probe + 1)))
                                    has_bg = (b1 > b0) and float(bg_clean[prev + 1 : ri, b0:b1].any(axis=1).mean()) >= 0.45
                                    has_in = (i1 > i0) and float(bright_clean[prev + 1 : ri, i0:i1].any(axis=1).mean()) >= 0.45
                                    can_bridge = has_bg and has_in
                                if can_bridge:
                                    prev = ri
                                else:
                                    groups.append((start, prev + 1))
                                    start = ri
                                    prev = ri
                            groups.append((start, prev + 1))
                            for r0, r1 in groups:
                                span_cells = r1 - r0
                                if span_cells < min_run:
                                    continue
                                n_bays = max(1, int(math.ceil(span_cells / float(max_bay))))
                                for k in range(n_bays):
                                    br0 = r0 + int(round(k * span_cells / float(n_bays)))
                                    br1 = r0 + int(round((k + 1) * span_cells / float(n_bays)))
                                    if br1 - br0 < 4:
                                        continue
                                    if float(wall_or_pane[br0:br1, max(0, col - 1) : min(w_grid, col + 2)].any(axis=1).mean()) >= 0.55:
                                        continue
                                    # Verify beyond-glass side is genuinely dim and interior side is genuinely bright.
                                    b0 = max(0, min(w_grid, col + (1 if bg_dir > 0 else -probe)))
                                    b1 = max(0, min(w_grid, col + (probe + 1 if bg_dir > 0 else 0)))
                                    i0 = max(0, min(w_grid, col + (-probe if bg_dir > 0 else 1)))
                                    i1 = max(0, min(w_grid, col + (0 if bg_dir > 0 else probe + 1)))
                                    if (b1 <= b0) or (i1 <= i0):
                                        continue
                                    if float(bg_clean[br0:br1, b0:b1].any(axis=1).mean()) < 0.45:
                                        continue
                                    if float(bright_clean[br0:br1, i0:i1].any(axis=1).mean()) < 0.45:
                                        continue
                                    cu_g = u0 + (col + u_shift_cells) * cell_m
                                    cv_g = v0 + 0.5 * (br0 + br1) * cell_m
                                    wx_g = ct * cu_g + st * cv_g
                                    wy_g = -st * cu_g + ct * cv_g
                                    fz_g = floor_plane.z_at(wx_g, wy_g) if floor_plane is not None else 0.0
                                    _emit_pane(
                                        "partition",
                                        cu_g,
                                        cv_g,
                                        pane_thickness_m,
                                        (br1 - br0) * cell_m,
                                        fz_g + 0.02,
                                        ceiling_slab_z_m - 0.02,
                                    )
                                    pane_occupancy[br0:br1, col] = True
                                    wall_or_pane[br0:br1, col] = True

                    def _extract_runs_along_u(frontier_mask: np.ndarray, v_shift_cells: float, bg_dir: int) -> None:
                        min_run = max(7, int(round(0.80 / cell_m)))
                        max_bay = max(min_run, int(round(2.40 / cell_m)))
                        max_bridge = max(6, int(round(2.50 / cell_m)))
                        probe = max(4, int(round(0.80 / cell_m)))
                        row_counts = frontier_mask.sum(axis=1)
                        used_rows = np.zeros(h_grid, dtype=bool)
                        for row in np.argsort(-row_counts):
                            row = int(row)
                            if row_counts[row] < 4 or used_rows[row]:
                                continue
                            r_lo = max(0, row - 2)
                            r_hi = min(h_grid, row + 3)
                            band = frontier_mask[r_lo:r_hi, :].any(axis=0)
                            cols = np.nonzero(band)[0]
                            if len(cols) < min_run:
                                continue
                            used_rows[max(0, row - dedup_band) : min(h_grid, row + dedup_band + 1)] = True
                            start = int(cols[0])
                            prev = start
                            groups: list[tuple[int, int]] = []
                            for col_v in cols[1:]:
                                ci_v = int(col_v)
                                gap = ci_v - prev
                                can_bridge = gap <= 3
                                if not can_bridge and gap <= max_bridge:
                                    b0 = max(0, min(h_grid, row + (1 if bg_dir > 0 else -probe)))
                                    b1 = max(0, min(h_grid, row + (probe + 1 if bg_dir > 0 else 0)))
                                    i0 = max(0, min(h_grid, row + (-probe if bg_dir > 0 else 1)))
                                    i1 = max(0, min(h_grid, row + (0 if bg_dir > 0 else probe + 1)))
                                    has_bg = (b1 > b0) and float(bg_clean[b0:b1, prev + 1 : ci_v].any(axis=0).mean()) >= 0.45
                                    has_in = (i1 > i0) and float(bright_clean[i0:i1, prev + 1 : ci_v].any(axis=0).mean()) >= 0.45
                                    can_bridge = has_bg and has_in
                                if can_bridge:
                                    prev = ci_v
                                else:
                                    groups.append((start, prev + 1))
                                    start = ci_v
                                    prev = ci_v
                            groups.append((start, prev + 1))
                            for c0, c1 in groups:
                                span_cells = c1 - c0
                                if span_cells < min_run:
                                    continue
                                n_bays = max(1, int(math.ceil(span_cells / float(max_bay))))
                                for k in range(n_bays):
                                    bc0 = c0 + int(round(k * span_cells / float(n_bays)))
                                    bc1 = c0 + int(round((k + 1) * span_cells / float(n_bays)))
                                    if bc1 - bc0 < 4:
                                        continue
                                    if float(wall_or_pane[max(0, row - 1) : min(h_grid, row + 2), bc0:bc1].any(axis=0).mean()) >= 0.55:
                                        continue
                                    b0 = max(0, min(h_grid, row + (1 if bg_dir > 0 else -probe)))
                                    b1 = max(0, min(h_grid, row + (probe + 1 if bg_dir > 0 else 0)))
                                    i0 = max(0, min(h_grid, row + (-probe if bg_dir > 0 else 1)))
                                    i1 = max(0, min(h_grid, row + (0 if bg_dir > 0 else probe + 1)))
                                    if (b1 <= b0) or (i1 <= i0):
                                        continue
                                    if float(bg_clean[b0:b1, bc0:bc1].any(axis=0).mean()) < 0.45:
                                        continue
                                    if float(bright_clean[i0:i1, bc0:bc1].any(axis=0).mean()) < 0.45:
                                        continue
                                    cu_g = u0 + 0.5 * (bc0 + bc1) * cell_m
                                    cv_g = v0 + (row + v_shift_cells) * cell_m
                                    wx_g = ct * cu_g + st * cv_g
                                    wy_g = -st * cu_g + ct * cv_g
                                    fz_g = floor_plane.z_at(wx_g, wy_g) if floor_plane is not None else 0.0
                                    _emit_pane(
                                        "partition",
                                        cu_g,
                                        cv_g,
                                        (bc1 - bc0) * cell_m,
                                        pane_thickness_m,
                                        fz_g + 0.02,
                                        ceiling_slab_z_m - 0.02,
                                    )
                                    pane_occupancy[row, bc0:bc1] = True
                                    wall_or_pane[row, bc0:bc1] = True

                    # Frontier where bg_clean directly borders bright_clean along +U / -U / +V / -V
                    # (ignoring solid walls).
                    f_up = np.zeros((h_grid, w_grid), dtype=bool)
                    f_up[:, 1:] = bg_clean[:, 1:] & bright_clean[:, :-1] & (~m_full[:, 1:]) & (~m_full[:, :-1])
                    f_un = np.zeros((h_grid, w_grid), dtype=bool)
                    f_un[:, :-1] = bg_clean[:, :-1] & bright_clean[:, 1:] & (~m_full[:, :-1]) & (~m_full[:, 1:])
                    f_vp = np.zeros((h_grid, w_grid), dtype=bool)
                    f_vp[1:, :] = bg_clean[1:, :] & bright_clean[:-1, :] & (~m_full[1:, :]) & (~m_full[:-1, :])
                    f_vn = np.zeros((h_grid, w_grid), dtype=bool)
                    f_vn[:-1, :] = bg_clean[:-1, :] & bright_clean[1:, :] & (~m_full[:-1, :]) & (~m_full[1:, :])

                    _extract_runs_along_v(f_up, 0.0, +1)
                    _extract_runs_along_v(f_un, 1.0, -1)
                    _extract_runs_along_u(f_vp, 0.0, +1)
                    _extract_runs_along_u(f_vn, 1.0, -1)

    return panes


def _point_to_oriented_rect_dist_2d(
    px: float, py: float, cx: float, cy: float, sx: float, sy: float, yaw: float
) -> float:
    dx = px - cx
    dy = py - cy
    c_r = math.cos(-yaw)
    s_r = math.sin(-yaw)
    lx = c_r * dx - s_r * dy
    ly = s_r * dx + c_r * dy
    ex = max(0.0, abs(lx) - 0.5 * sx)
    ey = max(0.0, abs(ly) - 0.5 * sy)
    return math.hypot(ex, ey)


def detect_ceiling_glare_panels(
    xyz: np.ndarray,
    haf: np.ndarray,
    intensity: np.ndarray | None,
    ceiling_slab_z_m: float,
    det_ceil_haf: float | None,
    grid_info: dict[str, object],
    floor_observed: np.ndarray,
    floor_meta: tuple[float, float, float, float, float],
    markers: Sequence[ExtractedMarker],
    *,
    blob_min_intensity: float = 160.0,
    min_blob_clearance_m: float = 0.25,
) -> list[CeilingGlarePanel]:
    """Detect real overhead ceiling light glare panels from 3D PCD ceiling intensity anomalies.

    Strictly masks and verifies every emitted panel stays >= min_blob_clearance_m (edge distance)
    away from ALL extracted retro-reflective markers so zero blobs are ever occluded or merged.
    """
    if intensity is None or len(xyz) == 0:
        return []
    hi = float(intensity.max())
    if hi <= 0.0:
        return []
    byte_scale = on_byte_intensity_scale(hi)
    scale_f = 1.0 if byte_scale else (1.0 / 255.0)
    non_blob_hi = (blob_min_intensity - 1.0) if byte_scale else min(hi, 0.99 * blob_min_intensity)

    ceil_ref_haf = det_ceil_haf if det_ceil_haf is not None else (ceiling_slab_z_m - 0.04)
    cm = (haf >= ceil_ref_haf - 0.16) & (haf <= ceil_ref_haf + 0.16) & (intensity < non_blob_hi)
    if int(cm.sum()) < 80:
        return []

    u0 = float(grid_info["u0"])
    v0 = float(grid_info["v0"])
    w10 = int(grid_info["w_grid"])
    h10 = int(grid_info["h_grid"])
    cell10 = float(grid_info["cell_m"])
    theta = float(grid_info["theta_align_rad"])
    ct, st = math.cos(theta), math.sin(theta)
    m_full_upp10: np.ndarray = grid_info["m_full_or_upp"]  # type: ignore[assignment]

    cell5 = 0.05
    w5 = max(4, int(math.ceil((w10 * cell10) / cell5)))
    h5 = max(4, int(math.ceil((h10 * cell10) / cell5)))

    cu = ct * xyz[cm, 0] - st * xyz[cm, 1]
    cv = st * xyz[cm, 0] + ct * xyz[cm, 1]
    ci = intensity[cm]
    iu = np.clip(((cu - u0) / cell5).astype(np.int32), 0, w5 - 1)
    iv = np.clip(((cv - v0) / cell5).astype(np.int32), 0, h5 - 1)

    cnt = np.zeros((h5, w5), dtype=np.int32)
    isum = np.zeros((h5, w5), dtype=np.float64)
    hi_cnt = np.zeros((h5, w5), dtype=np.int32)
    np.add.at(cnt, (iv, iu), 1)
    np.add.at(isum, (iv, iu), ci)
    hi_mask = ci >= (115.0 * scale_f)
    if np.any(hi_mask):
        np.add.at(hi_cnt, (iv[hi_mask], iu[hi_mask]), 1)

    on_floor5, _, _ = _grid_on_floor_mask(u0, v0, w5, h5, cell5, theta, floor_observed, floor_meta)
    # Map 10 cm wall/upper-header mask onto 5 cm grid.
    r10 = np.clip(((np.arange(h5) + 0.5) * cell5 / cell10).astype(np.int32), 0, h10 - 1)
    c10 = np.clip(((np.arange(w5) + 0.5) * cell5 / cell10).astype(np.int32), 0, w10 - 1)
    m_wall5 = m_full_upp10[np.ix_(r10, c10)]

    occ_cnts = cnt[cnt > 0]
    min_pts_cell = 2 if (len(occ_cnts) > 0 and float(np.median(occ_cnts)) >= 3.0) else 1
    valid_ceil = (cnt >= min_pts_cell) & on_floor5 & (~m_wall5)
    if int(valid_ceil.sum()) < 20:
        return []

    imean = np.where(valid_ceil, isum / np.maximum(cnt, 1), np.nan)
    med_global = float(np.nanmedian(imean[valid_ceil]))
    i_fill = np.where(valid_ceil, imean, med_global)
    bg_i = median_filter(i_fill, size=21)  # 1.05 m local ceiling tile baseline

    # Pre-exclude a moat around every extracted marker BEFORE connected-component extraction.
    blob_moat = np.zeros((h5, w5), dtype=bool)
    moat_r_m = min_blob_clearance_m + 0.05
    moat_r_cells = int(math.ceil(moat_r_m / cell5))
    all_blob_xy = [(m.x, m.y) for m in markers]
    for bx, by in all_blob_xy:
        bu = ct * bx - st * by
        bv = st * bx + ct * by
        giu = int(math.floor((bu - u0) / cell5))
        giv = int(math.floor((bv - v0) / cell5))
        for dv in range(-moat_r_cells, moat_r_cells + 1):
            nv = giv + dv
            if not (0 <= nv < h5):
                continue
            for du in range(-moat_r_cells, moat_r_cells + 1):
                nu = giu + du
                if not (0 <= nu < w5):
                    continue
                cu_c = u0 + (nu + 0.5) * cell5
                cv_c = v0 + (nv + 0.5) * cell5
                if math.hypot(cu_c - bu, cv_c - bv) <= moat_r_m:
                    blob_moat[nv, nu] = True

    allowed = valid_ceil & (~blob_moat)

    # Signature A: bright linear reflective ceiling light bands / bright LED diffusers.
    bright_diff = allowed & ((imean - bg_i) >= (14.0 * scale_f)) & (imean >= (45.0 * scale_f))
    bright_hi = allowed & (hi_cnt >= (2 if min_pts_cell >= 2 else 1))
    m_bright = binary_opening(bright_diff | bright_hi, structure=np.ones((2, 2), dtype=np.int8))

    # Signature B: interior recessed acrylic-diffuser LED troffer panels (local dark drop on lit ceiling).
    interior_away = allowed & (~binary_dilation(m_wall5 | (~on_floor5), iterations=6))
    dark_troffer = (
        interior_away
        & (bg_i >= (18.0 * scale_f))
        & ((bg_i - imean) >= (8.0 * scale_f))
        & (imean <= 0.68 * bg_i)
    )
    m_troffer = binary_opening(dark_troffer, structure=np.ones((2, 2), dtype=np.int8)) & (~m_bright)

    raw_cands: list[tuple[float, str, float, float, float, float, float]] = []
    # Each tuple: (priority_score, kind, cu, cv, su, sv, mean_intensity)
    for kind, mask_k in (("recessed_troffer", m_troffer), ("bright_fixture", m_bright)):
        lbl, ncc = label(mask_k, structure=np.ones((3, 3), dtype=np.int8))
        for cid in range(1, ncc + 1):
            ys, xs = np.nonzero(lbl == cid)
            n_cells = len(ys)
            if n_cells < 10:
                continue
            r0, r1 = int(ys.min()), int(ys.max()) + 1
            c0, c1 = int(xs.min()), int(xs.max()) + 1
            du = (c1 - c0) * cell5
            dv = (r1 - r0) * cell5
            long_s = max(du, dv)
            short_s = min(du, dv)
            fill_ratio = float(n_cells) / float((c1 - c0) * (r1 - r0))

            if long_s < 0.35 or short_s < 0.10:
                continue
            if kind == "recessed_troffer":
                # Keep crisp rectangular troffers (e.g. 0.25x1.20m) or linear slot troughs.
                if short_s > 0.65:
                    continue
                if long_s < 0.55:
                    continue
                if fill_ratio < 0.42 and short_s > 0.25:
                    continue
            else:
                # Reject broad diffuse sunlit zones (wide blobs with low aspect ratio).
                if short_s > 0.85 and (long_s / max(short_s, 1e-3)) < 2.2:
                    continue
                if short_s > 1.20:
                    continue

            mean_i_cc = float(np.nanmean(imean[ys, xs]))
            # Subdivide long continuous light runs (> 1.60 m) into modular ~1.20 m linear fixtures.
            max_mod = 1.45
            gap_m = 0.25
            if long_s > 1.60:
                n_mods = max(2, int(round(long_s / (1.20 + gap_m))))
                if du >= dv:
                    step = du / float(n_mods)
                    mod_u = max(0.45, min(max_mod, step - gap_m))
                    mod_v = max(0.16, min(0.55, dv))
                    cv_c = v0 + 0.5 * (r0 + r1) * cell5
                    for k in range(n_mods):
                        cu_c = u0 + c0 * cell5 + (k + 0.5) * step
                        score = (2.0 if kind == "recessed_troffer" else 1.0) * mod_u * mod_v
                        raw_cands.append((score, kind, cu_c, cv_c, mod_u, mod_v, mean_i_cc))
                else:
                    step = dv / float(n_mods)
                    mod_v = max(0.45, min(max_mod, step - gap_m))
                    mod_u = max(0.16, min(0.55, du))
                    cu_c = u0 + 0.5 * (c0 + c1) * cell5
                    for k in range(n_mods):
                        cv_c = v0 + r0 * cell5 + (k + 0.5) * step
                        score = (2.0 if kind == "recessed_troffer" else 1.0) * mod_u * mod_v
                        raw_cands.append((score, kind, cu_c, cv_c, mod_u, mod_v, mean_i_cc))
            else:
                su = max(0.16, min(max_mod, du))
                sv = max(0.16, min(max_mod, dv))
                if min(su, sv) > 0.60:
                    if su <= sv:
                        su = 0.55
                    else:
                        sv = 0.55
                cu_c = u0 + 0.5 * (c0 + c1) * cell5
                cv_c = v0 + 0.5 * (r0 + r1) * cell5
                score = (2.0 if kind == "recessed_troffer" else 1.0) * su * sv * (0.5 + fill_ratio)
                raw_cands.append((score, kind, cu_c, cv_c, su, sv, mean_i_cc))

    # Greedily accept highest-priority panels with HARD blob clearance & non-overlap guarantees.
    raw_cands.sort(key=lambda r: (-r[0], r[2], r[3]))
    accepted_uv: list[tuple[float, float, float, float]] = []
    panels: list[CeilingGlarePanel] = []
    panel_thickness = 0.008
    panel_cz = round(ceiling_slab_z_m - 0.5 * panel_thickness - 0.001, 4)

    for _, kind, cu_c, cv_c, su, sv, mean_i_cc in raw_cands:
        wx_p = ct * cu_c + st * cv_c
        wy_p = -st * cu_c + ct * cv_c

        # Verify panel center sits over observed floor and clear of wall/upper headers.
        ci5 = int(math.floor((cu_c - u0) / cell5))
        ri5 = int(math.floor((cv_c - v0) / cell5))
        if not (0 <= ri5 < h5 and 0 <= ci5 < w5):
            continue
        if (not on_floor5[ri5, ci5]) or m_wall5[ri5, ci5]:
            continue

        # HARD INVARIANT: exact 2D oriented-box edge distance >= min_blob_clearance_m from EVERY blob.
        if all_blob_xy:
            min_d = min(
                _point_to_oriented_rect_dist_2d(bx, by, wx_p, wy_p, su, sv, -theta)
                for bx, by in all_blob_xy
            )
        else:
            min_d = 999.0
        if min_d < min_blob_clearance_m:
            continue

        # Enforce non-overlap (>= 0.15 m clearance) against already-accepted glare panels in (u, v).
        overlaps = False
        for au, av, asu, asv in accepted_uv:
            if abs(cu_c - au) < 0.5 * (su + asu) + 0.15 and abs(cv_c - av) < 0.5 * (sv + asv) + 0.15:
                overlaps = True
                break
        if overlaps:
            continue

        accepted_uv.append((cu_c, cv_c, su, sv))
        idx = len(panels) + 1
        panels.append(
            CeilingGlarePanel(
                name=f"ceiling_glare_panel_{idx:03d}",
                kind=kind,
                cx=round(wx_p, 4),
                cy=round(wy_p, 4),
                cz=panel_cz,
                sx=round(su, 4),
                sy=round(sv, 4),
                sz=panel_thickness,
                yaw=round(-theta, 5),
                mean_intensity=round(mean_i_cc, 2),
                min_blob_dist_m=round(min_d, 4),
            )
        )

    return panels


def _sample_boxes_2d_perimeter(
    boxes: Sequence[ArchBox],
    slice_z_m: float,
    step_m: float = 0.03,
    *,
    floor_plane: FloorPlaneFit | None = None,
) -> np.ndarray:
    """Sample world-frame 2D perimeter points of boxes intersecting slice_z_m above floor_plane (or z=0)."""
    pts: list[tuple[float, float]] = []
    for b in boxes:
        z_eval = (floor_plane.z_at(b.cx, b.cy) + slice_z_m) if floor_plane is not None else slice_z_m
        if not (b.z_bot <= z_eval <= b.z_top):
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
    floor_plane: FloorPlaneFit | None = None,
) -> dict[str, float | int]:
    """Compare Gazebo boxes at lidar_height_m above floor against real PCD slice [lidar_h - half_slab, lidar_h + half_slab] HAF."""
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

    sim_xy = _sample_boxes_2d_perimeter(boxes, lidar_height_m, step_m=voxel_m, floor_plane=floor_plane)
    if len(sim_xy) == 0:
        return {"ref_voxels": int(len(ref_xy)), "sim_pts": 0, "recall_10cm": 0.0, "recall_15cm": 0.0, "precision_10cm": 0.0, "precision_15cm": 0.0}

    tree_sim = cKDTree(sim_xy)
    tree_ref = cKDTree(ref_xy)
    d_perim, _ = tree_sim.query(ref_xy, k=1)
    d_sim_to_ref, _ = tree_ref.query(sim_xy, k=1)

    # Exact solid-box Euclidean distance: 0.0 when a real PCD point lies inside a solid obstacle box.
    active_boxes = [
        b
        for b in boxes
        if b.z_bot <= ((floor_plane.z_at(b.cx, b.cy) + lidar_height_m) if floor_plane is not None else lidar_height_m) <= b.z_top
    ]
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
    floor_plane: FloorPlaneFit | None = None,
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
                fz_sp = floor_plane.z_at(px, py) if floor_plane is not None else 0.0
                spawns.append(
                    SpawnPose(
                        name="origin_corridor_spawn",
                        x=round(px, 3),
                        y=round(py, 3),
                        z=round(fz_sp + 0.02, 4),
                        yaw=round(math.pi / 2.0 - theta, 4),
                        clearance_m=round(exact_clr, 3),
                        visible_ceiling_blobs_10m=_count_blobs_10m(px, py),
                        floor_z_m=round(fz_sp, 4),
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
            fz_sp = floor_plane.z_at(px, py) if floor_plane is not None else 0.0
            spawns.append(
                SpawnPose(
                    name=f"corridor_spawn_{len(spawns)}",
                    x=round(px, 3),
                    y=round(py, 3),
                    z=round(fz_sp + 0.02, 4),
                    yaw=round(-theta, 4),
                    clearance_m=round(exact_clr, 3),
                    visible_ceiling_blobs_10m=_count_blobs_10m(px, py),
                    floor_z_m=round(fz_sp, 4),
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
    floor_plane: FloorPlaneFit | None = None,
) -> str:
    if not boxes:
        return ""
    parts: list[str] = []
    baseboard_rgba = "0.22 0.24 0.27 1"
    dark_rgba = "0.18 0.19 0.21 1"
    dark_spec = "0.26 0.26 0.28 1"
    for b in boxes:
        col_name = f"{b.name}_dark_col" if b.low_remission else f"{b.name}_col"
        vis_rgba = dark_rgba if b.low_remission else rgba
        vis_spec = dark_spec if b.low_remission else specular
        parts.append(
            f'        <collision name="{col_name}">'
            f"<pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} 0 0 {b.yaw:.5f}</pose>"
            f"<geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>"
            f"</collision>"
        )
        parts.append(
            f'        <visual name="{b.name}_vis">'
            f"<pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} 0 0 {b.yaw:.5f}</pose>"
            f"<geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>"
            f"<material><ambient>{vis_rgba}</ambient><diffuse>{vis_rgba}</diffuse><specular>{vis_spec}</specular></material>"
            f"</visual>"
        )
        if add_baseboard and max(b.sx, b.sy) >= 0.80 and b.z_bot <= 0.05 and b.sz >= 1.50:
            if floor_plane is not None:
                bb_top = floor_plane.z_at(b.cx, b.cy) + 0.10
                bb_bot = min(b.z_bot, floor_plane.z_at(b.cx, b.cy) - 0.04)
                bb_h = max(0.05, bb_top - bb_bot)
                bb_cz = 0.5 * (bb_bot + bb_top)
            else:
                bb_h = 0.10
                bb_cz = 0.5 * bb_h
            parts.append(
                f'        <visual name="{b.name}_baseboard">'
                f"<pose>{b.cx:.4f} {b.cy:.4f} {bb_cz:.4f} 0 0 {b.yaw:.5f}</pose>"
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


def _render_glass_panes_xml(glass_panes: Sequence[GlassPane]) -> str:
    """Translucent tinted glass panes + anodized mullions.

    Full-height `partition` glass walls carry a physically solid `<collision name="*_glass_pane_col">`
    box so robots physically collide with glass (triggering ContactMonitor) while SweptLidarWorldCache
    and generate_world_map.py skip `glass_pane` colliders so 2D LiDAR rays pass straight through —
    matching real MID360 / 2D-LiDAR physics where glass is invisible to lasers yet physically solid.
    Side `doorway` openings stay visual-only.
    """
    if not glass_panes:
        return ""
    glass_amb = "0.36 0.50 0.56 0.30"
    glass_dif = "0.42 0.56 0.62 0.30"
    glass_spec = "0.35 0.42 0.46 1"
    mullion_rgba = "0.34 0.37 0.40 1"
    parts: list[str] = []
    for gp in glass_panes:
        if gp.kind == "partition":
            parts.append(
                f'        <collision name="{gp.name}_glass_pane_col">'
                f"<pose>{gp.cx:.4f} {gp.cy:.4f} {gp.cz:.4f} 0 0 {gp.yaw:.5f}</pose>"
                f"<geometry><box><size>{gp.sx:.4f} {gp.sy:.4f} {gp.sz:.4f}</size></box></geometry>"
                f"</collision>"
            )
        parts.append(
            f'        <visual name="{gp.name}_pane">'
            f"<cast_shadows>false</cast_shadows>"
            f"<pose>{gp.cx:.4f} {gp.cy:.4f} {gp.cz:.4f} 0 0 {gp.yaw:.5f}</pose>"
            f"<geometry><box><size>{gp.sx:.4f} {gp.sy:.4f} {gp.sz:.4f}</size></box></geometry>"
            f"<material><ambient>{glass_amb}</ambient><diffuse>{glass_dif}</diffuse>"
            f"<specular>{glass_spec}</specular></material>"
            f"</visual>"
        )
        # Thin anodized aluminum perimeter framing (top bar, bottom sill, left & right mullions).
        cy_w, sy_w = math.cos(gp.yaw), math.sin(gp.yaw)
        bar_t = 0.028
        bar_h = 0.032
        if gp.sx >= gp.sy:
            span = gp.sx
            top_sx, top_sy = span, bar_t
            mull_sx, mull_sy = bar_t, bar_t
            end_offsets = [(-0.5 * span, 0.0), (0.5 * span, 0.0)]
        else:
            span = gp.sy
            top_sx, top_sy = bar_t, span
            mull_sx, mull_sy = bar_t, bar_t
            end_offsets = [(0.0, -0.5 * span), (0.0, 0.5 * span)]
        for bar_tag, bar_z in (("top_bar", gp.z_top - 0.5 * bar_h), ("bot_bar", gp.z_bot + 0.5 * bar_h)):
            parts.append(
                f'        <visual name="{gp.name}_{bar_tag}">'
                f"<cast_shadows>false</cast_shadows>"
                f"<pose>{gp.cx:.4f} {gp.cy:.4f} {bar_z:.4f} 0 0 {gp.yaw:.5f}</pose>"
                f"<geometry><box><size>{top_sx:.4f} {top_sy:.4f} {bar_h:.4f}</size></box></geometry>"
                f"<material><ambient>{mullion_rgba}</ambient><diffuse>{mullion_rgba}</diffuse>"
                f"<specular>0.18 0.18 0.20 1</specular></material>"
                f"</visual>"
            )
        for m_idx, (lx, ly) in enumerate(end_offsets, start=1):
            mx = gp.cx + cy_w * lx - sy_w * ly
            my = gp.cy + sy_w * lx + cy_w * ly
            parts.append(
                f'        <visual name="{gp.name}_mullion_{m_idx}">'
                f"<cast_shadows>false</cast_shadows>"
                f"<pose>{mx:.4f} {my:.4f} {gp.cz:.4f} 0 0 {gp.yaw:.5f}</pose>"
                f"<geometry><box><size>{mull_sx:.4f} {mull_sy:.4f} {gp.sz:.4f}</size></box></geometry>"
                f"<material><ambient>{mullion_rgba}</ambient><diffuse>{mullion_rgba}</diffuse>"
                f"<specular>0.18 0.18 0.20 1</specular></material>"
                f"</visual>"
            )
    body = "\n".join(parts)
    return (
        f'    <model name="site_glass_partitions">\n'
        f"      <static>true</static>\n"
        f'      <link name="glass">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def _render_ceiling_glare_panels_xml(glare_panels: Sequence[CeilingGlarePanel]) -> str:
    """Visual-only emissive overhead ceiling light glare panels (ZERO collision, cast_shadows=false)."""
    if not glare_panels:
        return ""
    bezel_rgba = "0.42 0.44 0.47 1"
    diff_amb = "0.95 0.96 0.92 1"
    diff_dif = "0.96 0.97 0.94 1"
    diff_em = "0.95 0.96 0.93 1"
    parts: list[str] = []
    for p in glare_panels:
        bezel_z = p.cz + 0.0025
        parts.append(
            f'        <visual name="{p.name}_bezel">'
            f"<cast_shadows>false</cast_shadows>"
            f"<pose>{p.cx:.4f} {p.cy:.4f} {bezel_z:.4f} 0 0 {p.yaw:.5f}</pose>"
            f"<geometry><box><size>{p.sx + 0.03:.4f} {p.sy + 0.03:.4f} 0.0050</size></box></geometry>"
            f"<material><ambient>{bezel_rgba}</ambient><diffuse>{bezel_rgba}</diffuse>"
            f"<specular>0.08 0.08 0.08 1</specular></material>"
            f"</visual>"
        )
        parts.append(
            f'        <visual name="{p.name}_diffuser">'
            f"<cast_shadows>false</cast_shadows>"
            f"<pose>{p.cx:.4f} {p.cy:.4f} {p.cz:.4f} 0 0 {p.yaw:.5f}</pose>"
            f"<geometry><box><size>{p.sx:.4f} {p.sy:.4f} {p.sz:.4f}</size></box></geometry>"
            f"<material><ambient>{diff_amb}</ambient><diffuse>{diff_dif}</diffuse>"
            f"<emissive>{diff_em}</emissive><specular>0.04 0.04 0.04 1</specular></material>"
            f"</visual>"
        )
    body = "\n".join(parts)
    return (
        f'    <model name="ceiling_glare_panels">\n'
        f"      <static>true</static>\n"
        f'      <link name="panels">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def _render_ground_plane_xml(
    bounds_xy: tuple[float, float, float, float],
    floor_plane: FloorPlaneFit | None,
) -> str:
    """Render flat <plane> ground_plane (default) or primitive tilted <box> slab matching floor_plane."""
    x0, x1, y0, y1 = bounds_xy
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    ground_sx = max(40.0, (x1 - x0) + 16.0)
    ground_sy = max(40.0, (y1 - y0) + 16.0)
    if floor_plane is None:
        return f"""    <model name="ground_plane">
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
    </model>"""

    slab_t = 0.20
    nx, ny, nz = floor_plane.normal()
    z_mid = floor_plane.z_at(cx, cy)
    bx = cx - 0.5 * slab_t * nx
    by = cy - 0.5 * slab_t * ny
    bz = z_mid - 0.5 * slab_t * nz
    pose_str = f"{bx:.5f} {by:.5f} {bz:.5f} {floor_plane.roll_rad:.6f} {floor_plane.pitch_rad:.6f} 0"
    return f"""    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <pose>{pose_str}</pose>
          <geometry><box><size>{ground_sx:.2f} {ground_sy:.2f} {slab_t:.3f}</size></box></geometry>
          <surface>
            <friction>
              <ode><mu>1.2</mu><mu2>1.2</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <pose>{pose_str}</pose>
          <geometry><box><size>{ground_sx:.2f} {ground_sy:.2f} {slab_t:.3f}</size></box></geometry>
          <material>
            <ambient>0.48 0.50 0.52 1</ambient>
            <diffuse>0.52 0.54 0.56 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>"""


def _render_floor_tiles_xml(
    bounds_xy: tuple[float, float, float, float],
    tile_m: float = 6.0,
    *,
    floor_plane: FloorPlaneFit | None = None,
) -> str:
    """Visual-only tiled polished concrete floor finish (model name 'floor_markings' is ignored by map generator)."""
    x0, x1, y0, y1 = bounds_xy
    nx_t = max(1, int(math.ceil((x1 - x0) / tile_m)))
    ny_t = max(1, int(math.ceil((y1 - y0) / tile_m)))
    dx = (x1 - x0) / float(nx_t)
    dy = (y1 - y0) / float(ny_t)
    parts: list[str] = []
    idx = 0
    if floor_plane is not None:
        fnx, fny, fnz = floor_plane.normal()
        f_roll = floor_plane.roll_rad
        f_pitch = floor_plane.pitch_rad
    else:
        fnx, fny, fnz = 0.0, 0.0, 1.0
        f_roll, f_pitch = 0.0, 0.0
    lift = 0.0012 if floor_plane is not None else 0.0005
    for ix in range(nx_t):
        tx = x0 + (ix + 0.5) * dx
        for iy in range(ny_t):
            ty = y0 + (iy + 0.5) * dy
            tz_base = floor_plane.z_at(tx, ty) if floor_plane is not None else 0.0
            px = tx + lift * fnx
            py = ty + lift * fny
            pz = tz_base + lift * fnz
            idx += 1
            parts.append(
                vis_box_xml(
                    f"floor_tile_{idx:03d}",
                    px,
                    py,
                    pz,
                    dx,
                    dy,
                    0.001,
                    "0.78 0.80 0.82 1",
                    roll=f_roll,
                    pitch=f_pitch,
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
    glass_panes: Sequence[GlassPane] = (),
    ceiling_glare_panels: Sequence[CeilingGlarePanel] = (),
    floor_plane: FloorPlaneFit | None = None,
) -> str:
    """Assemble complete primitive-only Gazebo Jetty SDF 1.9 world XML."""
    x0, x1, y0, y1 = bounds_xy
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)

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
        models_xml.append(
            _render_floor_tiles_xml(
                (x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5),
                floor_plane=floor_plane,
            )
        )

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
            floor_plane=floor_plane,
        )
        if blk:
            models_xml.append(blk)

    if glass_panes:
        glass_blk = _render_glass_panes_xml(glass_panes)
        if glass_blk:
            models_xml.append(glass_blk)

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
        if ceiling_glare_panels:
            glare_blk = _render_ceiling_glare_panels_xml(ceiling_glare_panels)
            if glare_blk:
                models_xml.append(glare_blk)
        else:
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

    ground_xml = _render_ground_plane_xml(bounds_xy, floor_plane)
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

{ground_xml}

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
    add_glass_panes: bool = False,
    add_ceiling_glare_panels: bool = False,
    preserve_floor_slope: bool = False,
    low_remission_intensity_max: float = 5.0,
    glare_min_blob_clearance_m: float = 0.25,
    subcell_trim: bool = True,
) -> tuple[str, dict[str, object], list[ArchBox], MarkerExtractionSummary]:
    """Full end-to-end 3D PCD -> Gazebo SDF reconstruction and quantitative evaluation."""
    xyz, intensity, intensity_field = load_pcd_xyzi(pcd_path)
    z_floor_grid, floor_obs, floor_meta, global_floor_z = estimate_local_floor_grid(xyz)
    fxmin, fymin, fcell, fw_f, fh_f = floor_meta
    fw, fh = int(fw_f), int(fh_f)
    pix_f = np.clip(((xyz[:, 0] - fxmin) / fcell).astype(np.int32), 0, fw - 1)
    piy_f = np.clip(((xyz[:, 1] - fymin) / fcell).astype(np.int32), 0, fh - 1)
    haf = xyz[:, 2] - z_floor_grid[piy_f, pix_f]

    bounds_xy = (
        float(xyz[:, 0].min()),
        float(xyz[:, 0].max()),
        float(xyz[:, 1].min()),
        float(xyz[:, 1].max()),
    )

    fitted_floor_plane = fit_floor_plane(
        z_floor_grid,
        floor_obs,
        floor_meta,
        bounds_xy,
        xyz=xyz,
        global_floor_z=global_floor_z,
    )
    active_floor_plane = fitted_floor_plane if preserve_floor_slope else None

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
        floor_plane=active_floor_plane,
        subcell_trim=subcell_trim,
        floor_observed=floor_obs,
        floor_meta=floor_meta,
    )

    low_remission_info: dict[str, object] = {"enabled": False, "tagged_boxes": 0}
    glass_panes: list[GlassPane] = []
    if add_glass_panes:
        boxes, low_remission_info = tag_low_remission_boxes(
            boxes,
            xyz,
            haf,
            intensity,
            grid_info,
            low_remission_intensity_max=low_remission_intensity_max,
        )
        glass_panes = detect_glass_panes(
            boxes,
            xyz,
            haf,
            intensity,
            grid_info,
            floor_obs,
            floor_meta,
            wall_top_z,
            floor_plane=active_floor_plane,
        )

    ceiling_glare_panels: list[CeilingGlarePanel] = []
    if add_ceiling_glare_panels and ceiling_slab_z_m is not None:
        ceiling_glare_panels = detect_ceiling_glare_panels(
            xyz,
            haf,
            intensity,
            ceiling_slab_z_m,
            det_ceil_haf,
            grid_info,
            floor_obs,
            floor_meta,
            marker_summary.markers,
            blob_min_intensity=marker_summary.intensity_used,
            min_blob_clearance_m=glare_min_blob_clearance_m,
        )

    fidelity_primary = evaluate_lidar_slice_fidelity(
        xyz,
        haf,
        boxes,
        lidar_height_m=lidar_height_m,
        half_slab_m=half_slab_m,
        floor_plane=active_floor_plane,
    )
    fidelity_lifter = evaluate_lidar_slice_fidelity(
        xyz,
        haf,
        boxes,
        lidar_height_m=0.30,
        half_slab_m=0.10,
        floor_plane=active_floor_plane,
    )

    spawns, lights_xy, panels_xy, passability = find_verified_free_space_spawns_and_lights(
        boxes,
        grid_info,
        floor_obs,
        floor_meta,
        marker_summary.markers,
        floor_plane=active_floor_plane,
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
        glass_panes=glass_panes,
        ceiling_glare_panels=ceiling_glare_panels,
        floor_plane=active_floor_plane,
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
        "floor_slope": {
            "preserved": bool(preserve_floor_slope),
            "a": round(fitted_floor_plane.a, 7),
            "b": round(fitted_floor_plane.b, 7),
            "c": round(fitted_floor_plane.c, 5),
            "slope_deg": round(fitted_floor_plane.slope_deg, 4),
            "roll_rad": round(fitted_floor_plane.roll_rad, 6),
            "pitch_rad": round(fitted_floor_plane.pitch_rad, 6),
            "min_z_obs_m": round(fitted_floor_plane.min_z_obs_m, 4),
            "max_z_obs_m": round(fitted_floor_plane.max_z_obs_m, 4),
            "span_obs_m": round(fitted_floor_plane.span_obs_m, 4),
            "rms_resid_m": round(fitted_floor_plane.rms_resid_m, 4),
            "inlier_fraction": round(fitted_floor_plane.inlier_fraction, 4),
            "wall_floor_anchor_z_m": grid_info["wall_floor_anchor_z"],
        },
        "detected_ceiling_raw_z_m": round(det_ceil_raw, 4) if det_ceil_raw is not None else None,
        "detected_ceiling_haf_m": round(det_ceil_haf, 4) if det_ceil_haf is not None else None,
        "ceiling_slab_z_m": ceiling_slab_z_m,
        "manhattan_align_deg": round(math.degrees(theta_align), 3),
        "building_yaw_deg": round(-math.degrees(theta_align), 3),
        "grid_cell_m": cell_m,
        "subcell_trim": bool(subcell_trim),
        "lidar_slice_params": {"lidar_height_m": lidar_height_m, "half_slab_m": half_slab_m},
        "collision_box_count": len(boxes),
        "total_collision_count": len(boxes) + 1 + (1 if ceiling_slab_z_m is not None else 0),
        "tier_box_counts": grid_info["tier_counts"],
        "blob_cleared_upper_cells": grid_info["blob_cleared_cells"],
        "glass_panes": {
            "enabled": bool(add_glass_panes),
            "count": len(glass_panes),
            "doorway_count": sum(1 for gp in glass_panes if gp.kind == "doorway"),
            "partition_count": sum(1 for gp in glass_panes if gp.kind == "partition"),
            "panes": [asdict(gp) for gp in glass_panes],
        },
        "low_remission_surfaces": low_remission_info,
        "ceiling_glare_panels": {
            "enabled": bool(add_ceiling_glare_panels),
            "count": len(ceiling_glare_panels),
            "min_blob_clearance_m": round(glare_min_blob_clearance_m, 3),
            "measured_min_blob_dist_m": (
                round(min(p.min_blob_dist_m for p in ceiling_glare_panels), 4)
                if ceiling_glare_panels
                else None
            ),
            "panels": [asdict(p) for p in ceiling_glare_panels],
        },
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
    ap.add_argument(
        "--add-glass-panes",
        action="store_true",
        help="Emit visual-only translucent glass doors/partitions (zero collision) and tag low-remission dark solid surfaces",
    )
    ap.add_argument(
        "--add-ceiling-glare-panels",
        action="store_true",
        help="Emit visual-only emissive ceiling light glare panels detected from real PCD ceiling fixtures (disjoint from all blobs)",
    )
    ap.add_argument(
        "--preserve-floor-slope",
        action="store_true",
        help="Fit and preserve the real planar floor slope as a primitive tilted <box> ground slab with updated sloped spawn Z heights",
    )
    ap.add_argument(
        "--no-subcell-trim",
        action="store_true",
        help="Disable sub-cell free-space wall surface fitting (revert to quantized cell-grid extents)",
    )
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
        add_glass_panes=args.add_glass_panes,
        add_ceiling_glare_panels=args.add_ceiling_glare_panels,
        preserve_floor_slope=args.preserve_floor_slope,
        subcell_trim=not args.no_subcell_trim,
    )

    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(sdf_text, encoding="utf-8")

    if args.out_meta is not None:
        args.out_meta.parent.mkdir(parents=True, exist_ok=True)
        args.out_meta.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    fid = meta["lidar_fidelity_primary"]
    mk = meta["marker_extraction"]
    gp_n = meta["glass_panes"]["count"]
    lr_n = meta["low_remission_surfaces"]["tagged_boxes"]
    gl_n = meta["ceiling_glare_panels"]["count"]
    sl_info = meta["floor_slope"]
    slope_tag = f"{sl_info['slope_deg']:.3f}deg" if sl_info["preserved"] else "flat"
    print(
        f"[pcd_to_gazebo] wrote {args.out_sdf} "
        f"(boxes={meta['collision_box_count']} total_cols={meta['total_collision_count']} "
        f"yaw={meta['building_yaw_deg']}deg ceil_z={meta['ceiling_slab_z_m']} floor={slope_tag} "
        f"glass={gp_n} dark_cols={lr_n} glare={gl_n} "
        f"blobs={mk['total_markers']} [ceil={mk['ceiling_markers']}, occl={mk['occluded_ceiling_blobs']}] "
        f"lidar_rec10={fid['recall_10cm']:.3f} prec10={fid['precision_10cm']:.3f} "
        f"chamfer={fid['symmetric_chamfer_m']*100:.2f}cm)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
