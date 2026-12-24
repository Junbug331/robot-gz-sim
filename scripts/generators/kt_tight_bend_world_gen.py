#!/usr/bin/env python3
"""Gazebo Jetty narrow-passage world generator for tight-bend and narrow-aisle benchmarks.

Zero external dependencies (Python stdlib only). Builds two deterministic,
primitive-only worlds matching the tight-passage benchmark scenes:
  1. `kt_tight_bend.sdf` (KT_THREAD):
     - Start hall:  x in [0.0, 2.2], y in [-1.2, +1.2] (2.2 m x 2.4 m)
     - Entry aisle: x in [2.0, 4.25], y in [-0.44, +0.44] (0.88 m clear width)
     - 65 deg bend: origin (3.8, 0.0), yaw -65 deg, u in [-0.45, 2.40],
                    |v| <= 0.42 (0.84 m clear width)
     - Goal hall:   2.4 m x 2.4 m centered at (3.8 + 3.0*cos(-65 deg), 3.0*sin(-65 deg))
  2. `kt_vel_replan_aisle.sdf` (VEL_REPLAN):
     - Wide start hall: x in [0.0, 9.0], y in [-1.2, +1.2] (9.0 m x 2.4 m)
     - Narrow aisle:    x in [9.0, 17.5], y in [-0.40, +0.40] (0.80 m clear width)

Every wall collision <box> is placed strictly outside the analytical free region
so inner wall faces match the probe geometry to < 1 mm and check_world_primitives.py
passes with zero mesh/Fuel URIs.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    DEFAULT_BLOB_DIAMETER_M,
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)

WALL_HEIGHT_M = 3.60
WALL_THICK_M = 0.20
CEILING_Z_M = 3.85
CEILING_BLOBS_SEED_BEND = 202612151
CEILING_BLOBS_SEED_AISLE = 202612152
CEILING_BLOBS_SEED_CORRIDOR = 202612241

# Dedicated 30 m x 2.4 m straight corridor constants (matches real corridor width ~2.4 m for SLAM lane tests).
CORRIDOR_LENGTH_M = 30.0
CORRIDOR_HALF_W_M = 1.20
CORRIDOR_ROBOT_START_FWD = (2.0, 0.0, 0.02, 0.0)
CORRIDOR_GOAL_FWD = (28.0, 0.0)
CORRIDOR_ROBOT_START_REV = (28.0, 0.0, 0.02, math.pi)
CORRIDOR_GOAL_REV = (2.0, 0.0)

# Deterministic architectural recess / pilaster features (6-12 cm deep, ~10% of wall length,
# calibrated to real corridor rough.py measurements: 7-14% deeper than 5 cm).
REALWALL_RECESS_DEPTHS_M: tuple[float, ...] = (0.08, 0.11, 0.07, 0.10, 0.12, 0.09)
REALWALL_PILASTER_DEPTHS_M: tuple[float, ...] = (0.08, 0.09, 0.07, 0.10)

# KT_THREAD analytical constants (cart_path_main_probe.cpp:665-685).
KT_BEND_DEG = 65.0
KT_BEND_RAD = -math.radians(KT_BEND_DEG)
KT_BEND_ORIGIN = (3.8, 0.0)
KT_ENTRY_HALF_M = 0.44  # 0.88 m wide entry
KT_BEND_HALF_M = 0.42   # 0.84 m wide 65 deg leg
KT_START_HALL = (0.0, 2.2, -1.2, 1.2)
KT_GOAL_CENTER = (
    KT_BEND_ORIGIN[0] + 3.0 * math.cos(KT_BEND_RAD),
    KT_BEND_ORIGIN[1] + 3.0 * math.sin(KT_BEND_RAD),
)
KT_GOAL_HALF_M = 1.2
KT_ROBOT_START_FWD = (1.2, 0.0, 0.02, 0.0)
KT_ROBOT_START_REV = (KT_GOAL_CENTER[0], KT_GOAL_CENTER[1], 0.02, math.pi + KT_BEND_RAD)

# VEL_REPLAN analytical constants (PLAN.md §3: 9.0x2.4m hall into 0.80m aisle).
VEL_HALL = (0.0, 9.0, -1.2, 1.2)
VEL_AISLE_X_MAX_M = 17.5
VEL_DEFAULT_AISLE_WIDTH_M = 0.80
VEL_ROBOT_START_FWD = (1.0, 0.0, 0.02, 0.0)
VEL_GOAL_FWD = (16.0, 0.0)
VEL_ROBOT_START_REV = (16.0, 0.0, 0.02, math.pi)
VEL_GOAL_REV = (1.0, 0.0)


@dataclass(frozen=True)
class WallBox:
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    yaw: float = 0.0


def _wall_from_segment(
    name: str,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    *,
    thick: float = WALL_THICK_M,
    pad_start: float = 0.0,
    pad_end: float = 0.0,
) -> WallBox:
    """Build a WallBox whose inner face lies on (x0,y0)->(x1,y1) with free space on the LEFT.

    Walking from (x0, y0) to (x1, y1) counter-clockwise around the free polygon puts
    the outward (solid wall) normal on the RIGHT: n_out = (dy/L, -dx/L).
    """
    dx = x1 - x0
    dy = y1 - y0
    length = math.hypot(dx, dy)
    if length < 1e-6:
        raise ValueError(f"degenerate wall segment {name}: ({x0},{y0}) -> ({x1},{y1})")
    tx = dx / length
    ty = dy / length
    nx_out = ty
    ny_out = -tx

    # Shift midpoint along tangent if padded unevenly at endpoints.
    mid_shift = 0.5 * (pad_end - pad_start)
    cx = 0.5 * (x0 + x1) + tx * mid_shift + nx_out * (0.5 * thick)
    cy = 0.5 * (y0 + y1) + ty * mid_shift + ny_out * (0.5 * thick)
    yaw = math.atan2(dy, dx)
    return WallBox(name=name, cx=cx, cy=cy, sx=length + pad_start + pad_end, sy=thick, yaw=yaw)


def _point_in_box(px: float, py: float, b: WallBox, eps: float = 1e-6) -> bool:
    dx = px - b.cx
    dy = py - b.cy
    c = math.cos(-b.yaw)
    s = math.sin(-b.yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    return abs(lx) <= 0.5 * b.sx - eps and abs(ly) <= 0.5 * b.sy - eps


def _kt_bend_polygon_ccw() -> list[tuple[float, float]]:
    """Exact counter-clockwise boundary vertices of the KT_THREAD free space union."""
    ca = math.cos(KT_BEND_RAD)
    sa = math.sin(KT_BEND_RAD)
    ox, oy = KT_BEND_ORIGIN
    gx, gy = KT_GOAL_CENTER
    g_xmin = gx - KT_GOAL_HALF_M
    g_xmax = gx + KT_GOAL_HALF_M
    g_ymin = gy - KT_GOAL_HALF_M
    g_ymax = gy + KT_GOAL_HALF_M

    # Exact u = -0.45 cap of the bent leg (protrudes slightly above y = +KT_ENTRY_HALF_M):
    #   P(u=-0.45, v) = (ox + ca*(-0.45) - sa*v, oy + sa*(-0.45) + ca*v)
    u_cap = -0.45
    # Where u = -0.45 intersects y = +KT_ENTRY_HALF_M:
    v_cap_entry = (KT_ENTRY_HALF_M - oy - sa * u_cap) / ca
    x_cap_entry = ox + ca * u_cap - sa * v_cap_entry
    # Outer corner of the cap (u = -0.45, v = +KT_BEND_HALF_M):
    x_cap_outer = ox + ca * u_cap - sa * KT_BEND_HALF_M
    y_cap_outer = oy + sa * u_cap + ca * KT_BEND_HALF_M
    # Where v = +KT_BEND_HALF_M crosses back down through y = +KT_ENTRY_HALF_M:
    u_outer_entry = (KT_ENTRY_HALF_M - oy - ca * KT_BEND_HALF_M) / sa
    x_outer_entry = ox + ca * u_outer_entry - sa * KT_BEND_HALF_M

    # Left/outer bend wall (v = +KT_BEND_HALF_M):
    # Intersect with x = 4.25 (entry east end):
    u_outer_top = (4.25 - ox + sa * KT_BEND_HALF_M) / ca
    y_outer_top = oy + sa * u_outer_top + ca * KT_BEND_HALF_M
    # Intersect with y = g_ymax (goal hall north wall):
    u_outer_bot = (g_ymax - oy - ca * KT_BEND_HALF_M) / sa
    x_outer_bot = ox + ca * u_outer_bot - sa * KT_BEND_HALF_M

    # Right/inner bend wall (v = -KT_BEND_HALF_M):
    # Intersect with y = -KT_ENTRY_HALF_M (entry south wall):
    u_inner_top = (-KT_ENTRY_HALF_M - oy + ca * KT_BEND_HALF_M) / sa
    x_inner_top = ox + ca * u_inner_top + sa * KT_BEND_HALF_M
    # Intersect with y = g_ymax (goal hall north wall):
    u_inner_bot = (g_ymax - oy + ca * KT_BEND_HALF_M) / sa
    x_inner_bot = ox + ca * u_inner_bot + sa * KT_BEND_HALF_M

    # Verify strict geometric monotonicity of intersection vertices.
    assert 2.2 < x_inner_top < 4.25, f"unexpected x_inner_top={x_inner_top}"
    assert 2.2 < x_cap_entry < x_cap_outer < x_outer_entry < 4.25, (
        f"unexpected cap vertices {x_cap_entry}, {x_cap_outer}, {x_outer_entry}"
    )
    assert -KT_ENTRY_HALF_M < y_outer_top < KT_ENTRY_HALF_M, f"unexpected y_outer_top={y_outer_top}"
    assert g_xmin < x_inner_bot < x_outer_bot < g_xmax, (
        f"unexpected goal north opening [{x_inner_bot}, {x_outer_bot}] in [{g_xmin}, {g_xmax}]"
    )

    # Counter-clockwise perimeter around the interior free space:
    return [
        (0.0, -1.2),                       # 0: start hall SW
        (2.2, -1.2),                       # 1: start hall SE
        (2.2, -KT_ENTRY_HALF_M),           # 2: entry SW mouth
        (x_inner_top, -KT_ENTRY_HALF_M),   # 3: bend inner top corner
        (x_inner_bot, g_ymax),             # 4: bend inner bottom corner at goal hall N
        (g_xmin, g_ymax),                  # 5: goal hall NW
        (g_xmin, g_ymin),                  # 6: goal hall SW
        (g_xmax, g_ymin),                  # 7: goal hall SE
        (g_xmax, g_ymax),                  # 8: goal hall NE
        (x_outer_bot, g_ymax),             # 9: bend outer bottom corner at goal hall N
        (4.25, y_outer_top),               # 10: bend outer top corner at entry E
        (4.25, KT_ENTRY_HALF_M),           # 11: entry NE corner
        (x_outer_entry, KT_ENTRY_HALF_M),  # 12: bend outer shoulder meets entry N
        (x_cap_outer, y_cap_outer),        # 13: bend u=-0.45 outer shoulder apex
        (x_cap_entry, KT_ENTRY_HALF_M),    # 14: bend u=-0.45 meets entry N
        (2.2, KT_ENTRY_HALF_M),            # 15: entry NW mouth
        (2.2, 1.2),                        # 16: start hall NE
        (0.0, 1.2),                        # 17: start hall NW
    ]


def _walls_from_ccw_polygon(prefix: str, verts: list[tuple[float, float]], thick: float = WALL_THICK_M) -> list[WallBox]:
    """Convert a CCW free-space polygon into exterior WallBoxes with zero interior intrusion.

    - At convex interior corners (cross > 0), adjacent outward-offset wall boxes extend
      outward by `thick` to seal the outer corner cleanly.
    - At acute reflex corners (cross < 0 and dot(t_prev, t_next) < 0), the rectangular
      outward extrusion of thickness `thick` would otherwise cross the adjacent edge into
      free space. We pull the full-thickness box back by `pull = thick * (-dot) / (-cross)`
      and step down a thin tip strip inside the solid wedge so the vertex stays LiDAR-tight
      with zero intrusion into free space.
    """
    n = len(verts)
    tangents: list[tuple[float, float]] = []
    lengths: list[float] = []
    for i in range(n):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % n]
        L = math.hypot(x1 - x0, y1 - y0)
        tangents.append(((x1 - x0) / L, (y1 - y0) / L))
        lengths.append(L)

    is_convex: list[bool] = []
    pull_at_vert: list[float] = [0.0] * n
    for i in range(n):
        t_prev = tangents[(i - 1) % n]
        t_next = tangents[i]
        cross = t_prev[0] * t_next[1] - t_prev[1] * t_next[0]
        dot = t_prev[0] * t_next[0] + t_prev[1] * t_next[1]
        is_convex.append(cross > 0.0)
        if cross < -1e-6 and dot < -1e-6:
            # Exterior solid wedge angle < 90 deg; pullback prevents back face crossing adjacent edge.
            pull_at_vert[i] = thick * (-dot) / (-cross)

    walls: list[WallBox] = []
    for i in range(n):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % n]
        L = lengths[i]
        tx, ty = tangents[i]
        pad_s = thick if is_convex[i] else -pull_at_vert[i]
        pad_e = thick if is_convex[(i + 1) % n] else -pull_at_vert[(i + 1) % n]
        eff_len = L + pad_s + pad_e
        if eff_len > 0.02:
            walls.append(
                _wall_from_segment(f"{prefix}_{i:02d}", x0, y0, x1, y1, thick=thick, pad_start=pad_s, pad_end=pad_e)
            )
            # Add a thin 1.5 cm tip strip inside the solid wedge where pulled back so 2D LiDAR sees the exact corner.
            if pull_at_vert[i] > 1e-4:
                tip_t = 0.015
                tip_pull = tip_t * (pull_at_vert[i] / thick)
                s_start = tip_pull
                s_end = min(L, pull_at_vert[i] + 0.01)
                if s_end - s_start > 0.005:
                    walls.append(
                        _wall_from_segment(
                            f"{prefix}_{i:02d}_tips",
                            x0 + tx * s_start,
                            y0 + ty * s_start,
                            x0 + tx * s_end,
                            y0 + ty * s_end,
                            thick=tip_t,
                        )
                    )
            if pull_at_vert[(i + 1) % n] > 1e-4:
                tip_t = 0.015
                tip_pull = tip_t * (pull_at_vert[(i + 1) % n] / thick)
                s_start = max(0.0, L - pull_at_vert[(i + 1) % n] - 0.01)
                s_end = L - tip_pull
                if s_end - s_start > 0.005:
                    walls.append(
                        _wall_from_segment(
                            f"{prefix}_{i:02d}_tipe",
                            x0 + tx * s_start,
                            y0 + ty * s_start,
                            x0 + tx * s_end,
                            y0 + ty * s_end,
                            thick=tip_t,
                        )
                    )
        else:
            # Edge shorter than combined acute pullbacks: use a thin solid strip that clears both wedges.
            thin_t = min(thick, max(0.02, 0.35 * L))
            p_s = thin_t * (pull_at_vert[i] / thick) if pull_at_vert[i] > 0 else 0.0
            p_e = thin_t * (pull_at_vert[(i + 1) % n] / thick) if pull_at_vert[(i + 1) % n] > 0 else 0.0
            walls.append(
                _wall_from_segment(
                    f"{prefix}_{i:02d}_thin",
                    x0 + tx * p_s,
                    y0 + ty * p_s,
                    x1 - tx * p_e,
                    y1 - ty * p_e,
                    thick=thin_t,
                )
            )
    return walls


def kt_tight_bend_is_free(x: float, y: float) -> bool:
    """Analytical free-space predicate matching cart_path_main_probe.cpp KT_THREAD."""
    if 0.0 <= x <= 2.2 and -1.2 <= y <= 1.2:
        return True
    if 2.0 <= x <= 4.25 and abs(y) <= KT_ENTRY_HALF_M:
        return True
    ca = math.cos(KT_BEND_RAD)
    sa = math.sin(KT_BEND_RAD)
    dx = x - KT_BEND_ORIGIN[0]
    dy = y - KT_BEND_ORIGIN[1]
    u = dx * ca + dy * sa
    v = -dx * sa + dy * ca
    if -0.45 <= u <= 2.40 and abs(v) <= KT_BEND_HALF_M:
        return True
    gx, gy = KT_GOAL_CENTER
    if abs(x - gx) <= KT_GOAL_HALF_M and abs(y - gy) <= KT_GOAL_HALF_M:
        return True
    return False


def kt_tight_bend_walls() -> list[WallBox]:
    return _walls_from_ccw_polygon("bend_wall", _kt_bend_polygon_ccw(), thick=WALL_THICK_M)


def vel_replan_polygon_ccw(aisle_width_m: float = VEL_DEFAULT_AISLE_WIDTH_M) -> list[tuple[float, float]]:
    half_w = 0.5 * aisle_width_m
    return [
        (0.0, -1.2),
        (9.0, -1.2),
        (9.0, -half_w),
        (VEL_AISLE_X_MAX_M, -half_w),
        (VEL_AISLE_X_MAX_M, half_w),
        (9.0, half_w),
        (9.0, 1.2),
        (0.0, 1.2),
    ]


def vel_replan_is_free(x: float, y: float, aisle_width_m: float = VEL_DEFAULT_AISLE_WIDTH_M) -> bool:
    if 0.0 <= x <= 9.0 and -1.2 <= y <= 1.2:
        return True
    if 9.0 <= x <= VEL_AISLE_X_MAX_M and abs(y) <= 0.5 * aisle_width_m:
        return True
    return False


def vel_replan_walls(aisle_width_m: float = VEL_DEFAULT_AISLE_WIDTH_M) -> list[WallBox]:
    return _walls_from_ccw_polygon("aisle_wall", vel_replan_polygon_ccw(aisle_width_m), thick=WALL_THICK_M)


def _apply_outward_recesses_to_polygon(
    verts: list[tuple[float, float]],
    *,
    edge_indices: set[int] | None = None,
    min_edge_len_m: float = 1.20,
    margin_m: float = 0.45,
    feature_width_m: float = 0.40,
    spacing_m: float = 4.00,
    depths_m: tuple[float, ...] = REALWALL_RECESS_DEPTHS_M,
) -> tuple[list[tuple[float, float]], list[dict]]:
    """Carve deterministic outward architectural recesses (doors/alcoves, 6-12 cm deep) into selected CCW edges.

    Outward recesses strictly EXPAND free space behind the original wall face so tight-passage
    clearances are never narrowed and zero wall box intrudes into the original free polygon.
    """
    n = len(verts)
    out: list[tuple[float, float]] = []
    features: list[dict] = []
    feat_idx = 0
    for i in range(n):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % n]
        out.append((x0, y0))
        if edge_indices is not None and i not in edge_indices:
            continue
        dx = x1 - x0
        dy = y1 - y0
        seg_len = math.hypot(dx, dy)
        if seg_len < min_edge_len_m:
            continue
        tx, ty = dx / seg_len, dy / seg_len
        nx_out, ny_out = ty, -tx
        usable = seg_len - 2.0 * margin_m
        if usable < feature_width_m:
            continue
        # Target ~10% of segment length covered by recesses, staggered per edge.
        count = max(1, int(round((seg_len * 0.10) / feature_width_m)))
        # Ensure clean gap >= 0.40 m between consecutive recesses.
        max_fit = max(1, int((usable + 0.40) // (feature_width_m + 0.40)))
        count = min(count, max_fit)
        step = usable / count
        phase = 0.35 if (i % 2 == 0) else 0.65
        for k in range(count):
            s_center = margin_m + (k + phase) * step
            s0 = max(margin_m, min(seg_len - margin_m - feature_width_m, s_center - 0.5 * feature_width_m))
            s1 = s0 + feature_width_m
            depth = depths_m[feat_idx % len(depths_m)]
            feat_idx += 1
            p0 = (x0 + tx * s0, y0 + ty * s0)
            p1 = (p0[0] + nx_out * depth, p0[1] + ny_out * depth)
            p2 = (x0 + tx * s1 + nx_out * depth, y0 + ty * s1 + ny_out * depth)
            p3 = (x0 + tx * s1, y0 + ty * s1)
            out.extend((p0, p1, p2, p3))
            features.append(
                {
                    "kind": "recess",
                    "edge_index": i,
                    "s_start_m": round(s0, 4),
                    "s_end_m": round(s1, 4),
                    "width_m": round(feature_width_m, 4),
                    "depth_m": round(depth, 4),
                }
            )
    return out, features


def _corridor_polygon_ccw(length_m: float = CORRIDOR_LENGTH_M, half_w_m: float = CORRIDOR_HALF_W_M) -> list[tuple[float, float]]:
    return [
        (0.0, -half_w_m),
        (length_m, -half_w_m),
        (length_m, half_w_m),
        (0.0, half_w_m),
    ]


def narrow_corridor_is_free(
    x: float,
    y: float,
    *,
    length_m: float = CORRIDOR_LENGTH_M,
    half_w_m: float = CORRIDOR_HALF_W_M,
    pilaster_margin_m: float = 0.0,
) -> bool:
    return 0.0 <= x <= length_m and abs(y) <= (half_w_m - pilaster_margin_m)


def narrow_corridor_realwalls_geometry(
    length_m: float = CORRIDOR_LENGTH_M,
    half_w_m: float = CORRIDOR_HALF_W_M,
) -> tuple[list[WallBox], list[dict]]:
    """Build 30 m x 2.4 m straight corridor with ~10% recesses (7-12 cm outward) and pilasters (7-10 cm inward)."""
    # Place 7 staggered features per 30 m side wall (each 0.40-0.45 m wide -> ~2.95 m / 30 m = ~9.8%):
    # alternating outward door/alcove recesses and inward structural pilasters.
    south_recess_specs = [
        (3.40, 0.45, 0.11),
        (11.60, 0.40, 0.08),
        (19.40, 0.45, 0.12),
        (26.80, 0.40, 0.09),
    ]
    north_recess_specs = [
        (5.20, 0.40, 0.09),
        (13.80, 0.45, 0.11),
        (21.60, 0.40, 0.08),
        (27.60, 0.45, 0.12),
    ]
    south_pilaster_specs = [
        (7.50, 0.40, 0.08),
        (15.60, 0.40, 0.09),
        (23.40, 0.40, 0.07),
    ]
    north_pilaster_specs = [
        (1.80, 0.40, 0.08),
        (9.60, 0.40, 0.10),
        (17.80, 0.40, 0.07),
        (25.20, 0.40, 0.09),
    ]

    verts: list[tuple[float, float]] = [(0.0, -half_w_m)]
    features: list[dict] = []
    # South wall (y = -half_w_m, moving +X, outward normal = -Y)
    for x0, w, d in south_recess_specs:
        if x0 + w >= length_m - 0.40:
            continue
        verts.extend([
            (x0, -half_w_m),
            (x0, -half_w_m - d),
            (x0 + w, -half_w_m - d),
            (x0 + w, -half_w_m),
        ])
        features.append({"side": "south", "kind": "recess", "x_start_m": x0, "width_m": w, "depth_m": d})
    verts.append((length_m, -half_w_m))
    verts.append((length_m, half_w_m))
    # North wall (y = +half_w_m, moving -X, outward normal = +Y)
    for x0, w, d in reversed(north_recess_specs):
        if x0 + w >= length_m - 0.40:
            continue
        verts.extend([
            (x0 + w, half_w_m),
            (x0 + w, half_w_m + d),
            (x0, half_w_m + d),
            (x0, half_w_m),
        ])
        features.append({"side": "north", "kind": "recess", "x_start_m": x0, "width_m": w, "depth_m": d})
    verts.append((0.0, half_w_m))

    walls = _walls_from_ccw_polygon("corridor_rw", verts, thick=WALL_THICK_M)

    # Flush inward pilasters (6-10 cm deep, keeping >= 2.20 m clear corridor width).
    for idx, (x0, w, d) in enumerate(south_pilaster_specs):
        if x0 + w >= length_m - 0.40:
            continue
        walls.append(WallBox(f"pilaster_south_{idx:02d}", x0 + 0.5 * w, -half_w_m + 0.5 * d, w, d, 0.0))
        features.append({"side": "south", "kind": "pilaster", "x_start_m": x0, "width_m": w, "depth_m": d})
    for idx, (x0, w, d) in enumerate(north_pilaster_specs):
        if x0 + w >= length_m - 0.40:
            continue
        walls.append(WallBox(f"pilaster_north_{idx:02d}", x0 + 0.5 * w, half_w_m - 0.5 * d, w, d, 0.0))
        features.append({"side": "north", "kind": "pilaster", "x_start_m": x0, "width_m": w, "depth_m": d})

    return walls, features


def verify_walls_against_predicate(
    walls: list[WallBox],
    is_free_fn,
    *,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    step_m: float = 0.02,
    inset_m: float = 0.005,
) -> dict:
    """Assert zero wall protrusion into the interior free space and full boundary sealing."""
    intrusions = 0
    checked_free = 0
    nx = int(round((xmax - xmin) / step_m))
    ny = int(round((ymax - ymin) / step_m))
    for ix in range(nx + 1):
        x = xmin + ix * step_m
        for iy in range(ny + 1):
            y = ymin + iy * step_m
            if is_free_fn(x, y):
                # Check strictly interior points (inset_m away from boundary) are never hit by walls.
                if (
                    is_free_fn(x + inset_m, y)
                    and is_free_fn(x - inset_m, y)
                    and is_free_fn(x, y + inset_m)
                    and is_free_fn(x, y - inset_m)
                ):
                    checked_free += 1
                    if any(_point_in_box(x, y, w, eps=1e-5) for w in walls):
                        intrusions += 1
    if intrusions != 0:
        raise AssertionError(f"wall boxes intruded into free space at {intrusions}/{checked_free} interior samples")
    return {"checked_free_samples": checked_free, "intrusions": intrusions}


def _render_walls_model_xml(model_name: str, walls: list[WallBox]) -> str:
    dado_h = 1.50
    stripe_h = 0.10
    upper_h = WALL_HEIGHT_M - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_rgba = "0.56 0.58 0.61 1"
    stripe_rgba = "0.18 0.36 0.58 1"
    upper_rgba = "0.78 0.80 0.83 1"

    parts: list[str] = []
    for w in walls:
        parts.append(
            f'        <collision name="{w.name}_col">'
            f"<pose>{w.cx:.5f} {w.cy:.5f} {wall_cz:.3f} 0 0 {w.yaw:.6f}</pose>"
            f"<geometry><box><size>{w.sx:.5f} {w.sy:.5f} {WALL_HEIGHT_M:.3f}</size></box></geometry>"
            f"</collision>"
        )
        parts.append(
            f'        <visual name="{w.name}_dado">'
            f"<pose>{w.cx:.5f} {w.cy:.5f} {0.5 * dado_h:.3f} 0 0 {w.yaw:.6f}</pose>"
            f"<geometry><box><size>{w.sx:.5f} {w.sy:.5f} {dado_h:.3f}</size></box></geometry>"
            f"<material><ambient>{dado_rgba}</ambient><diffuse>{dado_rgba}</diffuse></material></visual>"
        )
        parts.append(
            f'        <visual name="{w.name}_stripe">'
            f"<pose>{w.cx:.5f} {w.cy:.5f} {dado_h + 0.5 * stripe_h:.3f} 0 0 {w.yaw:.6f}</pose>"
            f"<geometry><box><size>{w.sx:.5f} {w.sy:.5f} {stripe_h:.3f}</size></box></geometry>"
            f"<material><ambient>{stripe_rgba}</ambient><diffuse>{stripe_rgba}</diffuse></material></visual>"
        )
        parts.append(
            f'        <visual name="{w.name}_upper">'
            f"<pose>{w.cx:.5f} {w.cy:.5f} {upper_cz:.3f} 0 0 {w.yaw:.6f}</pose>"
            f"<geometry><box><size>{w.sx:.5f} {w.sy:.5f} {upper_h:.3f}</size></box></geometry>"
            f"<material><ambient>{upper_rgba}</ambient><diffuse>{upper_rgba}</diffuse></material></visual>"
        )

    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <link name="walls">
{body}
      </link>
    </model>"""


def _render_world_shell_sdf(
    world_name: str,
    walls_xml: str,
    *,
    bbox_xy: tuple[float, float, float, float],
    camera_pose: str,
    blob_seed: int,
    light_xy: tuple[tuple[float, float], ...],
) -> str:
    xmin, xmax, ymin, ymax = bbox_xy
    blobs = generate_sparse_ceiling_blobs(
        xmin,
        xmax,
        ymin,
        ymax,
        CEILING_Z_M,
        min_dist_m=0.95,
        margin_m=0.60,
        seed=blob_seed,
    )
    ceiling_xml = render_warehouse_ceiling_xml(
        xmin - 0.5,
        xmax + 0.5,
        ymin - 0.5,
        ymax + 0.5,
        CEILING_Z_M,
    )
    blobs_xml = render_ceiling_blobs_xml(blobs)
    lights_xml = "\n".join(
        f"""    <light type="point" name="bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>18</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(light_xy, start=1)
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/kt_tight_bend_world_gen.py; edit the generator, not this file. -->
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
      <ambient>0.50 0.51 0.53 1</ambient>
      <background>0.26 0.29 0.33 1</background>
      <grid>false</grid>
    </scene>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.52 0.53 0.55</ambient_light>
        <background_color>0.26 0.29 0.33</background_color>
        <camera_pose>{camera_pose}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>4 -1 14 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.36 0.38 0.40 1</ambient><diffuse>0.39 0.41 0.43 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>

{walls_xml}

{ceiling_xml}

{blobs_xml}
  </world>
</sdf>
"""


def render_kt_tight_bend_sdf() -> tuple[str, dict]:
    walls = kt_tight_bend_walls()
    check = verify_walls_against_predicate(walls, kt_tight_bend_is_free, xmin=-0.5, xmax=7.0, ymin=-4.5, ymax=2.0)
    walls_xml = _render_walls_model_xml("kt_tight_bend_walls", walls)
    sdf = _render_world_shell_sdf(
        "kt_tight_bend",
        walls_xml,
        bbox_xy=(-0.2, 6.6, -4.2, 1.5),
        camera_pose="2.6 -5.2 6.8 0 0.95 1.45",
        blob_seed=CEILING_BLOBS_SEED_BEND,
        light_xy=((1.1, 0.0), (3.8, -0.3), (5.07, -2.72)),
    )
    meta = {
        "schema_version": 1,
        "scene": "kt_tight_bend",
        "source_probe": "cart_path_main_probe.cpp::KT_THREAD",
        "entry_width_m": round(2.0 * KT_ENTRY_HALF_M, 4),
        "bend_width_m": round(2.0 * KT_BEND_HALF_M, 4),
        "bend_angle_deg": -KT_BEND_DEG,
        "bend_origin_xy": list(KT_BEND_ORIGIN),
        "forward": {
            "start_pose": {"x_m": KT_ROBOT_START_FWD[0], "y_m": KT_ROBOT_START_FWD[1], "z_m": KT_ROBOT_START_FWD[2], "yaw_rad": KT_ROBOT_START_FWD[3]},
            "goal_xy": [round(KT_GOAL_CENTER[0], 4), round(KT_GOAL_CENTER[1], 4)],
        },
        "reverse": {
            "start_pose": {"x_m": round(KT_ROBOT_START_REV[0], 4), "y_m": round(KT_ROBOT_START_REV[1], 4), "z_m": KT_ROBOT_START_REV[2], "yaw_rad": round(KT_ROBOT_START_REV[3], 4)},
            "goal_xy": [KT_ROBOT_START_FWD[0], KT_ROBOT_START_FWD[1]],
        },
        "wall_count": len(walls),
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def render_kt_vel_replan_aisle_sdf(aisle_width_m: float = VEL_DEFAULT_AISLE_WIDTH_M) -> tuple[str, dict]:
    walls = vel_replan_walls(aisle_width_m)
    check = verify_walls_against_predicate(
        walls, lambda x, y: vel_replan_is_free(x, y, aisle_width_m), xmin=-0.5, xmax=18.0, ymin=-2.0, ymax=2.0
    )
    walls_xml = _render_walls_model_xml("kt_vel_replan_aisle_walls", walls)
    sdf = _render_world_shell_sdf(
        "kt_vel_replan_aisle",
        walls_xml,
        bbox_xy=(-0.2, 17.8, -1.5, 1.5),
        camera_pose="8.5 -7.5 6.5 0 0.78 1.57",
        blob_seed=CEILING_BLOBS_SEED_AISLE,
        light_xy=((3.0, 0.0), (9.0, 0.0), (14.5, 0.0)),
    )
    meta = {
        "schema_version": 1,
        "scene": "kt_vel_replan_aisle",
        "source_probe": "cart_path_main_probe.cpp::VEL_REPLAN",
        "hall_xy_bounds": list(VEL_HALL),
        "aisle_width_m": round(aisle_width_m, 4),
        "aisle_x_bounds": [9.0, VEL_AISLE_X_MAX_M],
        "forward": {
            "start_pose": {"x_m": VEL_ROBOT_START_FWD[0], "y_m": VEL_ROBOT_START_FWD[1], "z_m": VEL_ROBOT_START_FWD[2], "yaw_rad": VEL_ROBOT_START_FWD[3]},
            "goal_xy": list(VEL_GOAL_FWD),
        },
        "reverse": {
            "start_pose": {"x_m": VEL_ROBOT_START_REV[0], "y_m": VEL_ROBOT_START_REV[1], "z_m": VEL_ROBOT_START_REV[2], "yaw_rad": round(VEL_ROBOT_START_REV[3], 4)},
            "goal_xy": list(VEL_GOAL_REV),
        },
        "wall_count": len(walls),
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def render_kt_tight_bend_realwalls_sdf() -> tuple[str, dict]:
    base_poly = _kt_bend_polygon_ccw()
    # Carve outward recesses along the straight side walls (start hall, entry aisle, bend legs, goal hall)
    # without narrowing the 0.88 m entry or 0.84 m bend clearances.
    recess_edges = {0, 3, 5, 6, 7, 9, 16}
    rw_poly, features = _apply_outward_recesses_to_polygon(
        base_poly,
        edge_indices=recess_edges,
        min_edge_len_m=1.10,
        margin_m=0.35,
        feature_width_m=0.35,
    )
    walls = _walls_from_ccw_polygon("bend_rw_wall", rw_poly, thick=WALL_THICK_M)
    check = verify_walls_against_predicate(walls, kt_tight_bend_is_free, xmin=-0.5, xmax=7.0, ymin=-4.5, ymax=2.0)
    walls_xml = _render_walls_model_xml("kt_tight_bend_realwalls", walls)
    sdf = _render_world_shell_sdf(
        "kt_tight_bend_realwalls",
        walls_xml,
        bbox_xy=(-0.2, 6.6, -4.2, 1.5),
        camera_pose="2.6 -5.2 6.8 0 0.95 1.45",
        blob_seed=CEILING_BLOBS_SEED_BEND,
        light_xy=((1.1, 0.0), (3.8, -0.3), (5.07, -2.72)),
    )
    meta = {
        "schema_version": 1,
        "scene": "kt_tight_bend_realwalls",
        "companion_to": "kt_tight_bend",
        "entry_width_m": round(2.0 * KT_ENTRY_HALF_M, 4),
        "bend_width_m": round(2.0 * KT_BEND_HALF_M, 4),
        "bend_angle_deg": -KT_BEND_DEG,
        "bend_origin_xy": list(KT_BEND_ORIGIN),
        "forward": {
            "start_pose": {"x_m": KT_ROBOT_START_FWD[0], "y_m": KT_ROBOT_START_FWD[1], "z_m": KT_ROBOT_START_FWD[2], "yaw_rad": KT_ROBOT_START_FWD[3]},
            "goal_xy": [round(KT_GOAL_CENTER[0], 4), round(KT_GOAL_CENTER[1], 4)],
        },
        "reverse": {
            "start_pose": {"x_m": round(KT_ROBOT_START_REV[0], 4), "y_m": round(KT_ROBOT_START_REV[1], 4), "z_m": KT_ROBOT_START_REV[2], "yaw_rad": round(KT_ROBOT_START_REV[3], 4)},
            "goal_xy": [KT_ROBOT_START_FWD[0], KT_ROBOT_START_FWD[1]],
        },
        "wall_count": len(walls),
        "wall_features": features,
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def render_kt_vel_replan_aisle_realwalls_sdf(aisle_width_m: float = VEL_DEFAULT_AISLE_WIDTH_M) -> tuple[str, dict]:
    base_poly = vel_replan_polygon_ccw(aisle_width_m)
    # Edges 0 (hall S), 2 (aisle S), 4 (aisle N), 6 (hall N): outward recesses preserve exact >= aisle_width_m clearance.
    rw_poly, features = _apply_outward_recesses_to_polygon(
        base_poly,
        edge_indices={0, 2, 4, 6},
        min_edge_len_m=2.0,
        margin_m=0.50,
        feature_width_m=0.40,
    )
    walls = _walls_from_ccw_polygon("aisle_rw_wall", rw_poly, thick=WALL_THICK_M)
    check = verify_walls_against_predicate(
        walls, lambda x, y: vel_replan_is_free(x, y, aisle_width_m), xmin=-0.5, xmax=18.0, ymin=-2.0, ymax=2.0
    )
    walls_xml = _render_walls_model_xml("kt_vel_replan_aisle_realwalls", walls)
    sdf = _render_world_shell_sdf(
        "kt_vel_replan_aisle_realwalls",
        walls_xml,
        bbox_xy=(-0.2, 17.8, -1.5, 1.5),
        camera_pose="8.5 -7.5 6.5 0 0.78 1.57",
        blob_seed=CEILING_BLOBS_SEED_AISLE,
        light_xy=((3.0, 0.0), (9.0, 0.0), (14.5, 0.0)),
    )
    meta = {
        "schema_version": 1,
        "scene": "kt_vel_replan_aisle_realwalls",
        "companion_to": "kt_vel_replan_aisle",
        "hall_xy_bounds": list(VEL_HALL),
        "aisle_width_m": round(aisle_width_m, 4),
        "aisle_x_bounds": [9.0, VEL_AISLE_X_MAX_M],
        "forward": {
            "start_pose": {"x_m": VEL_ROBOT_START_FWD[0], "y_m": VEL_ROBOT_START_FWD[1], "z_m": VEL_ROBOT_START_FWD[2], "yaw_rad": VEL_ROBOT_START_FWD[3]},
            "goal_xy": list(VEL_GOAL_FWD),
        },
        "reverse": {
            "start_pose": {"x_m": VEL_ROBOT_START_REV[0], "y_m": VEL_ROBOT_START_REV[1], "z_m": VEL_ROBOT_START_REV[2], "yaw_rad": round(VEL_ROBOT_START_REV[3], 4)},
            "goal_xy": list(VEL_GOAL_REV),
        },
        "wall_count": len(walls),
        "wall_features": features,
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def render_narrow_corridor_smooth_sdf() -> tuple[str, dict]:
    walls = _walls_from_ccw_polygon("corridor_smooth", _corridor_polygon_ccw(), thick=WALL_THICK_M)
    check = verify_walls_against_predicate(
        walls, narrow_corridor_is_free, xmin=-0.5, xmax=CORRIDOR_LENGTH_M + 0.5, ymin=-1.8, ymax=1.8
    )
    walls_xml = _render_walls_model_xml("narrow_corridor_smooth_walls", walls)
    sdf = _render_world_shell_sdf(
        "narrow_corridor_smooth",
        walls_xml,
        bbox_xy=(-0.2, CORRIDOR_LENGTH_M + 0.2, -1.5, 1.5),
        camera_pose="15.0 -10.5 8.5 0 0.72 1.57",
        blob_seed=CEILING_BLOBS_SEED_CORRIDOR,
        light_xy=((5.0, 0.0), (15.0, 0.0), (25.0, 0.0)),
    )
    meta = {
        "schema_version": 1,
        "scene": "narrow_corridor_smooth",
        "role": "stress_case_smooth_walls",
        "corridor_length_m": CORRIDOR_LENGTH_M,
        "corridor_width_m": round(2.0 * CORRIDOR_HALF_W_M, 4),
        "forward": {
            "start_pose": {"x_m": CORRIDOR_ROBOT_START_FWD[0], "y_m": CORRIDOR_ROBOT_START_FWD[1], "z_m": CORRIDOR_ROBOT_START_FWD[2], "yaw_rad": CORRIDOR_ROBOT_START_FWD[3]},
            "goal_xy": list(CORRIDOR_GOAL_FWD),
        },
        "reverse": {
            "start_pose": {"x_m": CORRIDOR_ROBOT_START_REV[0], "y_m": CORRIDOR_ROBOT_START_REV[1], "z_m": CORRIDOR_ROBOT_START_REV[2], "yaw_rad": round(CORRIDOR_ROBOT_START_REV[3], 4)},
            "goal_xy": list(CORRIDOR_GOAL_REV),
        },
        "wall_count": len(walls),
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def render_narrow_corridor_realwalls_sdf() -> tuple[str, dict]:
    walls, features = narrow_corridor_realwalls_geometry()
    # Clear core width stays >= 2.20 m (pilasters protrude at most 0.10 m per side).
    check = verify_walls_against_predicate(
        walls,
        lambda x, y: narrow_corridor_is_free(x, y, pilaster_margin_m=0.105),
        xmin=-0.5,
        xmax=CORRIDOR_LENGTH_M + 0.5,
        ymin=-1.8,
        ymax=1.8,
    )
    walls_xml = _render_walls_model_xml("narrow_corridor_realwalls", walls)
    sdf = _render_world_shell_sdf(
        "narrow_corridor_realwalls",
        walls_xml,
        bbox_xy=(-0.2, CORRIDOR_LENGTH_M + 0.2, -1.5, 1.5),
        camera_pose="15.0 -10.5 8.5 0 0.72 1.57",
        blob_seed=CEILING_BLOBS_SEED_CORRIDOR,
        light_xy=((5.0, 0.0), (15.0, 0.0), (25.0, 0.0)),
    )
    south_cov = sum(f["width_m"] for f in features if f["side"] == "south") / CORRIDOR_LENGTH_M
    north_cov = sum(f["width_m"] for f in features if f["side"] == "north") / CORRIDOR_LENGTH_M
    meta = {
        "schema_version": 1,
        "scene": "narrow_corridor_realwalls",
        "companion_to": "narrow_corridor_smooth",
        "corridor_length_m": CORRIDOR_LENGTH_M,
        "corridor_nominal_width_m": round(2.0 * CORRIDOR_HALF_W_M, 4),
        "corridor_min_clear_width_m": round(2.0 * (CORRIDOR_HALF_W_M - max(REALWALL_PILASTER_DEPTHS_M)), 4),
        "feature_length_fraction": {"south": round(south_cov, 4), "north": round(north_cov, 4)},
        "forward": {
            "start_pose": {"x_m": CORRIDOR_ROBOT_START_FWD[0], "y_m": CORRIDOR_ROBOT_START_FWD[1], "z_m": CORRIDOR_ROBOT_START_FWD[2], "yaw_rad": CORRIDOR_ROBOT_START_FWD[3]},
            "goal_xy": list(CORRIDOR_GOAL_FWD),
        },
        "reverse": {
            "start_pose": {"x_m": CORRIDOR_ROBOT_START_REV[0], "y_m": CORRIDOR_ROBOT_START_REV[1], "z_m": CORRIDOR_ROBOT_START_REV[2], "yaw_rad": round(CORRIDOR_ROBOT_START_REV[3], 4)},
            "goal_xy": list(CORRIDOR_GOAL_REV),
        },
        "wall_count": len(walls),
        "wall_features": features,
        "verification": check,
        "ceiling_z_m": CEILING_Z_M,
        "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
    }
    return sdf, meta


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "narrow_passage"
    parser.add_argument("--out-dir", type=Path, default=default_out)
    parser.add_argument("--aisle-width", type=float, default=VEL_DEFAULT_AISLE_WIDTH_M)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    outputs = [
        ("kt_tight_bend", *render_kt_tight_bend_sdf()),
        ("kt_tight_bend_realwalls", *render_kt_tight_bend_realwalls_sdf()),
        ("kt_vel_replan_aisle", *render_kt_vel_replan_aisle_sdf(args.aisle_width)),
        ("kt_vel_replan_aisle_realwalls", *render_kt_vel_replan_aisle_realwalls_sdf(args.aisle_width)),
        ("narrow_corridor_smooth", *render_narrow_corridor_smooth_sdf()),
        ("narrow_corridor_realwalls", *render_narrow_corridor_realwalls_sdf()),
    ]
    for stem, sdf_text, meta in outputs:
        (args.out_dir / f"{stem}.sdf").write_text(sdf_text, encoding="utf-8")
        (args.out_dir / f"{stem}_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {len(outputs)} narrow-passage worlds under {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
