#!/usr/bin/env python3
"""Generator for worlds/warehouse/mega_distribution_center.sdf (64 m x 44 m x 10.0 m).

Builds a large, modern high-bay distribution center featuring:
- Polished light-grey concrete floor with expansion seams, a 9 m wide central
  cross-aisle highway, perimeter AMR drive loop, pedestrian walkway, and marked
  rolltainer/dock staging zones.
- 13 long 4-tier high-bay pallet rack rows (6.8 m tall) with vibrant cobalt-blue
  steel uprights, galvanized diagonal Z-bracing, bright crimson-red horizontal
  load beams, and dense shrink-wrapped white/light-grey master pallet stacks
  accented with brown and amber shipping cartons.
- 4 large ribbed roller-shutter loading dock bays (BAY 1..BAY 4) along the east
  far wall with dock status lights, bumpers, and guard bollards, plus a yellow
  counterbalance forklift actively carrying a shrink-wrapped pallet on the dock
  apron.
- Dedicated north-west rolltainer staging yard with 6 staged steel rolltainers,
  manual pallet jacks, and staged outbound pallets.
- High-bay dark steel roof trusses with long parallel rows of glowing linear LED
  light strips, plus 2 offline animated 3D human warehouse workers.

Zero external dependencies (Python stdlib only). 100% offline (--network=none)
and primitive-only collisions for high GPU RTF.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

_GEN_DIR = str(Path(__file__).resolve().parent)
if _GEN_DIR not in sys.path:
    sys.path.insert(0, _GEN_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from warehouse_props_lib import (  # noqa: E402
    col_box_xml,
    col_cyl_xml,
    render_electrical_cabinet_parts,
    render_gui_block_xml,
    render_human_worker_xml,
    render_pallet_jack_xml,
    render_staged_rolltainer_xml,
    vis_box_xml,
    vis_cyl_xml,
)

# 64 m (X) x 44 m (Y) x 10.0 m (Z) modern high-bay distribution center.
HALL_X_MIN_M = -22.0
HALL_X_MAX_M = 42.0
HALL_Y_MIN_M = -22.0
HALL_Y_MAX_M = 22.0
WALL_HEIGHT_M = 10.0
WALL_THICK_M = 0.28
CEILING_Z_M = 8.40
CEILING_BLOBS_SEED = 20261217
CEILING_BLOB_MIN_DIST_M = 1.70
CEILING_BLOB_MARGIN_M = 0.75

# Open central cross-aisle spawn pose (>= 4.0 m clear in every direction).
ROBOT_SPAWN_POSE = (0.0, 0.0, 0.02, 0.0)

# High-bay rack geometry: 4 bays x 3.40 m = 13.60 m long along Y, 1.70 m wide along X, 6.80 m tall.
RACK_NUM_BAYS = 4
RACK_BAY_LEN_M = 3.40
RACK_TOTAL_LEN_M = RACK_NUM_BAYS * RACK_BAY_LEN_M  # 13.60 m
RACK_WIDTH_X_M = 1.70
RACK_HEIGHT_M = 6.80
RACK_TIER_ZS: tuple[float, ...] = (1.65, 3.30, 4.95, 6.55)

# Rack rows perpendicular to central highway (pitch = 6.20 m -> 4.50 m wide drivable aisles!).
SOUTH_RACK_XS: tuple[float, ...] = (-10.5, -4.3, 1.9, 8.1, 14.3, 20.5, 26.7)
NORTH_RACK_XS: tuple[float, ...] = (-4.3, 1.9, 8.1, 14.3, 20.5, 26.7)
SOUTH_RACK_CY = -11.70  # spans Y in [-18.50, -4.90] -> 4.90 m south of center, 3.50 m perimeter lane
NORTH_RACK_CY = 11.70   # spans Y in [+4.90, +18.50] -> 4.90 m north of center, 3.50 m perimeter lane

DOCK_BAY_YS: tuple[tuple[int, float, bool], ...] = (
    (1, -14.2, False),
    (2, -4.6, True),
    (3, 4.6, True),
    (4, 14.2, False),
)

FORKLIFT_POSE = (31.8, -1.6, 0.38)
ROLLTAINER_POSES: tuple[tuple[float, float, float], ...] = (
    (-18.6, 9.2, 0.0),
    (-18.6, 11.0, 0.0),
    (-18.6, 12.8, 0.0),
    (-15.2, 9.2, 0.0),
    (-15.2, 11.0, 0.0),
    (-15.2, 12.8, 0.0),
)

WALKER_WAYPOINTS: tuple[tuple[float, float, float], ...] = (
    (7.5, 2.95, 2.0),
    (26.0, 2.95, 2.5),
    (26.0, 2.40, 1.0),
    (-12.0, 2.40, 1.5),
    (-12.0, 2.95, 1.0),
)
DOCK_WORKER_POSE = (35.8, 8.6, 0.0, -2.35)


def _render_highbay_pallet_parts(
    prefix: str,
    px: float,
    py: float,
    base_z: float,
    sx: float,
    sy: float,
    variant: int,
) -> list[str]:
    """Wooden Euro-pallet loaded with shrink-wrapped white/grey master stacks or warm shipping cartons (Ref 3)."""
    wood = "0.63 0.47 0.26 1"
    wrap_a = "0.87 0.89 0.91 1"
    wrap_b = "0.78 0.81 0.85 1"
    band_grey = "0.60 0.64 0.69 1"
    kraft_brown = "0.70 0.52 0.30 1"
    amber_box = "0.85 0.66 0.22 1"

    pal_h = 0.13
    top_z = base_z + pal_h
    parts: list[str] = [
        vis_box_xml(f"{prefix}_pal", px, py, base_z + 0.5 * pal_h, sx, sy, pal_h, wood),
    ]

    v = variant % 8
    if v in (0, 1, 2, 3, 4):
        # Signature Ref 3 shrink-wrapped white/light-grey master pallet load with tier seam.
        h_tot = 1.06 if (v % 2 == 0) else 0.94
        col = wrap_a if (v != 3) else wrap_b
        parts.append(vis_box_xml(f"{prefix}_w1", px, py, top_z + 0.5 * h_tot, 0.90 * sx, 0.90 * sy, h_tot, col, spec="0.28 0.30 0.32 1"))
        parts.append(vis_box_xml(f"{prefix}_wb", px, py, top_z + 0.52 * h_tot, 0.91 * sx, 0.91 * sy, 0.05, band_grey))
    elif v in (5, 6):
        # Warm kraft brown / golden-amber master cartons accenting inner bays (Ref 3).
        col_a = kraft_brown if v == 5 else amber_box
        col_b = amber_box if v == 5 else kraft_brown
        parts.append(vis_box_xml(f"{prefix}_k0", px, py - 0.16 * sy, top_z + 0.44, 0.86 * sx, 0.54 * sy, 0.88, col_a))
        parts.append(vis_box_xml(f"{prefix}_k1", px, py + 0.24 * sy, top_z + 0.38, 0.82 * sx, 0.36 * sy, 0.76, col_b))
    else:
        # Twin side-by-side white wrapped half-loads.
        parts.append(vis_box_xml(f"{prefix}_t0", px, py - 0.23 * sy, top_z + 0.46, 0.86 * sx, 0.42 * sy, 0.92, wrap_a, spec="0.26 0.28 0.30 1"))
        parts.append(vis_box_xml(f"{prefix}_t1", px, py + 0.23 * sy, top_z + 0.38, 0.86 * sx, 0.42 * sy, 0.76, wrap_b, spec="0.26 0.28 0.30 1"))
    return parts


def _render_highbay_rack_row_xml(
    model_name: str,
    cx: float,
    cy: float,
    *,
    aisle_face_sign: float,
    seed: int,
) -> str:
    """4-tier high-bay rack (6.8 m tall) with cobalt-blue uprights, silver Z-bracing & crimson-red beams (Ref 3)."""
    cobalt_blue = "0.06 0.29 0.78 1"
    crimson_red = "0.84 0.14 0.12 1"
    silver_brace = "0.74 0.77 0.80 1"
    guard_blue = "0.05 0.22 0.62 1"

    post_w = 0.11
    half_x = 0.5 * (RACK_WIDTH_X_M - post_w)
    y_start = cy - 0.5 * RACK_TOTAL_LEN_M

    parts: list[str] = [
        col_box_xml(
            f"{model_name}_col",
            cx,
            cy,
            0.5 * RACK_HEIGHT_M,
            RACK_WIDTH_X_M + 0.20,
            RACK_TOTAL_LEN_M + 0.24,
            RACK_HEIGHT_M,
        )
    ]

    # Upright frames along Y (5 frames for 4 bays).
    for f_idx in range(RACK_NUM_BAYS + 1):
        fy = y_start + f_idx * RACK_BAY_LEN_M
        for s_tag, dx in (("w", -half_x), ("e", +half_x)):
            parts.append(
                vis_box_xml(
                    f"up_{f_idx}_{s_tag}",
                    cx + dx,
                    fy,
                    0.5 * RACK_HEIGHT_M,
                    post_w,
                    post_w,
                    RACK_HEIGHT_M,
                    cobalt_blue,
                    spec="0.30 0.32 0.38 1",
                )
            )
            parts.append(vis_box_xml(f"foot_{f_idx}_{s_tag}", cx + dx, fy, 0.16, post_w + 0.06, post_w + 0.06, 0.32, guard_blue))

        # Prominent silver galvanized horizontal + diagonal Z-bracing on the central-highway end frame (Ref 3).
        is_highway_end = (aisle_face_sign > 0.0 and f_idx == RACK_NUM_BAYS) or (aisle_face_sign < 0.0 and f_idx == 0)
        if is_highway_end or f_idx in (0, RACK_NUM_BAYS):
            for b_i, bz in enumerate((0.40, 1.65, 3.30, 4.95, 6.55)):
                parts.append(vis_box_xml(f"hb_{f_idx}_{b_i}", cx, fy, bz, RACK_WIDTH_X_M - post_w, 0.055, 0.055, silver_brace))
            diag_len = math.hypot(RACK_WIDTH_X_M - post_w, 1.55)
            diag_ang = math.atan2(1.55, RACK_WIDTH_X_M - post_w)
            for d_i, dz in enumerate((1.02, 2.48, 4.12, 5.75)):
                pitch = diag_ang if (d_i % 2 == 0) else -diag_ang
                parts.append(vis_box_xml(f"db_{f_idx}_{d_i}", cx, fy, dz, diag_len, 0.045, 0.045, silver_brace, pitch=pitch))
            if is_highway_end:
                # Heavy steel floor-bolted blue rack-end bumper rail facing the central avenue.
                by_guard = fy + aisle_face_sign * 0.14
                parts.append(vis_box_xml("end_bumper", cx, by_guard, 0.14, RACK_WIDTH_X_M + 0.12, 0.10, 0.24, cobalt_blue))
        else:
            for b_i, bz in enumerate((1.65, 3.30, 4.95)):
                parts.append(vis_box_xml(f"hb_{f_idx}_{b_i}", cx, fy, bz, RACK_WIDTH_X_M - post_w, 0.05, 0.05, silver_brace))

    # Bright crimson-red horizontal load beams on all 4 tiers.
    for t_idx, tz in enumerate(RACK_TIER_ZS):
        for s_tag, dx in (("w", -half_x), ("e", +half_x)):
            parts.append(
                vis_box_xml(
                    f"bm_{t_idx}_{s_tag}",
                    cx + dx,
                    cy,
                    tz,
                    0.08,
                    RACK_TOTAL_LEN_M,
                    0.135,
                    crimson_red,
                    spec="0.26 0.18 0.18 1",
                )
            )

    # Loaded pallets on Floor + lower 3 beam tiers (4 loaded levels, 2 pallet slots per bay).
    pallet_x = 1.48
    pallet_y = 1.42
    level_bases = (0.0,) + tuple(tz + 0.068 for tz in RACK_TIER_ZS[:3])
    for b_idx in range(RACK_NUM_BAYS):
        bay_cy = y_start + (b_idx + 0.5) * RACK_BAY_LEN_M
        for slot, dy in enumerate((-0.80, +0.80)):
            py = bay_cy + dy
            for l_idx, base_z in enumerate(level_bases):
                variant = seed * 7 + b_idx * 3 + slot * 2 + l_idx * 5
                if l_idx == 3 and (variant % 11 == 0):
                    continue
                parts.extend(
                    _render_highbay_pallet_parts(
                        f"b{b_idx}_s{slot}_l{l_idx}",
                        cx,
                        py,
                        base_z,
                        pallet_x,
                        pallet_y,
                        variant,
                    )
                )

    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <link name="rack">
{body}
      </link>
    </model>"""


def _render_loading_dock_bay_parts(bay_num: int, wall_x: float, cy: float, *, green_ready: bool) -> list[str]:
    """Large ribbed white/silver roller-shutter loading dock door + BAY sign + bumpers + bollards (Ref 3)."""
    frame_rgba = "0.24 0.27 0.31 1"
    slat_a = "0.86 0.88 0.90 1"
    slat_b = "0.78 0.81 0.84 1"
    bumper_blk = "0.12 0.13 0.15 1"
    yellow = "0.95 0.76 0.08 1"
    lamp_col = "0.14 0.90 0.28 1" if green_ready else "0.94 0.18 0.14 1"
    lamp_em = "0.12 0.82 0.24 1" if green_ready else "0.88 0.14 0.10 1"

    door_w = 4.40
    door_h = 4.50
    p = f"dock_{bay_num}"
    parts: list[str] = [
        vis_box_xml(f"{p}_jamb_s", wall_x - 0.08, cy - 0.5 * door_w - 0.12, 0.5 * door_h, 0.18, 0.24, door_h, frame_rgba),
        vis_box_xml(f"{p}_jamb_n", wall_x - 0.08, cy + 0.5 * door_w + 0.12, 0.5 * door_h, 0.18, 0.24, door_h, frame_rgba),
        vis_box_xml(f"{p}_hood", wall_x - 0.18, cy, door_h + 0.24, 0.36, door_w + 0.48, 0.48, frame_rgba),
        # Crisp BAY 1..4 overhead plaque.
        vis_box_xml(f"{p}_sign", wall_x - 0.08, cy, door_h + 0.92, 0.05, 1.95, 0.78, "1 1 1 1", tex=f"bay_{bay_num}.png", roughness=0.40),
        # Emissive red/green dock status traffic lamp.
        vis_box_xml(f"{p}_lamp_box", wall_x - 0.12, cy - 0.5 * door_w - 0.32, 3.15, 0.14, 0.22, 0.42, bumper_blk),
        vis_box_xml(f"{p}_lamp", wall_x - 0.19, cy - 0.5 * door_w - 0.32, 3.22, 0.04, 0.14, 0.14, lamp_col, emissive=lamp_em),
        # Rubber dock bumpers flanking lower dock sill.
        vis_box_xml(f"{p}_bump_s", wall_x - 0.12, cy - 0.5 * door_w + 0.18, 0.52, 0.18, 0.28, 0.96, bumper_blk),
        vis_box_xml(f"{p}_bump_n", wall_x - 0.12, cy + 0.5 * door_w - 0.18, 0.52, 0.18, 0.28, 0.96, bumper_blk),
    ]
    # Ribbed horizontal shutter panels.
    n_slats = 10
    sh = door_h / n_slats
    for i in range(n_slats):
        sz = (i + 0.5) * sh
        col = slat_a if (i % 2 == 0) else slat_b
        parts.append(vis_box_xml(f"{p}_slat_{i}", wall_x - 0.04, cy, sz, 0.07 if i % 2 == 0 else 0.05, door_w, sh - 0.02, col, spec="0.28 0.29 0.31 1"))

    # Yellow/black steel bollards flanking each bay.
    for side, dy in (("s", -0.5 * door_w - 0.42), ("n", +0.5 * door_w + 0.42)):
        bx, by = wall_x - 0.48, cy + dy
        parts.append(col_cyl_xml(f"{p}_bol_{side}_col", bx, by, 0.55, 0.095, 1.10))
        parts.append(vis_cyl_xml(f"{p}_bol_{side}_body", bx, by, 0.55, 0.095, 1.10, yellow))
        parts.append(vis_cyl_xml(f"{p}_bol_{side}_band", bx, by, 0.84, 0.099, 0.16, bumper_blk))
    return parts


def _render_building_shell_xml() -> str:
    """High-bay 10 m industrial hall shell, white ribbed walls, steel trusses, glowing linear LED strips & 4 dock bays."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_h = 2.60
    upper_h = WALL_HEIGHT_M - dado_h
    upper_cz = dado_h + 0.5 * upper_h

    dado_rgba = "0.66 0.69 0.72 1"
    upper_rgba = "0.86 0.89 0.92 1"
    col_white = "0.82 0.85 0.88 1"
    truss_dark = "0.18 0.21 0.25 1"
    led_body = "0.24 0.27 0.30 1"
    led_glow = "0.96 0.98 1.00 1"
    clerestory = "0.90 0.95 1.00 1"

    parts: list[str] = [
        col_box_xml("west_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("east_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("north_wall_col", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("south_wall_col", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
    ]

    for wname, wx, wy, lx, ly in (
        ("west", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("east", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("north", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
        ("south", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
    ):
        parts.append(vis_box_xml(f"{wname}_dado", wx, wy, 0.5 * dado_h, lx, ly, dado_h, dado_rgba))
        parts.append(vis_box_xml(f"{wname}_upper", wx, wy, upper_cz, lx, ly, upper_h, upper_rgba))

    # Perimeter structural columns + bright upper clerestory daylight windows (Ref 3).
    for idx, px in enumerate((-14.0, -4.0, 6.0, 16.0, 26.0, 36.0), start=1):
        parts.append(vis_box_xml(f"col_n_{idx}", px, HALL_Y_MAX_M - 0.22, wall_cz, 0.42, 0.42, WALL_HEIGHT_M, col_white))
        parts.append(vis_box_xml(f"col_s_{idx}", px, HALL_Y_MIN_M + 0.22, wall_cz, 0.42, 0.42, WALL_HEIGHT_M, col_white))
        parts.append(col_box_xml(f"col_n_{idx}_col", px, HALL_Y_MAX_M - 0.22, wall_cz, 0.44, 0.44, WALL_HEIGHT_M))
        parts.append(col_box_xml(f"col_s_{idx}_col", px, HALL_Y_MIN_M + 0.22, wall_cz, 0.44, 0.44, WALL_HEIGHT_M))
    for idx, py in enumerate((-18.5, -9.4, 0.0, 9.4, 18.5), start=1):
        parts.append(vis_box_xml(f"col_e_{idx}", HALL_X_MAX_M - 0.22, py, wall_cz, 0.42, 0.42, WALL_HEIGHT_M, col_white))
        parts.append(vis_box_xml(f"col_w_{idx}", HALL_X_MIN_M + 0.22, py, wall_cz, 0.42, 0.42, WALL_HEIGHT_M, col_white))

    # Bright clerestory strip glazing high on east/north/south walls (Ref 3).
    for idx, wx in enumerate((-9.0, 1.0, 11.0, 21.0, 31.0), start=1):
        parts.append(vis_box_xml(f"clere_n_{idx}", wx, HALL_Y_MAX_M - 0.04, 7.60, 7.20, 0.06, 1.35, clerestory, emissive="0.34 0.38 0.42 1"))
        parts.append(vis_box_xml(f"clere_s_{idx}", wx, HALL_Y_MIN_M + 0.04, 7.60, 7.20, 0.06, 1.35, clerestory, emissive="0.34 0.38 0.42 1"))
    parts.append(vis_box_xml("clere_e_main", HALL_X_MAX_M - 0.04, 0.0, 7.20, 0.06, 36.0, 1.25, clerestory, emissive="0.38 0.42 0.46 1"))

    # 4 large loading dock bays along east far wall (BAY 1..BAY 4).
    for bay_num, by, green_ready in DOCK_BAY_YS:
        parts.extend(_render_loading_dock_bay_parts(bay_num, HALL_X_MAX_M, by, green_ready=green_ready))

    # Electrical control cabinets on west wall.
    parts.extend(render_electrical_cabinet_parts("elec_west_1", HALL_X_MIN_M + 0.14, -6.5, facing_axis="+x", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_west_2", HALL_X_MIN_M + 0.14, 6.5, facing_axis="+x", wall_height_m=WALL_HEIGHT_M))

    # High-bay dark steel roof trusses spanning Y (open between bays so top-down cameras never clip).
    for idx, tx in enumerate((-14.0, -4.0, 6.0, 16.0, 26.0, 36.0), start=1):
        parts.append(vis_box_xml(f"truss_bot_{idx}", tx, hall_cy, 8.95, 0.22, hall_ly, 0.16, truss_dark))
        parts.append(vis_box_xml(f"truss_top_{idx}", tx, hall_cy, 9.78, 0.22, hall_ly, 0.16, truss_dark))
        for w_i, wy in enumerate((-17.0, -10.0, -3.0, 4.0, 11.0, 18.0)):
            parts.append(vis_box_xml(f"truss_web_{idx}_{w_i}", tx, wy, 9.36, 0.12, 0.12, 0.72, truss_dark))
    for idx, py in enumerate((-17.0, -10.0, -3.0, 3.0, 10.0, 17.0), start=1):
        parts.append(vis_box_xml(f"purlin_{idx}", hall_cx, py, 9.85, hall_lx, 0.12, 0.12, truss_dark))
    # Dark graphite industrial ceiling deck above the high-bay trusses (Ref 3 high-contrast LED pop).
    parts.append(vis_box_xml("roof_deck", hall_cx, hall_cy, WALL_HEIGHT_M + 0.08, hall_lx + 0.5, hall_ly + 0.5, 0.14, "0.14 0.16 0.19 1"))

    # Long parallel rows of bright glowing cool-white linear LED light strips (Ref 3 signature!).
    led_xs = (-16.0, -7.0, 2.0, 11.0, 20.0, 29.0, 37.0)
    led_ys = (-16.5, -10.5, -2.8, 2.8, 10.5, 16.5)
    for ix, lx in enumerate(led_xs):
        for iy, ly in enumerate(led_ys):
            parts.append(vis_box_xml(f"led_h_{ix}_{iy}", lx, ly, 8.86, 4.40, 0.32, 0.09, led_body))
            parts.append(vis_box_xml(f"led_g_{ix}_{iy}", lx, ly, 8.80, 4.28, 0.26, 0.03, led_glow, emissive="0.96 0.98 1.00 1"))

    body = "\n".join(parts)
    return f"""    <model name="mega_dc_shell">
      <static>true</static>
      <link name="structure">
{body}
      </link>
    </model>"""


def _render_floor_and_markings_xml() -> str:
    """Polished light-grey concrete floor, expansion joints, yellow highway lanes, crosswalks & staging bays."""
    seam_rgba = "0.44 0.47 0.50 1"
    yellow = "0.94 0.76 0.08 1"
    white = "0.92 0.93 0.94 1"
    ped_green = "0.18 0.62 0.34 1"
    outbound_blue = "0.18 0.44 0.76 1"

    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M

    parts: list[str] = [
        # Polished light-grey concrete finish (subtle reflective specular sheen matching Ref 3).
        vis_box_xml(
            "polished_floor_finish",
            hall_cx,
            hall_cy,
            0.0005,
            hall_lx,
            hall_ly,
            0.001,
            "1.00 1.00 1.00 1",
            tex="concrete_polished_floor.png",
            roughness=0.28,
            metalness=0.08,
            spec="0.38 0.40 0.42 1",
        ),
    ]

    # Concrete slab expansion joint grid every 6.0 m.
    for idx, gx in enumerate(range(-18, 42, 6), start=1):
        parts.append(vis_box_xml(f"seam_x_{idx}", float(gx), hall_cy, 0.0014, 0.035, hall_ly - 0.2, 0.0012, seam_rgba, spec="0.06 0.06 0.06 1"))
    for idx, gy in enumerate(range(-18, 19, 6), start=1):
        parts.append(vis_box_xml(f"seam_y_{idx}", hall_cx, float(gy), 0.0014, hall_lx - 0.2, 0.035, 0.0012, seam_rgba, spec="0.06 0.06 0.06 1"))

    # Wide central cross-aisle highway boundary lines (Y = -4.35 and Y = +4.35).
    parts.extend(
        [
            vis_box_xml("hwy_line_s", hall_cx, -4.35, 0.0020, hall_lx - 3.0, 0.11, 0.0016, yellow),
            vis_box_xml("hwy_line_n", hall_cx, 4.35, 0.0020, hall_lx - 3.0, 0.11, 0.0016, yellow),
            # Green pedestrian safety corridor strip along north side of highway (Y = +2.90, width 1.6 m).
            vis_box_xml("ped_lane_fill", 7.0, 2.95, 0.0015, 42.0, 1.50, 0.0012, "0.22 0.48 0.32 1"),
            vis_box_xml("ped_lane_s", 7.0, 2.20, 0.0020, 42.0, 0.07, 0.0016, white),
            vis_box_xml("ped_lane_n", 7.0, 3.70, 0.0020, 42.0, 0.07, 0.0016, white),
        ]
    )

    # Dashed white centerline along central AMR highway (Y = -0.80).
    for idx, dx in enumerate(range(-16, 34, 4), start=1):
        parts.append(vis_box_xml(f"hwy_dash_{idx}", float(dx), -0.80, 0.0018, 1.80, 0.08, 0.0016, white))

    # Zebra pedestrian crosswalks across central highway at west & east staging junctions.
    for xname, xw in (("xwalk_w", -13.0), ("xwalk_e", 29.8)):
        for s_idx, sy in enumerate((-3.5, -2.5, -1.5, -0.5, 0.5, 1.5)):
            parts.append(vis_box_xml(f"{xname}_{s_idx}", xw, sy, 0.0020, 1.15, 0.34, 0.0016, white))

    # North-west rolltainer staging yard border (X in [-20.2..-13.2], Y in [7.4..14.8]).
    parts.extend(
        [
            vis_box_xml("rt_yard_s", -16.7, 7.4, 0.0020, 7.0, 0.09, 0.0016, yellow),
            vis_box_xml("rt_yard_n", -16.7, 14.8, 0.0020, 7.0, 0.09, 0.0016, yellow),
            vis_box_xml("rt_yard_w", -20.2, 11.1, 0.0020, 0.09, 7.48, 0.0016, yellow),
            vis_box_xml("rt_yard_e", -13.2, 11.1, 0.0020, 0.09, 7.48, 0.0016, yellow),
            # East dock staging lane outlines (outbound blue stripes in front of BAY 1..4).
            vis_box_xml("dock_stage_w", 34.5, 0.0, 0.0020, 0.10, 38.0, 0.0016, outbound_blue),
            # Robot home staging bay around (0.0, 0.0).
            vis_box_xml("spawn_l", 0.0, 1.05, 0.0020, 2.0, 0.07, 0.0016, ped_green),
            vis_box_xml("spawn_r", 0.0, -1.05, 0.0020, 2.0, 0.07, 0.0016, ped_green),
            vis_box_xml("spawn_b", -1.0, 0.0, 0.0020, 0.07, 2.16, 0.0016, ped_green),
        ]
    )

    body = "\n".join(parts)
    return f"""    <model name="mega_dc_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_dock_and_staging_pallets_xml() -> str:
    """Staged outbound shrink-wrapped pallets in the NW yard and beside the east loading docks."""
    parts: list[str] = []
    staged_specs = (
        ("nw_pal_1", -11.4, 9.5, 0),
        ("nw_pal_2", -11.4, 11.4, 5),
        ("nw_pal_3", -11.4, 13.3, 1),
        ("nw_pal_4", -18.5, 16.6, 2),
        ("nw_pal_5", -16.5, 16.6, 6),
        ("dock_pal_1", 37.8, -14.2, 0),
        ("dock_pal_2", 37.8, -9.6, 1),
        ("dock_pal_3", 37.8, 10.2, 5),
        ("dock_pal_4", 37.8, 14.2, 2),
    )
    for name, px, py, var in staged_specs:
        parts.append(col_box_xml(f"{name}_col", px, py, 0.60, 1.32, 1.24, 1.20))
        parts.extend(_render_highbay_pallet_parts(name, px, py, 0.0, 1.30, 1.22, var))
    body = "\n".join(parts)
    return f"""    <model name="staged_freight_pallets">
      <static>true</static>
      <link name="pallets">
{body}
      </link>
    </model>"""


def render_mega_distribution_center_sdf() -> str:
    shell_xml = _render_building_shell_xml()
    ceiling_xml = render_warehouse_ceiling_xml(
        HALL_X_MIN_M, HALL_X_MAX_M, HALL_Y_MIN_M, HALL_Y_MAX_M, CEILING_Z_M
    )
    ceiling_blobs = generate_sparse_ceiling_blobs(
        HALL_X_MIN_M,
        HALL_X_MAX_M,
        HALL_Y_MIN_M,
        HALL_Y_MAX_M,
        CEILING_Z_M,
        seed=CEILING_BLOBS_SEED,
        min_dist_m=CEILING_BLOB_MIN_DIST_M,
        margin_m=CEILING_BLOB_MARGIN_M,
    )
    ceiling_blobs_xml = render_ceiling_blobs_xml(ceiling_blobs)
    floor_xml = _render_floor_and_markings_xml()

    rack_models: list[str] = []
    for idx, rx in enumerate(SOUTH_RACK_XS, start=1):
        rack_models.append(
            _render_highbay_rack_row_xml(
                f"highbay_rack_s{idx:02d}",
                rx,
                SOUTH_RACK_CY,
                aisle_face_sign=+1.0,
                seed=idx,
            )
        )
    for idx, rx in enumerate(NORTH_RACK_XS, start=1):
        rack_models.append(
            _render_highbay_rack_row_xml(
                f"highbay_rack_n{idx:02d}",
                rx,
                NORTH_RACK_CY,
                aisle_face_sign=-1.0,
                seed=idx + 10,
            )
        )
    racks_xml = "\n\n".join(rack_models)

    staged_pallets_xml = _render_dock_and_staging_pallets_xml()
    rolltainers_xml = "\n\n".join(
        render_staged_rolltainer_xml(f"staged_rolltainer_{i}", rx, ry, ryaw, loaded=(i % 3 != 0))
        for i, (rx, ry, ryaw) in enumerate(ROLLTAINER_POSES, start=1)
    )
    pallet_jacks_xml = "\n\n".join(
        [
            render_pallet_jack_xml("pallet_jack_1", -11.4, 7.6, math.pi / 2.0),
            render_pallet_jack_xml("pallet_jack_2", 36.2, -7.4, -0.35),
        ]
    )
    wx0, wy0, _ = WALKER_WAYPOINTS[0]
    walking_worker_xml = render_human_worker_xml(
        "dc_walking_worker",
        (wx0, wy0, 0.0, 0.0),
        static_model=False,
        waypoints=WALKER_WAYPOINTS,
        speed_mps=1.00,
    )
    dock_worker_xml = render_human_worker_xml(
        "dc_dock_worker",
        DOCK_WORKER_POSE,
        static_model=True,
    )

    gui_xml = render_gui_block_xml(
        camera_pose="-11.5 -2.2 3.2 0 0.10 0.04",
        ambient_light="0.54 0.56 0.58",
        background_color="0.16 0.19 0.23",
    )

    point_lights = "\n".join(
        f"""    <light type="point" name="highbay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 8.20 0 0 0</pose>
      <diffuse>0.52 0.54 0.56 1</diffuse>
      <specular>0.16 0.16 0.18 1</specular>
      <attenuation><range>38</range><constant>0.38</constant><linear>0.018</linear><quadratic>0.0008</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(
            ((-10.0, 0.0), (6.0, -9.0), (6.0, 9.0), (22.0, -9.0), (22.0, 9.0), (35.0, 0.0)),
            start=1,
        )
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/mega_distribution_center_gen.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="mega_distribution_center">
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
      <ambient>0.52 0.54 0.57 1</ambient>
      <background>0.16 0.19 0.23 1</background>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>10 0 22 0 0 0</pose>
      <diffuse>0.86 0.88 0.90 1</diffuse>
      <specular>0.24 0.25 0.27 1</specular>
      <direction>-0.25 0.18 -0.95</direction>
    </light>
{point_lights}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <material><ambient>0.48 0.50 0.53 1</ambient><diffuse>0.52 0.55 0.58 1</diffuse><specular>0.22 0.23 0.25 1</specular></material>
        </visual>
      </link>
    </model>

{shell_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_xml}

{racks_xml}

{staged_pallets_xml}

{rolltainers_xml}

{pallet_jacks_xml}

{walking_worker_xml}

{dock_worker_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "warehouse" / "mega_distribution_center.sdf"
    parser.add_argument("--out-sdf", type=Path, default=default_out)
    args = parser.parse_args()
    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_mega_distribution_center_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf} ({args.out_sdf.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
