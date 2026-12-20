#!/usr/bin/env python3
"""Generator for worlds/warehouse/loaded_aisle_warehouse.sdf (44 m x 34 m x 7.5 m).

Builds a large, densely loaded industrial pallet-rack warehouse featuring:
- Dark slate-blue tiled concrete floor with expansion seams, yellow rack lanes,
  and red/white hazard corner strips.
- 6 tall numbered pallet-rack rows (01..06, 6 bays each, 4 cargo levels) with
  dark steel uprights, diagonal end bracing, safety-orange load beams, yellow &
  yellow/black diagonal-striped wrap-around rack end guards, and crisp white
  aisle-number + max-load plaques.
- Rich heavy-cargo mix on wooden Euro-pallets: framed wooden shipping crates,
  cardboard cartons, stacked white industrial pails, colorful plastic bins,
  and blue & green steel oil drums.
- Floor realism props outside main drive corridors: parked yellow/black
  counterbalance forklift beside aisle 06, orange safety cones & yellow
  wet-floor A-frame signs with floor cartons near aisle 04/05, fire
  extinguishers, and 3 staged rolltainers in a marked front staging bay.
- Two-tone grey-dado / white-upper concrete walls with electrical cabinets,
  overhead dark steel roof trusses, and suspended linear LED bay light bars.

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
    render_fire_extinguisher_parts,
    render_gui_block_xml,
    render_safety_cone_parts,
    render_staged_rolltainer_xml,
    render_wet_floor_aframe_parts,
    vis_box_xml,
    vis_cyl_xml,
)

# 44 m (X) x 34 m (Y) x 7.5 m (Z) industrial warehouse interior.
HALL_X_MIN_M = -13.0
HALL_X_MAX_M = 31.0
HALL_Y_MIN_M = -17.0
HALL_Y_MAX_M = 17.0
WALL_HEIGHT_M = 7.5
WALL_THICK_M = 0.24
CEILING_Z_M = 5.95
CEILING_BLOBS_SEED = 20261216
CEILING_BLOB_MIN_DIST_M = 1.35
CEILING_BLOB_MARGIN_M = 0.75

# Robot spawn pose in open front staging apron (>= 5.0 m clear in all directions).
ROBOT_SPAWN_POSE = (0.0, 0.0, 0.02, 0.0)

# 6 numbered pallet-rack rows running along +X (6 bays x 3.20 m = 19.20 m long).
RACK_X_START_M = 6.0
RACK_NUM_BAYS = 6
RACK_BAY_LEN_M = 3.20
RACK_TOTAL_LEN_M = RACK_NUM_BAYS * RACK_BAY_LEN_M  # 19.20 m -> X in [6.0, 25.2]
RACK_X_END_M = RACK_X_START_M + RACK_TOTAL_LEN_M
RACK_X_CENTER_M = 0.5 * (RACK_X_START_M + RACK_X_END_M)
RACK_DEPTH_M = 1.50
RACK_HEIGHT_M = 5.40
RACK_TIER_ZS: tuple[float, ...] = (1.55, 3.05, 4.55)

# Y centers (pitch = 4.60 m -> 3.10 m face-to-face aisle, 2.94 m guard-to-guard aisle).
RACK_ROWS: tuple[tuple[str, float], ...] = (
    ("01", 13.00),
    ("02", 8.40),
    ("03", 3.80),
    ("04", -0.80),
    ("05", -5.40),
    ("06", -10.00),
)

FORKLIFT_POSE = (7.60, -13.30, -2.75)
ROLLTAINER_POSES: tuple[tuple[float, float, float], ...] = (
    (-5.20, 14.40, -math.pi / 2.0),
    (-6.80, 14.40, -math.pi / 2.0),
    (-8.40, 14.40, -math.pi / 2.0),
)


def _render_pallet_cargo_parts(
    prefix: str,
    px: float,
    py: float,
    base_z: float,
    len_x: float,
    len_y: float,
    variant: int,
) -> list[str]:
    """Wooden Euro-pallet + rich heavy-cargo mix (crates, cartons, white pails, color bins, oil drums)."""
    wood = "0.62 0.46 0.25 1"
    crate_ply = "0.70 0.54 0.34 1"
    crate_frame = "0.52 0.38 0.21 1"
    kraft_a = "0.76 0.60 0.39 1"
    kraft_b = "0.65 0.49 0.31 1"
    kraft_c = "0.82 0.68 0.48 1"
    pail_white = "0.90 0.91 0.92 1"
    bin_red = "0.82 0.17 0.14 1"
    bin_blue = "0.14 0.42 0.78 1"
    bin_yellow = "0.93 0.76 0.10 1"
    bin_green = "0.20 0.64 0.24 1"
    olive_crate = "0.48 0.53 0.44 1"
    drum_blue = "0.10 0.34 0.70 1"
    drum_green = "0.10 0.52 0.24 1"
    drum_band = "0.88 0.89 0.90 1"
    wrap_grey = "0.83 0.85 0.87 1"

    pallet_h = 0.13
    top_z = base_z + pallet_h
    parts: list[str] = [
        vis_box_xml(f"{prefix}_pal", px, py, base_z + 0.5 * pallet_h, len_x, len_y, pallet_h, wood),
    ]

    v = variant % 7
    if v == 0:
        # Heavy framed wooden shipping crate (Ref 2).
        ch = 0.92
        cx_s, cy_s = 0.86 * len_x, 0.88 * len_y
        parts.append(vis_box_xml(f"{prefix}_cr", px, py, top_z + 0.5 * ch, cx_s, cy_s, ch, crate_ply))
        parts.append(vis_box_xml(f"{prefix}_crt", px, py, top_z + ch - 0.04, cx_s + 0.03, cy_s + 0.03, 0.08, crate_frame))
        parts.append(vis_box_xml(f"{prefix}_crb", px, py, top_z + 0.04, cx_s + 0.03, cy_s + 0.03, 0.08, crate_frame))
        parts.append(vis_box_xml(f"{prefix}_crm", px, py, top_z + 0.5 * ch, cx_s + 0.03, cy_s + 0.03, 0.07, crate_frame))
    elif v == 1:
        # Multi-size kraft cardboard shipping cartons with label (Ref 1 & 2).
        parts.append(vis_box_xml(f"{prefix}_b0", px - 0.18 * len_x, py, top_z + 0.34, 0.50 * len_x, 0.86 * len_y, 0.68, kraft_a))
        parts.append(vis_box_xml(f"{prefix}_b1", px + 0.23 * len_x, py - 0.02, top_z + 0.26, 0.38 * len_x, 0.80 * len_y, 0.52, kraft_b))
        parts.append(vis_box_xml(f"{prefix}_b2", px - 0.14 * len_x, py + 0.02, top_z + 0.68 + 0.18, 0.44 * len_x, 0.74 * len_y, 0.36, kraft_c))
        parts.append(vis_box_xml(f"{prefix}_b3", px + 0.23 * len_x, py, top_z + 0.52 + 0.19, 0.34 * len_x, 0.72 * len_y, 0.38, kraft_a))
    elif v == 2:
        # Stacked white industrial pails / buckets 2x2 columns (Ref 2).
        ph = 0.94
        pr = 0.165
        for ix, dx in enumerate((-0.24 * len_x, 0.24 * len_x)):
            for iy, dy in enumerate((-0.22 * len_y, 0.22 * len_y)):
                parts.append(vis_cyl_xml(f"{prefix}_p{ix}{iy}", px + dx, py + dy, top_z + 0.5 * ph, pr, ph, pail_white, spec="0.28 0.28 0.30 1"))
    elif v == 3:
        # Colorful red/blue/yellow/green stacked plastic storage bins (Ref 2).
        bh = 0.28
        colors = (
            (bin_green, bin_red, bin_yellow),
            (bin_blue, bin_blue, bin_yellow),
        )
        for ci, dx in enumerate((-0.23 * len_x, 0.23 * len_x)):
            for lvl in range(3):
                cz = top_z + (lvl + 0.5) * (bh + 0.015)
                col = colors[(ci + variant) % 2][(lvl + variant) % 3]
                parts.append(vis_box_xml(f"{prefix}_bn{ci}_{lvl}", px + dx, py, cz, 0.42 * len_x, 0.82 * len_y, bh, col, spec="0.26 0.26 0.28 1"))
    elif v == 4:
        # Industrial cobalt-blue & steel-green oil drums (Ref 1 & 2).
        dh = 0.88
        dr = 0.26
        drum_col = drum_blue if (variant % 2 == 0) else drum_green
        for di, dx in enumerate((-0.24 * len_x, 0.24 * len_x)):
            parts.append(vis_cyl_xml(f"{prefix}_dr{di}", px + dx, py - 0.18, top_z + 0.5 * dh, dr, dh, drum_col, spec="0.30 0.30 0.34 1"))
            parts.append(vis_cyl_xml(f"{prefix}_db{di}", px + dx, py - 0.18, top_z + 0.5 * dh, dr + 0.004, 0.18, drum_band))
            parts.append(vis_cyl_xml(f"{prefix}_drb{di}", px + dx, py + 0.30, top_z + 0.5 * dh, dr, dh, drum_col, spec="0.30 0.30 0.34 1"))
    elif v == 5:
        # Olive industrial ribbed totes + tall kraft master cartons (Ref 2).
        parts.append(vis_box_xml(f"{prefix}_ol0", px - 0.24 * len_x, py, top_z + 0.44, 0.40 * len_x, 0.78 * len_y, 0.88, olive_crate))
        parts.append(vis_box_xml(f"{prefix}_bx1", px + 0.20 * len_x, py, top_z + 0.36, 0.44 * len_x, 0.84 * len_y, 0.72, kraft_b))
        parts.append(vis_box_xml(f"{prefix}_bx2", px + 0.20 * len_x, py, top_z + 0.72 + 0.16, 0.38 * len_x, 0.74 * len_y, 0.32, kraft_c))
    else:
        # Shrink-wrapped bulk master pallet + upper kraft carton.
        parts.append(vis_box_xml(f"{prefix}_wr", px, py, top_z + 0.42, 0.88 * len_x, 0.86 * len_y, 0.84, wrap_grey, spec="0.28 0.30 0.32 1"))
        parts.append(vis_box_xml(f"{prefix}_top", px - 0.10 * len_x, py, top_z + 0.84 + 0.14, 0.54 * len_x, 0.66 * len_y, 0.28, kraft_a))
    return parts


def _render_rack_row_xml(row_label: str, cy: float, row_idx: int) -> str:
    """Tall 4-level industrial selective pallet rack row with end-guards, signs, and loaded pallets."""
    upright_steel = "0.24 0.27 0.31 1"
    brace_steel = "0.34 0.37 0.41 1"
    beam_orange = "0.94 0.36 0.05 1"
    deck_grey = "0.48 0.51 0.55 1"
    guard_yellow = "0.96 0.76 0.06 1"

    post_w = 0.095
    half_d = 0.5 * (RACK_DEPTH_M - post_w)
    guard_x_front_c = 0.5 * ((RACK_X_START_M - 0.315) + (RACK_X_START_M + 0.130))
    guard_x_rear_c = 0.5 * ((RACK_X_END_M - 0.130) + (RACK_X_END_M + 0.315))
    parts: list[str] = [
        # First collision covers the 6-bay rack frame + upright base shoes (exact 19.345 x 1.550 m envelope).
        col_box_xml(
            f"rack_{row_label}_col",
            RACK_X_CENTER_M,
            cy,
            0.5 * RACK_HEIGHT_M,
            RACK_TOTAL_LEN_M + 0.145,
            RACK_DEPTH_M + 0.050,
            RACK_HEIGHT_M,
        ),
        # Wrap-around front & rear end-guard colliders matching the yellow corner posts & floor-mounted returns.
        col_box_xml(
            f"r{row_label}_front_guard_col",
            guard_x_front_c,
            cy,
            0.360,
            0.445,
            RACK_DEPTH_M + 0.320,
            0.720,
        ),
        col_box_xml(
            f"r{row_label}_rear_guard_col",
            guard_x_rear_c,
            cy,
            0.360,
            0.445,
            RACK_DEPTH_M + 0.320,
            0.720,
        ),
    ]

    # Upright frames along the 6 bays + horizontal/diagonal bracing on front & rear end frames.
    for f_idx in range(RACK_NUM_BAYS + 1):
        fx = RACK_X_START_M + f_idx * RACK_BAY_LEN_M
        for s_tag, dy in (("l", +half_d), ("r", -half_d)):
            parts.append(
                vis_box_xml(
                    f"r{row_label}_up_{f_idx}_{s_tag}",
                    fx,
                    cy + dy,
                    0.5 * RACK_HEIGHT_M,
                    post_w,
                    post_w,
                    RACK_HEIGHT_M,
                    upright_steel,
                    spec="0.28 0.29 0.32 1",
                )
            )
            # Yellow upright base protector shoe on every frame.
            parts.append(
                vis_box_xml(
                    f"r{row_label}_shoe_{f_idx}_{s_tag}",
                    fx,
                    cy + dy,
                    0.22,
                    post_w + 0.05,
                    post_w + 0.05,
                    0.44,
                    guard_yellow,
                )
            )
        # End frames get detailed horizontal + diagonal X/Z steel cross-bracing (Ref 1 & 2).
        if f_idx in (0, RACK_NUM_BAYS):
            for b_i, bz in enumerate((0.55, 1.55, 2.55, 3.55, 4.55, RACK_HEIGHT_M - 0.08)):
                parts.append(vis_box_xml(f"r{row_label}_hb_{f_idx}_{b_i}", fx, cy, bz, 0.055, RACK_DEPTH_M - post_w, 0.055, brace_steel))
            diag_len = math.hypot(RACK_DEPTH_M - post_w, 1.00)
            diag_ang = math.atan2(1.00, RACK_DEPTH_M - post_w)
            for d_i, dz in enumerate((1.05, 2.05, 3.05, 4.05)):
                roll = diag_ang if (d_i % 2 == 0) else -diag_ang
                parts.append(
                    vis_box_xml(
                        f"r{row_label}_db_{f_idx}_{d_i}",
                        fx,
                        cy,
                        dz,
                        0.045,
                        diag_len,
                        0.045,
                        brace_steel,
                        roll=roll,
                    )
                )
        else:
            for b_i, bz in enumerate((1.55, 3.05, 4.55)):
                parts.append(vis_box_xml(f"r{row_label}_hb_{f_idx}_{b_i}", fx, cy, bz, 0.05, RACK_DEPTH_M - post_w, 0.05, brace_steel))

    # Bright safety-orange horizontal load beams on all 3 tiers + galvanized steel deck plates.
    for t_idx, tz in enumerate(RACK_TIER_ZS):
        for s_tag, dy in (("l", +half_d), ("r", -half_d)):
            parts.append(
                vis_box_xml(
                    f"r{row_label}_bm_{t_idx}_{s_tag}",
                    RACK_X_CENTER_M,
                    cy + dy,
                    tz,
                    RACK_TOTAL_LEN_M,
                    0.075,
                    0.125,
                    beam_orange,
                    spec="0.24 0.20 0.16 1",
                )
            )
        parts.append(
            vis_box_xml(
                f"r{row_label}_dk_{t_idx}",
                RACK_X_CENTER_M,
                cy,
                tz + 0.05,
                RACK_TOTAL_LEN_M - 0.08,
                RACK_DEPTH_M - 0.16,
                0.028,
                deck_grey,
            )
        )

    # Bold wrap-around safety-yellow & yellow/black diagonal-striped rack end guards (front & rear).
    for end_tag, gx, sign in (("front", RACK_X_START_M - 0.24, -1.0), ("rear", RACK_X_END_M + 0.24, +1.0)):
        guard_w = RACK_DEPTH_M + 0.18
        # Lower diagonal yellow/black striped steel bumper skirt (Ref 2).
        parts.append(
            vis_box_xml(
                f"r{row_label}_{end_tag}_stripe",
                gx,
                cy,
                0.15,
                0.12,
                guard_w,
                0.30,
                "1 1 1 1",
                tex="hazard_yellow_black.png",
                roughness=0.48,
            )
        )
        # Upper bright yellow heavy steel guard rail + corner posts (Ref 1).
        parts.append(vis_box_xml(f"r{row_label}_{end_tag}_rail", gx, cy, 0.44, 0.11, guard_w + 0.04, 0.22, guard_yellow))
        for s_tag, dy in (("l", +0.5 * guard_w), ("r", -0.5 * guard_w)):
            parts.append(vis_box_xml(f"r{row_label}_{end_tag}_post_{s_tag}", gx, cy + dy, 0.36, 0.15, 0.14, 0.72, guard_yellow))
            parts.append(vis_box_xml(f"r{row_label}_{end_tag}_ret_{s_tag}", gx - sign * 0.20, cy + dy, 0.235, 0.34, 0.12, 0.47, guard_yellow))

    # Crisp white aisle-number plaque (01..06) + max-load sign on front (-X) and rear (+X) ends.
    for end_tag, sx in (("front", RACK_X_START_M - 0.065), ("rear", RACK_X_END_M + 0.065)):
        parts.append(
            vis_box_xml(
                f"r{row_label}_{end_tag}_sign",
                sx,
                cy,
                3.68,
                0.03,
                0.68,
                0.50,
                "1 1 1 1",
                tex=f"aisle_{row_label}.png",
                roughness=0.40,
            )
        )
        parts.append(
            vis_box_xml(
                f"r{row_label}_{end_tag}_load",
                sx,
                cy,
                3.14,
                0.028,
                0.58,
                0.30,
                "1 1 1 1",
                tex="rack_load_sign.png",
                roughness=0.42,
            )
        )

    # Fire extinguishers mounted on the front left post of racks 02 and 05.
    if row_label in ("02", "05"):
        parts.extend(render_fire_extinguisher_parts(f"r{row_label}_ext", RACK_X_START_M - 0.14, cy + half_d + 0.06, cz=1.18))

    # Densely loaded wooden Euro-pallets across Floor + 3 beam tiers (2 pallet slots per bay).
    pallet_x = 1.32
    pallet_y = 1.30
    level_bases = (0.0,) + tuple(tz + 0.065 for tz in RACK_TIER_ZS)
    for b_idx in range(RACK_NUM_BAYS):
        bay_cx = RACK_X_START_M + (b_idx + 0.5) * RACK_BAY_LEN_M
        for slot, dx in enumerate((-0.74, +0.74)):
            px = bay_cx + dx
            for l_idx, base_z in enumerate(level_bases):
                # Deterministic varied mix; leave ~8% of back upper slots open for organic realism.
                variant = row_idx * 5 + b_idx * 3 + slot * 2 + l_idx * 4
                if l_idx == len(level_bases) - 1 and b_idx >= 2 and (variant % 9 == 0):
                    continue
                parts.extend(
                    _render_pallet_cargo_parts(
                        f"r{row_label}_b{b_idx}_s{slot}_l{l_idx}",
                        px,
                        cy,
                        base_z,
                        pallet_x,
                        pallet_y,
                        variant,
                    )
                )

    body = "\n".join(parts)
    return f"""    <model name="pallet_rack_{row_label}">
      <static>true</static>
      <link name="rack">
{body}
      </link>
    </model>"""


def _render_building_shell_xml() -> str:
    """Two-tone grey-dado / crisp-white upper walls, columns, electrical boxes, roof trusses & LED bay lights."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_h = 2.35
    trim_h = 0.12
    upper_h = WALL_HEIGHT_M - dado_h - trim_h
    upper_cz = dado_h + trim_h + 0.5 * upper_h

    dado_rgba = "0.49 0.52 0.55 1"
    trim_rgba = "0.26 0.29 0.33 1"
    upper_rgba = "0.87 0.89 0.91 1"
    col_steel = "0.24 0.27 0.31 1"
    truss_dark = "0.20 0.22 0.25 1"
    lamp_body = "0.18 0.20 0.23 1"
    lamp_glow = "0.97 0.98 0.96 1"

    parts: list[str] = [
        col_box_xml("front_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("back_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("left_wall_col", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("right_wall_col", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
    ]

    wall_defs = (
        ("front", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("back", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("left", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
        ("right", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
    )
    for wname, wx, wy, lx, ly in wall_defs:
        parts.append(vis_box_xml(f"{wname}_dado", wx, wy, 0.5 * dado_h, lx, ly, dado_h, dado_rgba))
        parts.append(vis_box_xml(f"{wname}_trim", wx, wy, dado_h + 0.5 * trim_h, lx, ly, trim_h, trim_rgba))
        parts.append(vis_box_xml(f"{wname}_upper", wx, wy, upper_cz, lx, ly, upper_h, upper_rgba))

    # Perimeter steel wall pilasters (visual columns flush against walls + corner colliders).
    for idx, px in enumerate((-8.0, 0.0, 8.0, 16.0, 24.0), start=1):
        parts.append(vis_box_xml(f"pil_l_{idx}", px, HALL_Y_MAX_M - 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(vis_box_xml(f"pil_r_{idx}", px, HALL_Y_MIN_M + 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(col_box_xml(f"pil_l_{idx}_col", px, HALL_Y_MAX_M - 0.16, wall_cz, 0.34, 0.34, WALL_HEIGHT_M))
        parts.append(col_box_xml(f"pil_r_{idx}_col", px, HALL_Y_MIN_M + 0.16, wall_cz, 0.34, 0.34, WALL_HEIGHT_M))
    for idx, py in enumerate((-11.0, -4.0, 4.0, 11.0), start=1):
        parts.append(vis_box_xml(f"pil_b_{idx}", HALL_X_MAX_M - 0.16, py, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(vis_box_xml(f"pil_f_{idx}", HALL_X_MIN_M + 0.16, py, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(col_box_xml(f"pil_b_{idx}_col", HALL_X_MAX_M - 0.16, py, wall_cz, 0.34, 0.34, WALL_HEIGHT_M))
        parts.append(col_box_xml(f"pil_f_{idx}_col", HALL_X_MIN_M + 0.16, py, wall_cz, 0.34, 0.34, WALL_HEIGHT_M))

    # Wall-mounted industrial electrical cabinets + steel conduit runs (Ref 1 right & back walls).
    parts.extend(render_electrical_cabinet_parts("elec_right_1", 10.5, HALL_Y_MIN_M + 0.14, facing_axis="+y", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_right_2", 18.5, HALL_Y_MIN_M + 0.14, facing_axis="+y", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_back_1", HALL_X_MAX_M - 0.14, -12.5, facing_axis="-x", wall_height_m=WALL_HEIGHT_M))

    # Overhead dark steel roof trusses spanning Y (open between bays so elevated camera views stay clear).
    for idx, tx in enumerate((-8.0, 0.0, 8.0, 16.0, 24.0), start=1):
        parts.append(vis_box_xml(f"truss_bot_{idx}", tx, hall_cy, 6.72, 0.18, hall_ly, 0.14, truss_dark))
        parts.append(vis_box_xml(f"truss_top_{idx}", tx, hall_cy, 7.36, 0.18, hall_ly, 0.14, truss_dark))
        for w_i, wy in enumerate((-13.0, -8.0, -3.0, 2.0, 7.0, 12.0)):
            parts.append(vis_box_xml(f"truss_web_{idx}_{w_i}", tx, wy, 7.04, 0.10, 0.10, 0.56, truss_dark))
    for idx, py in enumerate((-12.0, -6.0, 0.0, 6.0, 12.0), start=1):
        parts.append(vis_box_xml(f"purlin_{idx}", hall_cx, py, 7.42, hall_lx, 0.10, 0.10, truss_dark))
    # Corrugated steel roof deck above the trusses (visual only, matching Ref 1 ceiling).
    parts.append(vis_box_xml("roof_deck", hall_cx, hall_cy, WALL_HEIGHT_M + 0.06, hall_lx + 0.4, hall_ly + 0.4, 0.12, "0.68 0.66 0.63 1"))

    # Suspended linear industrial LED bay light bars on drop rods over the apron and every aisle.
    light_xs = (-4.0, 3.0, 11.5, 19.5, 27.0)
    light_ys = (-13.0, -7.7, -3.1, 1.5, 6.1, 10.7, 15.0)
    for ix, lx in enumerate(light_xs):
        for iy, ly in enumerate(light_ys):
            parts.append(vis_box_xml(f"led_body_{ix}_{iy}", lx, ly, 6.18, 2.10, 0.24, 0.08, lamp_body))
            parts.append(vis_box_xml(f"led_glow_{ix}_{iy}", lx, ly, 6.12, 2.00, 0.18, 0.03, lamp_glow, emissive="0.95 0.96 0.92 1"))
            parts.append(vis_cyl_xml(f"led_rod_a_{ix}_{iy}", lx - 0.78, ly, 6.48, 0.014, 0.56, truss_dark))
            parts.append(vis_cyl_xml(f"led_rod_b_{ix}_{iy}", lx + 0.78, ly, 6.48, 0.014, 0.56, truss_dark))

    body = "\n".join(parts)
    return f"""    <model name="warehouse_shell">
      <static>true</static>
      <link name="structure">
{body}
      </link>
    </model>"""


def _render_floor_and_markings_xml() -> str:
    """Dark slate-blue tiled concrete slab seams, yellow rack outlines & red/white hazard corner strips."""
    seam_rgba = "0.42 0.48 0.55 1"
    yellow_line = "0.94 0.76 0.08 1"
    stage_green = "0.20 0.64 0.36 1"

    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M

    parts: list[str] = [
        # Textured mottled dark slate-blue concrete floor finish overlay.
        vis_box_xml(
            "slate_floor_finish",
            hall_cx,
            hall_cy,
            0.0005,
            hall_lx,
            hall_ly,
            0.001,
            "0.86 0.90 0.95 1",
            tex="concrete_slate_floor.png",
            roughness=0.52,
            metalness=0.06,
            spec="0.22 0.24 0.28 1",
        ),
    ]

    # Crisp light-slate concrete slab expansion joint grid (every 4.0 m, matching Ref 1).
    for idx, gx in enumerate(range(-10, 31, 4), start=1):
        parts.append(vis_box_xml(f"seam_x_{idx}", float(gx), hall_cy, 0.0014, 0.032, hall_ly - 0.2, 0.0012, seam_rgba, spec="0.06 0.06 0.06 1"))
    for idx, gy in enumerate(range(-14, 15, 4), start=1):
        parts.append(vis_box_xml(f"seam_y_{idx}", hall_cx, float(gy), 0.0014, hall_lx - 0.2, 0.032, 0.0012, seam_rgba, spec="0.06 0.06 0.06 1"))

    # Safety-yellow rack perimeter lines + red/white hazard corner strips at every rack end (Ref 1).
    for row_label, cy in RACK_ROWS:
        hy = 0.5 * RACK_DEPTH_M + 0.22
        x0 = RACK_X_START_M - 0.44
        x1 = RACK_X_END_M + 0.44
        rl = x1 - x0
        parts.append(vis_box_xml(f"lane_r{row_label}_l", RACK_X_CENTER_M, cy + hy, 0.0020, rl, 0.09, 0.0016, yellow_line))
        parts.append(vis_box_xml(f"lane_r{row_label}_r", RACK_X_CENTER_M, cy - hy, 0.0020, rl, 0.09, 0.0016, yellow_line))
        # Red/white striped corner strips around the front and rear rack ends.
        for end_tag, ex in (("f", x0), ("b", x1)):
            parts.append(
                vis_box_xml(
                    f"haz_r{row_label}_{end_tag}",
                    ex,
                    cy,
                    0.0022,
                    0.16,
                    2.0 * hy + 0.14,
                    0.0018,
                    "1 1 1 1",
                    tex="hazard_red_white.png",
                    roughness=0.50,
                )
            )

    # Rolltainer staging bay outline on the front-left apron (around X=[-9.4..-4.2], Y=[13.2..15.6]).
    parts.extend(
        [
            vis_box_xml("rt_bay_s", -6.80, 13.30, 0.0020, 5.40, 0.08, 0.0016, yellow_line),
            vis_box_xml("rt_bay_n", -6.80, 15.50, 0.0020, 5.40, 0.08, 0.0016, yellow_line),
            vis_box_xml("rt_bay_w", -9.50, 14.40, 0.0020, 0.08, 2.28, 0.0016, yellow_line),
            vis_box_xml("rt_bay_e", -4.10, 14.40, 0.0020, 0.08, 2.28, 0.0016, yellow_line),
            # Subtle robot home staging corners around (0.0, 0.0).
            vis_box_xml("spawn_bay_l", 0.0, 0.95, 0.0020, 1.80, 0.06, 0.0016, stage_green),
            vis_box_xml("spawn_bay_r", 0.0, -0.95, 0.0020, 1.80, 0.06, 0.0016, stage_green),
            vis_box_xml("spawn_bay_b", -0.90, 0.0, 0.0020, 0.06, 1.96, 0.0016, stage_green),
        ]
    )

    body = "\n".join(parts)
    return f"""    <model name="warehouse_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_spill_zone_props_xml() -> str:
    """Orange safety cones, yellow wet-floor A-frame signs & spilled cardboard cartons near aisle 04/05 (Ref 1)."""
    kraft_a = "0.75 0.59 0.39 1"
    kraft_b = "0.66 0.50 0.31 1"
    kraft_c = "0.80 0.65 0.45 1"
    tote_dark = "0.22 0.28 0.34 1"

    # Tucked neatly at front mouth of aisle 04/05 (X in [4.130..6.236], Y in [-4.011..-2.389]) -> >= 4.77 m from spawn.
    parts: list[str] = [
        col_box_xml("spill_cluster_col", 5.183, -3.200, 0.330, 2.106, 1.622, 0.660),
        *render_safety_cone_parts("cone_1", 4.55, -2.55),
        *render_safety_cone_parts("cone_2", 4.45, -3.35),
        *render_safety_cone_parts("cone_3", 4.95, -3.85),
        *render_wet_floor_aframe_parts("wet_sign_1", 4.35, -2.92, yaw=-0.18),
        *render_wet_floor_aframe_parts("wet_sign_2", 4.78, -3.72, yaw=-0.42),
        # Organic cluster of slightly askew floor cartons & a tipped grey tote behind the cones.
        vis_box_xml("spill_box_1", 5.25, -2.80, 0.22, 0.58, 0.44, 0.44, kraft_a, yaw=0.22),
        vis_box_xml("spill_box_2", 5.65, -3.28, 0.18, 0.52, 0.40, 0.36, kraft_b, yaw=-0.38),
        vis_box_xml("spill_box_3", 5.18, -3.36, 0.16, 0.46, 0.38, 0.32, kraft_c, yaw=0.55),
        vis_box_xml("spill_box_4", 5.58, -2.72, 0.15, 0.42, 0.34, 0.30, kraft_b, yaw=-0.15),
        vis_box_xml("spill_tote", 5.92, -3.05, 0.19, 0.54, 0.38, 0.38, tote_dark, yaw=0.31),
    ]
    body = "\n".join(parts)
    return f"""    <model name="aisle_spill_props">
      <static>true</static>
      <link name="props">
{body}
      </link>
    </model>"""


def _render_staged_cross_aisle_pallet_xml() -> str:
    """Loaded wooden Euro-pallet staged in the front cross-aisle (1.73 m clear passage to aisle_spill_props)."""
    wood = "0.62 0.46 0.25 1"
    kraft_a = "0.76 0.60 0.39 1"
    kraft_b = "0.65 0.49 0.31 1"
    wrap_grey = "0.83 0.85 0.87 1"

    # X in [1.200, 2.400], Y in [-3.700, -2.700], Z in [0.000, 0.960] -> 2.955 m from spawn (0, 0).
    parts: list[str] = [
        col_box_xml("staged_pallet_col", 1.800, -3.200, 0.480, 1.200, 1.000, 0.960),
        vis_box_xml("staged_pallet_base", 1.800, -3.200, 0.065, 1.200, 1.000, 0.130, wood),
        vis_box_xml("staged_pallet_wrap", 1.800, -3.200, 0.415, 1.180, 0.980, 0.570, wrap_grey, spec="0.28 0.30 0.32 1"),
        vis_box_xml("staged_pallet_top_l", 1.520, -3.200, 0.830, 0.560, 0.920, 0.260, kraft_a),
        vis_box_xml("staged_pallet_top_r", 2.080, -3.200, 0.830, 0.560, 0.920, 0.260, kraft_b),
    ]
    body = "\n".join(parts)
    return f"""    <model name="staged_cross_aisle_pallet">
      <static>true</static>
      <link name="pallet">
{body}
      </link>
    </model>"""


def render_loaded_aisle_warehouse_sdf() -> str:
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
    racks_xml = "\n\n".join(_render_rack_row_xml(lbl, cy, idx) for idx, (lbl, cy) in enumerate(RACK_ROWS))
    spill_xml = _render_spill_zone_props_xml()
    staged_pallet_xml = _render_staged_cross_aisle_pallet_xml()
    rolltainers_xml = "\n\n".join(
        render_staged_rolltainer_xml(f"staged_rolltainer_{i}", rx, ry, ryaw, loaded=(i != 3))
        for i, (rx, ry, ryaw) in enumerate(ROLLTAINER_POSES, start=1)
    )
    gui_xml = render_gui_block_xml(
        camera_pose="-7.2 -11.5 3.8 0 0.22 0.54",
        ambient_light="0.50 0.52 0.55",
        background_color="0.18 0.21 0.25",
    )

    point_lights = "\n".join(
        f"""    <light type="point" name="bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 5.80 0 0 0</pose>
      <diffuse>0.46 0.46 0.44 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <attenuation><range>28</range><constant>0.42</constant><linear>0.025</linear><quadratic>0.0015</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(
            ((-2.0, -6.0), (-2.0, 6.0), (12.0, -7.0), (12.0, 6.0), (23.0, -6.0), (23.0, 6.0)),
            start=1,
        )
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/loaded_aisle_warehouse_gen.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="loaded_aisle_warehouse">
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
      <ambient>0.48 0.50 0.53 1</ambient>
      <background>0.18 0.21 0.25 1</background>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>8 0 18 0 0 0</pose>
      <diffuse>0.82 0.80 0.76 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.32 0.24 -0.92</direction>
    </light>
{point_lights}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.22 0.26 0.31 1</ambient><diffuse>0.25 0.30 0.36 1</diffuse><specular>0.12 0.13 0.15 1</specular></material>
        </visual>
      </link>
    </model>

{shell_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_xml}

{racks_xml}

{spill_xml}

{staged_pallet_xml}

{rolltainers_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "warehouse" / "loaded_aisle_warehouse.sdf"
    parser.add_argument("--out-sdf", type=Path, default=default_out)
    args = parser.parse_args()
    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_loaded_aisle_warehouse_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf} ({args.out_sdf.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
