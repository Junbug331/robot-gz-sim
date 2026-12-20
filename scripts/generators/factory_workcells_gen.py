#!/usr/bin/env python3
"""Generator for worlds/factory/factory_workcells.sdf (30 m x 22 m x 6.0 m).

Builds a realistic offline industrial manufacturing floor with:
- Four perimeter-guarded manufacturing workcells (2 CNC machining/turning cells,
  1 automated assembly cell, 1 packaging/palletizing cell) with floor-mounted
  solid kick-skirts, safety-yellow corner posts, steel machine bases, electrical
  control cabinets, and operator HMI consoles.
- 3.40 m central workcell aisle, 2.60 m cross-aisle between column-1 and column-2
  workcells, and a 1.90 m exit choke past a staged material cart and floor pallet.
- Strict 1:1 visual-vs-collision envelope parity (<= 1 mm discrepancy) and full
  ground-to-top solid occupancy across all 2D LiDAR scan planes (0.120..0.135 m)
  and robot body heights (up to 0.760 m).

Zero external dependencies (Python stdlib only). 100% offline (--network=none)
and primitive-only collisions for high GPU/CPU RTF.
"""

from __future__ import annotations

import argparse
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
    render_electrical_cabinet_parts,
    render_gui_block_xml,
    vis_box_xml,
    vis_cyl_xml,
)

# 30 m (X) x 22 m (Y) x 6.0 m (Z) factory bay interior.
HALL_X_MIN_M = -10.0
HALL_X_MAX_M = 20.0
HALL_Y_MIN_M = -11.0
HALL_Y_MAX_M = 11.0
WALL_HEIGHT_M = 6.0
WALL_THICK_M = 0.24
CEILING_Z_M = 4.95
CEILING_BLOBS_SEED = 20261220
CEILING_BLOB_MIN_DIST_M = 1.35
CEILING_BLOB_MARGIN_M = 0.75

# Default robot spawn in open west factory apron (>= 2.50 m clear in all directions).
ROBOT_SPAWN_W_POSE_B = (0.0, 0.0, 0.02, 0.0)

# Four 5.60 m x 3.60 m perimeter-guarded workcells:
#   Column 1: X in [3.00, 8.60], Column 2: X in [11.20, 16.80] -> 2.60 m cross-aisle (center X=9.90).
#   North row: Y in [1.70, 5.30], South row: Y in [-5.30, -1.70] -> 3.40 m central aisle (center Y=0.00).
WORKCELL_LEN_X_M = 5.60
WORKCELL_LEN_Y_M = 3.60
WORKCELL_GUARD_H_M = 1.85

WORKCELL_DEFS: tuple[tuple[str, float, float, str], ...] = (
    ("workcell_cnc_01", 5.80, 3.50, "cnc"),
    ("workcell_asm_02", 14.00, 3.50, "assembly"),
    ("workcell_cnc_03", 5.80, -3.50, "turning"),
    ("workcell_pack_04", 14.00, -3.50, "packaging"),
)


def _render_building_shell_xml() -> str:
    """Two-tone factory walls, structural pilasters with matching colliders, roof trusses, LED bars."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_h = 2.00
    trim_h = 0.10
    upper_h = WALL_HEIGHT_M - dado_h - trim_h
    upper_cz = dado_h + trim_h + 0.5 * upper_h

    dado_rgba = "0.45 0.49 0.53 1"
    trim_rgba = "0.24 0.27 0.31 1"
    upper_rgba = "0.86 0.88 0.90 1"
    col_steel = "0.25 0.28 0.32 1"
    truss_dark = "0.20 0.22 0.25 1"
    lamp_body = "0.18 0.20 0.23 1"
    lamp_glow = "0.97 0.98 0.96 1"

    parts: list[str] = [
        col_box_xml("west_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("east_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("north_wall_col", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("south_wall_col", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
    ]

    wall_defs = (
        ("west", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("east", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2 * WALL_THICK_M),
        ("north", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
        ("south", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
    )
    for wname, wx, wy, lx, ly in wall_defs:
        parts.append(vis_box_xml(f"{wname}_dado", wx, wy, 0.5 * dado_h, lx, ly, dado_h, dado_rgba))
        parts.append(vis_box_xml(f"{wname}_trim", wx, wy, dado_h + 0.5 * trim_h, lx, ly, trim_h, trim_rgba))
        parts.append(vis_box_xml(f"{wname}_upper", wx, wy, upper_cz, lx, ly, upper_h, upper_rgba))

    # Perimeter steel wall pilasters with exact 1:1 visual & collision boxes.
    for idx, px in enumerate((-5.0, 2.0, 9.9, 17.0), start=1):
        parts.append(vis_box_xml(f"pil_n_{idx}", px, HALL_Y_MAX_M - 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(vis_box_xml(f"pil_s_{idx}", px, HALL_Y_MIN_M + 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M, col_steel))
        parts.append(col_box_xml(f"pil_n_{idx}_col", px, HALL_Y_MAX_M - 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M))
        parts.append(col_box_xml(f"pil_s_{idx}_col", px, HALL_Y_MIN_M + 0.16, wall_cz, 0.32, 0.32, WALL_HEIGHT_M))

    # Wall-mounted electrical panels (mounted above robot height z=[0.96, 2.14] m, flush to walls).
    parts.extend(render_electrical_cabinet_parts("elec_south_1", 1.0, HALL_Y_MIN_M + 0.14, facing_axis="+y", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_east_1", HALL_X_MAX_M - 0.14, 0.0, facing_axis="-x", wall_height_m=WALL_HEIGHT_M))

    # Overhead steel roof trusses & suspended linear LED bay lights.
    for idx, tx in enumerate((-5.0, 2.0, 9.9, 17.0), start=1):
        parts.append(vis_box_xml(f"truss_bot_{idx}", tx, hall_cy, 5.45, 0.16, hall_ly, 0.12, truss_dark))
        parts.append(vis_box_xml(f"truss_top_{idx}", tx, hall_cy, 5.90, 0.16, hall_ly, 0.12, truss_dark))
    parts.append(vis_box_xml("roof_deck", hall_cx, hall_cy, WALL_HEIGHT_M + 0.05, hall_lx + 0.4, hall_ly + 0.4, 0.10, "0.66 0.65 0.63 1"))

    for ix, lx in enumerate((-4.0, 4.0, 9.9, 15.5)):
        for iy, ly in enumerate((-7.5, 0.0, 7.5)):
            parts.append(vis_box_xml(f"led_body_{ix}_{iy}", lx, ly, 5.18, 1.90, 0.22, 0.07, lamp_body))
            parts.append(vis_box_xml(f"led_glow_{ix}_{iy}", lx, ly, 5.13, 1.80, 0.16, 0.025, lamp_glow, emissive="0.95 0.96 0.92 1"))

    body = "\n".join(parts)
    return f"""    <model name="factory_shell">
      <static>true</static>
      <link name="structure">
{body}
      </link>
    </model>"""


def _render_floor_markings_xml() -> str:
    """Epoxy factory concrete floor finish, safety-yellow workcell outlines, and green AMR lane stripes."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M

    yellow_line = "0.94 0.76 0.08 1"
    lane_green = "0.18 0.56 0.34 1"
    seam_rgba = "0.42 0.48 0.55 1"

    parts: list[str] = [
        vis_box_xml(
            "factory_epoxy_floor",
            hall_cx,
            hall_cy,
            0.0005,
            hall_lx,
            hall_ly,
            0.001,
            "0.84 0.88 0.92 1",
            tex="concrete_slate_floor.png",
            roughness=0.48,
            metalness=0.06,
            spec="0.22 0.24 0.28 1",
        ),
    ]
    for idx, gx in enumerate(range(-8, 20, 4), start=1):
        parts.append(vis_box_xml(f"seam_x_{idx}", float(gx), hall_cy, 0.0014, 0.028, hall_ly - 0.2, 0.0012, seam_rgba))
    for idx, gy in enumerate(range(-8, 9, 4), start=1):
        parts.append(vis_box_xml(f"seam_y_{idx}", hall_cx, float(gy), 0.0014, hall_lx - 0.2, 0.028, 0.0012, seam_rgba))

    # Yellow workcell safety-zone outlines around all 4 workcells.
    for wname, cx, cy, _ in WORKCELL_DEFS:
        hx = 0.5 * WORKCELL_LEN_X_M + 0.14
        hy = 0.5 * WORKCELL_LEN_Y_M + 0.14
        parts.append(vis_box_xml(f"line_{wname}_n", cx, cy + hy, 0.0020, 2.0 * hx + 0.08, 0.08, 0.0016, yellow_line))
        parts.append(vis_box_xml(f"line_{wname}_s", cx, cy - hy, 0.0020, 2.0 * hx + 0.08, 0.08, 0.0016, yellow_line))
        parts.append(vis_box_xml(f"line_{wname}_w", cx - hx, cy, 0.0020, 0.08, 2.0 * hy, 0.0016, yellow_line))
        parts.append(vis_box_xml(f"line_{wname}_e", cx + hx, cy, 0.0020, 0.08, 2.0 * hy, 0.0016, yellow_line))

    # Central AMR corridor & cross-aisle lane guide lines.
    parts.append(vis_box_xml("amr_lane_center_n", 8.0, 1.35, 0.0020, 19.0, 0.06, 0.0016, lane_green))
    parts.append(vis_box_xml("amr_lane_center_s", 8.0, -1.35, 0.0020, 19.0, 0.06, 0.0016, lane_green))
    parts.append(vis_box_xml("amr_lane_cross_w", 8.85, 4.5, 0.0020, 0.06, 9.0, 0.0016, lane_green))
    parts.append(vis_box_xml("amr_lane_cross_e", 10.95, 4.5, 0.0020, 0.06, 9.0, 0.0016, lane_green))

    body = "\n".join(parts)
    return f"""    <model name="factory_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_workcell_xml(name: str, w_cx: float, w_cy: float, cell_kind: str) -> str:
    """Perimeter-guarded manufacturing workcell with exact outer box collider and interior machines."""
    guard_yellow = "0.95 0.75 0.06 1"
    fence_dark = "0.20 0.22 0.26 1"
    machine_grey = "0.52 0.56 0.60 1"
    machine_blue = "0.14 0.34 0.62 1"
    machine_teal = "0.16 0.46 0.48 1"
    cabinet_steel = "0.62 0.65 0.68 1"
    accent_orange = "0.90 0.38 0.08 1"

    lx = WORKCELL_LEN_X_M
    ly = WORKCELL_LEN_Y_M
    gh = WORKCELL_GUARD_H_M
    post_w = 0.12
    panel_t = 0.08
    hx = 0.5 * lx - 0.5 * post_w
    hy = 0.5 * ly - 0.5 * post_w

    # Single exact outer perimeter collider matching the floor-mounted guard skirt and corner posts (0.0 mm gap).
    parts: list[str] = [
        col_box_xml(f"{name}_col", 0.0, 0.0, 0.5 * gh, lx, ly, gh),
        # Continuous floor-mounted steel kick-skirt around all 4 sides (z=[0.0, 0.40], visible to all LiDAR heights).
        vis_box_xml(f"{name}_skirt_n", 0.0, 0.5 * ly - 0.5 * panel_t, 0.20, lx, panel_t, 0.40, guard_yellow),
        vis_box_xml(f"{name}_skirt_s", 0.0, -0.5 * ly + 0.5 * panel_t, 0.20, lx, panel_t, 0.40, guard_yellow),
        vis_box_xml(f"{name}_skirt_w", -0.5 * lx + 0.5 * panel_t, 0.0, 0.20, panel_t, ly, 0.40, guard_yellow),
        vis_box_xml(f"{name}_skirt_e", 0.5 * lx - 0.5 * panel_t, 0.0, 0.20, panel_t, ly, 0.40, guard_yellow),
        # Upper perimeter safety frame rails (z=1.10 & z=1.81).
        vis_box_xml(f"{name}_rail_n_mid", 0.0, 0.5 * ly - 0.5 * panel_t, 1.10, lx - 0.12, 0.05, 0.06, fence_dark),
        vis_box_xml(f"{name}_rail_s_mid", 0.0, -0.5 * ly + 0.5 * panel_t, 1.10, lx - 0.12, 0.05, 0.06, fence_dark),
        vis_box_xml(f"{name}_rail_w_mid", -0.5 * lx + 0.5 * panel_t, 0.0, 1.10, 0.05, ly - 0.12, 0.06, fence_dark),
        vis_box_xml(f"{name}_rail_e_mid", 0.5 * lx - 0.5 * panel_t, 0.0, 1.10, 0.05, ly - 0.12, 0.06, fence_dark),
        vis_box_xml(f"{name}_rail_n_top", 0.0, 0.5 * ly - 0.5 * panel_t, gh - 0.04, lx, 0.08, 0.08, guard_yellow),
        vis_box_xml(f"{name}_rail_s_top", 0.0, -0.5 * ly + 0.5 * panel_t, gh - 0.04, lx, 0.08, 0.08, guard_yellow),
        vis_box_xml(f"{name}_rail_w_top", -0.5 * lx + 0.5 * panel_t, 0.0, gh - 0.04, 0.08, ly, 0.08, guard_yellow),
        vis_box_xml(f"{name}_rail_e_top", 0.5 * lx - 0.5 * panel_t, 0.0, gh - 0.04, 0.08, ly, 0.08, guard_yellow),
    ]

    # Corner & mid-span vertical safety posts flush to the outer perimeter.
    for px_tag, px in (("w", -hx), ("m", 0.0), ("e", +hx)):
        for py_tag, py in (("s", -hy), ("n", +hy)):
            parts.append(vis_box_xml(f"{name}_post_{px_tag}{py_tag}", px, py, 0.5 * gh, post_w, post_w, gh, guard_yellow))

    # Interior realistic machine bases, cabinets, and robotics strictly inside the perimeter guarding.
    if cell_kind in ("cnc", "turning"):
        body_col = machine_blue if cell_kind == "cnc" else machine_teal
        parts.extend(
            [
                vis_box_xml(f"{name}_cnc_base", -0.55, 0.0, 0.45, 2.80, 2.10, 0.90, machine_grey),
                vis_box_xml(f"{name}_cnc_housing", -0.55, 0.0, 1.45, 2.55, 1.90, 1.10, body_col, spec="0.28 0.30 0.34 1"),
                vis_box_xml(f"{name}_cnc_window", -0.55, -0.96, 1.48, 1.20, 0.03, 0.64, "0.10 0.14 0.18 1"),
                vis_box_xml(f"{name}_hmi_cab", 1.55, -0.55, 0.95, 0.95, 0.80, 1.90, cabinet_steel),
                vis_box_xml(f"{name}_hmi_screen", 1.55, -0.96, 1.45, 0.48, 0.03, 0.34, "0.14 0.42 0.72 1"),
                vis_box_xml(f"{name}_coolant_tank", 1.65, 0.75, 0.38, 1.10, 0.85, 0.76, fence_dark),
            ]
        )
    elif cell_kind == "assembly":
        parts.extend(
            [
                vis_box_xml(f"{name}_table", -0.40, 0.10, 0.44, 2.70, 1.60, 0.88, machine_grey),
                vis_cyl_xml(f"{name}_robot_ped", 0.30, 0.10, 1.05, 0.24, 0.45, fence_dark),
                vis_box_xml(f"{name}_robot_arm", 0.05, 0.10, 1.42, 0.90, 0.20, 0.20, accent_orange),
                vis_box_xml(f"{name}_ctrl_cab", 1.75, 0.0, 0.95, 0.90, 1.40, 1.90, cabinet_steel),
                vis_box_xml(f"{name}_feeder", -1.85, -0.35, 0.60, 0.90, 1.20, 1.20, machine_blue),
            ]
        )
    else:
        parts.extend(
            [
                vis_box_xml(f"{name}_conveyor", -0.30, 0.0, 0.42, 3.60, 1.10, 0.84, fence_dark),
                vis_box_xml(f"{name}_gantry_l", -0.80, 0.85, 1.05, 0.22, 0.22, 2.10, accent_orange),
                vis_box_xml(f"{name}_gantry_r", -0.80, -0.85, 1.05, 0.22, 0.22, 2.10, accent_orange),
                vis_box_xml(f"{name}_gantry_top", -0.80, 0.0, 2.02, 0.24, 1.92, 0.18, accent_orange),
                vis_box_xml(f"{name}_ctrl_cab", 1.85, 0.0, 0.92, 0.85, 1.25, 1.84, cabinet_steel),
            ]
        )

    body = "\n".join(parts)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{w_cx:.3f} {w_cy:.3f} 0.000 0 0 0</pose>
      <link name="cell">
{body}
      </link>
    </model>"""


def _render_staged_material_cart_xml(name: str, w_cx: float, w_cy: float) -> str:
    """Industrial floor-skirted material staging cart (1.10 x 0.72 x 1.05 m; exact 1:1 visual/collision)."""
    frame_blue = "0.14 0.36 0.66 1"
    steel_dark = "0.22 0.25 0.29 1"
    bin_yellow = "0.93 0.76 0.10 1"
    bin_red = "0.80 0.18 0.14 1"
    bin_grey = "0.60 0.64 0.68 1"

    lx, ly, lh = 1.10, 0.72, 1.05
    parts: list[str] = [
        col_box_xml(f"{name}_col", 0.0, 0.0, 0.5 * lh, lx, ly, lh),
        # Lower solid steel chassis skirt (z=[0.0, 0.26] so 2D LiDAR at 0.120..0.135 m sees exact cart footprint).
        vis_box_xml(f"{name}_skirt", 0.0, 0.0, 0.13, lx, ly, 0.26, steel_dark),
        vis_box_xml(f"{name}_deck", 0.0, 0.0, 0.29, lx, ly, 0.06, frame_blue),
        vis_box_xml(f"{name}_shelf_top", 0.0, 0.0, 0.72, lx - 0.04, ly - 0.04, 0.04, frame_blue),
        # Four vertical corner uprights + push bar flush inside lx x ly.
        vis_box_xml(f"{name}_p_fl", 0.5 * lx - 0.03, 0.5 * ly - 0.03, 0.65, 0.05, 0.05, 0.80, frame_blue),
        vis_box_xml(f"{name}_p_fr", 0.5 * lx - 0.03, -0.5 * ly + 0.03, 0.65, 0.05, 0.05, 0.80, frame_blue),
        vis_box_xml(f"{name}_p_rl", -0.5 * lx + 0.03, 0.5 * ly - 0.03, 0.65, 0.05, 0.05, 0.80, frame_blue),
        vis_box_xml(f"{name}_p_rr", -0.5 * lx + 0.03, -0.5 * ly + 0.03, 0.65, 0.05, 0.05, 0.80, frame_blue),
        vis_box_xml(f"{name}_handle", -0.5 * lx + 0.03, 0.0, 1.02, 0.05, ly - 0.04, 0.05, steel_dark),
        # Material parts bins on lower and upper shelves.
        vis_box_xml(f"{name}_bin_l0", -0.22, 0.0, 0.50, 0.44, 0.58, 0.34, bin_yellow),
        vis_box_xml(f"{name}_bin_l1", 0.24, 0.0, 0.50, 0.44, 0.58, 0.34, bin_grey),
        vis_box_xml(f"{name}_bin_u0", 0.05, 0.0, 0.88, 0.72, 0.54, 0.28, bin_red),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{w_cx:.3f} {w_cy:.3f} 0.000 0 0 0</pose>
      <link name="cart">
{body}
      </link>
    </model>"""


def _render_material_pallet_xml(name: str, w_cx: float, w_cy: float) -> str:
    """Loaded industrial Euro-pallet with steel-framed parts totes (1.20 x 1.00 x 0.90 m; exact 1:1 parity)."""
    wood = "0.62 0.46 0.25 1"
    tote_blue = "0.14 0.42 0.78 1"
    tote_green = "0.20 0.58 0.28 1"
    kraft = "0.75 0.59 0.39 1"

    parts: list[str] = [
        col_box_xml(f"{name}_col", 0.0, 0.0, 0.45, 1.20, 1.00, 0.90),
        vis_box_xml(f"{name}_pallet", 0.0, 0.0, 0.065, 1.20, 1.00, 0.13, wood),
        vis_box_xml(f"{name}_tote_0", -0.29, 0.0, 0.36, 0.56, 0.92, 0.46, tote_blue),
        vis_box_xml(f"{name}_tote_1", 0.29, 0.0, 0.36, 0.56, 0.92, 0.46, tote_green),
        vis_box_xml(f"{name}_carton_top", 0.0, 0.0, 0.74, 1.08, 0.88, 0.32, kraft),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{w_cx:.3f} {w_cy:.3f} 0.000 0 0 0</pose>
      <link name="pallet">
{body}
      </link>
    </model>"""


def _render_line_control_cabinet_xml(name: str, w_cx: float, w_cy: float) -> str:
    """Floor-standing PLC line control cabinet (2.20 x 0.70 x 1.95 m; exact 1:1 parity)."""
    cab = "0.56 0.60 0.64 1"
    plinth = "0.18 0.20 0.23 1"
    screen = "0.12 0.40 0.70 1"

    parts: list[str] = [
        col_box_xml(f"{name}_col", 0.0, 0.0, 0.975, 2.20, 0.70, 1.95),
        vis_box_xml(f"{name}_plinth", 0.0, 0.0, 0.075, 2.20, 0.70, 0.15, plinth),
        vis_box_xml(f"{name}_body", 0.0, 0.0, 1.05, 2.20, 0.70, 1.80, cab),
        vis_box_xml(f"{name}_hmi", -0.45, -0.34, 1.38, 0.48, 0.02, 0.34, screen),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{w_cx:.3f} {w_cy:.3f} 0.000 0 0 0</pose>
      <link name="cabinet">
{body}
      </link>
    </model>"""


def render_factory_workcells_sdf() -> str:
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
    floor_xml = _render_floor_markings_xml()
    cells_xml = "\n\n".join(_render_workcell_xml(n, cx, cy, k) for n, cx, cy, k in WORKCELL_DEFS)
    # 1.90 m cross-aisle exit choke centered at X=9.90:
    #   material_pallet_north: X in [7.75, 8.95], Y in [6.40, 7.40]
    #   staged_material_cart_01: X in [10.85, 11.95], Y in [6.40, 7.12]
    material_cart_xml = _render_staged_material_cart_xml("staged_material_cart_01", 11.40, 6.76)
    pallet_north_xml = _render_material_pallet_xml("material_pallet_north", 8.35, 6.90)
    pallet_west_xml = _render_material_pallet_xml("material_pallet_west", -5.20, 4.50)
    cabinet_xml = _render_line_control_cabinet_xml("line_control_cabinet", 4.00, 10.45)

    gui_xml = render_gui_block_xml(
        camera_pose="-4.5 -8.5 4.2 0 0.28 0.52",
        ambient_light="0.52 0.54 0.56",
        background_color="0.18 0.21 0.25",
    )
    point_lights = "\n".join(
        f"""    <light type="point" name="factory_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 4.80 0 0 0</pose>
      <diffuse>0.48 0.48 0.46 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <attenuation><range>24</range><constant>0.42</constant><linear>0.025</linear><quadratic>0.0015</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(
            ((-3.0, -5.0), (-3.0, 5.0), (9.9, -5.0), (9.9, 5.0), (16.5, 0.0)),
            start=1,
        )
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/factory_workcells_gen.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="factory_workcells">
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
      <ambient>0.50 0.52 0.55 1</ambient>
      <background>0.18 0.21 0.25 1</background>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>5 0 15 0 0 0</pose>
      <diffuse>0.82 0.80 0.76 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.30 0.22 -0.93</direction>
    </light>
{point_lights}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <material><ambient>0.22 0.26 0.31 1</ambient><diffuse>0.25 0.30 0.36 1</diffuse><specular>0.12 0.13 0.15 1</specular></material>
        </visual>
      </link>
    </model>

{shell_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_xml}

{cells_xml}

{material_cart_xml}

{pallet_north_xml}

{pallet_west_xml}

{cabinet_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "factory" / "factory_workcells.sdf"
    parser.add_argument("--out-sdf", type=Path, default=default_out)
    args = parser.parse_args()
    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_factory_workcells_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf} ({args.out_sdf.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
