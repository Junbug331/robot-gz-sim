#!/usr/bin/env python3
"""Generate watertight binary STL visual meshes for the .93 lifter rig and real rack cart.

Zero external dependencies (Python stdlib only). Reads all dimensions from rig_params.py so
updating measured tape numbers and re-running this script regenerates every mesh in metres.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
_COMMON_DIR = _HERE.parent / "common"
for _p in (str(_HERE), str(_COMMON_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from rig_params import DEFAULT_REAL_RACK, RealRackParams, RigParams  # noqa: E402
from generate_realsense_d455_meshes import (  # noqa: E402
    build_realsense_d455_combined_tris as _build_d455_combined_tris,
    build_wt901_housing_tris as _build_wt901_housing_tris,
)
from stl_primitives import (  # noqa: E402
    Tri,
    Vec3,
    annular_ring_y as _annular_ring_y,
    box_tris as _box_tris,
    cylinder_axis as _cylinder_axis,
    extrude_polygon_x as _extrude_polygon_x,
    extrude_polygon_y as _extrude_polygon_y,
    extrude_polygon_z as _extrude_polygon_z,
    rounded_rect_ring as _rounded_rect_ring,
    transform_tris as _transform_tris,
    tube_path as _tube_path,
    write_binary_stl as _write_binary_stl,
)

# The archived browser STL has a taller enclosure and raised hatch. Gazebo uses rear_panel.xacro.
PREVIEW_RIG = RigParams(box_top_z_m=0.285, deck_box_gap_m=0.016)

# Real rig D455 mount poses (x/y/rpy from rig .93 collision_config.json; z=0.060 front / 0.215 back from user 2026-12-14 rig measurement) and sim-owned WT901 mount pose (base_link, metres/rad).
FRONT_D455_XYZ: Vec3 = (0.562, 0.059, 0.060)
FRONT_D455_RPY: Vec3 = (0.0, -0.033161, 0.0)
BACK_D455_XYZ: Vec3 = (-0.562, -0.059, 0.215)
BACK_D455_RPY: Vec3 = (0.0, 0.008727, 3.141593)
WT901_IMU_XYZ: Vec3 = (-0.460, 0.000, 0.2925)
WT901_IMU_RPY: Vec3 = (0.0, 0.0, 0.0)

# Visual-only recessed camera bay envelopes (0% self-occlusion for 87x58 deg depth/IR & 90x65 deg RGB).
FRONT_CAM_BAY_X_MIN = 0.535
FRONT_CAM_BAY_Y_MIN = -0.145
FRONT_CAM_BAY_Y_MAX = 0.165
FRONT_CAM_BAY_Z_MAX = 0.120

REAR_CAM_BAY_X_MAX = -0.535
REAR_CAM_BAY_Y_MIN = -0.165
REAR_CAM_BAY_Y_MAX = 0.145
REAR_CAM_BAY_Z_MAX = 0.275


# ---------------------------------------------------------------------------
# Robot (.93 Jetson Lifter Rig) mesh builders
# ---------------------------------------------------------------------------


def _build_rig_hull_main(rig: RigParams) -> list[Tri]:
    """Main dark-slate lower chassis body with TiM571 corner pockets and front D455 recessed bay."""
    hx = rig.hull_len_m * 0.5
    hy = rig.hull_wid_m * 0.5
    z_bot = rig.hull_bottom_z_m
    z_top = rig.hull_top_z_m
    z_pocket_bot = rig.lidar_scan_z_m - 0.036  # lower bumper shelf beneath TiM571 window
    z_bay_top = min(FRONT_CAM_BAY_Z_MAX, z_top - 0.015)
    r = rig.hull_corner_r_m
    cut_x = hx - 0.145
    cut_y = hy - 0.135

    tris: list[Tri] = []

    # 1. Lower hull layer (z_bot .. z_pocket_bot): convex pieces leaving the front D455 bay open.
    lower_main = _rounded_rect_ring(-hx, FRONT_CAM_BAY_X_MIN, -hy, hy, r, 0.0, 0.0, r, segs=8)
    tris.extend(_extrude_polygon_z(lower_main, z_bot, z_pocket_bot))
    lower_fr = _rounded_rect_ring(FRONT_CAM_BAY_X_MIN, hx, -hy, FRONT_CAM_BAY_Y_MIN, 0.0, r, 0.0, 0.0, segs=8)
    lower_fl = _rounded_rect_ring(FRONT_CAM_BAY_X_MIN, hx, FRONT_CAM_BAY_Y_MAX, hy, 0.0, 0.0, r, 0.0, segs=8)
    tris.extend(_extrude_polygon_z(lower_fr, z_bot, z_pocket_bot))
    tris.extend(_extrude_polygon_z(lower_fl, z_bot, z_pocket_bot))

    # 2. Mid hull layer (z_pocket_bot .. z_bay_top): TiM571 corner cutouts + front D455 bay open.
    #    Rear-left (-X,+Y) pocket sits at x < -cut_x, y > cut_y; front-right (+X,-Y) pocket at x > cut_x, y < -cut_y.
    mid_center = _rounded_rect_ring(-cut_x, cut_x, -hy, hy, 0.0, 0.0, 0.0, 0.0, segs=4)
    tris.extend(_extrude_polygon_z(mid_center, z_pocket_bot, z_bay_top))
    mid_rear = _rounded_rect_ring(-hx, -cut_x, -hy, cut_y, r, 0.0, 0.0, 0.0, segs=8)
    tris.extend(_extrude_polygon_z(mid_rear, z_pocket_bot, z_bay_top))
    mid_front_spine = _rounded_rect_ring(cut_x, FRONT_CAM_BAY_X_MIN, -cut_y, hy, 0.0, 0.0, 0.0, 0.0, segs=4)
    tris.extend(_extrude_polygon_z(mid_front_spine, z_pocket_bot, z_bay_top))
    mid_fr_cheek = _rounded_rect_ring(FRONT_CAM_BAY_X_MIN, hx, -cut_y, FRONT_CAM_BAY_Y_MIN, 0.0, 0.0, 0.0, 0.0, segs=4)
    mid_fl_cheek = _rounded_rect_ring(FRONT_CAM_BAY_X_MIN, hx, FRONT_CAM_BAY_Y_MAX, hy, 0.0, 0.0, r, 0.0, segs=8)
    tris.extend(_extrude_polygon_z(mid_fr_cheek, z_pocket_bot, z_bay_top))
    tris.extend(_extrude_polygon_z(mid_fl_cheek, z_pocket_bot, z_bay_top))

    # 3. Top structural bridge (z_bay_top .. z_top): continuous across front above the camera bay,
    #    preserving the diagonal TiM571 corner cutouts.
    upper_ring: list[tuple[float, float]] = [
        (cut_x, -hy),
        (cut_x, -cut_y),
        (hx, -cut_y),
    ]
    for k in range(9):
        a = (math.pi * 0.5) * (k / 8.0)
        upper_ring.append((hx - r + r * math.cos(a), hy - r + r * math.sin(a)))
    upper_ring.extend([
        (-cut_x, hy),
        (-cut_x, cut_y),
        (-hx, cut_y),
    ])
    for k in range(9):
        a = math.pi + (math.pi * 0.5) * (k / 8.0)
        upper_ring.append((-hx + r + r * math.cos(a), -hy + r + r * math.sin(a)))
    tris.extend(_extrude_polygon_z(upper_ring, z_bay_top, z_top))
    return tris


def _build_rig_hull_bumpers(rig: RigParams) -> list[Tri]:
    """Light-grey corner bumper end-caps split cleanly around the front D455 bay."""
    hx = rig.hull_len_m * 0.5 + 0.002
    hy = rig.hull_wid_m * 0.5 + 0.002
    z_bot = rig.hull_bottom_z_m + 0.002
    z_mid = rig.lidar_scan_z_m - 0.034
    z_top = rig.hull_top_z_m - 0.004
    cap_len = 0.135
    r = rig.hull_corner_r_m

    tris: list[Tri] = []
    # Front lower bumper split left/right of the front D455 bay (y in [FRONT_CAM_BAY_Y_MIN, FRONT_CAM_BAY_Y_MAX]).
    front_low_r = _rounded_rect_ring(hx - cap_len, hx, -hy, FRONT_CAM_BAY_Y_MIN, 0.0, r, 0.0, 0.0, segs=8)
    front_low_l = _rounded_rect_ring(hx - cap_len, hx, FRONT_CAM_BAY_Y_MAX, hy, 0.0, 0.0, r, 0.0, segs=8)
    rear_low = _rounded_rect_ring(-hx, -hx + cap_len, -hy, hy, r, 0.0, 0.0, r, segs=8)
    tris.extend(_extrude_polygon_z(front_low_r, z_bot, z_mid))
    tris.extend(_extrude_polygon_z(front_low_l, z_bot, z_mid))
    tris.extend(_extrude_polygon_z(rear_low, z_bot, z_mid))

    # Full-height corner caps on the two non-lidar corners: (+X,+Y) and (-X,-Y).
    fl_cap = _rounded_rect_ring(hx - cap_len, hx, hy - 0.145, hy, 0.0, 0.0, r, 0.0, segs=8)
    rr_cap = _rounded_rect_ring(-hx, -hx + cap_len, -hy, -hy + 0.145, r, 0.0, 0.0, 0.0, segs=8)
    tris.extend(_extrude_polygon_z(fl_cap, z_mid, z_top))
    tris.extend(_extrude_polygon_z(rr_cap, z_mid, z_top))
    return tris


def _build_rig_electronics_box(rig: RigParams) -> list[Tri]:
    """Tall grey rear electronics enclosure with rear D455 recessed bay and top hatch."""
    x0 = -rig.hull_len_m * 0.5
    x1 = x0 + rig.box_len_m
    hy = rig.box_wid_m * 0.5
    z0 = rig.hull_top_z_m
    z1 = rig.box_top_z_m
    z_bay_top = min(REAR_CAM_BAY_Z_MAX, z1 - 0.008)
    r = rig.box_corner_r_m

    tris: list[Tri] = []
    # Main enclosure walls around the rear D455 bay (z0 .. z_bay_top): 3 convex blocks.
    front_block = _rounded_rect_ring(REAR_CAM_BAY_X_MAX, x1, -hy, hy, 0.0, 0.012, 0.012, 0.0, segs=6)
    rear_right_cheek = _rounded_rect_ring(x0, REAR_CAM_BAY_X_MAX, -hy, REAR_CAM_BAY_Y_MIN, r, 0.0, 0.0, 0.0, segs=8)
    rear_left_cheek = _rounded_rect_ring(x0, REAR_CAM_BAY_X_MAX, REAR_CAM_BAY_Y_MAX, hy, 0.0, 0.0, 0.0, r, segs=8)
    tris.extend(_extrude_polygon_z(front_block, z0, z_bay_top))
    tris.extend(_extrude_polygon_z(rear_right_cheek, z0, z_bay_top))
    tris.extend(_extrude_polygon_z(rear_left_cheek, z0, z_bay_top))

    # Full-width top bridge above the rear D455 bay (z_bay_top .. z1 - 0.005).
    body_ring = _rounded_rect_ring(x0, x1, -hy, hy, r, 0.012, 0.012, r, segs=8)
    tris.extend(_extrude_polygon_z(body_ring, z_bay_top, z1 - 0.005))
    # Slightly beveled top cap plate.
    top_ring = _rounded_rect_ring(x0 + 0.003, x1 - 0.003, -hy + 0.003, hy - 0.003,
                                  r - 0.003, 0.010, 0.010, r - 0.003, segs=8)
    tris.extend(_extrude_polygon_z(top_ring, z1 - 0.005, z1))

    # Recessed top access hatch panel (+0.0025 m crisp step lip).
    hatch_ring = _rounded_rect_ring(x0 + 0.055, x1 - 0.045, -hy + 0.070, hy - 0.070,
                                    0.015, 0.015, 0.015, 0.015, segs=5)
    tris.extend(_extrude_polygon_z(hatch_ring, z1, z1 + 0.0025))
    return tris


def _build_rig_box_handle(rig: RigParams) -> list[Tri]:
    """Stainless steel U-shaped pull handle and quarter-turn latch on top of the electronics box."""
    bx = rig.box_center_x_m
    hy = rig.box_wid_m * 0.5
    z_top = rig.box_top_z_m + 0.0025
    span = rig.box_handle_len_m * 0.5
    h = rig.box_handle_h_m
    hy_pos = hy - 0.115
    rad = 0.0055

    # U-handle mounted near the +Y end of the top hatch (matching rig top/side photos).
    pts: list[Vec3] = [
        (bx - span, hy_pos, z_top),
        (bx - span, hy_pos, z_top + h - 0.008),
        (bx - span + 0.008, hy_pos, z_top + h),
        (bx + span - 0.008, hy_pos, z_top + h),
        (bx + span, hy_pos, z_top + h - 0.008),
        (bx + span, hy_pos, z_top),
    ]
    tris = _tube_path(pts, rad, segs=10)
    # Quarter-turn chrome latch near the -Y end of the top hatch.
    tris.extend(_cylinder_axis((bx, -hy + 0.100, z_top), (bx, -hy + 0.100, z_top + 0.007), 0.011, segs=14))
    return tris


def _build_rig_deck_plate(rig: RigParams) -> list[Tri]:
    """Rounded brushed-aluminum lift deck plate in lift_deck_link local coordinates."""
    hx = rig.deck_len_m * 0.5
    hy = rig.deck_wid_m * 0.5
    t_tot = rig.deck_thick_m
    z0 = -t_tot * 0.5
    z1 = z0 + rig.deck_plate_thick_m
    r = rig.deck_corner_r_m

    ring = _rounded_rect_ring(-hx, hx, -hy, hy, r, r, r, r, segs=10)
    return _extrude_polygon_z(ring, z0, z1)


def _build_rig_deck_pad(rig: RigParams) -> list[Tri]:
    """Dark blue-green textured anti-slip deck mat on top of the aluminum plate."""
    inset = 0.004
    hx = rig.deck_len_m * 0.5 - inset
    hy = rig.deck_wid_m * 0.5 - inset
    t_tot = rig.deck_thick_m
    z0 = -t_tot * 0.5 + rig.deck_plate_thick_m
    z1 = t_tot * 0.5
    r = max(0.01, rig.deck_corner_r_m - inset)

    ring = _rounded_rect_ring(-hx, hx, -hy, hy, r, r, r, r, segs=10)
    return _extrude_polygon_z(ring, z0, z1)


def _build_rig_lift_base_mech(rig: RigParams) -> list[Tri]:
    """Twin ORGO-30 outer actuator housings and base subframe fixed to base_link."""
    cx = rig.deck_center_x_m
    z_bot = rig.hull_bottom_z_m + 0.015
    z_top = rig.hull_top_z_m - 0.002
    h = z_top - z_bot
    zc = (z_bot + z_top) * 0.5

    tris: list[Tri] = []
    # Two outer vertical actuator barrels centered under the deck's front/rear bolt pairs.
    for dx in (-0.28, 0.28):
        for dy in (-0.18, 0.18):
            tris.extend(_box_tris(cx + dx, dy, zc, 0.076, 0.076, h))
        # Cross tie beam linking left/right actuator housings.
        tris.extend(_box_tris(cx + dx, 0.0, z_bot + 0.025, 0.055, 0.42, 0.045))
    # Central longitudinal spine housing.
    tris.extend(_box_tris(cx, 0.0, z_bot + 0.025, 0.62, 0.14, 0.045))
    return tris


def _build_rig_lift_upper_mech(rig: RigParams) -> list[Tri]:
    """Telescopic steel lift columns and upper yoke attached to lift_deck_link (visible when raised)."""
    z_top = -rig.deck_thick_m * 0.5
    col_h = rig.deck_stroke_m + 0.028  # stays engaged inside base housings at full 100 mm lift
    z_bot = z_top - col_h
    zc = (z_bot + z_top) * 0.5

    tris: list[Tri] = []
    # Four telescoping polished-steel guide columns matching the 4 bolt pairs on top of the deck.
    for dx in (-0.28, 0.28):
        for dy in (-0.18, 0.18):
            tris.extend(_box_tris(dx, dy, zc, 0.052, 0.052, col_h))
        # Upper yoke cross-bar beneath the deck plate.
        tris.extend(_box_tris(dx, 0.0, z_top - 0.018, 0.068, 0.44, 0.032))
    # Two longitudinal under-deck support rails.
    for dy in (-0.18, 0.18):
        tris.extend(_box_tris(0.0, dy, z_top - 0.018, 0.72, 0.045, 0.028))
    return tris


def _build_sick_tim_tris() -> list[Tri]:
    """Upright SICK TiM571 housing matching sick_tim_upright_link in lifter_amr.urdf.xacro."""
    tris = _box_tris(0.0, 0.0, -0.0365, 0.060, 0.061, 0.046)
    tris.extend(_cylinder_axis((0.0, 0.0, -0.014), (0.0, 0.0, 0.022), 0.029, segs=18))
    tris.extend(_cylinder_axis((0.0, 0.0, 0.021), (0.0, 0.0, 0.027), 0.030, segs=18))
    return tris


def _build_rig_combined_model_stl(rig: RigParams) -> list[Tri]:
    """Single-mesh binary model.stl of lifter_amr at rest in base_link metres (for GET /api/models/<name>/mesh)."""
    tris: list[Tri] = []
    tris.extend(_build_rig_hull_main(rig))
    tris.extend(_build_rig_hull_bumpers(rig))
    tris.extend(_build_rig_electronics_box(rig))
    tris.extend(_build_rig_box_handle(rig))
    tris.extend(_build_rig_lift_base_mech(rig))

    # Lowered lift deck at rest (lift_deck_joint origin = (deck_center_x, 0, deck_down_top - deck_thick/2)).
    deck_xyz = (rig.deck_center_x_m, 0.0, rig.deck_down_top_z_m - rig.deck_thick_m * 0.5)
    tris.extend(_transform_tris(_build_rig_deck_plate(rig), deck_xyz))
    tris.extend(_transform_tris(_build_rig_deck_pad(rig), deck_xyz))
    tris.extend(_transform_tris(_build_rig_lift_upper_mech(rig), deck_xyz))

    # Drive wheels (y = +/- wheel_base/2, z = wheel_radius) touching z = 0 floor.
    for sy in (-1.0, 1.0):
        wy = sy * rig.wheel_base_m * 0.5
        tris.extend(_cylinder_axis((0.0, wy - 0.021, rig.wheel_radius_m), (0.0, wy + 0.021, rig.wheel_radius_m),
                                   rig.wheel_radius_m, segs=20))

    # Four corner support casters touching z = 0 floor.
    for cx in (-0.520, 0.520):
        for cy in (-0.240, 0.240):
            tris.extend(_cylinder_axis((cx, cy - 0.014, 0.030), (cx, cy + 0.014, 0.030), 0.030, segs=14))

    # Front red E-stop button (moved clear of front D455 bay to y = -0.180).
    tris.extend(_cylinder_axis((rig.hull_len_m * 0.5 - 0.007, -0.180, 0.082),
                               (rig.hull_len_m * 0.5 + 0.007, -0.180, 0.082), 0.015, segs=14))

    # Dual diagonal upright SICK TiM571 LiDARs.
    tim = _build_sick_tim_tris()
    tris.extend(_transform_tris(tim, (rig.lidar_0_x_m, rig.lidar_0_y_m, rig.lidar_scan_z_m),
                                (0.0, 0.0, rig.lidar_0_yaw_rad)))
    tris.extend(_transform_tris(tim, (rig.lidar_1_x_m, rig.lidar_1_y_m, rig.lidar_scan_z_m),
                                (0.0, 0.0, rig.lidar_1_yaw_rad)))

    # Front and rear RealSense D455 housings at exact rig .93 depth joint poses.
    d455 = _build_d455_combined_tris()
    tris.extend(_transform_tris(d455, FRONT_D455_XYZ, FRONT_D455_RPY))
    tris.extend(_transform_tris(d455, BACK_D455_XYZ, BACK_D455_RPY))

    # Dedicated WitMotion WT901C IMU housing at sim-owned mount pose on rear electronics box.
    tris.extend(_transform_tris(_build_wt901_housing_tris(), WT901_IMU_XYZ, WT901_IMU_RPY))
    return tris


# ---------------------------------------------------------------------------
# Cart (real_rack) mesh builders
# ---------------------------------------------------------------------------


def _build_rack_steel_frame(cart: RealRackParams) -> list[Tri]:
    """White painted rectangular-tube steel perimeter frame and cross-bars (z >= underside_z_m)."""
    hl = cart.frame_len_m * 0.5
    hw = cart.frame_wid_m * 0.5
    rh = cart.frame_rail_h_m
    rw = cart.frame_rail_w_m
    zc = cart.underside_z_m + rh * 0.5

    tris: list[Tri] = []
    # Two long outer side rails.
    for sy in (-1.0, 1.0):
        tris.extend(_box_tris(0.0, sy * (hw - rw * 0.5), zc, cart.frame_len_m, rw, rh))
    # Two short end rails.
    for sx in (-1.0, 1.0):
        tris.extend(_box_tris(sx * (hl - rw * 0.5), 0.0, zc, rw, cart.frame_wid_m - 2.0 * rw, rh))
    # Cross-members at the caster mounting stations and mid-span (strictly flush with underside_z_m).
    for cx in (-cart.length_nom_m * 0.5, 0.0, cart.length_nom_m * 0.5):
        tris.extend(_box_tris(cx, 0.0, zc, 0.055, cart.frame_wid_m - 2.0 * rw, rh))
    # Four steel caster top mounting pads flush at underside_z_m.
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            tris.extend(_box_tris(sx * cart.length_nom_m * 0.5, sy * cart.width_m * 0.5,
                                  cart.underside_z_m + 0.004, 0.095, 0.080, 0.008))
    return tris


def _build_rack_bolster_rails(cart: RealRackParams) -> list[Tri]:
    """Twin longitudinal padded beige canvas bolster rails sitting atop the white steel frame."""
    z_base = cart.underside_z_m + cart.frame_rail_h_m
    bh = cart.bolster_h_m
    bw = cart.bolster_w_m
    hw = cart.frame_wid_m * 0.5
    x0 = -cart.frame_len_m * 0.5 + cart.headboard_thick_m + 0.015
    x1 = cart.frame_len_m * 0.5 - 0.015
    r = min(0.022, bh * 0.35, bw * 0.35)

    tris: list[Tri] = []
    for sy in (-1.0, 1.0):
        yc = sy * (hw - bw * 0.5)
        ring_yz = _rounded_rect_ring(yc - bw * 0.5, yc + bw * 0.5, z_base, z_base + bh,
                                     0.008, 0.008, r, r, segs=6)
        tris.extend(_extrude_polygon_x(ring_yz, x0, x1))
    return tris


def _build_rack_divider(cart: RealRackParams) -> list[Tri]:
    """Single padded dark navy/black vertical divider centered at origin (instanced 13x)."""
    ht = cart.divider_thick_m * 0.5
    hw = cart.divider_wid_m * 0.5
    h = cart.divider_h_m
    r = 0.042

    # Rounded top corners, squared bottom edge sitting into the padded bolster channel.
    ring_yz = _rounded_rect_ring(-hw, hw, 0.0, h, 0.010, 0.010, r, r, segs=6)
    tris = _extrude_polygon_x(ring_yz, -ht * 0.65, ht * 0.65)
    # Slight puffed center pad on both faces for stitched cushion relief.
    inner_yz = _rounded_rect_ring(-hw + 0.016, hw - 0.016, 0.016, h - 0.016,
                                  0.008, 0.008, max(0.01, r - 0.014), max(0.01, r - 0.014), segs=5)
    tris.extend(_extrude_polygon_x(inner_yz, -ht, ht))
    return tris


def _build_rack_headboard(cart: RealRackParams) -> list[Tri]:
    """Tall slightly angled dark-grey padded end panel at the cart's -X end."""
    x_end = -cart.frame_len_m * 0.5
    z_base = cart.underside_z_m + cart.frame_rail_h_m
    h = cart.headboard_h_m
    t = cart.headboard_thick_m
    hw = cart.frame_wid_m * 0.5
    lean = 0.055  # subtle outward lean matching rolltainer3.jpg and vid_003.jpg

    # Side profile in (x, z) extruded across cart width Y.
    ring_xz = [
        (x_end, z_base),
        (x_end + t, z_base),
        (x_end + t - lean, z_base + h - 0.045),
        (x_end - lean, z_base + h - 0.045),
    ]
    tris = _extrude_polygon_y(ring_xz, -hw, hw)
    # Rounded padded top bumper bolster across the top edge of the headboard.
    top_x = x_end + t * 0.5 - lean
    top_z = z_base + h - 0.024
    tris.extend(_cylinder_axis((top_x, -hw, top_z), (top_x, hw, top_z), t * 0.62, segs=14))
    return tris


def _build_rack_tow_handle(cart: RealRackParams) -> list[Tri]:
    """White painted tubular U-shaped push/tow handle protruding from the -X headboard."""
    x_end = -cart.frame_len_m * 0.5
    z_base = cart.underside_z_m + cart.frame_rail_h_m
    zh = z_base + cart.handle_z_above_frame_m
    lean = 0.055 * (cart.handle_z_above_frame_m / cart.headboard_h_m)
    x_mount = x_end - lean + 0.010
    x_tip = x_mount - cart.handle_protrusion_m
    hy = cart.frame_wid_m * 0.34
    rad = 0.014

    pts: list[Vec3] = [
        (x_mount, -hy, zh),
        (x_tip + 0.035, -hy, zh),
        (x_tip, -hy + 0.035, zh),
        (x_tip, hy - 0.035, zh),
        (x_tip + 0.035, hy, zh),
        (x_mount, hy, zh),
    ]
    return _tube_path(pts, rad, segs=12)


def _build_rack_caster_fork(cart: RealRackParams) -> list[Tri]:
    """Stamped galvanized steel swivel caster fork in swivel-pivot local coordinates (z=0 at plate)."""
    off = cart.swivel_offset_m
    drop = cart.underside_z_m - cart.wheel_radius_m  # pivot z=0 down to axle z=-drop
    inner_half_y = cart.wheel_tread_w_m * 0.5 + 0.006
    leg_t = 0.007

    tris: list[Tri] = []
    # Swivel raceway collar + top plate.
    tris.extend(_cylinder_axis((0.0, 0.0, -0.022), (0.0, 0.0, -0.002), 0.034, segs=16))
    tris.extend(_box_tris(0.0, 0.0, -0.005, 0.088, 0.072, 0.008))
    # Top fork crown bridging from kingpin to the two side legs.
    tris.extend(_box_tris(-off * 0.35, 0.0, -0.028, 0.075, (inner_half_y + leg_t) * 2.0, 0.014))

    # Two angled stamped steel fork legs sweeping from crown to wheel axle (-off, +/-y, -drop).
    leg_profile_xz = [
        (0.022, -0.024),
        (-0.028, -0.024),
        (-off - 0.020, -drop - 0.016),
        (-off + 0.018, -drop - 0.016),
    ]
    for sy in (-1.0, 1.0):
        y0 = sy * inner_half_y
        y1 = sy * (inner_half_y + leg_t)
        tris.extend(_extrude_polygon_y(leg_profile_xz, min(y0, y1), max(y0, y1)))

    # Hex axle bolt passing through both fork legs.
    ax_hy = inner_half_y + leg_t + 0.008
    tris.extend(_cylinder_axis((-off, -ax_hy, -drop), (-off, ax_hy, -drop), 0.0085, segs=6))
    return tris


def _build_rack_wheel_tire(cart: RealRackParams) -> list[Tri]:
    """Yellow polyurethane caster wheel tread in wheel-axle local coordinates."""
    r_out = cart.wheel_radius_m
    r_in = r_out * 0.68
    return _annular_ring_y(0.0, cart.wheel_tread_w_m, r_in, r_out, bevel=0.005, segs=32)


def _build_rack_wheel_hub(cart: RealRackParams) -> list[Tri]:
    """Dark metallic 5-spoke caster hub and bearing boss in wheel-axle local coordinates."""
    r_rim = cart.wheel_radius_m * 0.70
    r_boss = cart.wheel_radius_m * 0.28
    w = cart.wheel_tread_w_m

    tris = _annular_ring_y(0.0, w * 0.82, r_rim * 0.84, r_rim, bevel=0.002, segs=24)
    tris.extend(_cylinder_axis((0.0, -w * 0.52, 0.0), (0.0, w * 0.52, 0.0), r_boss, segs=18))
    # Five radial spokes matching step4_wheel.jpg.
    for k in range(5):
        ang = 2.0 * math.pi * k / 5.0
        p0 = (r_boss * 0.8 * math.cos(ang), 0.0, r_boss * 0.8 * math.sin(ang))
        p1 = (r_rim * 0.9 * math.cos(ang), 0.0, r_rim * 0.9 * math.sin(ang))
        tris.extend(_cylinder_axis(p0, p1, 0.0045, segs=8))
    return tris


def _build_rack_wire_panel() -> list[Tri]:
    """Unit 1.0 x 0.022 x 1.0 m framed wire-mesh side/door panel centered at origin."""
    frame_t = 0.022
    wire_t = 0.005
    tris: list[Tri] = []
    # Perimeter tubular steel frame (left/right stiles, bottom/top rails).
    for sx in (-0.5 + frame_t * 0.5, 0.5 - frame_t * 0.5):
        tris.extend(_box_tris(sx, 0.0, 0.0, frame_t, frame_t, 1.0))
    for sz in (-0.5 + frame_t * 0.5, 0.5 - frame_t * 0.5):
        tris.extend(_box_tris(0.0, 0.0, sz, 1.0 - 2.0 * frame_t, frame_t, frame_t))
    # Interior wire grid (6 vertical, 8 horizontal rods) scaled with panel dimensions.
    inner_span = 1.0 - 2.0 * frame_t
    for i in range(1, 7):
        vx = -0.5 + frame_t + inner_span * (i / 7.0)
        tris.extend(_box_tris(vx, 0.0, 0.0, wire_t, wire_t, inner_span))
    for j in range(1, 9):
        vz = -0.5 + frame_t + inner_span * (j / 9.0)
        tris.extend(_box_tris(0.0, 0.0, vz, inner_span, wire_t, wire_t))
    return tris


def generate_all(
    rig: RigParams = PREVIEW_RIG,
    cart: RealRackParams = DEFAULT_REAL_RACK,
    models_root: Path | None = None,
) -> dict[Path, int]:
    """Generate all lifter rig and real-rack binary STLs under sim/robot-gz-sim/models/; returns {path: bytes}."""
    root = models_root or _HERE.parent
    rig_model_dir = root / "lifter_amr"
    rig_dir = rig_model_dir / "meshes"
    rack_dir = root / "rolltainers" / "meshes"

    specs: list[tuple[Path, list[Tri], str]] = [
        (rig_dir / "rig_hull_main.stl", _build_rig_hull_main(rig), "rig_hull_main"),
        (rig_dir / "rig_hull_bumpers.stl", _build_rig_hull_bumpers(rig), "rig_hull_bumpers"),
        (rig_dir / "rig_electronics_box.stl", _build_rig_electronics_box(rig), "rig_electronics_box"),
        (rig_dir / "rig_box_handle.stl", _build_rig_box_handle(rig), "rig_box_handle"),
        (rig_dir / "rig_lift_deck_plate.stl", _build_rig_deck_plate(rig), "rig_lift_deck_plate"),
        (rig_dir / "rig_lift_deck_pad.stl", _build_rig_deck_pad(rig), "rig_lift_deck_pad"),
        (rig_dir / "rig_lift_base_mech.stl", _build_rig_lift_base_mech(rig), "rig_lift_base_mech"),
        (rig_dir / "rig_lift_upper_mech.stl", _build_rig_lift_upper_mech(rig), "rig_lift_upper_mech"),
        (rig_model_dir / "model.stl", _build_rig_combined_model_stl(rig), "lifter_amr_model"),
        (rack_dir / "rack_steel_frame.stl", _build_rack_steel_frame(cart), "rack_steel_frame"),
        (rack_dir / "rack_bolster_rails.stl", _build_rack_bolster_rails(cart), "rack_bolster_rails"),
        (rack_dir / "rack_divider.stl", _build_rack_divider(cart), "rack_divider"),
        (rack_dir / "rack_headboard.stl", _build_rack_headboard(cart), "rack_headboard"),
        (rack_dir / "rack_tow_handle.stl", _build_rack_tow_handle(cart), "rack_tow_handle"),
        (rack_dir / "rack_caster_fork.stl", _build_rack_caster_fork(cart), "rack_caster_fork"),
        (rack_dir / "rack_caster_wheel_tire.stl", _build_rack_wheel_tire(cart), "rack_caster_wheel_tire"),
        (rack_dir / "rack_caster_wheel_hub.stl", _build_rack_wheel_hub(cart), "rack_caster_wheel_hub"),
        (rack_dir / "rack_wire_panel.stl", _build_rack_wire_panel(), "rack_wire_panel"),
    ]
    written: dict[Path, int] = {}
    for path, tris, label in specs:
        written[path] = _write_binary_stl(path, tris, label)
    return written


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models-root", default="", help="Override sim/robot-gz-sim/models/ output root")
    args = parser.parse_args()
    root = Path(args.models_root).resolve() if args.models_root else None
    written = generate_all(models_root=root)
    total = sum(written.values())
    for path, size in sorted(written.items()):
        print(f"STL: {path} ({size} bytes, {(size - 84) // 50} tris)")
    print(f"TOTAL: {len(written)} meshes, {total} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
