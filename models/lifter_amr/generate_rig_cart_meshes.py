#!/usr/bin/env python3
"""Generate binary STL visual meshes for the lifter and real rack cart.

Zero external dependencies (Python stdlib only). All link-local and assembled coordinates are in metres.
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

import rig_details  # noqa: E402
import rig_visuals  # noqa: E402
from rig_params import DEFAULT_RIG, DEFAULT_REAL_RACK, RealRackParams, RigParams  # noqa: E402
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
    rounded_rect_ring as _rounded_rect_ring,
    transform_tris as _transform_tris,
    tube_path as _tube_path,
    write_binary_stl as _write_binary_stl,
)

FRONT_D455_XYZ: Vec3 = (0.562, 0.059, 0.060)
FRONT_D455_RPY: Vec3 = (0.0, -0.033161, 0.0)
BACK_D455_XYZ: Vec3 = (-0.562, -0.059, 0.215)
BACK_D455_RPY: Vec3 = (0.0, 0.008727, 3.141593)
WT901_IMU_XYZ: Vec3 = (-0.460, 0.000, 0.2725)
WT901_IMU_RPY: Vec3 = (0.0, 0.0, 0.0)


def _rig_meshes(rig: RigParams) -> dict[str, list[Tri]]:
    cameras = [(FRONT_D455_XYZ, FRONT_D455_RPY), (BACK_D455_XYZ, BACK_D455_RPY)]
    fixed = rig_details.fittings(rig, cameras)
    fixed["electronics_box"] += rig_visuals.rear_corners(rig)
    fixed["hull_main"] = rig_visuals.hull(rig)
    fixed["hull_bumpers"] = rig_visuals.bumpers(rig)
    fixed["box_handle"] = rig_visuals.handle(rig)
    fixed["lift_base_mech"] = rig_visuals.lift_base(rig)
    deck = rig_visuals.deck(rig)
    scanner = rig_visuals.scanner()

    tris = rig_visuals.cabinet_boxes()
    for mesh in fixed.values():
        tris.extend(mesh)
    deck_xyz = (rig.deck_center_x_m, 0.0, rig.deck_down_top_z_m - rig.deck_thick_m * 0.5)
    for mesh in deck.values():
        tris.extend(_transform_tris(mesh, deck_xyz))

    # Drive wheels (y = +/- wheel_base/2, z = wheel_radius) touching z = 0 floor.
    for sy in (-1.0, 1.0):
        wy = sy * rig.wheel_base_m * 0.5
        tris.extend(_cylinder_axis((0.0, wy - 0.021, rig.wheel_radius_m), (0.0, wy + 0.021, rig.wheel_radius_m),
                                   rig.wheel_radius_m, segs=20))

        tris.extend(_cylinder_axis((0.0, wy - 0.022, rig.wheel_radius_m), (0.0, wy + 0.022, rig.wheel_radius_m),
                                   0.028, segs=20))

    # Four corner support casters touching z = 0 floor.
    for cx in (-0.520, 0.520):
        for cy in (-0.240, 0.240):
            tris.extend(rig_visuals.caster(cx, cy))

    for x, y, yaw in ((rig.lidar_0_x_m, rig.lidar_0_y_m, rig.lidar_0_yaw_rad),
                      (rig.lidar_1_x_m, rig.lidar_1_y_m, rig.lidar_1_yaw_rad)):
        for mesh in scanner.values():
            tris.extend(_transform_tris(mesh, (x, y, rig.lidar_scan_z_m), (0.0, 0.0, yaw)))
    for xyz, rpy in cameras:
        tris.extend(_transform_tris(_build_d455_combined_tris(), xyz, rpy))
    tris.extend(_transform_tris(_build_wt901_housing_tris(), WT901_IMU_XYZ, WT901_IMU_RPY))
    return {**fixed, **deck, **scanner, "model": tris}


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
    rig: RigParams = DEFAULT_RIG,
    cart: RealRackParams = DEFAULT_REAL_RACK,
    models_root: Path | None = None,
) -> dict[Path, int]:
    """Generate all lifter rig and real-rack binary STLs under sim/robot-gz-sim/models/; returns {path: bytes}."""
    root = models_root or _HERE.parent
    rig_model_dir = root / "lifter_amr"
    rig_dir = rig_model_dir / "meshes"
    rack_dir = root / "rolltainers" / "meshes"

    meshes = _rig_meshes(rig)
    combined = meshes.pop("model")
    specs = [(rig_dir / f"rig_{name}.stl", tris, f"rig_{name}") for name, tris in meshes.items()]
    specs += [
        (rig_model_dir / "model.stl", combined, "lifter_amr_model"),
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
