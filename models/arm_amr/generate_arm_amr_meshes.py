#!/usr/bin/env python3
"""Generate deterministic watertight binary STL visual meshes for arm_amr (manipulator AMR).

Grounded in the physical dual-LiDAR mobile base + 6-DOF cobot + rear pedestal cabinet + machined-aluminum
2-finger gripper photos and motion video. Zero external dependencies (Python stdlib only).

Generates:
  - models/arm_amr/meshes/*.stl (multi-material base, rear pedestal cabinet, and 6-DOF cobot + gripper)
  - models/arm_amr/model.stl    (combined arm_amr mobile base preview mesh in metres)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
_COMMON_DIR = _HERE.parent / "common"
for _p in (str(_HERE), str(_COMMON_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from generate_realsense_d455_meshes import build_wt901_housing_tris  # noqa: E402
from stl_primitives import (  # noqa: E402
    Tri,
    Vec3,
    add_quad,
    box_tris,
    cylinder_axis,
    extrude_polygon_x,
    extrude_polygon_y,
    extrude_polygon_z,
    rounded_rect_ring,
    transform_tris,
    tube_path,
    write_binary_stl,
)

# ---------------------------------------------------------------------------
# Calibrated arm_amr chassis envelope & sensor poses (must stay invariant)
# ---------------------------------------------------------------------------

HULL_LEN_M = 0.800
HULL_WID_M = 0.600
HULL_Z_BOT_M = 0.0415
HULL_Z_TOP_M = 0.2745
HULL_CORNER_R_M = 0.055

WHEEL_BASE_M = 0.565
WHEEL_RADIUS_M = 0.080

LIDAR_0_POSE = (-0.332722, -0.249546, 0.211, -0.785670)
LIDAR_1_POSE = (0.336925, 0.224190, 0.211, 2.366757)
IMU_XYZ = (0.0, 0.0, 0.150)
IMU_RPY = (-3.130267, -0.002188, -0.000012)

# Rear pedestal cabinet dimensions in arm_pedestal_link frame (origin at (-0.260, 0.0, 0.3995)).
PED_LEN_M = 0.280
PED_WID_M = 0.570
PED_H_M = 0.250
PED_REAR_R_M = 0.052
PED_FRONT_R_M = 0.012


# ---------------------------------------------------------------------------
# Reusable watertight procedural geometry helpers
# ---------------------------------------------------------------------------


def _orthonormal_basis(axis: Vec3) -> tuple[Vec3, Vec3, Vec3]:
    mag = math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2)
    if mag <= 1e-12:
        return (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
    ez = (axis[0] / mag, axis[1] / mag, axis[2] / mag)
    ref = (1.0, 0.0, 0.0) if abs(ez[0]) < 0.8 else (0.0, 1.0, 0.0)
    # ex = normalize(ref x ez) or ez x ref; pick right-handed (ex x ey = ez)
    cx = ez[1] * ref[2] - ez[2] * ref[1]
    cy = ez[2] * ref[0] - ez[0] * ref[2]
    cz = ez[0] * ref[1] - ez[1] * ref[0]
    cm = math.sqrt(cx * cx + cy * cy + cz * cz)
    ex = (cx / cm, cy / cm, cz / cm)
    ey = (
        ez[1] * ex[2] - ez[2] * ex[1],
        ez[2] * ex[0] - ez[0] * ex[2],
        ez[0] * ex[1] - ez[1] * ex[0],
    )
    return ex, ey, ez


def _pt_on_axis(origin: Vec3, ex: Vec3, ey: Vec3, ez: Vec3, r: float, ang: float, z: float) -> Vec3:
    ca, sa = math.cos(ang), math.sin(ang)
    return (
        origin[0] + z * ez[0] + r * (ca * ex[0] + sa * ey[0]),
        origin[1] + z * ez[1] + r * (ca * ex[1] + sa * ey[1]),
        origin[2] + z * ez[2] + r * (ca * ex[2] + sa * ey[2]),
    )


def _revolved_solid(
    origin: Vec3,
    axis: Vec3,
    profile_rz: list[tuple[float, float]],
    segs: int = 28,
) -> list[Tri]:
    """Closed solid of revolution along `axis` from `origin`.

    `profile_rz` is a list of (radius >= 0, axial_coord) ordered from start to end along +axis.
    End caps are added automatically whenever the first or last radius is positive.
    """
    ex, ey, ez = _orthonormal_basis(axis)
    rings: list[list[Vec3]] = []
    for r, z in profile_rz:
        if r <= 1e-9:
            c = (origin[0] + z * ez[0], origin[1] + z * ez[1], origin[2] + z * ez[2])
            rings.append([c] * segs)
        else:
            rings.append([
                _pt_on_axis(origin, ex, ey, ez, r, 2.0 * math.pi * k / segs, z)
                for k in range(segs)
            ])

    tris: list[Tri] = []
    # Bottom cap if r0 > 0
    r0, z0 = profile_rz[0]
    if r0 > 1e-9:
        c0 = (origin[0] + z0 * ez[0], origin[1] + z0 * ez[1], origin[2] + z0 * ez[2])
        for k in range(segs):
            kn = (k + 1) % segs
            tris.append((c0, rings[0][kn], rings[0][k]))

    # Side bands
    for j in range(len(profile_rz) - 1):
        ra, _ = profile_rz[j]
        rb, _ = profile_rz[j + 1]
        if ra <= 1e-9 and rb <= 1e-9:
            continue
        for k in range(segs):
            kn = (k + 1) % segs
            a0, a1 = rings[j][k], rings[j][kn]
            b0, b1 = rings[j + 1][k], rings[j + 1][kn]
            if ra <= 1e-9:
                tris.append((a0, b1, b0))
            elif rb <= 1e-9:
                tris.append((a0, a1, b0))
            else:
                add_quad(tris, a0, a1, b1, b0)

    # Top cap if r_last > 0
    rn, zn = profile_rz[-1]
    if rn > 1e-9:
        cn = (origin[0] + zn * ez[0], origin[1] + zn * ez[1], origin[2] + zn * ez[2])
        for k in range(segs):
            kn = (k + 1) % segs
            tris.append((cn, rings[-1][k], rings[-1][kn]))
    return tris


def _annular_ring_axis(
    origin: Vec3,
    axis: Vec3,
    z0: float,
    z1: float,
    r_inner: float,
    r_outer: float,
    bevel: float = 0.0015,
    segs: int = 32,
) -> list[Tri]:
    """Closed annular ring (washer/trim band) along `axis` with subtle outer bevel."""
    ex, ey, ez = _orthonormal_basis(axis)
    b = min(bevel, (z1 - z0) * 0.35, (r_outer - r_inner) * 0.35)
    # Closed cross-section loop oriented CCW in (r, z) so outward normals point away from material.
    loop: list[tuple[float, float]] = [
        (r_inner, z0),
        (r_outer - b, z0),
        (r_outer, z0 + b),
        (r_outer, z1 - b),
        (r_outer - b, z1),
        (r_inner, z1),
    ]
    m = len(loop)
    tris: list[Tri] = []
    for k in range(segs):
        a0 = 2.0 * math.pi * k / segs
        a1 = 2.0 * math.pi * ((k + 1) % segs) / segs
        for j in range(m):
            ra, za = loop[j]
            rb, zb = loop[(j + 1) % m]
            p00 = _pt_on_axis(origin, ex, ey, ez, ra, a0, za)
            p10 = _pt_on_axis(origin, ex, ey, ez, rb, a0, zb)
            p11 = _pt_on_axis(origin, ex, ey, ez, rb, a1, zb)
            p01 = _pt_on_axis(origin, ex, ey, ez, ra, a1, za)
            # With (r, z) loop CCW, (p10 - p00) x (p01 - p00) points outward.
            add_quad(tris, p00, p01, p11, p10)
    return tris


def _arc_segment_axis(
    origin: Vec3,
    axis: Vec3,
    z0: float,
    z1: float,
    r_inner: float,
    r_outer: float,
    ang0: float,
    ang1: float,
    arc_segs: int = 8,
) -> list[Tri]:
    """Closed curved arc block (used for wrist green status LED segments)."""
    ex, ey, ez = _orthonormal_basis(axis)
    in0: list[Vec3] = []
    out0: list[Vec3] = []
    in1: list[Vec3] = []
    out1: list[Vec3] = []
    for k in range(arc_segs + 1):
        ang = ang0 + (ang1 - ang0) * (k / arc_segs)
        in0.append(_pt_on_axis(origin, ex, ey, ez, r_inner, ang, z0))
        out0.append(_pt_on_axis(origin, ex, ey, ez, r_outer, ang, z0))
        in1.append(_pt_on_axis(origin, ex, ey, ez, r_inner, ang, z1))
        out1.append(_pt_on_axis(origin, ex, ey, ez, r_outer, ang, z1))

    tris: list[Tri] = []
    for k in range(arc_segs):
        # Outer cylindrical wall
        add_quad(tris, out0[k], out0[k + 1], out1[k + 1], out1[k])
        # Inner cylindrical wall
        add_quad(tris, in0[k + 1], in0[k], in1[k], in1[k + 1])
        # Top face (+ez)
        add_quad(tris, in1[k], out1[k], out1[k + 1], in1[k + 1])
        # Bottom face (-ez)
        add_quad(tris, out0[k], in0[k], in0[k + 1], out0[k + 1])
    # Start angular cap (-theta)
    add_quad(tris, in0[0], out0[0], out1[0], in1[0])
    # End angular cap (+theta)
    add_quad(tris, out0[-1], in0[-1], in1[-1], out1[-1])
    return tris


def _dome_profile(radius: float, z_start: float, dome_len: float, steps: int = 8) -> list[tuple[float, float]]:
    """Return (r, z) points for a smooth bullet/hemispherical dome starting at (radius, z_start)."""
    pts: list[tuple[float, float]] = []
    for k in range(1, steps + 1):
        t = (math.pi * 0.5) * (k / steps)
        pts.append((radius * math.cos(t), z_start + dome_len * math.sin(t)))
    return pts


# ---------------------------------------------------------------------------
# A. Mobile Base (base_link) visual mesh builders (parameterized for AMR bases)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class MobileBaseSpec:
    """Parameterized dimensions and sensor layout for MOONS-like dual-LiDAR AMR mobile bases."""

    length_m: float = HULL_LEN_M
    width_m: float = HULL_WID_M
    corner_r_m: float = HULL_CORNER_R_M
    z_bot_m: float = HULL_Z_BOT_M
    z_top_m: float = HULL_Z_TOP_M
    diagonal: str = "sw_ne"  # "sw_ne": (-X,-Y)/(+X,+Y) cutouts; "nw_se": (-X,+Y)/(+X,-Y) cutouts
    mid_inset_x_m: float = 0.030
    mid_inset_y_m: float = 0.030
    cut_x_m: float = 0.255
    cut_y_m: float = 0.155
    bumper_pad_x_m: float = 0.007
    bumper_pad_y_m: float = 0.006
    charge_pad_offset_x_m: float = 0.003
    charge_pad_thickness_m: float = 0.012
    charge_bar_offset_x_m: float = 0.009
    side_estop: bool = True
    side_estop_protrusion_scale: float = 1.0
    wheel_base_m: float = WHEEL_BASE_M
    wheel_radius_m: float = WHEEL_RADIUS_M
    caster_x_m: float = 0.300
    caster_y_m: float = 0.0  # 0.0 -> 2 centerline preview casters (arm_amr); >0 -> 4 corner casters
    lidars: tuple[tuple[float, float, float, float], ...] = (LIDAR_0_POSE, LIDAR_1_POSE)
    lidar_upside_down: bool = True
    use_wt901_imu: bool = True
    imu_xyz: Vec3 = IMU_XYZ
    imu_rpy: Vec3 = IMU_RPY
    imu_box_size: Vec3 = (0.060, 0.035, 0.015)


ARM_AMR_BASE_SPEC = MobileBaseSpec()


def build_hull_lower_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Two-tier light silver-grey sheet-metal chassis shell with recessed rear I/O bay and upper skirt."""
    hx = spec.length_m * 0.5
    hy = spec.width_m * 0.5
    r = spec.corner_r_m
    z_bot = spec.z_bot_m
    z_bay0 = 0.068
    z_bay1 = 0.154
    z_sh0 = 0.172
    z_sh1 = 0.178
    z_up0 = 0.236
    z_up1 = 0.266

    bay_y = min(0.110, hy - 0.120)
    bay_split_x = -hx + 0.060
    bay_back_x = -hx + 0.028

    tris: list[Tri] = []

    # 1. Lower continuous base skirt below rear I/O bay (z_bot .. z_bay0).
    full_ring = rounded_rect_ring(-hx, hx, -hy, hy, r, r, r, r, segs=10)
    tris.extend(extrude_polygon_z(full_ring, z_bot, z_bay0))

    # 2. Mid lower hull around the recessed rear (-X) I/O bay (z_bay0 .. z_bay1): 4 convex blocks.
    main_mid = rounded_rect_ring(bay_split_x, hx, -hy, hy, 0.0, r, r, 0.0, segs=10)
    rear_l_cheek = rounded_rect_ring(-hx, bay_split_x, bay_y, hy, 0.0, 0.0, 0.0, r, segs=10)
    rear_r_cheek = rounded_rect_ring(-hx, bay_split_x, -hy, -bay_y, r, 0.0, 0.0, 0.0, segs=10)
    rear_bay_back = rounded_rect_ring(bay_back_x, bay_split_x, -bay_y, bay_y, 0.0, 0.0, 0.0, 0.0, segs=2)
    tris.extend(extrude_polygon_z(main_mid, z_bay0, z_bay1))
    tris.extend(extrude_polygon_z(rear_l_cheek, z_bay0, z_bay1))
    tris.extend(extrude_polygon_z(rear_r_cheek, z_bay0, z_bay1))
    tris.extend(extrude_polygon_z(rear_bay_back, z_bay0, z_bay1))

    # 3. Upper lip of lower shell above rear I/O bay + crisp chamfered shoulder (z_bay1 .. z_sh1).
    tris.extend(extrude_polygon_z(full_ring, z_bay1, z_sh0))
    sh_ring = rounded_rect_ring(-hx + 0.004, hx - 0.004, -hy + 0.004, hy - 0.004, r - 0.004, r - 0.004, r - 0.004, r - 0.004, segs=10)
    tris.extend(extrude_polygon_z(sh_ring, z_sh0, z_sh1))

    # 4. Subtle raised mid-side service access panels on +/-Y faces (non-coplanar, crisp seam lines).
    for sy in (-1.0, 1.0):
        tris.extend(box_tris(0.0, sy * (hy + 0.0005), 0.108, 0.420, 0.003, 0.118))

    # 5. Upper floating deck collar skirt (z_up0 .. z_up1, clean seam at z=0.266 under black top deck).
    tris.extend(extrude_polygon_z(full_ring, z_up0, z_up1))
    return tris


def build_mid_channel_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Full-perimeter dark recessed shadow band, deep diagonal LiDAR recesses, and corner standoffs."""
    hx = spec.length_m * 0.5 - spec.mid_inset_x_m
    hy = spec.width_m * 0.5 - spec.mid_inset_y_m
    cut_x = spec.cut_x_m
    cut_y = spec.cut_y_m
    r = 0.028
    z0 = 0.175
    z1 = 0.238

    tris: list[Tri] = []
    center_core = rounded_rect_ring(-cut_x, cut_x, -hy, hy, 0.0, 0.0, 0.0, 0.0, segs=2)
    tris.extend(extrude_polygon_z(center_core, z0, z1))

    if spec.diagonal == "sw_ne":
        # (-X,-Y) and (+X,+Y) diagonal LiDAR pockets remain completely open.
        nw_wing = rounded_rect_ring(-hx, -cut_x, -cut_y, hy, 0.0, 0.0, 0.0, r, segs=6)
        se_wing = rounded_rect_ring(cut_x, hx, -hy, cut_y, 0.0, r, 0.0, 0.0, segs=6)
        tris.extend(extrude_polygon_z(nw_wing, z0, z1))
        tris.extend(extrude_polygon_z(se_wing, z0, z1))
        st_outer_x = hx - 0.040
        st_outer_y = hy - 0.040
        st_inner_x = cut_x - 0.020
        st_inner_y = hy - 0.040
        standoffs = (
            (-st_outer_x, st_outer_y),
            (st_outer_x, -st_outer_y),
            (-st_inner_x, -st_inner_y),
            (st_inner_x, st_inner_y),
        )
    elif spec.diagonal == "nw_se":
        # Opposite-diagonal (-X,+Y) and (+X,-Y) LiDAR pockets remain completely open.
        sw_wing = rounded_rect_ring(-hx, -cut_x, -hy, cut_y, r, 0.0, 0.0, 0.0, segs=6)
        ne_wing = rounded_rect_ring(cut_x, hx, -cut_y, hy, 0.0, 0.0, r, 0.0, segs=6)
        tris.extend(extrude_polygon_z(sw_wing, z0, z1))
        tris.extend(extrude_polygon_z(ne_wing, z0, z1))
        st_outer_x = hx - 0.040
        st_outer_y = hy - 0.036
        st_inner_x = cut_x - 0.020
        st_inner_y = hy - 0.036
        standoffs = (
            (-st_outer_x, -st_outer_y),
            (st_outer_x, st_outer_y),
            (-st_inner_x, st_inner_y),
            (st_inner_x, -st_inner_y),
        )
    else:
        raise ValueError(f"unsupported diagonal '{spec.diagonal}' (expected sw_ne|nw_se)")

    # Four dark cylindrical deck-support standoffs visible inside the shadow gap at non-LiDAR & inner corners.
    for sx, sy in standoffs:
        tris.extend(cylinder_axis((sx, sy, 0.172), (sx, sy, 0.240), 0.015, segs=14))

    # Dark lower chassis underpan + subtle wheel-arch shadow liners at x=0.
    up_hx = spec.length_m * 0.5 - 0.040
    up_hy = spec.width_m * 0.5 - 0.040
    underpan = rounded_rect_ring(-up_hx, up_hx, -up_hy, up_hy, 0.030, 0.030, 0.030, 0.030, segs=6)
    tris.extend(extrude_polygon_z(underpan, 0.038, 0.043))
    liner_y = spec.width_m * 0.5 - 0.004
    for sy in (-1.0, 1.0):
        tris.extend(box_tris(0.0, sy * liner_y, 0.056, 0.185, 0.010, 0.034))
    return tris


def build_top_deck_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Matte black Delrin/anodized top work plate flush at z_top."""
    inset = 0.0035
    hx = spec.length_m * 0.5 - inset
    hy = spec.width_m * 0.5 - inset
    r = spec.corner_r_m - inset
    z0 = 0.266
    z1 = spec.z_top_m

    ring_base = rounded_rect_ring(-hx, hx, -hy, hy, r, r, r, r, segs=10)
    ring_top = rounded_rect_ring(-hx + 0.002, hx - 0.002, -hy + 0.002, hy - 0.002, r - 0.002, r - 0.002, r - 0.002, r - 0.002, segs=10)
    tris = extrude_polygon_z(ring_base, z0, z1 - 0.002)
    tris.extend(extrude_polygon_z(ring_top, z1 - 0.002, z1))
    return tris


def build_bumpers_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Matte dark-charcoal rubber wrap-around corner bumpers, front charging-pad housing, and fasteners."""
    shell_hx = spec.length_m * 0.5
    shell_hy = spec.width_m * 0.5
    hx = shell_hx + spec.bumper_pad_x_m
    hy = shell_hy + spec.bumper_pad_y_m
    r = spec.corner_r_m + spec.bumper_pad_y_m
    z0 = 0.034
    z1 = 0.064
    wrap_x = 0.095

    tris: list[Tri] = []
    front_bumper = rounded_rect_ring(hx - wrap_x, hx, -hy, hy, 0.006, r, r, 0.006, segs=10)
    tris.extend(extrude_polygon_z(front_bumper, z0, z1))
    rear_bumper = rounded_rect_ring(-hx, -hx + wrap_x, -hy, hy, r, 0.006, 0.006, r, segs=10)
    tris.extend(extrude_polygon_z(rear_bumper, z0, z1))

    # Front (+X) black rectangular charging contact pad housing.
    tris.extend(box_tris(shell_hx + spec.charge_pad_offset_x_m, 0.0, 0.114, spec.charge_pad_thickness_m, 0.136, 0.056))
    # Optional secondary corner E-stop bezel on (+X, +Y) side.
    if spec.side_estop:
        tris.extend(box_tris(shell_hx - 0.058, shell_hy + 0.001, 0.112, 0.044, 0.008, 0.044))

    # Small black lower sheet-metal perimeter screw bosses on +/-Y side panels.
    for sy in (-1.0, 1.0):
        for sx in (-0.235, -0.195, 0.195, 0.235):
            tris.extend(cylinder_axis((sx, sy * (shell_hy - 0.001), 0.052), (sx, sy * (shell_hy + 0.003), 0.052), 0.0035, segs=8))
    return tris


def build_base_metal_details_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Brushed stainless rear I/O bay plate + key switches, front charge strips, and top deck inserts."""
    shell_hx = spec.length_m * 0.5
    shell_hy = spec.width_m * 0.5
    bay_back_x = -shell_hx + 0.028
    tris: list[Tri] = []
    # Rear (-X) stainless backplate inside recessed bay + two chrome rotary switches.
    tris.extend(box_tris(bay_back_x - 0.001, 0.0, 0.111, 0.004, 0.214, 0.082))
    for sw_y in (-0.022, 0.022):
        tris.extend(cylinder_axis((bay_back_x - 0.002, sw_y, 0.112), (bay_back_x - 0.018, sw_y, 0.112), 0.009, segs=14))
        tris.extend(box_tris(bay_back_x - 0.019, sw_y, 0.112, 0.008, 0.004, 0.016))

    # Front (+X) twin horizontal metallic/brass charging contact bars.
    for cz in (0.103, 0.125):
        tris.extend(box_tris(shell_hx + spec.charge_bar_offset_x_m, 0.0, cz, 0.004, 0.106, 0.012))

    # Flush countersunk M6 deck mounting inserts on top of black work plate.
    dy_outer = min(0.220, shell_hy - 0.080)
    dy_inner = min(0.090, dy_outer * 0.45)
    for dx in (-0.080, 0.060, 0.200, 0.320):
        for dy in (-dy_outer, -dy_inner, dy_inner, dy_outer):
            tris.extend(cylinder_axis((dx, dy, spec.z_top_m - 0.001), (dx, dy, spec.z_top_m + 0.0008), 0.0045, segs=10))
    return tris


def build_base_red_details_for(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Safety-red E-stop mushrooms and red battery charge-port cap on chassis."""
    shell_hx = spec.length_m * 0.5
    shell_hy = spec.width_m * 0.5
    bay_back_x = -shell_hx + 0.028
    tris: list[Tri] = []
    # Rear (-X) recessed bay: red mushroom E-stop (right, y=+0.068) & red battery cap (left, y=-0.072).
    tris.extend(_revolved_solid(
        (bay_back_x - 0.002, 0.068, 0.116), (-1.0, 0.0, 0.0),
        [(0.012, 0.0), (0.012, 0.014), (0.020, 0.016), (0.020, 0.028), (0.016, 0.032), (0.0, 0.032)],
        segs=20,
    ))
    tris.extend(box_tris(bay_back_x - 0.010, -0.072, 0.106, 0.016, 0.024, 0.032))
    # Optional secondary small red E-stop button near (+X, +Y) corner.
    if spec.side_estop:
        sc = spec.side_estop_protrusion_scale
        tris.extend(_revolved_solid(
            (shell_hx - 0.058, shell_hy + 0.004, 0.112), (0.0, 1.0, 0.0),
            [(0.010, 0.0), (0.010, 0.006 * sc), (0.014, 0.008 * sc), (0.014, 0.015 * sc), (0.011, 0.017 * sc), (0.0, 0.017 * sc)],
            segs=16,
        ))
    return tris


def build_mobile_base_parts(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> dict[str, list[Tri]]:
    """Build all six multi-material mobile base STL parts for a given MobileBaseSpec."""
    return {
        "hull_lower": build_hull_lower_for(spec),
        "mid_channel": build_mid_channel_for(spec),
        "top_deck": build_top_deck_for(spec),
        "bumpers": build_bumpers_for(spec),
        "base_metal_details": build_base_metal_details_for(spec),
        "base_red_details": build_base_red_details_for(spec),
    }


def build_hull_lower() -> list[Tri]:
    return build_hull_lower_for(ARM_AMR_BASE_SPEC)


def build_mid_channel() -> list[Tri]:
    return build_mid_channel_for(ARM_AMR_BASE_SPEC)


def build_top_deck() -> list[Tri]:
    return build_top_deck_for(ARM_AMR_BASE_SPEC)


def build_bumpers() -> list[Tri]:
    return build_bumpers_for(ARM_AMR_BASE_SPEC)


def build_base_metal_details() -> list[Tri]:
    return build_base_metal_details_for(ARM_AMR_BASE_SPEC)


def build_base_red_details() -> list[Tri]:
    return build_base_red_details_for(ARM_AMR_BASE_SPEC)


# ---------------------------------------------------------------------------
# B. Rear Electronics Pedestal Cabinet (arm_pedestal_link, enable_arm:=true)
# ---------------------------------------------------------------------------


def build_pedestal_cabinet() -> list[Tri]:
    """Full-width powder-coated silver-grey rear pedestal enclosure matching _20.._23 & video.

    In arm_pedestal_link local coordinates: z in [-0.125, +0.125] (base_link z=0.2745..0.5245).
    """
    hx = PED_LEN_M * 0.5   # 0.140
    hy = PED_WID_M * 0.5   # 0.285
    z0 = -PED_H_M * 0.5    # -0.125
    z1 = PED_H_M * 0.5     # +0.125
    rr = PED_REAR_R_M
    fr = PED_FRONT_R_M

    body_ring = rounded_rect_ring(-hx, hx, -hy, hy, rr, fr, fr, rr, segs=10)
    lid_ring = rounded_rect_ring(-hx + 0.003, hx - 0.003, -hy + 0.003, hy - 0.003, rr - 0.003, fr - 0.002, fr - 0.002, rr - 0.003, segs=10)

    tris = extrude_polygon_z(body_ring, z0, z1 - 0.006)
    tris.extend(extrude_polygon_z(lid_ring, z1 - 0.006, z1))
    return tris


def build_pedestal_plate() -> list[Tri]:
    """Brushed silver rear (-X) branding nameplate with 4 corner dome bolts (_20)."""
    x_face = -PED_LEN_M * 0.5
    tris = box_tris(x_face - 0.0025, 0.0, -0.005, 0.003, 0.250, 0.165)
    for dy in (-0.110, 0.110):
        for dz in (-0.072, 0.062):
            tris.extend(cylinder_axis((x_face - 0.004, dy, dz), (x_face - 0.008, dy, dz), 0.005, segs=10))
    return tris


def build_pedestal_dark() -> list[Tri]:
    """Top cable grommet behind arm base (_23), side panel seam & fasteners (_21, _22)."""
    hy = PED_WID_M * 0.5
    z1 = PED_H_M * 0.5
    tris: list[Tri] = []
    # Black rubber cable exit grommet on top plate behind arm base (_23).
    tris.extend(cylinder_axis((-0.095, -0.025, z1 - 0.001), (-0.095, -0.025, z1 + 0.009), 0.016, segs=16))
    # Subtle side panel center vertical seam bar & 6 black fastener heads per side (_21, _22).
    for sy in (-1.0, 1.0):
        tris.extend(box_tris(0.0, sy * (hy + 0.001), 0.0, 0.003, 0.0016, PED_H_M - 0.020))
        for dx in (-0.018, 0.018):
            for dz in (-0.095, 0.0, 0.095):
                tris.extend(cylinder_axis((dx, sy * (hy + 0.0005), dz), (dx, sy * (hy + 0.003), dz), 0.0032, segs=8))
    # Top lid perimeter countersunk screw heads (_21, _23).
    for dx in (-0.115, 0.0, 0.115):
        for dy in (-0.255, 0.255):
            tris.extend(cylinder_axis((dx, dy, z1 + 0.0002), (dx, dy, z1 + 0.002), 0.0032, segs=8))
    return tris


# ---------------------------------------------------------------------------
# C. 6-DOF Cobot Manipulator (arm_base_link, arm_link1..arm_link6)
#    All visuals align strictly to Modified-DH frames in arm_amr.urdf.xacro.
# ---------------------------------------------------------------------------


def build_arm_base_flange() -> list[Tri]:
    """Flared porcelain-white arm mounting base pedestal with 4 bolt-gusset ears (arm_base_link)."""
    tris = _revolved_solid(
        (0.0, 0.0, 0.0), (0.0, 0.0, 1.0),
        [
            (0.079, 0.000),
            (0.079, 0.014),
            (0.074, 0.020),
            (0.064, 0.048),
            (0.058, 0.068),
        ],
        segs=32,
    )
    # Four external mounting flange ears / ribs matching crop_booth_23.jpg.
    for k in range(4):
        ang = math.pi * 0.25 + k * (math.pi * 0.5)
        ca, sa = math.cos(ang), math.sin(ang)
        lug = _revolved_solid((0.069 * ca, 0.069 * sa, 0.0), (0.0, 0.0, 1.0), [(0.014, 0.0), (0.014, 0.014), (0.008, 0.022)], segs=12)
        tris.extend(lug)
    return tris


def build_arm_base_collar() -> list[Tri]:
    """Slate-grey J1 lower rotary transition collar (arm_base_link, z=0.068..0.080)."""
    return _revolved_solid(
        (0.0, 0.0, 0.067), (0.0, 0.0, 1.0),
        [(0.058, 0.0), (0.0595, 0.002), (0.0595, 0.012), (0.058, 0.014)],
        segs=32,
    )


def build_arm_link1_white() -> list[Tri]:
    """J1 vertical turret + horizontal J2 shoulder T-junction boss (arm_link1; Z2 = -Y1)."""
    tris: list[Tri] = []
    # Vertical J1 turret meeting base collar at z=-0.072 (0.152 - 0.072 = 0.080) up to top cap z=+0.064.
    tris.extend(_revolved_solid(
        (0.0, 0.0, -0.072), (0.0, 0.0, 1.0),
        [(0.057, 0.0), (0.058, 0.004), (0.058, 0.130), (0.053, 0.134), (0.053, 0.137)],
        segs=32,
    ))
    # Horizontal shoulder boss protruding along -Y1 (= +Z2) to y=-0.070.
    tris.extend(_revolved_solid(
        (0.0, 0.0, 0.0), (0.0, -1.0, 0.0),
        [(0.056, 0.0), (0.056, 0.068), (0.054, 0.071)],
        segs=28,
    ))
    # Curved white umbilical strain-relief clip loop from rear pedestal up onto J1 turret (_23).
    return tris


def build_arm_link1_orange() -> list[Tri]:
    """Signature FAIRINO vivid safety-orange ring on top of J1 turret (arm_link1)."""
    return _annular_ring_axis((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.058, 0.0655, 0.051, 0.0585, bevel=0.0012, segs=32)


def build_arm_link1_collar() -> list[Tri]:
    """Slate-grey J2 rotary collar between J1 shoulder boss and J2 shoulder drum (arm_link1)."""
    return _revolved_solid(
        (0.0, -0.069, 0.0), (0.0, -1.0, 0.0),
        [(0.0555, 0.0), (0.0575, 0.002), (0.0575, 0.012), (0.0555, 0.014)],
        segs=32,
    )


def build_arm_link2_white() -> list[Tri]:
    """J2 shoulder drum + offset upper-arm tube (z2=+0.125) + J3 rounded bullet-dome elbow (arm_link2)."""
    z_arm = 0.125
    tris: list[Tri] = []
    # J2 shoulder drum (x=0, y=0, z2=+0.082..+0.169).
    tris.extend(_revolved_solid(
        (0.0, 0.0, 0.082), (0.0, 0.0, 1.0),
        [(0.055, 0.0), (0.0565, 0.003), (0.0565, 0.082), (0.050, 0.086), (0.050, 0.088)],
        segs=32,
    ))
    # Upper-arm cylindrical tube along -X2 from x=0 to x=-0.425 at z2=z_arm.
    tris.extend(_revolved_solid(
        (0.0, 0.0, z_arm), (-1.0, 0.0, 0.0),
        [
            (0.050, 0.000),
            (0.050, 0.048),
            (0.0445, 0.060),
            (0.0445, 0.365),
            (0.048, 0.378),
            (0.048, 0.425),
        ],
        segs=28,
    ))
    # J3 elbow drum (x=-0.425, y=0) with smooth hemispherical/bullet outer dome (+Z2, _23, _17).
    elbow_prof = [(0.051, 0.0), (0.0525, 0.003), (0.0525, 0.094)]
    elbow_prof.extend(_dome_profile(0.0525, 0.094, 0.036, steps=8))
    tris.extend(_revolved_solid((-0.425, 0.0, 0.075), (0.0, 0.0, 1.0), elbow_prof, segs=32))
    return tris


def build_arm_link2_orange() -> list[Tri]:
    """FAIRINO orange accent ring on outer (+Z2) shoulder cap (arm_link2)."""
    return _annular_ring_axis((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.163, 0.1705, 0.049, 0.057, bevel=0.0012, segs=32)


def build_arm_link2_collar() -> list[Tri]:
    """Upper-arm grey transition collars (shoulder & elbow ends) + J3 rotary collar (arm_link2)."""
    z_arm = 0.125
    tris: list[Tri] = []
    # Shoulder-to-tube collar ring (matching crop_booth_23.jpg & crop_robot_11.jpg).
    tris.extend(_revolved_solid(
        (-0.052, 0.0, z_arm), (-1.0, 0.0, 0.0),
        [(0.046, 0.0), (0.0485, 0.003), (0.0485, 0.017), (0.046, 0.020)],
        segs=28,
    ))
    # Tube-to-elbow collar ring.
    tris.extend(_revolved_solid(
        (-0.354, 0.0, z_arm), (-1.0, 0.0, 0.0),
        [(0.046, 0.0), (0.0485, 0.003), (0.0485, 0.017), (0.046, 0.020)],
        segs=28,
    ))
    # J3 rotary joint seam collar on inner (-Z2) face of elbow drum (z2=0.062..0.076).
    tris.extend(_revolved_solid(
        (-0.425, 0.0, 0.062), (0.0, 0.0, 1.0),
        [(0.051, 0.0), (0.053, 0.002), (0.053, 0.012), (0.051, 0.014)],
        segs=32,
    ))
    return tris


def build_arm_link3_white() -> list[Tri]:
    """J3 elbow output drum + stepped forearm tube (z3=+0.022) + J4 wrist-1 drum (arm_link3)."""
    z_fore = 0.022
    tris: list[Tri] = []
    # J3 elbow inner output drum (x=0, y=0, z3=-0.022..+0.063).
    tris.extend(_revolved_solid(
        (0.0, 0.0, -0.023), (0.0, 0.0, 1.0),
        [(0.045, 0.0), (0.045, 0.002), (0.0505, 0.006), (0.0505, 0.083), (0.049, 0.086)],
        segs=30,
    ))
    # Forearm tube along -X3 from x=0 to x=-0.395 at z3=z_fore (21 mm clear of upper arm when folded).
    tris.extend(_revolved_solid(
        (0.0, 0.0, z_fore), (-1.0, 0.0, 0.0),
        [
            (0.044, 0.000),
            (0.044, 0.042),
            (0.0375, 0.054),
            (0.0375, 0.350),
            (0.040, 0.362),
            (0.040, 0.395),
        ],
        segs=26,
    ))
    # J4 wrist-1 drum at x=-0.395 (z3=-0.018..+0.064; connects cleanly to arm_j4 at z3=+0.102).
    tris.extend(_revolved_solid(
        (-0.395, 0.0, -0.019), (0.0, 0.0, 1.0),
        [(0.038, 0.0), (0.038, 0.002), (0.043, 0.006), (0.043, 0.081), (0.0415, 0.084)],
        segs=28,
    ))
    return tris


def build_arm_link3_orange() -> list[Tri]:
    """FAIRINO orange accent rings on J3 elbow inner cap (-Z3) and J4 wrist-1 outer cap (-Z3)."""
    tris = _annular_ring_axis((0.0, 0.0, 0.0), (0.0, 0.0, -1.0), 0.017, 0.024, 0.0435, 0.051, bevel=0.0012, segs=30)
    tris.extend(_annular_ring_axis((-0.395, 0.0, 0.0), (0.0, 0.0, -1.0), 0.013, 0.020, 0.0365, 0.0435, bevel=0.0012, segs=28))
    return tris


def build_arm_link3_collar() -> list[Tri]:
    """Forearm elbow transition collar + J4 rotary joint collar (arm_link3)."""
    z_fore = 0.022
    tris: list[Tri] = []
    # Elbow-to-forearm grey transition collar.
    tris.extend(_revolved_solid(
        (-0.044, 0.0, z_fore), (-1.0, 0.0, 0.0),
        [(0.039, 0.0), (0.0415, 0.002), (0.0415, 0.014), (0.039, 0.016)],
        segs=26,
    ))
    # J4 rotary collar at z3=+0.064..+0.075 (meets arm_link4 at z4=-0.027).
    tris.extend(_revolved_solid(
        (-0.395, 0.0, 0.064), (0.0, 0.0, 1.0),
        [(0.0415, 0.0), (0.0435, 0.002), (0.0435, 0.010), (0.0415, 0.012)],
        segs=28,
    ))
    return tris


def build_arm_link4_white() -> list[Tri]:
    """J4 output drum + J4->J5 wrist bridge barrel (arm_link4; j5 at (0, -0.102, 0))."""
    tris: list[Tri] = []
    # J4 output cylinder along Z4 (z4=-0.027..+0.036) with smooth rounded outer end cap.
    j4_prof = [(0.041, 0.0), (0.0425, 0.002), (0.0425, 0.056)]
    j4_prof.extend(_dome_profile(0.0425, 0.056, 0.014, steps=6))
    tris.extend(_revolved_solid((0.0, 0.0, -0.027), (0.0, 0.0, 1.0), j4_prof, segs=28))
    # Wrist bridge barrel extending along -Y4 from y=0 down to y=-0.064.
    tris.extend(_revolved_solid(
        (0.0, 0.0, 0.0), (0.0, -1.0, 0.0),
        [(0.0385, 0.0), (0.0385, 0.063), (0.0375, 0.065)],
        segs=26,
    ))
    return tris


def build_arm_link4_collar() -> list[Tri]:
    """Slate-grey J5 rotary collar (arm_link4, y4=-0.064..-0.075)."""
    return _revolved_solid(
        (0.0, -0.064, 0.0), (0.0, -1.0, 0.0),
        [(0.0375, 0.0), (0.0395, 0.002), (0.0395, 0.009), (0.0375, 0.011)],
        segs=28,
    )


def build_arm_link5_white() -> list[Tri]:
    """J5 cross-barrel + vertical J6 wrist housing (arm_link5; j6 at (0, +0.100, 0), -Y5 is UP in home)."""
    tris: list[Tri] = []
    # J5 cross barrel along Z5 (z5=-0.027..+0.032) with rounded rear end cap.
    j5_prof = [(0.0375, 0.0), (0.039, 0.002), (0.039, 0.052)]
    j5_prof.extend(_dome_profile(0.039, 0.052, 0.012, steps=5))
    tris.extend(_revolved_solid((0.0, 0.0, -0.027), (0.0, 0.0, 1.0), j5_prof, segs=28))
    # Vertical J6 housing barrel along +Y5 from top cap (y5=-0.044) to J6 silver LED collar (y5=+0.076).
    tris.extend(_revolved_solid(
        (0.0, -0.045, 0.0), (0.0, 1.0, 0.0),
        [(0.033, 0.0), (0.033, 0.002), (0.0385, 0.006), (0.0385, 0.119), (0.0375, 0.122)],
        segs=28,
    ))
    return tris


def build_arm_link5_orange() -> list[Tri]:
    """FAIRINO orange accent ring on the top cap (-Y5 face) of the vertical wrist barrel (_21, _22)."""
    return _annular_ring_axis((0.0, 0.0, 0.0), (0.0, -1.0, 0.0), 0.039, 0.0455, 0.032, 0.039, bevel=0.001, segs=28)


def build_arm_wrist_silver() -> list[Tri]:
    """J6 metallic silver LED collar + CNC machined aluminum 2-finger adaptive gripper (arm_link6).

    In arm_link6 frame, z6=0 is the ISO tool flange and +Z6 points toward the tool tips (-Z_base in home).
    """
    tris: list[Tri] = []
    # 1. J6 metallic silver status-LED collar (z6=-0.024..+0.002).
    tris.extend(_revolved_solid(
        (0.0, 0.0, -0.024), (0.0, 0.0, 1.0),
        [(0.0375, 0.0), (0.039, 0.002), (0.039, 0.024), (0.0375, 0.026)],
        segs=28,
    ))

    # 2. CNC-machined raw aluminum gripper adapter neck & chamfered actuator yoke (z6=+0.030..+0.074).
    tris.extend(_revolved_solid(
        (0.0, 0.0, 0.028), (0.0, 0.0, 1.0),
        [(0.034, 0.0), (0.034, 0.012), (0.028, 0.020), (0.028, 0.024)],
        segs=24,
    ))
    # Chamfered rectangular CNC yoke block (matching crop_gripper_02.jpg & crop_booth_22.jpg).
    yoke_ring = rounded_rect_ring(-0.038, 0.038, -0.022, 0.022, 0.007, 0.007, 0.007, 0.007, segs=4)
    tris.extend(extrude_polygon_z(yoke_ring, 0.048, 0.072))
    # Tapered gusset shoulders joining neck to yoke.
    tris.extend(box_tris(0.0, 0.0, 0.044, 0.058, 0.038, 0.014))

    # 3. Articulated parallel/adaptive 2-finger linkage struts & ribbed aluminum jaw pads (z6=+0.072..+0.140).
    for sx in (-1.0, 1.0):
        # Twin angled linkage arms connecting yoke to each jaw.
        for sy in (-0.013, 0.013):
            tris.extend(cylinder_axis((sx * 0.016, sy, 0.070), (sx * 0.030, sy, 0.098), 0.0045, segs=8))
            tris.extend(cylinder_axis((sx * 0.028, sy, 0.072), (sx * 0.040, sy, 0.100), 0.0040, segs=8))

        # Inner angled clamping face of each machined jaw pad (z6=0.096..0.138).
        jaw_x_in = sx * 0.024
        jaw_x_out = sx * 0.044
        tris.extend(box_tris(sx * 0.027, 0.0, 0.118, 0.007, 0.042, 0.040))
        # Outer contoured backing spine with 5 horizontal cooling/grip ribs (matching crop_gripper_02.jpg!).
        tris.extend(box_tris(sx * 0.036, -0.019, 0.118, 0.017, 0.005, 0.038))
        tris.extend(box_tris(sx * 0.036, 0.019, 0.118, 0.017, 0.005, 0.038))
        for k in range(5):
            rz = 0.102 + k * 0.008
            tris.extend(box_tris((jaw_x_in + jaw_x_out) * 0.5 + sx * 0.004, 0.0, rz, 0.016, 0.040, 0.0036))
    return tris


def build_arm_wrist_led_green() -> list[Tri]:
    """Four glowing emerald-green cobot status LED segments on the J6 silver collar (_02, _11, _22)."""
    tris: list[Tri] = []
    for k in range(4):
        base_ang = k * (math.pi * 0.5) + 0.18
        tris.extend(_arc_segment_axis(
            (0.0, 0.0, 0.0), (0.0, 0.0, 1.0),
            z0=-0.016, z1=-0.010,
            r_inner=0.0382, r_outer=0.0398,
            ang0=base_ang, ang1=base_ang + 0.72,
            arc_segs=6,
        ))
    return tris


def build_arm_wrist_mount_grey() -> list[Tri]:
    """Matte metallic-grey tool-mount collar and angled compact eye-in-hand camera pod (_21, _22, video)."""
    tris: list[Tri] = []
    # Tool-mount adapter collar (z6=0.002..0.030).
    tris.extend(_revolved_solid(
        (0.0, 0.0, 0.001), (0.0, 0.0, 1.0),
        [(0.038, 0.0), (0.0395, 0.002), (0.0395, 0.027), (0.037, 0.029)],
        segs=28,
    ))
    # Side bracket arm + angled compact eye-in-hand camera pod looking toward gripper tips (+X6 side).
    tris.extend(box_tris(0.046, 0.0, 0.016, 0.024, 0.034, 0.022))
    cam_body = box_tris(0.0, 0.0, 0.0, 0.034, 0.048, 0.038)
    tris.extend(transform_tris(cam_body, (0.068, 0.0, 0.024), (0.0, 0.42, 0.0)))
    return tris


def build_arm_wrist_dark() -> list[Tri]:
    """Dark optical camera lens bezel, gripper linkage pivot bolts, and twin black thumb-knob locks."""
    tris: list[Tri] = []
    # Camera optical window/lens barrel protruding from angled camera pod.
    lens_local = _revolved_solid(
        (0.0, 0.0, 0.019), (0.0, 0.0, 1.0),
        [(0.013, 0.0), (0.013, 0.008), (0.011, 0.010)],
        segs=18,
    )
    tris.extend(transform_tris(lens_local, (0.068, 0.0, 0.024), (0.0, 0.42, 0.0)))

    # Twin black thumb-knob quick-release locks protruding from sides of gripper yoke (_02, _22).
    for sx in (-1.0, 1.0):
        tris.extend(cylinder_axis((sx * 0.038, 0.0, 0.060), (sx * 0.052, 0.0, 0.060), 0.0055, segs=10))
        tris.extend(cylinder_axis((sx * 0.050, 0.0, 0.060), (sx * 0.058, 0.0, 0.060), 0.0115, segs=12))

    # Gripper pivot pins & central actuator drive block.
    tris.extend(box_tris(0.0, 0.0, 0.079, 0.024, 0.024, 0.014))
    for sx in (-1.0, 1.0):
        tris.extend(cylinder_axis((sx * 0.022, -0.020, 0.086), (sx * 0.022, 0.020, 0.086), 0.0038, segs=10))
        tris.extend(cylinder_axis((sx * 0.032, -0.021, 0.098), (sx * 0.032, 0.021, 0.098), 0.0038, segs=10))
    return tris


# ---------------------------------------------------------------------------
# D. Combined browser 3D preview model.stl (arm_amr mobile base in metres)
# ---------------------------------------------------------------------------


def _build_tim571_tris(x: float, y: float, z: float, yaw: float, upside_down: bool = True) -> list[Tri]:
    local: list[Tri] = []
    if upside_down:
        local.extend(box_tris(0.0, 0.0, 0.0365, 0.060, 0.061, 0.046))
        local.extend(cylinder_axis((0.0, 0.0, -0.022), (0.0, 0.0, 0.014), 0.029, segs=18))
        local.extend(cylinder_axis((0.0, 0.0, -0.026), (0.0, 0.0, -0.021), 0.030, segs=18))
    else:
        local.extend(box_tris(0.0, 0.0, -0.0365, 0.060, 0.061, 0.046))
        local.extend(cylinder_axis((0.0, 0.0, -0.014), (0.0, 0.0, 0.022), 0.029, segs=18))
        local.extend(cylinder_axis((0.0, 0.0, 0.021), (0.0, 0.0, 0.026), 0.030, segs=18))
    return transform_tris(local, (x, y, z), (0.0, 0.0, yaw))


def build_mobile_base_model_stl(spec: MobileBaseSpec = ARM_AMR_BASE_SPEC) -> list[Tri]:
    """Assemble full browser model.stl in metres for a MOONS-like dual-LiDAR AMR mobile base."""
    parts = build_mobile_base_parts(spec)
    tris: list[Tri] = []
    for key in ("hull_lower", "mid_channel", "top_deck", "bumpers", "base_metal_details", "base_red_details"):
        tris.extend(parts[key])

    # Drive wheels touching z = 0 floor.
    half_wb = spec.wheel_base_m * 0.5
    wr = spec.wheel_radius_m
    for sy in (-1.0, 1.0):
        wy = sy * half_wb
        tris.extend(cylinder_axis((0.0, wy - 0.018, wr), (0.0, wy + 0.018, wr), wr, segs=24))
        tris.extend(cylinder_axis((0.0, wy - 0.020, wr), (0.0, wy + 0.020, wr), 0.044, segs=16))

    # Casters touching z = 0 floor.
    if spec.caster_y_m > 1e-6:
        for cx in (spec.caster_x_m, -spec.caster_x_m):
            for cy in (spec.caster_y_m, -spec.caster_y_m):
                tris.extend(cylinder_axis((cx, cy - 0.013, 0.040), (cx, cy + 0.013, 0.040), 0.040, segs=16))
    else:
        for cx in (spec.caster_x_m, -spec.caster_x_m):
            tris.extend(cylinder_axis((cx, -0.016, 0.040), (cx, 0.016, 0.040), 0.040, segs=16))

    # Dual SICK TiM571 LiDARs.
    for lx, ly, lz, lyaw in spec.lidars:
        tris.extend(_build_tim571_tris(lx, ly, lz, lyaw, upside_down=spec.lidar_upside_down))

    # IMU housing.
    if spec.use_wt901_imu:
        tris.extend(transform_tris(build_wt901_housing_tris(), spec.imu_xyz, spec.imu_rpy))
    else:
        ix, iy, iz = spec.imu_xyz
        sx, sy, sz = spec.imu_box_size
        tris.extend(box_tris(ix, iy, iz, sx, sy, sz))
    return tris


def build_combined_base_model_stl() -> list[Tri]:
    """Assemble full browser model.stl in metres for arm_amr mobile base (GET /api/models/<name>/mesh)."""
    return build_mobile_base_model_stl(ARM_AMR_BASE_SPEC)


# ---------------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------------


def generate_all(models_root: Path | None = None) -> dict[Path, int]:
    """Generate all arm_amr binary STL meshes under models/arm_amr/; returns {path: bytes}."""
    root = models_root or _HERE.parent
    arm_dir = root / "arm_amr"
    mesh_dir = arm_dir / "meshes"

    specs: list[tuple[Path, list[Tri], str]] = [
        # Mobile base (base_link)
        (mesh_dir / "arm_amr_hull_lower.stl", build_hull_lower(), "arm_amr_hull_lower"),
        (mesh_dir / "arm_amr_mid_channel.stl", build_mid_channel(), "arm_amr_mid_channel"),
        (mesh_dir / "arm_amr_top_deck.stl", build_top_deck(), "arm_amr_top_deck"),
        (mesh_dir / "arm_amr_bumpers.stl", build_bumpers(), "arm_amr_bumpers"),
        (mesh_dir / "arm_amr_base_metal_details.stl", build_base_metal_details(), "arm_amr_base_metal_details"),
        (mesh_dir / "arm_amr_base_red_details.stl", build_base_red_details(), "arm_amr_base_red_details"),
        # Rear pedestal cabinet (arm_pedestal_link)
        (mesh_dir / "arm_pedestal_cabinet.stl", build_pedestal_cabinet(), "arm_pedestal_cabinet"),
        (mesh_dir / "arm_pedestal_plate.stl", build_pedestal_plate(), "arm_pedestal_plate"),
        (mesh_dir / "arm_pedestal_dark.stl", build_pedestal_dark(), "arm_pedestal_dark"),
        # 6-DOF cobot manipulator + wrist camera + aluminum gripper
        (mesh_dir / "arm_base_flange.stl", build_arm_base_flange(), "arm_base_flange"),
        (mesh_dir / "arm_base_collar.stl", build_arm_base_collar(), "arm_base_collar"),
        (mesh_dir / "arm_link1_white.stl", build_arm_link1_white(), "arm_link1_white"),
        (mesh_dir / "arm_link1_orange.stl", build_arm_link1_orange(), "arm_link1_orange"),
        (mesh_dir / "arm_link1_collar.stl", build_arm_link1_collar(), "arm_link1_collar"),
        (mesh_dir / "arm_link2_white.stl", build_arm_link2_white(), "arm_link2_white"),
        (mesh_dir / "arm_link2_orange.stl", build_arm_link2_orange(), "arm_link2_orange"),
        (mesh_dir / "arm_link2_collar.stl", build_arm_link2_collar(), "arm_link2_collar"),
        (mesh_dir / "arm_link3_white.stl", build_arm_link3_white(), "arm_link3_white"),
        (mesh_dir / "arm_link3_orange.stl", build_arm_link3_orange(), "arm_link3_orange"),
        (mesh_dir / "arm_link3_collar.stl", build_arm_link3_collar(), "arm_link3_collar"),
        (mesh_dir / "arm_link4_white.stl", build_arm_link4_white(), "arm_link4_white"),
        (mesh_dir / "arm_link4_collar.stl", build_arm_link4_collar(), "arm_link4_collar"),
        (mesh_dir / "arm_link5_white.stl", build_arm_link5_white(), "arm_link5_white"),
        (mesh_dir / "arm_link5_orange.stl", build_arm_link5_orange(), "arm_link5_orange"),
        (mesh_dir / "arm_wrist_silver.stl", build_arm_wrist_silver(), "arm_wrist_silver"),
        (mesh_dir / "arm_wrist_led_green.stl", build_arm_wrist_led_green(), "arm_wrist_led_green"),
        (mesh_dir / "arm_wrist_mount_grey.stl", build_arm_wrist_mount_grey(), "arm_wrist_mount_grey"),
        (mesh_dir / "arm_wrist_dark.stl", build_arm_wrist_dark(), "arm_wrist_dark"),
        # Combined base preview mesh for GET /api/models/<name>/mesh
        (arm_dir / "model.stl", build_combined_base_model_stl(), "arm_amr_model"),
    ]
    written: dict[Path, int] = {}
    for path, tris, label in specs:
        written[path] = write_binary_stl(path, tris, label)
    return written


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--models-root", default="", help="Override models/ output root directory")
    args = parser.parse_args()
    root = Path(args.models_root).resolve() if args.models_root else None
    written = generate_all(models_root=root)
    total = sum(written.values())
    total_tris = sum((sz - 84) // 50 for sz in written.values())
    for path, size in sorted(written.items()):
        print(f"STL: {path} ({size} bytes, {(size - 84) // 50} tris)")
    print(f"TOTAL: {len(written)} meshes, {total_tris} tris, {total} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
