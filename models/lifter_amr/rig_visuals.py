"""Painted chassis, cabinet and moving lift, in metres in their respective link frames."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from rig_params import RigParams
from stl_primitives import (
    Tri,
    add_quad,
    box_tris,
    cylinder_axis,
    extrude_polygon_z,
    rounded_rect_ring,
)


def slab(x0, x1, y0, y1, bottom, top, radii):
    return extrude_polygon_z(rounded_rect_ring(x0, x1, y0, y1, *radii, segs=12), bottom, top)


def hull(rig: RigParams) -> list[Tri]:
    z0 = rig.hull_bottom_z_m
    z1 = z0 + rig.lower_panel_height_m
    hy = rig.hull_wid_m / 2
    hx = rig.hull_len_m / 2
    body = box_tris(0, 0, (z0 + z1) / 2, 1.070, 2 * hy, z1 - z0)
    body += box_tris(-(hx + 0.535) / 2, 0, (z0 + z1) / 2, hx - 0.535, 0.442, z1 - z0)
    for lo, hi in ((-0.221, -0.145), (0.165, 0.221)):
        body += box_tris((hx + 0.535) / 2, (lo + hi) / 2, (z0 + z1) / 2, hx - 0.535, hi - lo, z1 - z0)
    return body


def _clip_half_plane(poly, cx: float, cy: float, nx: float, ny: float, d: float):
    """Clip a 2D polygon to points satisfying (p - c) . n >= d."""
    if not poly:
        return []
    out = []
    n = len(poly)
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        da = (a[0] - cx) * nx + (a[1] - cy) * ny - d
        db = (b[0] - cx) * nx + (b[1] - cy) * ny - d
        if da >= -1e-9:
            out.append(a)
            if db < -1e-9:
                t = da / (da - db)
                out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        elif db >= -1e-9:
            t = da / (da - db)
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    clean = []
    for pt in out:
        if not clean or math.hypot(pt[0] - clean[-1][0], pt[1] - clean[-1][1]) > 1e-6:
            clean.append(pt)
    if len(clean) >= 2 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) <= 1e-6:
        clean.pop()
    return clean if len(clean) >= 3 else []


def _frustum_z(z0: float, z1: float, r0: float, r1: float, segs: int = 36) -> list[Tri]:
    """Closed vertical frustum centered on the Z axis from (z0, r0) to (z1, r1)."""
    ring0 = [(r0 * math.cos(math.tau * k / segs), r0 * math.sin(math.tau * k / segs), z0) for k in range(segs)]
    ring1 = [(r1 * math.cos(math.tau * k / segs), r1 * math.sin(math.tau * k / segs), z1) for k in range(segs)]
    tris: list[Tri] = []
    for k in range(segs):
        kn = (k + 1) % segs
        add_quad(tris, ring0[k], ring0[kn], ring1[kn], ring1[k])
        tris.append(((0.0, 0.0, z0), ring0[kn], ring0[k]))
        tris.append(((0.0, 0.0, z1), ring1[k], ring1[kn]))
    return tris


def bumpers(rig: RigParams) -> list[Tri]:
    z0 = rig.hull_bottom_z_m
    z1 = z0 + rig.lower_panel_height_m
    hx, hy = rig.hull_len_m / 2, rig.hull_wid_m / 2
    r = rig.hull_corner_r_m
    s2 = math.sqrt(0.5)
    caps = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            radii = [0.0] * 4
            radii[{(-1, -1): 0, (1, -1): 1, (1, 1): 2, (-1, 1): 3}[sx, sy]] = r
            ring = rounded_rect_ring(*sorted((sx * 0.535, sx * hx)), *sorted((sy * 0.221, sy * hy)), *radii, segs=24)
            if sx == sy:
                caps += extrude_polygon_z(ring, z0, z1)
                continue
            # Full-height corner cradle up to z1 = 0.107 m (13 mm below the 0.120 m scan plane)
            # with a diagonal pocket cradling the lower scanner housing above z_shelf = 0.058 m.
            z_shelf = 0.058
            caps += extrude_polygon_z(ring, z0, z_shelf)
            # Pick the corner scanner matching this corner's X sign (regardless of lidar_0/lidar_1 index order).
            scanners = ((rig.lidar_0_x_m, rig.lidar_0_y_m), (rig.lidar_1_x_m, rig.lidar_1_y_m))
            cx, cy = next((px, py) for px, py in scanners if (px > 0) == (sx > 0))
            ux, uy = sx * s2, sy * s2
            vx, vy = -sy * s2, sx * s2
            v_half = 0.0335
            u_back = -0.034
            cheek_pos = _clip_half_plane(ring, cx, cy, vx, vy, v_half)
            cheek_neg = _clip_half_plane(ring, cx, cy, -vx, -vy, v_half)
            back_wall = _clip_half_plane(
                _clip_half_plane(
                    _clip_half_plane(ring, cx, cy, -ux, -uy, -u_back),
                    cx, cy, vx, vy, -v_half,
                ),
                cx, cy, -vx, -vy, -v_half,
            )
            for poly in (cheek_pos, cheek_neg, back_wall):
                if poly:
                    caps += extrude_polygon_z(poly, z_shelf, z1)
    return caps


def rear_corners(rig: RigParams) -> list[Tri]:
    hx, hy = rig.hull_len_m / 2, rig.box_wid_m / 2
    z0 = rig.box_top_z_m - rig.upper_panel_height_m
    r = rig.box_corner_r_m
    return slab(-hx, -hx + r, -hy, -hy + r, z0, rig.box_top_z_m, (r, 0, 0, 0)) + slab(
        -hx, -hx + r, hy - r, hy, z0, rig.box_top_z_m, (0, 0, 0, r)
    )


def cabinet_boxes() -> list[Tri]:
    """Use the Gazebo panel and roof dimensions directly in the combined export."""
    here = Path(__file__).resolve().parent
    panel = ET.parse(here / "rear_panel.xacro")
    panels = panel.findall(".//{http://www.ros.org/wiki/xacro}panel_part")
    expected = {"rear_spine", "rear_left", "rear_right", "rear_left_face", "rear_right_face"}
    if {e.attrib["name"] for e in panels} != expected:
        raise ValueError("Rear panel layout does not match the cabinet export")
    boxes = [(e.attrib["xyz"], e.attrib["size"]) for e in panels]
    robot = ET.parse(here / "lifter_amr.urdf.xacro")
    roof = robot.find("./link[@name='base_link']/visual[@name='rear_roof']")
    boxes.append((roof.find("origin").attrib["xyz"], roof.find("geometry/box").attrib["size"]))
    return [tri for xyz, size in boxes for tri in box_tris(*map(float, (xyz + " " + size).split()))]


def handle(rig: RigParams) -> list[Tri]:
    cx, y = rig.box_center_x_m, rig.box_wid_m / 2 - 0.123
    half = rig.box_handle_len_m / 2
    z = rig.box_top_z_m
    bend = 0.011
    tube_r = 0.0050
    zc = z + rig.box_handle_h_m - bend

    # Smooth planar-swept U-handle along the robot's X axis with zero segment seams.
    stations = [((cx - half, y, z - 0.0005), (-1.0, 0.0, 0.0))]
    bend_steps = 10
    for k in range(bend_steps + 1):
        a = k * (math.pi * 0.5) / bend_steps
        stations.append(
            ((cx - half + bend - bend * math.cos(a), y, zc + bend * math.sin(a)), (-math.cos(a), 0.0, math.sin(a)))
        )
    for k in range(bend_steps + 1):
        a = (bend_steps - k) * (math.pi * 0.5) / bend_steps
        stations.append(
            ((cx + half - bend + bend * math.cos(a), y, zc + bend * math.sin(a)), (math.cos(a), 0.0, math.sin(a)))
        )
    stations.append(((cx + half, y, z - 0.0005), (1.0, 0.0, 0.0)))

    segs = 20
    rings = []
    for (px, py, pz), (nx, ny, nz) in stations:
        ring = []
        for k in range(segs):
            th = math.tau * k / segs
            ct, st = math.cos(th), math.sin(th)
            ring.append((px + tube_r * ct * nx, py + tube_r * st, pz + tube_r * ct * nz))
        rings.append(ring)

    tris: list[Tri] = []
    for r0, r1 in zip(rings, rings[1:]):
        for k in range(segs):
            kn = (k + 1) % segs
            add_quad(tris, r0[k], r1[k], r1[kn], r0[kn])
    p_start, p_end = stations[0][0], stations[-1][0]
    for k in range(segs):
        kn = (k + 1) % segs
        tris.append((p_start, rings[0][k], rings[0][kn]))
        tris.append((p_end, rings[-1][kn], rings[-1][k]))

    # Pair of round machined thumb latches near the left and right ends of the hatch.
    for side in (-1, 1):
        ly = side * 0.249
        tris += cylinder_axis((cx, ly, z), (cx, ly, z + 0.0018), 0.0072, segs=32)
        tris += cylinder_axis((cx, ly, z + 0.0018), (cx, ly, z + 0.0055), 0.0088, segs=32)
        tris += cylinder_axis((cx, ly, z + 0.0055), (cx, ly, z + 0.0060), 0.0082, segs=32)
    return tris


# Each pair of screws sits directly above a sliding guide.
GUIDES = ((-0.28, 0.21), (0.30, 0.15))


def lift_base(rig: RigParams) -> list[Tri]:
    bottom = rig.hull_bottom_z_m + rig.lower_panel_height_m
    shoulder = rig.box_top_z_m - rig.upper_panel_height_m
    base = slab(-0.500, 0.500, -0.277, 0.277, bottom, shoulder, (0.026,) * 4)
    if rig.hull_top_z_m > shoulder + 1e-6:
        base += slab(-0.345, 0.496, -0.273, 0.273, shoulder, rig.hull_top_z_m, (0.024,) * 4)
    for x, spacing in GUIDES:
        for y in (-spacing, spacing):
            cx = rig.deck_center_x_m + x
            base += cylinder_axis((cx, y, bottom), (cx, y, rig.hull_top_z_m), 0.038)
    return base


def lift_guides(rig: RigParams) -> list[Tri]:
    top = -rig.deck_thick_m / 2
    bottom = top - rig.deck_stroke_m - 0.016
    guides = []
    for x, spacing in GUIDES:
        guides += box_tris(x, 0, top - 0.009, 0.075, 2 * spacing + 0.074, 0.018)
        for y in (-spacing, spacing):
            guides += cylinder_axis((x, y, bottom), (x, y, top), 0.025, segs=28)
            guides += cylinder_axis((x, y, top - 0.028), (x, y, top - 0.018), 0.033, segs=28)
    for y in (-0.113, 0.113):
        guides += box_tris(0.01, y, top - 0.007, 0.56, 0.037, 0.014)
    return guides


def deck(rig: RigParams) -> dict[str, list[Tri]]:
    hx, hy = rig.deck_len_m / 2, rig.deck_wid_m / 2
    z = rig.deck_thick_m / 2
    r = rig.deck_corner_r_m
    edge = 0.004
    plate = slab(-hx, hx, -hy, hy, -z, z - rig.deck_pad_thick_m, (r,) * 4)
    pad = slab(
        -hx + edge, hx - edge, -hy + edge, hy - edge, z - rig.deck_pad_thick_m, z - 0.0005, (r - edge,) * 4
    )
    tread = []
    # Crossed strips give the mat relief without instancing thousands of studs.
    for along_x, half, span in ((True, hy, hx), (False, hx, hy)):
        count = int((half - edge - 0.003) / 0.006)
        for i in range(-count, count + 1):
            offset = i * 0.006
            d = max(0.0, abs(offset) - (half - r))
            run = 2 * (span - r + math.sqrt((r - edge - 0.002) ** 2 - d * d))
            if along_x:
                tread += box_tris(0, offset, z - 0.00035, run, 0.0013, 0.0003)
            else:
                tread += box_tris(offset, 0, z - 0.0003, 0.0013, run, 0.0004)
    screws = []
    for x, spacing in GUIDES:
        for side in (-1, 1):
            for dy in (-0.008, 0.008):
                y = side * spacing + dy
                screws += cylinder_axis((x, y, z - 0.001), (x, y, z), 0.006)
    return dict(
        lift_deck_plate=plate,
        lift_deck_pad=pad,
        lift_tread=tread,
        deck_screws=screws,
        lift_upper_mech=lift_guides(rig),
    )


def scanner() -> dict[str, list[Tri]]:
    """TiM scanner in the local laser frame: rounded lower housing, thin dark flange and tapered optical cone."""
    # Off-white rounded-corner lower body sitting on the z = 0.058 m cradle floor (local z = -0.060..-0.021).
    housing = extrude_polygon_z(rounded_rect_ring(-0.030, 0.030, -0.030, 0.030, *([0.011] * 4), segs=16), -0.060, -0.021)
    # Thin dark top flange recessed cleanly inside the z = 0.107 m cradle (local z = -0.021..-0.016), plus left dark bar.
    cap = extrude_polygon_z(rounded_rect_ring(-0.030, 0.030, -0.030, 0.030, *([0.011] * 4), segs=16), -0.021, -0.016)
    cap += box_tris(0.0215, 0.0301, -0.0405, 0.009, 0.0006, 0.0085)
    # Front faceplate and four corner flange screw heads in metallic light-grey.
    label = box_tris(0.0, 0.0302, -0.039, 0.032, 0.0006, 0.027)
    for sx in (-1, 1):
        for sy in (-1, 1):
            label += cylinder_axis((sx * 0.0225, sy * 0.0225, -0.016), (sx * 0.0225, sy * 0.0225, -0.0150), 0.0023, 14)
    # Crisp small SICK-blue badge accent near the top of the front faceplate and 3 tiny status dots below.
    accent = box_tris(0.0, 0.0306, -0.0295, 0.016, 0.0007, 0.0038)
    for x, r_dot in ((-0.0095, 0.0017), (0.0, 0.0012), (0.0095, 0.0019)):
        cap += cylinder_axis((x, 0.0306, -0.0405), (x, 0.0310, -0.0405), r_dot, 12)
    # Tapered black optical cone rising boldly into the gap under the deck / rear cabinet, open across z = 0.
    z_bot, z_top = -0.016, 0.016
    r_bot, r_top = 0.0280, 0.0195

    def _cone_r(z_val: float) -> float:
        return r_bot + (r_top - r_bot) * (z_val - z_bot) / (z_top - z_bot)

    glass = _frustum_z(z_bot, -0.0005, _cone_r(z_bot), _cone_r(-0.0005), segs=36)
    glass += _frustum_z(0.0005, z_top, _cone_r(0.0005), _cone_r(z_top), segs=36)
    return dict(
        scanner_housing=housing,
        scanner_cap=cap,
        scanner_window=glass,
        scanner_label=label,
        scanner_accent=accent,
    )

def caster(cx: float, cy: float) -> list[Tri]:
    """Match the 30 mm spherical caster visual at floor level."""
    radius = 0.030
    rings = []
    for i in range(1, 10):
        angle = math.pi * i / 10
        r = radius * math.sin(angle)
        z = radius * (1 - math.cos(angle))
        rings.append([(cx + r * math.cos(j * math.pi / 8), cy + r * math.sin(j * math.pi / 8), z)
                      for j in range(16)])
    tris = []
    for j in range(16):
        k = (j + 1) % 16
        tris.append(((cx, cy, 0), rings[0][k], rings[0][j]))
        tris.append(((cx, cy, 2 * radius), rings[-1][j], rings[-1][k]))
        for lower, upper in zip(rings, rings[1:]):
            add_quad(tris, lower[j], lower[k], upper[k], upper[j])
    return tris
