"""Sculpted watertight binary-STL mesh builders for trolley_cart visual components.

Pure-Python + stdlib (reusing models/common/stl_primitives.py). All coordinates are
in metres in the trolley base_link frame (+X front sensor pod & handle, +Y left, +Z up).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

_COMMON_DIR = Path(__file__).resolve().parents[2] / "common"
if str(_COMMON_DIR) not in sys.path:
    sys.path.insert(0, str(_COMMON_DIR))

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
)
from .dimensions import DECK_BOTTOM_M, DECK_TOP_M


def _add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(v: Vec3, s: float) -> Vec3:
    return (v[0] * s, v[1] * s, v[2] * s)


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(v: Vec3) -> Vec3:
    mag = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if mag <= 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def _loft_rings(rings: list[list[Vec3]], cap_start: bool = True, cap_end: bool = True) -> list[Tri]:
    """Loft a sequence of equal-length CCW closed 3D rings into a watertight mesh."""
    tris: list[Tri] = []
    n = len(rings[0])
    for r in range(len(rings) - 1):
        r0, r1 = rings[r], rings[r + 1]
        for i in range(n):
            j = (i + 1) % n
            add_quad(tris, r0[i], r0[j], r1[j], r1[i])
    if cap_start:
        r0 = rings[0]
        c0 = (sum(p[0] for p in r0) / n, sum(p[1] for p in r0) / n, sum(p[2] for p in r0) / n)
        for i in range(n):
            j = (i + 1) % n
            tris.append((c0, r0[j], r0[i]))
    if cap_end:
        rl = rings[-1]
        cl = (sum(p[0] for p in rl) / n, sum(p[1] for p in rl) / n, sum(p[2] for p in rl) / n)
        for i in range(n):
            j = (i + 1) % n
            tris.append((cl, rl[i], rl[j]))
    return tris


def _chamfered_slab_z(
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    r_bl: float,
    r_br: float,
    r_tr: float,
    r_tl: float,
    top_inset: tuple[float, float, float, float],
    bot_inset: tuple[float, float, float, float],
    top_drop: float = 0.0032,
    bot_rise: float = 0.0020,
    segs: int = 8,
) -> list[Tri]:
    """Build a watertight rounded-corner slab with per-side top and bottom chamfers.

    top_inset / bot_inset are (ix0, ix1, iy0, iy1) inward offsets on (-X, +X, -Y, +Y).
    Zero inset on a side keeps that seam strictly vertical for gap-free joining.
    """
    def _ring_at(z: float, insets: tuple[float, float, float, float]) -> list[Vec3]:
        ix0, ix1, iy0, iy1 = insets
        xa, xb = x0 + ix0, x1 - ix1
        ya, yb = y0 + iy0, y1 - iy1
        # Shrink corner radii proportionally when both adjacent sides are inset.
        rbl = max(0.0, r_bl - min(ix0, iy0)) if r_bl > 1e-6 else 0.0
        rbr = max(0.0, r_br - min(ix1, iy0)) if r_br > 1e-6 else 0.0
        rtr = max(0.0, r_tr - min(ix1, iy1)) if r_tr > 1e-6 else 0.0
        rtl = max(0.0, r_tl - min(ix0, iy1)) if r_tl > 1e-6 else 0.0
        pts = rounded_rect_ring(xa, xb, ya, yb, rbl, rbr, rtr, rtl, segs=segs)
        return [(px, py, z) for px, py in pts]

    zero = (0.0, 0.0, 0.0, 0.0)
    rings = [
        _ring_at(z0, bot_inset),
        _ring_at(z0 + bot_rise, zero),
        _ring_at(z1 - top_drop, zero),
        _ring_at(z1, top_inset),
    ]
    return _loft_rings(rings, cap_start=True, cap_end=True)


def _sweep_tube(points: list[Vec3], radii: list[float] | float, segs: int = 18) -> list[Tri]:
    """Sweep a circular cross-section along a 3D centerline with parallel-transport framing."""
    n_pts = len(points)
    if n_pts < 2:
        return []
    r_list = [float(radii)] * n_pts if isinstance(radii, (int, float)) else [float(r) for r in radii]

    tangents: list[Vec3] = []
    for i in range(n_pts):
        if i == 0:
            t = _norm(_sub(points[1], points[0]))
        elif i == n_pts - 1:
            t = _norm(_sub(points[-1], points[-2]))
        else:
            t0 = _norm(_sub(points[i], points[i - 1]))
            t1 = _norm(_sub(points[i + 1], points[i]))
            t = _norm(_add(t0, t1))
            if _dot(t, t) <= 1e-12:
                t = t1
        tangents.append(t)

    # Initial frame perpendicular to tangents[0].
    t0 = tangents[0]
    ref = (1.0, 0.0, 0.0) if abs(t0[0]) < 0.8 else (0.0, 1.0, 0.0)
    u = _norm(_cross(t0, ref))
    v = _cross(t0, u)

    rings: list[list[Vec3]] = []
    for i in range(n_pts):
        if i > 0:
            prev_t = tangents[i - 1]
            cur_t = tangents[i]
            axis = _cross(prev_t, cur_t)
            sin_a = math.sqrt(_dot(axis, axis))
            cos_a = max(-1.0, min(1.0, _dot(prev_t, cur_t)))
            if sin_a > 1e-8:
                k = _scale(axis, 1.0 / sin_a)
                # Rodrigues rotation of u around k by angle atan2(sin_a, cos_a).
                u = _add(
                    _add(_scale(u, cos_a), _scale(_cross(k, u), sin_a)),
                    _scale(k, _dot(k, u) * (1.0 - cos_a)),
                )
            u = _norm(_sub(u, _scale(cur_t, _dot(u, cur_t))))
            v = _cross(cur_t, u)

        p = points[i]
        rad = r_list[i]
        ring: list[Vec3] = []
        for s in range(segs):
            ang = 2.0 * math.pi * s / segs
            ca, sa = math.cos(ang), math.sin(ang)
            ring.append((
                p[0] + rad * (ca * u[0] + sa * v[0]),
                p[1] + rad * (ca * u[1] + sa * v[1]),
                p[2] + rad * (ca * u[2] + sa * v[2]),
            ))
        rings.append(ring)

    return _loft_rings(rings, cap_start=True, cap_end=True)


def _annular_ring_z(
    cx: float, cy: float, z0: float, z1: float, r_in: float, r_out: float, segs: int = 24
) -> list[Tri]:
    """Vertical hollow sleeve / annular collar along Z."""
    tris: list[Tri] = []
    for k in range(segs):
        a0 = 2.0 * math.pi * k / segs
        a1 = 2.0 * math.pi * ((k + 1) % segs) / segs
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        o00 = (cx + r_out * c0, cy + r_out * s0, z0)
        o10 = (cx + r_out * c1, cy + r_out * s1, z0)
        o11 = (cx + r_out * c1, cy + r_out * s1, z1)
        o01 = (cx + r_out * c0, cy + r_out * s0, z1)
        i00 = (cx + r_in * c0, cy + r_in * s0, z0)
        i10 = (cx + r_in * c1, cy + r_in * s1, z0)
        i11 = (cx + r_in * c1, cy + r_in * s1, z1)
        i01 = (cx + r_in * c0, cy + r_in * s0, z1)
        add_quad(tris, o00, o10, o11, o01)
        add_quad(tris, i10, i00, i01, i11)
        add_quad(tris, o01, o11, i11, i01)
        add_quad(tris, i00, i10, o10, o00)
    return tris


def _hex_prism_y(cx: float, cy0: float, cy1: float, cz: float, flat_r: float) -> list[Tri]:
    """Hexagonal nut / bolt head extruded along Y."""
    ring = [
        (cx + flat_r * math.cos(math.pi / 3.0 * k), cz + flat_r * math.sin(math.pi / 3.0 * k))
        for k in range(6)
    ]
    return extrude_polygon_y(ring, cy0, cy1)


def _hex_prism_z(cx: float, cy: float, z0: float, z1: float, flat_r: float) -> list[Tri]:
    """Hexagonal bolt head extruded along Z."""
    ring = [
        (cx + flat_r * math.cos(math.pi / 3.0 * k), cy + flat_r * math.sin(math.pi / 3.0 * k))
        for k in range(6)
    ]
    return extrude_polygon_z(ring, z0, z1)


# ---------------------------------------------------------------------------
# 1. Molded green plastic deck shell + recessed accents
# ---------------------------------------------------------------------------


def build_deck_shell() -> list[Tri]:
    """Injection-molded 750 x 450 x 41 mm green platform deck with rounded corners,
    perimeter top/bottom chamfers, through-cut side carrying slots, and molded center plaque."""
    z0, z1 = DECK_BOTTOM_M, DECK_TOP_M
    cr = 0.022
    slot_x = 0.062
    slot_y_in = 0.165
    slot_y_out = 0.193
    c_out = 0.0034
    c_slot = 0.0020

    tris: list[Tri] = []
    # Front slab (x in [+0.062, +0.375], rounded front corners).
    tris.extend(_chamfered_slab_z(
        slot_x, 0.375, -0.225, 0.225, z0, z1,
        0.0, cr, cr, 0.0,
        top_inset=(0.0, c_out, c_out, c_out),
        bot_inset=(0.0, 0.0022, 0.0022, 0.0022),
    ))
    # Rear slab (x in [-0.375, -0.062], rounded rear corners).
    tris.extend(_chamfered_slab_z(
        -0.375, -slot_x, -0.225, 0.225, z0, z1,
        cr, 0.0, 0.0, cr,
        top_inset=(c_out, 0.0, c_out, c_out),
        bot_inset=(0.0022, 0.0, 0.0022, 0.0022),
    ))
    # Center deck panel between left/right carrying slots.
    tris.extend(_chamfered_slab_z(
        -slot_x, slot_x, -slot_y_in, slot_y_in, z0, z1,
        0.0, 0.0, 0.0, 0.0,
        top_inset=(0.0, 0.0, c_slot, c_slot),
        bot_inset=(0.0, 0.0, 0.0015, 0.0015),
    ))
    # Left & right outer carrying-handle grab rails.
    for sy in (1.0, -1.0):
        ya, yb = (slot_y_out, 0.225) if sy > 0 else (-0.225, -slot_y_out)
        ti = (0.0, 0.0, c_slot, c_out) if sy > 0 else (0.0, 0.0, c_out, c_slot)
        bi = (0.0, 0.0, 0.0015, 0.0022) if sy > 0 else (0.0, 0.0, 0.0022, 0.0015)
        tris.extend(_chamfered_slab_z(-slot_x, slot_x, ya, yb, z0, z1, 0.0, 0.0, 0.0, 0.0, ti, bi))

    # Molded smooth center diamond plaque (slightly proud by 0.8 mm) + central gate boss.
    diag = 0.072
    diamond = [(diag, 0.0), (0.0, diag), (-diag, 0.0), (0.0, -diag)]
    tris.extend(extrude_polygon_z(diamond, z1 - 0.0002, z1 + 0.0008))
    tris.extend(cylinder_axis((0.0, 0.0, z1 + 0.0005), (0.0, 0.0, z1 + 0.0015), 0.0055, segs=16))

    # Front and rear rectangular molded inset-panel frames (generic, no text).
    for sx in (1.0, -1.0):
        px = sx * 0.256
        tris.extend(box_tris(px, 0.0, z1 + 0.0004, 0.040, 0.158, 0.0008))
        # Subtle raised lip bars around each rectangular plaque.
        for dx in (-0.019, 0.019):
            tris.extend(box_tris(px + dx, 0.0, z1 + 0.0010, 0.0025, 0.158, 0.0008))
        for dy in (-0.078, 0.078):
            tris.extend(box_tris(px, dy, z1 + 0.0010, 0.040, 0.0025, 0.0008))

    # Subtle outer top perimeter step ridge framing the diamond tread zone.
    ring_out = rounded_rect_ring(-0.362, 0.362, -0.212, 0.212, 0.016, 0.016, 0.016, 0.016, segs=6)
    for i in range(len(ring_out)):
        p0 = ring_out[i]
        p1 = ring_out[(i + 1) % len(ring_out)]
        tris.extend(cylinder_axis((p0[0], p0[1], z1 + 0.0005), (p1[0], p1[1], z1 + 0.0005), 0.0011, segs=6))

    return tris


def build_deck_recess_accents() -> list[Tri]:
    """Darker-green molded circular tie-down hole recesses and side carrying-slot inner liners."""
    z1 = DECK_TOP_M
    tris: list[Tri] = []
    # Front center (34 mm) and rear center (28 mm) circular molded holes.
    holes = [
        (0.326, 0.0, 0.0170),
        (-0.332, 0.0, 0.0140),
        (-0.342, 0.194, 0.0105),
        (-0.342, -0.194, 0.0105),
        (-0.346, 0.165, 0.0062),
        (-0.346, -0.165, 0.0062),
    ]
    for hx, hy, hr in holes:
        # Dark recessed disc flush just proud of deck top + narrow outer molded chamfer ring.
        tris.extend(cylinder_axis((hx, hy, z1 - 0.004), (hx, hy, z1 + 0.0003), hr, segs=22))
        tris.extend(_annular_ring_z(hx, hy, z1 + 0.0001, z1 + 0.0010, hr, hr + 0.0022, segs=22))

    # Inner shadow walls lining the two side carrying slots (rounded corner fillets).
    for sy in (1.0, -1.0):
        yc = sy * 0.179
        for sx in (-1.0, 1.0):
            tris.extend(box_tris(sx * 0.0615, yc, DECK_BOTTOM_M + 0.020, 0.002, 0.028, 0.038))
    return tris


def build_deck_bolts() -> list[Tri]:
    """16 warm gold/brass zinc-plated bolt heads on top of the green deck (4 clusters x 4 bolts)."""
    z1 = DECK_TOP_M
    tris: list[Tri] = []
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for dx in (0.246, 0.300):
                for dy in (0.126, 0.184):
                    bx, by = sx * dx, sy * dy
                    # Flush round washer base + low domed hex/carriage bolt head.
                    tris.extend(cylinder_axis((bx, by, z1 - 0.0005), (bx, by, z1 + 0.0014), 0.0072, segs=12))
                    tris.extend(_hex_prism_z(bx, by, z1 + 0.0012, z1 + 0.0028, 0.0056))
    return tris


# ---------------------------------------------------------------------------
# 2. Smoothly bent white tubular push handle + black rubber grip collars
# ---------------------------------------------------------------------------


def _handle_centerline() -> list[Vec3]:
    """C1 tangent-continuous 3D polyline from left hinge (+Y) over top bar to right hinge (-Y).

    Top centerline sits at x = 0.370 m, z = 0.7475 m (top surface = 0.760 m exact, safely clear
    of the upward-pitched wide-angle front camera vertical FOV).
    """
    x_base = 0.335
    y_side = 0.194
    z_start = DECK_TOP_M + 0.015
    x_top = 0.370
    z_top = 0.7475
    alpha = math.radians(14.0)
    sa, ca = math.sin(alpha), math.cos(alpha)
    r_elbow = 0.066

    # Top elbow starts at distance r_elbow below the top bar along the tilted handle plane.
    x_e0 = x_top - r_elbow * sa
    z_e0 = z_top - r_elbow * ca
    # Intersection of tilted line with vertical line x = x_base.
    dist_kink = (x_e0 - x_base) / sa
    z_kink = z_e0 - dist_kink * ca
    # Smooth circular fillet around the 14 deg outward kink.
    t_kink = 0.035
    r_kink = t_kink / math.tan(alpha * 0.5)
    z_arc0 = z_kink - t_kink
    x_kc = x_base + r_kink
    z_kc = z_arc0

    left_half: list[Vec3] = []
    # Vertical lower upright.
    left_half.append((x_base, y_side, z_start))
    left_half.append((x_base, y_side, 0.335))
    left_half.append((x_base, y_side, 0.490))
    left_half.append((x_base, y_side, z_arc0))
    # Smooth outward lean bend (10 steps).
    for k in range(1, 11):
        ang = alpha * (k / 10.0)
        left_half.append((x_kc - r_kink * math.cos(ang), y_side, z_kc + r_kink * math.sin(ang)))
    # Upper tilted straight segment up to elbow start.
    left_half.append((x_e0, y_side, z_e0))
    # Smooth 90 deg rounded top-left elbow (14 steps) in the tilted handle plane.
    y_ec = y_side - r_elbow
    for k in range(1, 15):
        phi = (math.pi * 0.5) * (k / 14.0)
        # At phi=0: (x_e0, y_side, z_e0); at phi=pi/2: (x_top, y_ec, z_top).
        s_up = r_elbow * math.sin(phi)
        left_half.append((x_e0 + s_up * sa, y_ec + r_elbow * math.cos(phi), z_e0 + s_up * ca))

    # Mirror for right half (descending back to -Y hinge).
    right_half = [(p[0], -p[1], p[2]) for p in reversed(left_half)]
    return left_half + right_half


def build_handle_frame() -> list[Tri]:
    """Gloss-white continuous bent tubular steel handle U-frame + two horizontal crossbars."""
    pts = _handle_centerline()
    tris = _sweep_tube(pts, radii=0.0125, segs=20)

    # Two horizontal white steel crossbars with subtle flared weld fillets at both uprights.
    for z_bar in (0.335, 0.490):
        tris.extend(cylinder_axis((0.335, -0.194, z_bar), (0.335, 0.194, z_bar), 0.0085, segs=16))
        for sy in (-1.0, 1.0):
            tris.extend(cylinder_axis(
                (0.335, sy * 0.180, z_bar), (0.335, sy * 0.194, z_bar), 0.0102, segs=14
            ))
    return tris


def build_handle_grips() -> list[Tri]:
    """Two stepped black molded rubber bumper/grip collars on the top horizontal bar."""
    x_top, z_top = 0.370, 0.7475
    tris: list[Tri] = []
    for cy in (-0.108, 0.108):
        # Stepped profile along Y: raised end flanges + central ribbed grip collar.
        y_segs = [
            (cy - 0.021, 0.0145),
            (cy - 0.019, 0.0168),
            (cy - 0.011, 0.0168),
            (cy - 0.009, 0.0150),
            (cy + 0.009, 0.0150),
            (cy + 0.011, 0.0168),
            (cy + 0.019, 0.0168),
            (cy + 0.021, 0.0145),
        ]
        pts = [(x_top, y, z_top) for y, _ in y_segs]
        rads = [r for _, r in y_segs]
        tris.extend(_sweep_tube(pts, rads, segs=20))
    return tris


# ---------------------------------------------------------------------------
# 3. Galvanized steel folding hinge U-brackets + chrome locking bar & coil springs
# ---------------------------------------------------------------------------


def build_hinge_brackets() -> list[Tri]:
    """Stamped zinc-galvanized steel folding handle hinge U-brackets with stepped side cheeks,
    bolted base flanges, front hex deck bolts, and pivot/stop rivet pins."""
    z0 = DECK_TOP_M
    tris: list[Tri] = []

    # Side cheek profile in (x, z): tall rounded rear ear + stepped angled front ramp.
    cheek_poly: list[tuple[float, float]] = [
        (0.304, z0 + 0.003),
        (0.370, z0 + 0.003),
        (0.370, z0 + 0.016),
        (0.354, z0 + 0.024),
        (0.349, z0 + 0.056),
    ]
    # Rounded top arc of cheek ear centered at (0.3265, z0 + 0.056), radius 0.0225.
    cx_e, cz_e, r_e = 0.3265, z0 + 0.056, 0.0225
    for k in range(1, 9):
        ang = math.pi * (k / 8.0)
        cheek_poly.append((cx_e + r_e * math.cos(ang), cz_e + r_e * math.sin(ang)))

    for sy in (1.0, -1.0):
        yc = sy * 0.194
        # Base mounting flange bolted onto the green deck corner.
        tris.extend(box_tris(0.337, yc, z0 + 0.0022, 0.070, 0.048, 0.0044))
        # Front hex mounting bolt head on the exposed front tab.
        tris.extend(_hex_prism_z(0.360, yc, z0 + 0.004, z0 + 0.0095, 0.0068))
        # Pair of sculpted vertical side cheeks straddling the handle upright.
        for dy in (-0.0185, 0.0185):
            tris.extend(extrude_polygon_y(cheek_poly, yc + dy - 0.0022, yc + dy + 0.0022))
        # Upper handle pivot pin (solid steel rivet head on outer faces).
        tris.extend(cylinder_axis((0.322, yc - 0.0235, z0 + 0.066), (0.322, yc + 0.0235, z0 + 0.066), 0.0062, segs=14))
        # Lower rear stop pin.
        tris.extend(cylinder_axis((0.312, yc - 0.0230, z0 + 0.028), (0.312, yc + 0.0230, z0 + 0.028), 0.0052, segs=12))
        # Outer retaining washer around the locking-rod vertical slot.
        outer_y = yc + sy * 0.0225
        tris.extend(cylinder_axis((0.336, outer_y - 0.0018, z0 + 0.036), (0.336, outer_y + 0.0018, z0 + 0.036), 0.0092, segs=14))
    return tris


def build_locking_bar_and_springs() -> list[Tri]:
    """Full-width chrome foot-release locking rod + two coiled helical tension springs."""
    z_rod = DECK_TOP_M + 0.036
    x_rod = 0.336
    tris: list[Tri] = []

    # Main horizontal chrome steel rod spanning full handle width through both brackets.
    tris.extend(cylinder_axis((x_rod, -0.223, z_rod), (x_rod, 0.223, z_rod), 0.0052, segs=16))
    # Outer cotter/retaining clip cross-pins at both ends.
    for sy in (-1.0, 1.0):
        ey = sy * 0.219
        tris.extend(cylinder_axis((x_rod - 0.002, ey, z_rod - 0.011), (x_rod + 0.004, ey, z_rod + 0.011), 0.0016, segs=8))

    # Two helical coil tension springs (7 turns each) just inside left & right hinge brackets.
    for sy in (-1.0, 1.0):
        ys = sy * 0.163
        p0 = (x_rod + 0.004, ys, z_rod + 0.006)
        p1 = (0.322, ys, DECK_TOP_M + 0.062)
        axis = _sub(p1, p0)
        length = math.sqrt(_dot(axis, axis))
        ez = _scale(axis, 1.0 / length)
        ex = (0.0, 1.0, 0.0)
        ey_vec = _cross(ez, ex)
        turns = 7
        steps = turns * 10
        coil_r = 0.0072
        helix: list[Vec3] = []
        for k in range(steps + 1):
            frac = k / steps
            ang = 2.0 * math.pi * turns * frac
            base = _add(p0, _scale(axis, frac))
            ca, sa = math.cos(ang), math.sin(ang)
            helix.append((
                base[0] + coil_r * (ca * ex[0] + sa * ey_vec[0]),
                base[1] + coil_r * (ca * ex[1] + sa * ey_vec[1]),
                base[2] + coil_r * (ca * ex[2] + sa * ey_vec[2]),
            ))
        tris.extend(_sweep_tube(helix, radii=0.0012, segs=7))
        # Top and bottom spring hook loops.
        tris.extend(cylinder_axis((x_rod, ys, z_rod), helix[0], 0.0012, segs=6))
        tris.extend(cylinder_axis(helix[-1], (0.322, ys, DECK_TOP_M + 0.066), 0.0012, segs=6))

    return tris


# ---------------------------------------------------------------------------
# 4. Under-deck steel subframe, aluminum axle brackets, enclosures & heatsink
# ---------------------------------------------------------------------------


def build_subframe_plate() -> list[Tri]:
    """Dark charcoal powder-coated steel chassis plate (680 x 410 mm, rounded corners)
    bolted at z = 0.115..0.120 m directly atop the 4 swivel casters (mount_z = 0.116 m),
    with bent side flanges, drive-wheel side clearance scallops, and deck standoff pillars."""
    z_bot, z_top = 0.115, 0.120
    cr = 0.044
    tris: list[Tri] = []

    # Main rounded-corner steel plate.
    ring = rounded_rect_ring(-0.340, 0.340, -0.204, 0.204, cr, cr, cr, cr, segs=10)
    tris.extend(extrude_polygon_z(ring, z_bot, z_top))

    # Bent downward stiffening side lips along front/rear straight side rails (clear of drive wheels).
    for sy in (-1.0, 1.0):
        for sx in (-1.0, 1.0):
            tris.extend(box_tris(sx * 0.205, sy * 0.198, 0.1115, 0.185, 0.006, 0.009))
        # Curved wheel-arch bridge over the drive wheel (z = 0.115..0.122).
        tris.extend(box_tris(0.0, sy * 0.196, 0.1185, 0.220, 0.012, 0.009))

    # 8 cylindrical steel standoff pillars bridging subframe (z=0.120) to green deck (z=0.130).
    for sx in (-0.300, -0.110, 0.110, 0.300):
        for sy in (-0.168, 0.168):
            tris.extend(cylinder_axis((sx, sy, z_top - 0.001), (sx, sy, DECK_BOTTOM_M + 0.001), 0.010, segs=12))

    # Central cross-brace rail tying the two hub-motor mounts together beneath the subframe.
    tris.extend(box_tris(0.0, 0.0, 0.106, 0.072, 0.236, 0.018))
    return tris


def build_axle_brackets() -> list[Tri]:
    """Machined silver-aluminum hub-motor axle dropout brackets + large hex axle nuts."""
    tris: list[Tri] = []
    # Profile in (x, z): wide bolted top shoulder narrowing smoothly around the wheel axle at (0, 0.0855).
    bracket_poly: list[tuple[float, float]] = [
        (-0.040, 0.116),
        (0.040, 0.116),
        (0.036, 0.074),
        (0.024, 0.064),
        (-0.024, 0.064),
        (-0.036, 0.074),
    ]
    for sy in (-1.0, 1.0):
        y_in = sy * 0.166
        y_out = sy * 0.175
        ya, yb = min(y_in, y_out), max(y_in, y_out)
        tris.extend(extrude_polygon_y(bracket_poly, ya, yb))
        # Large machined silver hex axle nut + threaded shaft tip centered at (0, 0.0855).
        ny0, ny1 = (0.174, 0.184) if sy > 0 else (-0.184, -0.174)
        tris.extend(_hex_prism_y(0.0, ny0, ny1, 0.0855, 0.0135))
        tris.extend(cylinder_axis(
            (0.0, sy * 0.182, 0.0855), (0.0, sy * 0.188, 0.0855), 0.0075, segs=12
        ))
        # Pair of top mounting bolts locking the bracket to the steel subframe.
        for dx in (-0.022, 0.022):
            tris.extend(cylinder_axis(
                (dx, sy * 0.174, 0.106), (dx, sy * 0.179, 0.106), 0.0042, segs=10
            ))
    return tris


def build_under_front_enclosure() -> list[Tri]:
    """Cool-grey stepped under-deck front battery/compute enclosure (strictly clear of front casters)."""
    tris: list[Tri] = []
    # Upper stepped collar under the steel subframe (y in [-0.084, +0.084] < caster sweep 0.097 m).
    ring_top = rounded_rect_ring(0.185, 0.340, -0.084, 0.084, 0.010, 0.010, 0.010, 0.010, segs=6)
    tris.extend(extrude_polygon_z(ring_top, 0.096, 0.115))
    # Lower chamfered housing block (z = 0.048..0.098 m, 48 mm ground clearance).
    tris.extend(_chamfered_slab_z(
        0.205, 0.326, -0.064, 0.064, 0.048, 0.098,
        0.012, 0.012, 0.012, 0.012,
        top_inset=(0.0, 0.0, 0.0, 0.0),
        bot_inset=(0.005, 0.005, 0.005, 0.005),
        top_drop=0.001,
        bot_rise=0.006,
        segs=6,
    ))
    # Iconic horizontal front pull-handle ridge across the front face of the grey housing.
    tris.extend(box_tris(0.331, 0.0, 0.085, 0.014, 0.092, 0.009))
    for sy in (-1.0, 1.0):
        tris.extend(box_tris(0.327, sy * 0.042, 0.085, 0.010, 0.008, 0.011))
    return tris


def build_motor_controller_heatsink() -> list[Tri]:
    """Black finned aluminum motor controller mounted under the subframe between front caster
    and central drive wheel (x in [0.106, 0.212], clear of both drive wheel and front caster)."""
    tris: list[Tri] = []
    for sy in (1.0, -1.0):
        yc = sy * 0.132
        # Main controller body block.
        tris.extend(box_tris(0.158, yc, 0.099, 0.102, 0.040, 0.026))
        # 11 crisp vertical extruded cooling fins on the outward-facing wall.
        y_fin = yc + sy * 0.022
        for k in range(11):
            fx = 0.113 + k * 0.0090
            tris.extend(box_tris(fx, y_fin, 0.099, 0.0032, 0.007, 0.024))
    return tris


def build_front_pod_bezel(plate_point_fn, mid_u: float) -> list[Tri]:
    """Rounded raised perimeter bezel frame around the 45 deg tilted front camera faceplate."""
    from .front_module import rounded_outline

    outer_2d = list(rounded_outline(mid_u - 0.0742, mid_u + 0.0742, -0.0246, 0.0242, 0.0062))
    inner_2d = list(rounded_outline(mid_u - 0.0685, mid_u + 0.0685, -0.0188, 0.0184, 0.0040))
    n = min(len(outer_2d), len(inner_2d))
    outer_2d = outer_2d[:n]
    inner_2d = inner_2d[:n]

    # Build closed ring frame around the flat faceplate without occluding any camera lens or LED.
    o_back = [plate_point_fn(u, v, -0.0052) for u, v in outer_2d]
    o_front = [plate_point_fn(u, v, -0.0014) for u, v in outer_2d]
    i_front = [plate_point_fn(u, v, -0.0014) for u, v in inner_2d]
    i_back = [plate_point_fn(u, v, -0.0024) for u, v in inner_2d]

    tris: list[Tri] = []
    for k in range(n):
        kn = (k + 1) % n
        add_quad(tris, o_back[k], o_back[kn], o_front[kn], o_front[k])
        add_quad(tris, o_front[k], o_front[kn], i_front[kn], i_front[k])
        add_quad(tris, i_front[k], i_front[kn], i_back[kn], i_back[k])
        add_quad(tris, i_back[k], i_back[kn], o_back[kn], o_back[k])
    return tris


def build_lidar_shroud(sy: float, scan_z_m: float) -> list[Tri]:
    """Flush light-grey rounded vertical LiDAR shroud dropping from the lower bezel edge.

    Sits strictly below/behind the 44.5 deg tilted faceplate plane (front wall x = 0.4240 m
    flush with front_pod_bezel lower edge x = 0.4242 m, top z = 0.1490 m) and terminates at
    z = scan_z_m + 0.0028 m so the horizontal optical scan plane remains unobstructed.
    Rear cradle side posts (x <= 0.400 m, well behind the scanner axis) tie down cleanly to
    the bottom U-cradle.
    """
    x0, x1 = 0.3820, 0.4240
    half_w = 0.0225
    y0, y1 = sy - half_w, sy + half_w
    z0 = scan_z_m + 0.0028
    z1 = 0.1490
    r_front = 0.0065
    r_rear = 0.0010
    r_top = 0.0028
    bot_bev = 0.0005

    def _ring(z: float, inset_front: float, inset_side: float) -> list[Vec3]:
        xa = x0
        xb = x1 - inset_front
        ya = y0 + inset_side
        yb = y1 - inset_side
        rf = max(0.0015, r_front - min(inset_front, inset_side))
        rr = max(0.0005, r_rear)
        pts = rounded_rect_ring(xa, xb, ya, yb, rr, rf, rf, rr, segs=10)
        return [(px, py, z) for px, py in pts]

    rings: list[list[Vec3]] = [
        _ring(z0, bot_bev, bot_bev),
        _ring(z0 + bot_bev, 0.0, 0.0),
        _ring(z1 - r_top, 0.0, 0.0),
    ]
    top_steps = 5
    for k in range(1, top_steps + 1):
        th = (math.pi * 0.5) * (k / top_steps)
        inset = r_top * (1.0 - math.cos(th))
        rings.append(_ring(z1 - r_top + r_top * math.sin(th), inset, inset))

    tris = _loft_rings(rings, cap_start=True, cap_end=True)

    # Rear vertical cradle side posts and solid rear back-wall (behind the forward scan window)
    # wrapping the rear half of the turret and tying the vertical shroud down to scanner_guard.
    post_z0 = scan_z_m - 0.0095
    post_z1 = z0 + 0.0006
    post_h = post_z1 - post_z0
    post_cz = 0.5 * (post_z0 + post_z1)
    post_x0, post_x1 = 0.3750, 0.4000
    post_cx = 0.5 * (post_x0 + post_x1)
    post_dx = post_x1 - post_x0
    post_thick = 0.0032
    for sign in (1.0, -1.0):
        post_cy = sy + sign * (half_w - 0.5 * post_thick)
        tris.extend(box_tris(post_cx, post_cy, post_cz, post_dx, post_thick, post_h))
    # Solid rear housing wall and rounded rear inner pocket wrapping the rear half of the turret.
    # Every rear ray hits the solid mount at 16.4-22.2 mm (> 10 mm OGRE2 near clip, > 5.5 sigma
    # below the 30 mm STL-27L min_range_m so Gaussian sensor noise never leaks a close self-hit).
    back_x0, back_x1 = 0.3750, 0.4003
    tris.extend(box_tris(0.5 * (back_x0 + back_x1), sy, post_cz, back_x1 - back_x0, 2.0 * half_w, post_h))
    # Curved concave pocket ribs in the two rear inner corners so diagonal rear rays also hit <= 22.2 mm.
    sx_origin = 0.416663
    pocket_r = 0.0215
    for sign in (1.0, -1.0):
        # Corner blocks stepping around the rear pocket so diagonal rear rays also hit <= 22.5 mm.
        for x_step, y_in in ((0.4033, 0.0150), (0.4073, 0.0180)):
            y_out = half_w
            cy = sy + sign * 0.5 * (y_in + y_out)
            dy = y_out - y_in
            cx = 0.5 * (back_x0 + x_step)
            dx = x_step - back_x0
            if dx > 0.0 and dy > 0.0 and math.hypot(sx_origin - x_step, y_in) <= pocket_r + 0.002:
                tris.extend(box_tris(cx, cy, post_cz, dx, dy, post_h))
    return tris
