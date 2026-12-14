"""Visual fittings in the fixed base frame. Small dimensions are photo estimates in metres."""

import math

from rig_params import RigParams
from rig_visuals import slab
from stl_primitives import (
    Tri,
    add_quad,
    box_tris,
    cylinder_axis,
    extrude_polygon_x,
    rounded_rect_ring,
)


def end_plate(x, y, z, depth, width, height, radius):
    outline = rounded_rect_ring(y - width / 2, y + width / 2, z - height / 2, z + height / 2, *([radius] * 4))
    return extrude_polygon_x(outline, x - depth / 2, x + depth / 2)


def dial(x0, x1, y, z, radius, sides=20):
    return cylinder_axis((x0, y, z), (x1, y, z), radius, sides)


def face(x, y, z, width, height, radius=0):
    """Outward-only face so the physical shell stays invisible from the internal optical frame."""
    ring = rounded_rect_ring(y - width / 2, y + width / 2, z - height / 2, z + height / 2, *([radius] * 4))
    if x < 0:
        ring.reverse()
    return [((x, y, z), (x, *a), (x, *b)) for a, b in zip(ring, ring[1:] + ring[:1]) if a != b]


def camera_mount(parts, rig, xyz):
    # The outer window follows the lens spacing. The calibrated links remain inside the shell.
    x, y, z = xyz
    sign = 1 if x > 0 else -1
    cy = y - sign * 0.0475
    outer = sign * rig.hull_len_m / 2
    rubber, rim = parts["camera_mounts"], parts["camera_rims"]
    rubber += face(outer + sign * 0.0004, cy, z, 0.160, 0.056, 0.027)
    rim += face(outer + sign * 0.0008, cy, z, 0.131, 0.031, 0.015)
    parts["camera_glass"] += face(outer + sign * 0.0011, cy, z, 0.124, 0.024, 0.011)
    for offset in (-0.095, -0.059, -0.0305, 0.0):
        lens = y + sign * offset
        rubber += face(outer + sign * 0.0014, lens, z, 0.013, 0.013, 0.0064)
        parts["camera_glass"] += face(outer + sign * 0.0017, lens, z, 0.009, 0.009, 0.0044)
        rim += face(outer + sign * 0.002, lens + 0.001, z + 0.001, 0.002, 0.002, 0.0009)
    for bolt in (cy - 0.047, cy + 0.047):
        for h in (z - 0.022, z + 0.022):
            rim += face(outer + sign * 0.0008, bolt, h, 0.004, 0.004, 0.0019)
            parts["camera_glass"] += face(outer + sign * 0.0011, bolt, h, 0.0025, 0.0025, 0.0012)


def fascia(parts, rig):
    bottom = rig.hull_bottom_z_m
    top = bottom + rig.lower_panel_height_m
    hx = rig.hull_len_m / 2
    # Close the ends between the solid side walls, including the top and underside.
    for sign, lo, hi, shell in (
        (1, bottom, top, parts["fascia"]),
        (-1, rig.box_top_z_m - rig.upper_panel_height_m, rig.box_top_z_m, parts["electronics_box"]),
    ):
        x, inner = sign * hx, sign * 0.535
        left, right = -sign * 0.145, sign * 0.165
        shell += face(x, (left + right) / 2, (lo + hi) / 2, 0.310, hi - lo)
        add_quad(shell, (inner, left, lo), (inner, right, lo), (x, right, lo), (x, left, lo))
        if sign > 0:
            add_quad(shell, (inner, left, hi), (x, left, hi), (x, right, hi), (inner, right, hi))
        else:
            # Flush outward-facing roof skin from the 50 mm near-clip boundary (-0.610) to the rear edge (-0.650).
            add_quad(shell, (-0.610, left, hi), (x, left, hi), (x, right, hi), (-0.610, right, hi))

    for side in (-1, 1):
        parts["hardware"] += dial(0.650, 0.654, side * 0.193, 0.042, 0.005)
        parts["trim"] += dial(0.654, 0.6544, side * 0.193, 0.042, 0.002, 6)
        parts["trim"] += box_tris(0.6505, side * 0.195, 0.101, 0.001, 0.045, 0.006)
        parts["lights"] += box_tris(0.6515, side * 0.195, 0.101, 0.001, 0.041, 0.003)

    # Broad rear charging block, three brass blades and two recessed fastener plates.
    parts["trim"] += end_plate(-0.653, 0, 0.065, 0.006, 0.435, 0.082, 0.008)
    for z in (0.048, 0.064, 0.080):
        parts["contacts"] += end_plate(-0.657, 0, z, 0.003, 0.110, 0.010, 0.001)
    for side in (-1, 1):
        parts["fascia"] += end_plate(-0.6565, side * 0.102, 0.064, 0.001, 0.066, 0.017, 0.005)
        for offset in (-0.016, 0.016):
            parts["trim"] += dial(-0.657, -0.658, side * 0.102 + offset, 0.064, 0.004)
    for sign, z in ((1, 0.074), (-1, 0.065)):
        y = -sign * 0.181
        if sign < 0:
            # Lower rear emergency stop with a yellow safety collar behind the red mushroom head.
            parts["trim"] += dial(-0.650, -0.658, y, z, 0.023, 32)
            parts["stop_collars"] += dial(-0.658, -0.6635, y, z, 0.0185, 32)
            head_start, head_end = -0.6635, -0.6745
            cap_end = -0.6755
            knurl_start, knurl_end = -0.665, -0.6735
        else:
            parts["trim"] += dial(0.650, 0.661, y, z, 0.023, 32)
            head_start, head_end = 0.661, 0.673
            cap_end = 0.674
            knurl_start, knurl_end = 0.663, 0.672
        parts["stops"] += dial(head_start, head_end, y, z, 0.021, 40)
        parts["stops"] += dial(head_end, cap_end, y, z, 0.012, 28)
        for i in range(32):
            a = math.tau * i / 32
            parts["stops"] += dial(
                knurl_start, knurl_end, y + 0.0208 * math.cos(a), z + 0.0208 * math.sin(a), 0.001, 6
            )


def controls(parts):
    dark, silver = parts["trim"], parts["hardware"]
    # Closed inlet cover and paired breaker levers.
    dark += end_plate(-0.652, 0.210, 0.202, 0.004, 0.080, 0.061, 0.010)
    parts["switchgear"] += end_plate(-0.656, 0.210, 0.202, 0.004, 0.076, 0.058, 0.010)
    dark += cylinder_axis((-0.654, 0.186, 0.233), (-0.654, 0.234, 0.233), 0.004)
    parts["switchgear"] += cylinder_axis((-0.654, 0.194, 0.233), (-0.654, 0.226, 0.233), 0.0045)
    parts["switchgear"] += box_tris(-0.656, 0.210, 0.172, 0.004, 0.011, 0.003)
    dark += face(-0.6503, 0.115, 0.209, 0.049, 0.048, 0.002)
    for y in (0.105, 0.125):
        parts["fascia"] += face(-0.6507, y, 0.209, 0.018, 0.042)
        dark += face(-0.6511, y, 0.212, 0.013, 0.024)
        parts["switchgear"] += face(-0.6513, y, 0.218, 0.017, 0.007)
        silver += face(-0.6515, y, 0.218, 0.010, 0.002)
        silver += face(-0.6515, y, 0.195, 0.006, 0.001)
    for y in (0.085, 0.145):
        for z in (0.189, 0.229):
            dark += face(-0.6505, y, z, 0.007, 0.007, 0.0034)

    # Pushbutton and toggle over the circular data and power sockets.
    dark += dial(-0.650, -0.660, -0.174, 0.223, 0.011)
    dark += box_tris(-0.655, -0.223, 0.223, 0.010, 0.027, 0.021)
    silver += cylinder_axis((-0.660, -0.223, 0.223), (-0.671, -0.223, 0.229), 0.003)
    for y in (-0.170, -0.208, -0.246):
        dark += dial(-0.650, -0.656, y, 0.184, 0.013)
        if y != -0.246:
            parts["switchgear"] += dial(-0.656, -0.658, y, 0.184, 0.0105)
            silver += box_tris(-0.6584, y, 0.184, 0.0010, 0.0145, 0.0072)
            dark += box_tris(-0.6591, y, 0.184, 0.0014, 0.0128, 0.0056)
            if y == -0.170:
                parts["usb_accent"] += box_tris(-0.6601, y, 0.1852, 0.0008, 0.0108, 0.0022)
            else:
                silver += box_tris(-0.6601, y, 0.1842, 0.0006, 0.0102, 0.0012)
    # Fine panel seam and the four pairs of edge fasteners.
    for side in (-1, 1):
        for y in (0.088, 0.268):
            for z in (0.151, 0.251):
                dark += face(-0.6505, side * y, z, 0.008, 0.008, 0.0039)
        parts["fascia"] += face(-0.6502, side * 0.258, 0.201, 0.001, 0.081)
        parts["fascia"] += face(-0.6502, 0, 0.201 + side * 0.040, 0.516, 0.001)


def panels(parts, rig):
    cx, z = rig.box_center_x_m, rig.box_top_z_m
    hy = rig.hull_wid_m / 2
    trim, silver = parts["trim"], parts["hardware"]
    trim += slab(cx - 0.109, cx + 0.109, -0.265, 0.265, z, z + 0.00025, (0.019,) * 4)
    parts["electronics_box"] += slab(
        cx - 0.1075, cx + 0.1075, -0.2635, 0.2635, z + 0.00025, z + 0.0005, (0.018,) * 4
    )
    for side in (-1, 1):
        for y in (-0.255, -0.128, 0.0, 0.128, 0.255):
            x = cx + side * 0.134
            trim += cylinder_axis((x, y, z), (x, y, z + 0.0005), 0.004, 12)
        for x in (cx - 0.070, cx + 0.070):
            trim += cylinder_axis((x, side * 0.338, z), (x, side * 0.338, z + 0.0005), 0.004, 12)
        trim += box_tris(-0.522, side * hy, 0.199, 0.0015, 0.001, 0.126)
        for x in (-0.580, -0.420):
            for h in (0.137, 0.261):
                trim += box_tris(x, side * hy, h, 0.031, 0.001, 0.002)
        for x in (-0.538, -0.506):
            for h in (0.158, 0.241):
                trim += cylinder_axis((x, side * hy, h), (x, side * (hy + 0.0015), h), 0.0045, 16)
        for x in (-0.490, -0.294, -0.098, 0.098, 0.294, 0.490):
            silver += cylinder_axis((x, side * hy, 0.042), (x, side * (hy + 0.0025), 0.042), 0.0045, 16)
            trim += cylinder_axis((x, side * (hy + 0.0025), 0.042), (x, side * (hy + 0.003), 0.042), 0.002, 6)
        for x in (-0.490, 0.490):
            parts["contacts"] += cylinder_axis(
                (x, side * hy, 0.082), (x, side * (hy + 0.001), 0.082), 0.015, 28
            )
            trim += cylinder_axis((x, side * (hy + 0.001), 0.082), (x, side * (hy + 0.0015), 0.082), 0.008)
        for x in (-0.445, -0.267, -0.089, 0.089, 0.267, 0.445):
            silver += cylinder_axis((x, side * 0.277, 0.126), (x, side * 0.278, 0.126), 0.003, 12)


def fittings(rig: RigParams, cameras) -> dict[str, list[Tri]]:
    parts = dict(
        trim=[],
        hardware=[],
        fascia=[],
        contacts=[],
        stops=[],
        stop_collars=[],
        lights=[],
        switchgear=[],
        usb_accent=[],
        electronics_box=[],
    )
    fascia(parts, rig)
    controls(parts)
    panels(parts, rig)
    parts["camera_mounts"] = []
    parts["camera_rims"] = []
    parts["camera_glass"] = []
    for xyz, _ in cameras:
        camera_mount(parts, rig, xyz)
    return parts
