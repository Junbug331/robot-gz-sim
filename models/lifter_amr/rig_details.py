"""Visual fittings in the fixed base frame. Small dimensions are photo estimates in metres."""

import math

from rig_params import RigParams
from rig_visuals import slab
from stl_primitives import (
    Tri,
    box_tris,
    cylinder_axis,
    extrude_polygon_x,
    extrude_polygon_z,
    rounded_rect_ring,
    transform_tris,
)


def end_plate(x, y, z, depth, width, height, radius):
    outline = rounded_rect_ring(y - width / 2, y + width / 2, z - height / 2, z + height / 2, *([radius] * 4))
    return extrude_polygon_x(outline, x - depth / 2, x + depth / 2)


def dial(x0, x1, y, z, radius, sides=20):
    return cylinder_axis((x0, y, z), (x1, y, z), radius, sides)


def camera_mount(parts, xyz, rpy):
    # Local origin at the left IR lens. The glass is 4.6 mm forward of this plane.
    cy = -0.0475
    rubber = end_plate(-0.003, cy, 0, 0.010, 0.160, 0.056, 0.027)
    rim = end_plate(0.0026, cy, 0, 0.001, 0.131, 0.035, 0.016)
    for y in (-0.095, -0.059, -0.0305, 0.0):
        rim += dial(0.0045, 0.0049, y, 0, 0.0053)
        rubber += dial(0.0049, 0.0051, y, 0, 0.0042)
        rim += dial(0.0051, 0.0053, y + 0.001, 0.001, 0.0012, 10)
    for y in (cy - 0.047, cy + 0.047):
        for z in (-0.023, 0.023):
            rim += dial(0.002, 0.0024, y, z, 0.0022, 12)
            rubber += dial(0.0024, 0.0027, y, z, 0.0013, 6)
    parts["camera_mounts"] += transform_tris(rubber, xyz, rpy)
    parts["camera_rims"] += transform_tris(rim, xyz, rpy)


def fascia(parts, rig):
    bottom = rig.hull_bottom_z_m
    top = bottom + rig.lower_panel_height_m
    # Keep the stereo apertures open as the cheeks flare toward each end.
    for sign, lo, hi in ((1, bottom, top), (-1, rig.box_top_z_m - rig.upper_panel_height_m, 0.262)):
        parts["fascia"] += box_tris(sign * 0.548, sign * 0.01, (lo + hi) / 2, 0.026, 0.310, hi - lo)
        for side, edge in ((-1, -0.145), (1, 0.165)):
            inner = 0.0115 + side * 0.081
            # The breaker pair sits on the wider rear left return.
            if sign == -1 and side == -1:
                inner = -0.128
            ring = [(0.560, inner), (0.650, edge), (0.560, edge)]
            if side == -1:
                ring.reverse()
            parts["fascia"] += extrude_polygon_z([(sign * x, sign * y) for x, y in ring], lo, hi)

    parts["fascia"] += box_tris(-0.593, -0.01, 0.143, 0.064, 0.274, 0.016)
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
        parts["trim"] += dial(sign * 0.65, sign * 0.661, y, z, 0.023, 32)
        parts["stops"] += dial(sign * 0.661, sign * 0.673, y, z, 0.021, 40)
        parts["stops"] += dial(sign * 0.673, sign * 0.674, y, z, 0.012, 28)
        for i in range(32):
            a = math.tau * i / 32
            parts["stops"] += dial(
                sign * 0.663, sign * 0.672, y + 0.0208 * math.cos(a), z + 0.0208 * math.sin(a), 0.001, 6
            )


def controls(parts):
    dark, silver = parts["trim"], parts["hardware"]
    # Closed inlet cover and paired breaker levers.
    dark += end_plate(-0.654, 0.210, 0.202, 0.008, 0.080, 0.061, 0.010)
    dark += end_plate(-0.661, 0.210, 0.202, 0.007, 0.071, 0.052, 0.008)
    silver += cylinder_axis((-0.660, 0.186, 0.231), (-0.660, 0.234, 0.231), 0.003)
    dark += box_tris(-0.665, 0.210, 0.179, 0.006, 0.028, 0.010)
    for y in (0.182, 0.238):
        for z in (0.181, 0.222):
            silver += dial(-0.658, -0.659, y, z, 0.002)
    dark += end_plate(-0.572, 0.101, 0.206, 0.024, 0.043, 0.046, 0.003)
    for y in (0.092, 0.110):
        parts["fascia"] += box_tris(-0.586, y, 0.205, 0.004, 0.014, 0.032)
        dark += box_tris(-0.592, y, 0.211, 0.009, 0.010, 0.018)
        silver += box_tris(-0.597, y, 0.215, 0.001, 0.006, 0.0015)

    # Pushbutton and toggle over the circular data and power sockets.
    dark += dial(-0.650, -0.660, -0.182, 0.223, 0.011)
    dark += box_tris(-0.655, -0.231, 0.223, 0.010, 0.027, 0.021)
    silver += cylinder_axis((-0.660, -0.231, 0.223), (-0.671, -0.231, 0.229), 0.003)
    for y in (-0.181, -0.216, -0.251):
        dark += dial(-0.650, -0.656, y, 0.184, 0.013)
        parts["fascia"] += dial(-0.656, -0.658, y, 0.184, 0.010)
        if y == -0.251:
            dark += dial(-0.658, -0.660, y, 0.184, 0.008)
        else:
            dark += box_tris(-0.659, y, 0.184, 0.002, 0.013, 0.006)
            silver += box_tris(-0.6602, y, 0.183, 0.0006, 0.010, 0.001)
    for side in (-1, 1):
        for y in (0.18, 0.27):
            for z in (0.151, 0.251):
                dark += dial(-0.650, -0.651, side * y, z, 0.004, 12)
        for i in range(6):
            dark += end_plate(-0.6505, side * 0.267, 0.202 + 0.005 * i, 0.001, 0.021, 0.002, 0.0008)


def panels(parts, rig):
    cx, z = rig.box_center_x_m, rig.box_top_z_m
    hy = rig.hull_wid_m / 2
    trim, silver = parts["trim"], parts["hardware"]
    trim += slab(cx - 0.109, cx + 0.109, -0.265, 0.265, z, z + 0.00025, (0.019,) * 4)
    parts["electronics_box"] += slab(
        cx - 0.1075, cx + 0.1075, -0.2635, 0.2635, z + 0.00025, z + 0.0005, (0.018,) * 4
    )
    for side in (-1, 1):
        for y in (-0.255, -0.170, 0.170, 0.255):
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
    parts = dict(trim=[], hardware=[], fascia=[], contacts=[], stops=[], lights=[], electronics_box=[])
    fascia(parts, rig)
    controls(parts)
    panels(parts, rig)
    parts["camera_mounts"] = []
    parts["camera_rims"] = []
    for xyz, rpy in cameras:
        camera_mount(parts, xyz, rpy)
    return parts
