"""Trolley front module in the floor frame, with optical offsets on its tilted camera plate."""

import math

from .dimensions import DECK_RIM_M, DECK_TOP_M

# .85's raw local scans, LiDAR-frame bearings: the first and last returns past the side lips, and the last return of
# the right lip's 51-71 mm self-return.
KT85_SCAN_WINDOW_DEG = (2.83, 181.03)
KT85_RIGHT_LIP_LAST_RETURN_DEG = 6.31
PLATE_ELEVATION_RAD = math.radians(44.5)
FISHEYE_SPACING_M = .0981
IR_LEDS_OPTICAL_M = ((.0236, -.010, 0.), (.0236, .010, 0.))
PRINT = (.37, .38, .37)
PLATE = (.57, .58, .56)
STEEL = (.34, .35, .34)
BLACK = (.009, .010, .011)


DECK_FACE_X_M = .375
# Video metrology uses the 450 mm deck width. The rotor edge and guard arc put the rotor axis 37 ± 2.5 mm ahead of the deck.
SCANNER_BODY_X_M = DECK_FACE_X_M + .03704
SIDE_SCALE_M_PX = DECK_RIM_M / (738 - 340)


def traced_xz(u, v):
    """The near end cap in photo 2. (606,340) is the deck's upper front corner."""
    return DECK_FACE_X_M + (606 - u) * SIDE_SCALE_M_PX, DECK_TOP_M + (340 - v) * SIDE_SCALE_M_PX


def physical_ir_xyz():
    return (DECK_FACE_X_M + .0421, .050, .180)


def plate_point(right_m, down_m, forward_m):
    """Plate right is chassis -y; its normal points forward and up."""
    x, y, z = physical_ir_xyz()
    c, s = math.cos(PLATE_ELEVATION_RAD), math.sin(PLATE_ELEVATION_RAD)
    return (round(x + s * down_m + c * forward_m, 7), round(y - right_m, 7),
            round(z - c * down_m + s * forward_m, 7))


def ray_edge_x_m(side_m, lidar_bearing_deg, scanner_yaw_rad):
    """Forward offset from the ray origin of the point side_m to its left (right if negative) on the ray at
    lidar_bearing_deg: x = y / tan(bearing + yaw)."""
    return side_m / math.tan(math.radians(lidar_bearing_deg) + scanner_yaw_rad)


def rounded_outline(left, right, bottom, top, radius):
    for u, v, start in ((right - radius, top - radius, 0), (left + radius, top - radius, 90),
                        (left + radius, bottom + radius, 180), (right - radius, bottom + radius, 270)):
        for angle in range(start, start + 91, 15):
            theta = math.radians(angle)
            yield u + radius * math.cos(theta), v + radius * math.sin(theta)


def front_module_parts(scanner_pose, scan_z_m, half_beam_deg):
    boxes, rods, prisms, domes = [], [], [], []

    def box(name, center, size, color=PRINT, group="hardware", **sensing):
        boxes.append(dict(name=name, group=group, center_m=center, size_m=size, color=color, **sensing))

    def rod(name, start, end, radius, color, **surface):
        rods.append(dict(name=name, group="hardware", start_m=start, end_m=end, radius_m=radius, color=color, **surface))

    def prism(name, corners, sweep, color):
        prisms.append(dict(name=name, corners_m=corners, sweep_m=sweep, color=color))

    def on_plate(name, u, v, base, tip, radius, color, **surface):
        rod(name, plate_point(u, v, base), plate_point(u, v, tip), radius, color, **surface)

    # The video's rectified lid has a 141 x 40 mm flat face within a 147 x 49 mm rounded rim.
    sx, sy, scanner_yaw_rad = scanner_pose
    mid_u = FISHEYE_SPACING_M / 2
    module_y = physical_ir_xyz()[1] - mid_u
    u0, u1 = mid_u - .0705, mid_u + .0705
    face_w = -.002
    rim = [plate_point(u, v, face_w) for u, v in rounded_outline(u0, u1, -.020, .019, .005)]
    prism("camera_plate", rim, (-.003 * math.cos(PLATE_ELEVATION_RAD), 0., -.003 * math.sin(PLATE_ELEVATION_RAD)), PLATE)
    rim_edge = rounded_outline(mid_u - .0735, mid_u + .0735, -.0242, .0246, .006)
    prisms[-1]["hull_points_m"] = [plate_point(u, v, -.003) for u, v in rim_edge]
    lenses = (("ir", 0., .0095, .009), ("fisheye", FISHEYE_SPACING_M, .0085, .00775))
    openings = [(u, 0., recess_radius) for _, u, recess_radius, _ in lenses]
    openings.extend((u, v, .00425) for u, v, _ in IR_LEDS_OPTICAL_M)
    prisms[-1]["counterbores"] = [dict(center_m=plate_point(u, v, face_w), radius_m=r, depth_m=.0018)
                                  for u, v, r in openings]
    half_pocket = .021
    # Each bevel passes through its scan-plane lip at .85's window edge in the calibrated ray frame, never behind the
    # ray origin (its front face would then return the beams past the edge beyond 30 mm), and curves back into the ear.
    window_edge_deg = {1: KT85_SCAN_WINDOW_DEG[1] + half_beam_deg, -1: KT85_SCAN_WINDOW_DEG[0] - half_beam_deg}
    lip_x = {sign: sx + max(0., ray_edge_x_m(sign * half_pocket, edge_deg, scanner_yaw_rad))
             for sign, edge_deg in window_edge_deg.items()}
    rear_x, _, rear_z = plate_point(0, -.0242, -.005)
    nose_x = DECK_FACE_X_M + .059
    nose_z = rear_z - (nose_x - rear_x) / math.tan(PLATE_ELEVATION_RAD)
    _, bottom_z = traced_xz(592, 773)

    def bevel_x(sign, z):
        return lip_x[sign] + (nose_x - lip_x[sign]) * (z - scan_z_m) / (nose_z - scan_z_m)

    for name, sign in (("camera_module", 1), ("module_right", -1)):
        section = ((rear_x, rear_z), (nose_x, nose_z), (bevel_x(sign, bottom_z), bottom_z),
                   (DECK_FACE_X_M, bottom_z), (DECK_FACE_X_M, DECK_TOP_M))
        inside_y = sy + sign * half_pocket
        bend_y = module_y + sign * .0635
        ear_y = module_y + sign * .085
        prism(name, [(x, inside_y, z) for x, z in section], (0., bend_y - inside_y, 0.), PRINT)
        cheek = prisms[-1]
        cheek["edge_radius_m"] = .005
        cheek["end_profile_m"] = [(DECK_FACE_X_M + .008 * (x - DECK_FACE_X_M) / (nose_x - DECK_FACE_X_M),
                                   ear_y, .133 + .033 * (z - bottom_z) / (rear_z - bottom_z)) for x, z in section]
    bridge_z = scan_z_m + .022
    bridge_x = rear_x + (rear_z - bridge_z) * math.tan(PLATE_ELEVATION_RAD)
    bridge = ((rear_x, rear_z), (bridge_x, bridge_z), (DECK_FACE_X_M, bridge_z))
    prism("module_bridge", [(x, round(sy + half_pocket, 7), z) for x, z in bridge], (0., -2 * half_pocket, 0.), PRINT)
    for name, u, _, radius in lenses:
        on_plate(name + "_bezel", u, 0, -.0038, -.0025, radius, (.10, .105, .10), segments=64)
        on_plate(name + "_glass", u, 0, -.0025, -.001, radius * .76, (.004, .008, .012), finish="polished", segments=64)
        domes.append(dict(name=name + "_lens", center_m=plate_point(u, 0, -.0063),
                          radius_m=.006, color=(.004, .008, .012), finish="polished"))
    for name, (u, v, w) in zip(("top", "bottom"), IR_LEDS_OPTICAL_M):
        on_plate("led_socket_" + name, u, v, -.0038, -.0025, .0037, BLACK, segments=64)
        domes.append(dict(name="led_" + name, center_m=plate_point(u, v, w-.003), radius_m=.003, color=(.72, .44, .48)))
    for column, u in enumerate((mid_u - .0589, mid_u, mid_u + .0589)):
        for row, v in enumerate((-.0128, .0128)):
            on_plate(f"lid_bolt_{column}_{row}", u, v, -.0024, -.0018, .0028, STEEL)
            on_plate(f"lid_socket_{column}_{row}", u, v, -.0018, -.0016, .0011, BLACK)

    for side, sign in (("left", 1), ("right", -1)):
        y = module_y + sign * .085
        ear = rounded_outline(y - .0095, y + .0095, .131, .1676, .003)
        prism("mount_ear_" + side, [(DECK_FACE_X_M, ey, z) for ey, z in ear], (.0088, 0., 0.), PRINT)
        for row, z in enumerate((.1445, .1622)):
            rod(f"ear_bolt_{side}_{row}", (.3838, y, z), (.3903, y, z), .004, BLACK)
        tab = rounded_outline(.393, .409, module_y + sign * .075 - .008, module_y + sign * .075 + .008, .004)
        prism("lid_clamp_" + side, [(x, ey, .170) for x, ey in tab], (0., 0., .0025), PLATE)
        rod("clamp_screw_" + side, (.4015, module_y + sign * .079, .168), (.4015, module_y + sign * .079, .1735), .0021, STEEL)
    # These two .85 scan shadows are located in the calibrated ray frame; their hidden surfaces are unmeasured.
    # The right lip ends its beams with no reading: .85's still scans have no return there above 0.05 m. Its front
    # corner on the scanner side meets the ray half a beam beyond its last return.
    box("rear_scan_baffle", ((DECK_FACE_X_M + sx - .018) / 2, sy, .143),
        (sx - .018 - DECK_FACE_X_M, .042, .033), group="ray_only")
    lip_y, lip_size = -.060, (.0048, .003, .002)
    lip_front_x = ray_edge_x_m(lip_y + lip_size[1] / 2, KT85_RIGHT_LIP_LAST_RETURN_DEG + half_beam_deg, scanner_yaw_rad)
    box("right_scan_lip", (sx + lip_front_x - lip_size[0] / 2, sy + lip_y, scan_z_m), lip_size, group="ray_only",
        echo=False)
    # The centre chin follows the front of the scanner case; its open bottom exposes the rotor.
    chin_y = .0207
    chin_nose = DECK_FACE_X_M + .0595
    cap = rounded_outline(sy - chin_y, sy + chin_y, .1405, .1605, .004)
    prism("chin_front", [(chin_nose - .05 * (z - .1405), y, z) for y, z in cap], (-.009, 0., 0.), PRINT)
    # A chamfer wraps over the mounting ears and meets the underside of the camera lid.
    prisms[-1]["hull_points_m"] = [(SCANNER_BODY_X_M + .0278, sy + y, z)
                                   for y in (-.012, -.004) for z in (.1595, .162)]
    roof = rounded_outline(DECK_FACE_X_M, chin_nose - .002, sy - chin_y, sy + chin_y, .003)
    prism("scanner_chin", [(x, y, .162) for x, y in roof], (0., 0., .002), PRINT)
    for label, sign in (("left", 1), ("right", -1)):
        box("chin_" + label, (SCANNER_BODY_X_M + .009, sy + sign * .019, .154), (.026, .002, .021))
    for col, y in enumerate((-.052, -.031, .031, .052)):
        bolt_x = bevel_x(1 if y > 0 else -1, .154)
        rod(f"front_bolt_{col}", (bolt_x - .001, sy + y, .154), (bolt_x + .001, sy + y, .154), .0026, BLACK)
    guard_radius = .0246
    arc_x = DECK_FACE_X_M + .0619 - guard_radius
    guard = [(DECK_FACE_X_M, sy - guard_radius)]
    for degrees in range(-90, 91, 10):
        angle = math.radians(degrees)
        guard.append((arc_x + guard_radius * math.cos(angle), sy + guard_radius * math.sin(angle)))
    guard.append((DECK_FACE_X_M, sy + guard_radius))
    prism("scanner_guard", [(x, y, scan_z_m - .0123) for x, y in guard], (0., 0., .003), PRINT)
    box("front_electronics_case", (.331, .005, .093), (.071, .111, .041), (.11, .12, .12))
    box("front_acrylic_panel", (.369, .028, .119), (.045, .072, .014), (.025, .26, .050))
    rod("panel_indicator", (.391, .013, .119), (.392, .013, .119), .002, (.07, .90, .19), finish="indicator")
    for name, y, color in (("supply", -.042, (.35, .025, .018)), ("return", -.047, BLACK)):
        bend = (.344, y, .109)
        rod("wire_" + name, (.377, y-.004, .133), bend, .0016, color)
        rod("wire_" + name + "_tail", bend, (.331, y+.007, .108), .0016, color)
    return {"boxes": boxes, "rods": rods, "prisms": prisms, "domes": domes}
