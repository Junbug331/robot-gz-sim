"""Trolley front sensor pod geometry in the floor frame, with optical offsets on its tilted camera plate."""

import math

from .dimensions import DECK_CENTRE_Z_M, DECK_RIM_M, DECK_TOP_M

# Raw local scanner window bearings: first and last returns past the side lips, and the last return of
# the right lip's 51-71 mm self-return.
SCANNER_WINDOW_DEG = (2.83, 181.03)
SCANNER_RIGHT_LIP_LAST_RETURN_DEG = 6.31
PLATE_ELEVATION_RAD = math.radians(44.5)
FISHEYE_SPACING_M = .0981
IR_LEDS_OPTICAL_M = ((.0236, -.010, 0.), (.0236, .010, 0.))

# Calibrated OGRE2 linear RGB/RGBA finishes matching the real 3D-printed front sensor pod & fittings.
PRINT = (.30, .32, .33)
PLATE = (.46, .48, .49)
STEEL = (.58, .61, .64)
CHROME = (.68, .71, .74)
BLACK = (.020, .022, .026)
ANODIZED = (.048, .052, .058)
GLASS = (.008, .012, .020)
LED_RING = (.74, .16, .24)
LED_CORE = (.98, .72, .78)
RED_RING = (.62, .06, .06)

DECK_FACE_X_M = .375
# Video metrology uses the 450 mm deck width. The rotor edge and guard arc put the rotor axis 37 +- 2.5 mm ahead of the deck.
SCANNER_BODY_X_M = DECK_FACE_X_M + .03704
SIDE_SCALE_M_PX = DECK_RIM_M / (738 - 340)


def traced_xz(u, v):
    """Side profile coordinates relative to the deck's upper front corner."""
    return DECK_FACE_X_M + (606 - u) * SIDE_SCALE_M_PX, DECK_TOP_M + (340 - v) * SIDE_SCALE_M_PX


def physical_ir_xyz():
    return (DECK_FACE_X_M + .0332, .050, .1672)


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

    # Rectified front lid has a 141 x 40 mm flat face within a 147 x 49 mm rounded rim.
    sx, sy, scanner_yaw_rad = scanner_pose
    mid_u = FISHEYE_SPACING_M / 2
    module_y = physical_ir_xyz()[1] - mid_u
    u0, u1 = mid_u - .0705, mid_u + .0705
    face_w = -.002
    rim = [plate_point(u, v, face_w) for u, v in rounded_outline(u0, u1, -.020, .019, .005)]
    prism("camera_plate", rim, (-.003 * math.cos(PLATE_ELEVATION_RAD), 0., -.003 * math.sin(PLATE_ELEVATION_RAD)), PLATE)
    rim_edge = rounded_outline(mid_u - .0735, mid_u + .0735, -.0242, .0246, .006)
    prisms[-1]["hull_points_m"] = [plate_point(u, v, -.003) for u, v in rim_edge]

    # Dual front camera lenses: IR blob camera (u = 0, y = +0.050) + wide-angle fisheye camera (u = 0.0981, y = -0.0481).
    lenses = (("ir", 0., .0112, .0102), ("fisheye", FISHEYE_SPACING_M, .0096, .0084))
    openings = [(u, 0., recess_radius) for _, u, recess_radius, _ in lenses]
    openings.extend((u, v, .0045) for u, v, _ in IR_LEDS_OPTICAL_M)
    prisms[-1]["counterbores"] = [dict(center_m=plate_point(u, v, face_w), radius_m=r, depth_m=.0018)
                                  for u, v, r in openings]

    half_pocket = .021
    # Each bevel passes through its scan-plane lip at the calibrated window edge, never behind the
    # ray origin, and curves smoothly back into the mounting ear.
    window_edge_deg = {1: SCANNER_WINDOW_DEG[1] + half_beam_deg, -1: SCANNER_WINDOW_DEG[0] - half_beam_deg}
    lip_x = {sign: sx + max(0., ray_edge_x_m(sign * half_pocket, edge_deg, scanner_yaw_rad))
             for sign, edge_deg in window_edge_deg.items()}
    rear_x, _, rear_z = plate_point(0, -.0242, -.005)
    nose_x = DECK_FACE_X_M + .0515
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

    # Recessed camera bezels, dark lens barrels, glossy convex optical domes, and subtle optical glint.
    for name, u, recess_r, radius in lenses:
        on_plate(name + "_recess", u, 0, -.0042, -.0020, recess_r, ANODIZED, segments=48)
        on_plate(name + "_bezel", u, 0, -.0036, -.0016, radius, BLACK, segments=48)
        on_plate(name + "_glass", u, 0, -.0022, -.0012, radius * .76, GLASS, finish="polished", segments=48)
        domes.append(dict(name=name + "_lens", center_m=plate_point(u, 0, -.0048),
                          radius_m=radius * .54, color=GLASS, finish="polished"))
        # Subtle inner aperture iris reflection ring visible inside the dark optical glass.
        on_plate(name + "_iris", u, 0, -.0013, -.0009, radius * .22, (.20, .26, .28), segments=24)

    # Dual vertical IR illuminator LEDs next to the IR camera (dark socket + rose-pink emitter + hot core).
    for name, (u, v, w) in zip(("top", "bottom"), IR_LEDS_OPTICAL_M):
        on_plate("led_socket_" + name, u, v, -.0040, -.0018, .0045, BLACK, segments=36)
        domes.append(dict(name="led_" + name, center_m=plate_point(u, v, w - .0026), radius_m=.0034, color=LED_RING))
        domes.append(dict(name="led_core_" + name, center_m=plate_point(u, v, w - .0006), radius_m=.0015, color=LED_CORE))

    # 6 countersunk black M3 faceplate socket screws (left, center, right columns).
    for column, u in enumerate((mid_u - .0589, mid_u, mid_u + .0589)):
        for row, v in enumerate((-.0128, .0128)):
            on_plate(f"lid_bolt_{column}_{row}", u, v, -.0026, -.0016, .0030, ANODIZED)
            on_plate(f"lid_socket_{column}_{row}", u, v, -.0017, -.0013, .0014, BLACK)

    # Side mounting ears, heavy black M6 socket-head cap bolts + steel washers, and side lid clamps.
    for side, sign in (("left", 1), ("right", -1)):
        y = module_y + sign * .085
        ear = rounded_outline(y - .0095, y + .0095, .131, .1676, .003)
        prism("mount_ear_" + side, [(DECK_FACE_X_M, ey, z) for ey, z in ear], (.0088, 0., 0.), PRINT)
        for row, z in enumerate((.1445, .1622)):
            rod(f"ear_washer_{side}_{row}", (.3836, y, z), (.3852, y, z), .0054, STEEL)
            rod(f"ear_bolt_{side}_{row}", (.3850, y, z), (.3922, y, z), .0043, BLACK)
        tab = rounded_outline(.388, .403, module_y + sign * .075 - .007, module_y + sign * .075 + .007, .0035)
        prism("lid_clamp_" + side, [(x, ey, .163) for x, ey in tab], (0., 0., .0025), PLATE)
        rod("clamp_screw_" + side, (.396, module_y + sign * .078, .161), (.396, module_y + sign * .078, .1665), .0021, BLACK)

    # Ray-only scan shadows located in the calibrated ray frame (omitted from visual URDF).
    box("rear_scan_baffle", ((DECK_FACE_X_M + sx - .018) / 2, sy, .143),
        (sx - .018 - DECK_FACE_X_M, .042, .033), group="ray_only")
    lip_y, lip_size = -.060, (.0048, .003, .002)
    lip_front_x = ray_edge_x_m(lip_y + lip_size[1] / 2, SCANNER_RIGHT_LIP_LAST_RETURN_DEG + half_beam_deg, scanner_yaw_rad)
    box("right_scan_lip", (sx + lip_front_x - lip_size[0] / 2, sy + lip_y, scan_z_m), lip_size, group="ray_only",
        echo=False)

    # Central LiDAR nose hood, clean flush roof, lower front screws, and curved bottom scanner guard lip.
    chin_y = .0205
    chin_nose = DECK_FACE_X_M + .0555
    cap = rounded_outline(sy - chin_y, sy + chin_y, .1410, .1528, .0042)
    prism("chin_front", [(chin_nose - .04 * (z - .1410), y, z) for y, z in cap], (-.011, 0., 0.), PLATE)
    roof = rounded_outline(DECK_FACE_X_M, chin_nose - .002, sy - chin_y, sy + chin_y, .0035)
    prism("scanner_chin", [(x, y, .1512) for x, y in roof], (0., 0., .0020), PLATE)
    for label, sign in (("left", 1), ("right", -1)):
        box("chin_" + label, (SCANNER_BODY_X_M + .007, sy + sign * .0185, .1470), (.020, .0025, .011), PRINT)
    for col, y in enumerate((-.052, -.031, .031, .052)):
        bolt_x = bevel_x(1 if y > 0 else -1, .1465)
        rod(f"front_bolt_{col}", (bolt_x - .001, sy + y, .1465), (bolt_x + .0014, sy + y, .1465), .0026, BLACK)

    guard_radius = .0246
    arc_x = DECK_FACE_X_M + .0619 - guard_radius
    guard = [(DECK_FACE_X_M, sy - guard_radius)]
    for degrees in range(-90, 91, 10):
        angle = math.radians(degrees)
        guard.append((arc_x + guard_radius * math.cos(angle), sy + guard_radius * math.sin(angle)))
    guard.append((DECK_FACE_X_M, sy + guard_radius))
    prism("scanner_guard", [(x, y, scan_z_m - .0123) for x, y in guard], (0., 0., .003), PRINT)

    # Front rim stainless hardware switches flanking the camera pod (embedded in front green face x = 0.375).
    # Robot's right (-Y): rotary selector key/knob switch.
    ry_sw = -0.146
    rod("front_rotary_bezel", (DECK_FACE_X_M - .001, ry_sw, DECK_CENTRE_Z_M),
        (DECK_FACE_X_M + .0045, ry_sw, DECK_CENTRE_Z_M), .0108, CHROME)
    rod("front_rotary_collar", (DECK_FACE_X_M + .004, ry_sw, DECK_CENTRE_Z_M),
        (DECK_FACE_X_M + .0065, ry_sw, DECK_CENTRE_Z_M), .0076, STEEL)
    box("front_rotary_blade", (DECK_FACE_X_M + .0075, ry_sw, DECK_CENTRE_Z_M), (.0055, .0130, .0030), CHROME)

    # Robot's left (+Y): two flush stainless push-button switches (inner with red accent ring, outer power switch).
    for idx, (by_sw, has_red_ring) in enumerate(((0.130, True), (0.174, False))):
        rod(f"front_btn_bezel_{idx}", (DECK_FACE_X_M - .001, by_sw, DECK_CENTRE_Z_M),
            (DECK_FACE_X_M + .0042, by_sw, DECK_CENTRE_Z_M), .0096, CHROME)
        if has_red_ring:
            rod(f"front_btn_ring_{idx}", (DECK_FACE_X_M + .0038, by_sw, DECK_CENTRE_Z_M),
                (DECK_FACE_X_M + .0054, by_sw, DECK_CENTRE_Z_M), .0078, RED_RING)
        rod(f"front_btn_cap_{idx}", (DECK_FACE_X_M + .0042, by_sw, DECK_CENTRE_Z_M),
            (DECK_FACE_X_M + .0068, by_sw, DECK_CENTRE_Z_M), .0066, STEEL)

    # Translucent green-lit electronics case tucked between deck (0.130) and steel subframe (0.118) under front pod.
    box("front_acrylic_panel", (.362, .048, .123), (.054, .084, .012), (.06, .48, .14, 0.72))
    rod("panel_indicator_0", (.388, .036, .123), (.391, .036, .123), .0028, (.12, .98, .26), finish="indicator")
    rod("panel_indicator_1", (.388, .048, .123), (.391, .048, .123), .0024, (.18, .99, .32), finish="indicator")

    # Tidy under-pod power/signal harness wires routed back under the subframe.
    for name, y, color in (("supply", -.044, (.58, .05, .04)), ("return", -.050, BLACK), ("sig", -.038, (.82, .84, .85))):
        bend = (.344, y, .112)
        rod("wire_" + name, (.376, y - .004, .130), bend, .0019, color)
        rod("wire_" + name + "_tail", bend, (.325, y + .008, .108), .0019, color)

    return {"boxes": boxes, "rods": rods, "prisms": prisms, "domes": domes}
