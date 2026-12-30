"""Trolley fittings and sculpted visual meshes in the base_link frame."""

from .dimensions import DECK_TOP_M
from .front_module import FISHEYE_SPACING_M, PLATE, PRINT, front_module_parts, plate_point
from .trolley_sculpted import (
    build_axle_brackets,
    build_deck_bolts,
    build_deck_recess_accents,
    build_deck_shell,
    build_front_pod_bezel,
    build_handle_frame,
    build_handle_grips,
    build_hinge_brackets,
    build_lidar_shroud,
    build_locking_bar_and_springs,
    build_motor_controller_heatsink,
    build_subframe_plate,
    build_under_front_enclosure,
)

# Calibrated OGRE2 linear RGB finishes matching the real hardware trolley cart.
GREEN = (.042, .175, .092)
GREEN_RIB = (.056, .218, .112)
GREEN_RECESS = (.020, .088, .044)
WHITE = (.84, .86, .87)
GALV_STEEL = (.54, .58, .62)
CHROME = (.72, .75, .78)
ALLOY = (.58, .61, .65)
BRASS = (.64, .48, .16)
SUBFRAME_DARK = (.042, .046, .052)
RUBBER_BLACK = (.020, .022, .025)
HEATSINK_BLACK = (.032, .035, .040)
UNDER_GREY = (.28, .30, .31)
CONNECTOR_RED = (.62, .055, .048)
HARNESS_WHITE = (.82, .84, .85)


def trolley_parts(scanner_pose, scan_z_m, half_beam_deg):
    parts = front_module_parts(scanner_pose, scan_z_m, half_beam_deg)
    boxes, rods = parts["boxes"], parts["rods"]
    sculpted = parts.setdefault("sculpted", [])

    def box(name, group, center, size, color, **surface):
        boxes.append(dict(name=name, group=group, center_m=center, size_m=size, color=color, **surface))

    def rod(name, group, start, end, radius, color, **surface):
        rods.append(dict(name=name, group=group, start_m=start, end_m=end, radius_m=radius, color=color, **surface))

    def mesh(name, tris, color):
        sculpted.append(dict(name=name, tris=tris, color=color))

    # Sculpted watertight binary STL meshes (deck, handle, hinges, locking bar, subframe, brackets, enclosures).
    mesh("deck_shell", build_deck_shell(), GREEN)
    mesh("deck_recess_accents", build_deck_recess_accents(), GREEN_RECESS)
    mesh("deck_bolts", build_deck_bolts(), BRASS)
    mesh("handle_frame", build_handle_frame(), WHITE)
    mesh("handle_grips", build_handle_grips(), RUBBER_BLACK)
    mesh("hinge_brackets", build_hinge_brackets(), GALV_STEEL)
    mesh("locking_bar_springs", build_locking_bar_and_springs(), CHROME)
    mesh("subframe_plate", build_subframe_plate(), SUBFRAME_DARK)
    mesh("axle_brackets", build_axle_brackets(), ALLOY)
    mesh("under_front_enclosure", build_under_front_enclosure(), UNDER_GREY)
    mesh("motor_controller_heatsink", build_motor_controller_heatsink(), HEATSINK_BLACK)
    mesh("front_pod_bezel", build_front_pod_bezel(plate_point, FISHEYE_SPACING_M / 2.0), PLATE)
    mesh("lidar_shroud", build_lidar_shroud(scanner_pose[0], scanner_pose[1], scan_z_m), PLATE)

    # Molded crisscross diamond anti-slip ribs across the green deck top surface, clipped cleanly
    # around the two side carrying slots, center smooth diamond plaque, and molded hole zones.
    def _clip_rib(x0, x1, slope, offset):
        # Sample along x and emit continuous sub-segments outside excluded regions.
        steps = 48
        inside = []
        for s in range(steps + 1):
            x = x0 + (x1 - x0) * (s / steps)
            y = slope * (x + offset)
            in_slot = abs(x) < 0.068 and 0.158 < abs(y) < 0.200
            in_diamond = abs(x) + abs(y) < 0.075
            in_front_hole = (x - 0.326) ** 2 + y ** 2 < 0.022 ** 2
            in_rear_hole = (x + 0.332) ** 2 + y ** 2 < 0.019 ** 2
            in_plaque = (0.233 < abs(x) < 0.279) and abs(y) < 0.082
            ok = not (in_slot or in_diamond or in_front_hole or in_rear_hole or in_plaque)
            inside.append((x, y, ok))
        segs = []
        start = None
        for idx, (x, y, ok) in enumerate(inside):
            if ok and start is None:
                start = (x, y)
            elif not ok and start is not None:
                prev = inside[idx - 1]
                if ((prev[0] - start[0]) ** 2 + (prev[1] - start[1]) ** 2) ** 0.5 >= 0.022:
                    segs.append((start, (prev[0], prev[1])))
                start = None
        if start is not None:
            last = inside[-1]
            if ((last[0] - start[0]) ** 2 + (last[1] - start[1]) ** 2) ** 0.5 >= 0.022:
                segs.append((start, (last[0], last[1])))
        return segs

    for family, slope in (("up", 1), ("down", -1)):
        for index in range(-5, 6):
            offset = .102 * index
            x_min = max(-.345, -.196 - offset)
            x_max = min(.345, .196 - offset)
            if x_max - x_min < 0.025:
                continue
            for seg_i, ((sx0, sy0), (sx1, sy1)) in enumerate(_clip_rib(x_min, x_max, slope, offset)):
                rod(
                    f"rib_{family}_{index + 5}_{seg_i}",
                    "skin_detail",
                    (sx0, sy0, DECK_TOP_M + .0004),
                    (sx1, sy1, DECK_TOP_M + .0004),
                    .0010,
                    GREEN_RIB,
                    finish="plastic",
                )

    # Rear under-deck battery / electronics pack (strictly clear of drive wheels and rear swivel casters).
    box("rear_electronics_pack", "hardware", (-.162, 0.0, .090), (.115, .165, .048), SUBFRAME_DARK)

    # Side motor-controller red power connector + neatly looped white/black cable harness (both sides).
    for side, sy in (("left", 1.0), ("right", -1.0)):
        box(f"controller_conn_{side}", "hardware", (.132, sy * .152, .086), (.042, .016, .014), CONNECTOR_RED)
        box(f"controller_plug_{side}", "hardware", (.102, sy * .152, .086), (.014, .014, .014), (.08, .38, .12))
        rod(f"harness_white_a_{side}", "hardware", (.152, sy * .152, .086), (.205, sy * .154, .086), .0038, HARNESS_WHITE)
        rod(f"harness_white_b_{side}", "hardware", (.205, sy * .154, .086), (.212, sy * .150, .096), .0038, HARNESS_WHITE)
        rod(f"harness_white_c_{side}", "hardware", (.212, sy * .150, .096), (.196, sy * .148, .105), .0038, HARNESS_WHITE)
        rod(f"harness_black_{side}", "hardware", (.148, sy * .148, .082), (.196, sy * .150, .082), .0030, RUBBER_BLACK)

    # Static caster geometry for combined browser model.stl only (omitted from runtime trolley_body_visual.xacro,
    # which uses articulated 2-joint swivel_caster links).
    for side, cy in (("left", .170), ("right", -.170)):
        for end, x in (("front", .302), ("rear", -.302)):
            name = end + "_" + side
            rod("caster_tread_" + name, "hardware_visual", (x, cy - .013, .045), (x, cy + .013, .045),
                .045, (.76, .73, .59))
            box("caster_fork_" + name, "hardware", (x - .012, cy, .092), (.047, .039, .046), RUBBER_BLACK)
            rod("caster_hub_" + name, "hardware_visual", (x, cy - .014, .045), (x, cy + .014, .045), .022, ALLOY)

    return parts
