"""KT trolley fittings in the axle frame. The deck follows the video fit and the handle top follows the size table."""

from .dimensions import DECK_CENTRE_Z_M, DECK_RIM_M, DECK_TOP_M
from .front_module import front_module_parts

GREEN = (.013, .060, .028)
WHITE = (.88, .90, .87)
STEEL = (.43, .47, .50)
DARK = (.045, .049, .052)


def trolley_parts(scanner_pose, scan_z_m, half_beam_deg):
    parts = front_module_parts(scanner_pose, scan_z_m, half_beam_deg)
    boxes, rods = parts["boxes"], parts["rods"]

    def box(name, group, center, size, color, **surface):
        boxes.append(dict(name=name, group=group, center_m=center, size_m=size, color=color, **surface))

    def rod(name, group, start, end, radius, color, **surface):
        rods.append(dict(name=name, group=group, start_m=start, end_m=end, radius_m=radius, color=color, **surface))

    # Five adjoining sections leave the two photographed carrying slots clear in both render and collision.
    for side, sign in (("front", 1), ("rear", -1)):
        radii = (0, .015, .015, 0) if sign > 0 else (.015, 0, 0, .015)
        box("deck_" + side, "skin", (sign * .2175, 0, DECK_CENTRE_Z_M), (.315, .450, DECK_RIM_M), GREEN,
            finish="plastic", corner_radii_m=radii)
    box("deck_middle", "skin", (0, 0, DECK_CENTRE_Z_M), (.120, .328, DECK_RIM_M), GREEN, finish="plastic")
    for side, y in (("left", .206), ("right", -.206)):
        box("deck_rim_" + side, "skin", (0, y, DECK_CENTRE_Z_M), (.120, .038, DECK_RIM_M), GREEN, finish="plastic")

    # Shallow molded diamonds are clipped to the panel between the two carrying slots.
    for family, slope in (("up", 1), ("down", -1)):
        for index in range(-3, 4):
            offset = .120 * index
            left, right = max(-.327, -.146 - offset), min(.327, .146 - offset)
            rod(f"rib_{family}_{index+3}", "skin_detail",
                (left, slope * (left + offset), DECK_TOP_M + .0001), (right, slope * (right + offset), DECK_TOP_M + .0001),
                .00065, (.016, .069, .033), finish="plastic")

    box("drive_tray", "hardware", (0, 0, .123), (.66, .345, .014), DARK)
    box("electronics", "hardware", (-.195, 0, .091), (.135, .170, .05), DARK)
    for side, y in (("left", .194), ("right", -.194)):
        box("hinge_" + side, "skin", (.336, y, DECK_TOP_M + .016), (.058, .038, .032), STEEL)
        for face, dy in (("inner", -.016), ("outer", .016)):
            box(f"hinge_cheek_{side}_{face}", "skin_detail", (.336, y + dy, DECK_TOP_M + .033),
                (.037, .004, .047), (.29, .32, .34), finish="metal")
        rod("hinge_pin_" + side, "skin_detail", (.336, y - .023, DECK_TOP_M + .041), (.336, y + .023, DECK_TOP_M + .041),
            .0075, STEEL, finish="metal")
        rod("handle_" + side, "skin", (.335, y, DECK_TOP_M + .020), (.335, y, .614), .012, WHITE)
        rod("handle_bend_" + side, "skin", (.335, y, .614), (.369, y, .7475), .0125, WHITE)
        for end, x in (("front", .302), ("rear", -.302)):
            cy = .170 if y > 0 else -.170
            name = end + "_" + side
            rod("caster_tread_" + name, "hardware_visual", (x, cy - .013, .045), (x, cy + .013, .045),
                .043, (.51, .47, .37))
            box("caster_fork_" + name, "hardware", (x - .012, cy, .099), (.047, .039, .042), STEEL)
            rod("caster_hub_" + name, "hardware_visual", (x, cy - .014, .045), (x, cy + .014, .045), .016, STEEL)
    rod("handle_top", "skin", (.369, -.194, .7475), (.369, .194, .7475), .0125, WHITE)
    for side, center_y in (("left", .112), ("right", -.112)):
        rod("grip_sleeve_" + side, "skin_detail", (.369, center_y - .016, .7465),
            (.369, center_y + .016, .7465), .0135, (.009, .010, .009), finish="rubber")
    for name, z in (("lower", .330), ("upper", .485)):
        rod("handle_crossbar_" + name, "skin", (.335, -.194, z), (.335, .194, z), .007, WHITE)
    return parts
