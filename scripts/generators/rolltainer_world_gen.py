"""Primitive-only rolltainer world SDF and rolltainer_pose seed renderer for Gazebo Sim.

Zero external dependencies (Python stdlib only). Every generated rolltainer world uses only
<box>, <cylinder>, and ground_plane <plane> collisions so SweptLidarPlugin raycasts every
surface and check_world_primitives.py passes.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import sys

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from rolltainer_catalog_presets import (  # noqa: E402
    CATALOG_PRESETS,
    DEFAULT_PARKED_ROW,
    DEFAULT_PARKED_ROW_GAP_M,
)
from rolltainer_catalog_sdf import (  # noqa: E402
    render_catalog_world_sdf,
    render_parked_row_world_sdf,
)
from rolltainer_real_rack_sdf import (  # noqa: E402
    DEFAULT_REAL_RACK,
    DEFAULT_RIG,
    REAL_MEASURED_1350X490_RACK,
    SWIVEL_DAMPING_NMS,
    SWIVEL_FRICTION_NM,
    caster_swivel_dynamics,
    SWIVEL_PATTERNS,
    WHEEL_DAMPING_NMS,
    WHEEL_FRICTION_NM,
    RealRackParams,
    _box_inertia,
    _cylinder_inertia_y,
    parse_world_pose_spec,
    render_caster_wheel_collisions_xml,
    render_real_rack_world_sdf,
    resolve_swivel_yaws,
)


@dataclass(frozen=True)
class PoseSpec:
    name: str
    preset_name: str
    description: str
    robot_spawn_xyz: tuple[float, float, float]
    robot_spawn_yaw_rad: float
    cart_x_m: float
    cart_y_m: float
    cart_yaw_rad: float
    caster_z_offset_m: float
    lift_height_m: float


@dataclass(frozen=True)
class CartPreset:
    name: str
    description: str
    width_m: float          # short side pivot-to-pivot [m] (rolltainer_pose width)
    length_nom_m: float     # long side pivot-to-pivot [m] (rolltainer_pose length_nom)
    block_len_m: float      # caster wheel + fork length [m]
    block_wid_m: float      # caster wheel + fork width [m]
    swivel_offset_m: float  # pivot-to-block offset [m]
    entry_distance_m: float
    entry_side: str         # "short" or "long"
    cart_x_m: float         # cart centre ahead of robot spawn (0, 0, 0) [m]
    cart_y_m: float
    cart_yaw_rad: float     # long axis heading in world frame [rad]
    caster_height_m: float  # caster block + fork collider height [m]
    underside_z_m: float    # lowest cage/deck surface above floor [m]
    cage_top_z_m: float     # top rail height above floor [m]


# Both presets are marked UNKNOWN in models/lifter_amr/SPEC.md until the target cart is measured.
CART_PRESETS: dict[str, CartPreset] = {
    "reference": CartPreset(
        name="reference",
        description="Reference simulation cart (1.10 x 1.43 m pivots, short-side entry; unmeasured target cart)",
        width_m=1.100,
        length_nom_m=1.430,
        block_len_m=0.115,
        block_wid_m=0.085,
        swivel_offset_m=0.045,
        entry_distance_m=1.500,
        entry_side="short",
        cart_x_m=2.500,
        cart_y_m=0.000,
        cart_yaw_rad=0.0,
        caster_height_m=0.165,
        underside_z_m=0.350,
        cage_top_z_m=1.550,
    ),
    "narrow_long": CartPreset(
        name="narrow_long",
        description="Narrow capture cart (0.50 x 1.43 m pivots, long-side entry for 0.72 m lifter AMR; unmeasured target cart)",
        width_m=0.500,
        length_nom_m=1.430,
        block_len_m=0.115,
        block_wid_m=0.085,
        swivel_offset_m=0.045,
        entry_distance_m=1.500,
        entry_side="long",
        cart_x_m=2.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_height_m=0.165,
        underside_z_m=0.350,
        cage_top_z_m=1.550,
    ),
    "real_rack": CartPreset(
        name="real_rack",
        description="Real narrow divider rack rolltainer (0.48 x 1.40 m approximate user tape 12-08, dynamic swivel casters, long-side entry)",
        width_m=DEFAULT_REAL_RACK.width_m,
        length_nom_m=DEFAULT_REAL_RACK.length_nom_m,
        block_len_m=DEFAULT_REAL_RACK.block_len_m,
        block_wid_m=DEFAULT_REAL_RACK.block_wid_m,
        swivel_offset_m=DEFAULT_REAL_RACK.swivel_offset_m,
        entry_distance_m=1.500,
        entry_side="long",
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_height_m=DEFAULT_REAL_RACK.underside_z_m - 0.002,
        underside_z_m=DEFAULT_REAL_RACK.underside_z_m,
        cage_top_z_m=DEFAULT_REAL_RACK.top_z_m,
    ),
    "real_measured_1350x490": CartPreset(
        name="real_measured_1350x490",
        description="Real-measured narrow divider rack rolltainer (0.49 x 1.35 m 3-view wheel centres, 2.20 x 0.60 m outer body with 0.425/0.055 m overhangs, realistic caster silhouette, long-side entry)",
        width_m=REAL_MEASURED_1350X490_RACK.width_m,
        length_nom_m=REAL_MEASURED_1350X490_RACK.length_nom_m,
        block_len_m=REAL_MEASURED_1350X490_RACK.block_len_m,
        block_wid_m=REAL_MEASURED_1350X490_RACK.block_wid_m,
        swivel_offset_m=REAL_MEASURED_1350X490_RACK.swivel_offset_m,
        entry_distance_m=1.500,
        entry_side="long",
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_height_m=REAL_MEASURED_1350X490_RACK.underside_z_m - 0.002,
        underside_z_m=REAL_MEASURED_1350X490_RACK.underside_z_m,
        cage_top_z_m=REAL_MEASURED_1350X490_RACK.top_z_m,
    ),
}

for _cname, _cspec in CATALOG_PRESETS.items():
    CART_PRESETS[_cname] = CartPreset(
        name=_cspec.name,
        description=_cspec.description,
        width_m=_cspec.wheel_rect_wid_m,
        length_nom_m=_cspec.wheel_rect_len_m,
        block_len_m=round(max(0.080, _cspec.primary_wheel_diam_m * 0.92), 4),
        block_wid_m=round(_cspec.primary_wheel_width_m + 0.026, 4),
        swivel_offset_m=_cspec.primary_trail_m,
        entry_distance_m=1.500,
        entry_side=_cspec.entry_side,
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_height_m=_cspec.underside_z_m - 0.002,
        underside_z_m=_cspec.underside_z_m,
        cage_top_z_m=_cspec.top_z_m,
    )

NAMED_POSES: dict[str, PoseSpec] = {
    "rack_long_entry_start": PoseSpec(
        name="rack_long_entry_start",
        preset_name="real_rack",
        description="Robot parked across the real_rack long side 1.50 m from rolltainer centre (lift down, casters free to swivel)",
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        lift_height_m=0.0,
    ),
    "rack_on_deck_turn": PoseSpec(
        name="rack_on_deck_turn",
        preset_name="real_rack",
        description="Real_rack rolltainer centered on the raised lift deck (0.250 m top, wheels 0.070 m clear at rest) for turn-in-place carrying",
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        cart_x_m=DEFAULT_RIG.deck_center_x_m,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.090,
        lift_height_m=0.100,
    ),
    "real_measured_1350x490_long_entry_start": PoseSpec(
        name="real_measured_1350x490_long_entry_start",
        preset_name="real_measured_1350x490",
        description="Robot parked across real_measured_1350x490 long side 1.50 m from rolltainer centre (lift down, casters free to swivel)",
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        lift_height_m=0.0,
    ),
}

for _cname, _cspec in CATALOG_PRESETS.items():
    if _cspec.enterable:
        NAMED_POSES[f"{_cname}_long_entry_start"] = PoseSpec(
            name=f"{_cname}_long_entry_start",
            preset_name=_cname,
            description=f"Robot parked across {_cname} long side 1.50 m from rolltainer centre (lift down)",
            robot_spawn_xyz=(0.0, 0.0, 0.02),
            robot_spawn_yaw_rad=0.0,
            cart_x_m=1.500,
            cart_y_m=0.000,
            cart_yaw_rad=math.pi / 2.0,
            caster_z_offset_m=0.0,
            lift_height_m=0.0,
        )


def get_cart_preset(name: str) -> CartPreset:
    if name not in CART_PRESETS:
        raise ValueError(f"unknown cart preset '{name}' (available: {', '.join(sorted(CART_PRESETS))})")
    return CART_PRESETS[name]


def get_named_pose(name: str) -> PoseSpec:
    if name not in NAMED_POSES:
        raise ValueError(f"unknown pose '{name}' (available: {', '.join(sorted(NAMED_POSES))})")
    return NAMED_POSES[name]


def _validate_preset_numbers(preset: CartPreset) -> None:
    for field_name in (
        "width_m", "length_nom_m", "block_len_m", "block_wid_m",
        "entry_distance_m", "caster_height_m", "underside_z_m", "cage_top_z_m",
    ):
        val = getattr(preset, field_name)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"preset.{field_name}={val!r} must be finite and > 0")
    if not math.isfinite(preset.swivel_offset_m) or preset.swivel_offset_m < 0.0:
        raise ValueError(f"preset.swivel_offset_m={preset.swivel_offset_m!r} must be finite and >= 0")
    for field_name in ("cart_x_m", "cart_y_m", "cart_yaw_rad"):
        val = getattr(preset, field_name)
        if not math.isfinite(val):
            raise ValueError(f"preset.{field_name}={val!r} must be finite")


def render_rolltainer_pose_launch_args(pose_name: str) -> list[str]:
    """Return ros2 launch args realizing a named pose's robot spawn and initial lift height."""
    p = get_named_pose(pose_name)
    sx, sy, sz = p.robot_spawn_xyz
    return [
        f"spawn_x:={sx:.4f}", f"spawn_y:={sy:.4f}", f"spawn_z:={sz:.4f}",
        f"spawn_yaw:={p.robot_spawn_yaw_rad:.6f}", f"initial_lift_height_m:={p.lift_height_m:.4f}",
    ]


def render_rolltainer_pose_world_sdf(
    pose_name: str, cart_params: RealRackParams | None = None,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None, swivel_seed: int | None = None, check_meshes: bool = True,
    preset_name: str | None = None,
    brake_lug_casters: tuple[int, ...] | list[int] | None = None,
) -> str:
    """Render a Gazebo Jetty world SDF for one of the named poses in NAMED_POSES."""
    pose = get_named_pose(pose_name)
    target_preset = preset_name or pose.preset_name
    preset = get_cart_preset(target_preset)
    if target_preset in CATALOG_PRESETS:
        spec = CATALOG_PRESETS[target_preset]
        if not spec.enterable:
            raise ValueError(f"preset '{target_preset}' is not enterable for pose '{pose_name}'")
        return render_catalog_world_sdf(
            spec=spec, cart_x_m=pose.cart_x_m, cart_y_m=pose.cart_y_m, cart_yaw_rad=pose.cart_yaw_rad,
            caster_z_offset_m=pose.caster_z_offset_m, swivel_yaws_rad=swivel_yaws_rad,
            swivel_pattern=swivel_pattern, swivel_seed=swivel_seed, check_meshes=check_meshes,
            robot_spawn_xyz=pose.robot_spawn_xyz, robot_spawn_yaw_rad=pose.robot_spawn_yaw_rad,
            lift_height_m=pose.lift_height_m,
        )
    if target_preset not in ("real_rack", "real_measured_1350x490"):
        raise ValueError(f"pose '{pose_name}' does not support static preset '{target_preset}'")
    resolved_params = cart_params or (
        REAL_MEASURED_1350X490_RACK if target_preset == "real_measured_1350x490" else DEFAULT_REAL_RACK
    )
    world_name = "rolltainer_real_measured_1350x490" if target_preset == "real_measured_1350x490" else "rolltainer_pick"
    return render_real_rack_world_sdf(
        preset_name=preset.name, preset_description=preset.description,
        cart_x_m=pose.cart_x_m, cart_y_m=pose.cart_y_m, cart_yaw_rad=pose.cart_yaw_rad,
        caster_z_offset_m=pose.caster_z_offset_m, cart_params=resolved_params,
        swivel_yaws_rad=swivel_yaws_rad, swivel_pattern=swivel_pattern,
        swivel_seed=swivel_seed, check_meshes=check_meshes,
        robot_spawn_xyz=pose.robot_spawn_xyz, robot_spawn_yaw_rad=pose.robot_spawn_yaw_rad,
        lift_height_m=pose.lift_height_m,
        world_name=world_name,
        brake_lug_casters=brake_lug_casters,
    )


def render_rolltainer_world_sdf(
    preset: CartPreset,
    caster_z_offset_m: float = 0.0,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    brake_lug_casters: tuple[int, ...] | list[int] | None = None,
) -> str:
    """Render a primitive-only Gazebo Jetty SDF world containing an asymmetric 12x10 m hall and one rolltainer."""
    _validate_preset_numbers(preset)
    if not math.isfinite(caster_z_offset_m) or caster_z_offset_m < 0.0 or caster_z_offset_m > 0.5:
        raise ValueError(f"caster_z_offset_m={caster_z_offset_m} must lie in [0.0, 0.5]")
    if preset.name in ("real_rack", "real_measured_1350x490"):
        cart_params = REAL_MEASURED_1350X490_RACK if preset.name == "real_measured_1350x490" else DEFAULT_REAL_RACK
        world_name = "rolltainer_real_measured_1350x490" if preset.name == "real_measured_1350x490" else "rolltainer_pick"
        return render_real_rack_world_sdf(
            preset_name=preset.name,
            preset_description=preset.description,
            cart_x_m=preset.cart_x_m,
            cart_y_m=preset.cart_y_m,
            cart_yaw_rad=preset.cart_yaw_rad,
            caster_z_offset_m=caster_z_offset_m,
            cart_params=cart_params,
            swivel_yaws_rad=swivel_yaws_rad,
            swivel_pattern=swivel_pattern,
            swivel_seed=swivel_seed,
            world_name=world_name,
            brake_lug_casters=brake_lug_casters,
        )
    if preset.name in CATALOG_PRESETS:
        return render_catalog_world_sdf(
            spec=CATALOG_PRESETS[preset.name],
            cart_x_m=preset.cart_x_m,
            cart_y_m=preset.cart_y_m,
            cart_yaw_rad=preset.cart_yaw_rad,
            caster_z_offset_m=caster_z_offset_m,
            swivel_yaws_rad=swivel_yaws_rad,
            swivel_pattern=swivel_pattern,
            swivel_seed=swivel_seed,
        )
    yaws = resolve_swivel_yaws(
        swivel_yaws_rad=swivel_yaws_rad,
        swivel_pattern=swivel_pattern,
        swivel_seed=swivel_seed,
        length_nom_m=preset.length_nom_m,
        width_m=preset.width_m,
    )

    hl = preset.length_nom_m * 0.5
    hw = preset.width_m * 0.5
    ch = preset.caster_height_m
    wheel_r = 0.0625  # 125 mm polyurethane caster wheel diameter
    wheel_w = 0.036
    off = preset.swivel_offset_m
    drop = ch - wheel_r
    strut_h = max(0.01, preset.underside_z_m - ch)
    strut_z = ch + strut_h * 0.5

    # Upper deck & cage rails sit strictly above underside_z_m (empty underside clears scan plane and lift deck).
    deck_len = preset.length_nom_m + 0.16
    deck_wid = preset.width_m + 0.16
    deck_thick = 0.030
    deck_z = preset.underside_z_m + deck_thick * 0.5
    post_h = preset.cage_top_z_m - (preset.underside_z_m + deck_thick)
    post_z = preset.underside_z_m + deck_thick + post_h * 0.5
    rail_mid_z = preset.underside_z_m + deck_thick + post_h * 0.50
    rail_top_z = preset.cage_top_z_m - 0.02
    px = deck_len * 0.5 - 0.025
    py = deck_wid * 0.5 - 0.025

    frame_mass_kg = 41.0
    swivel_mass_kg = 0.5
    wheel_mass_kg = 0.5
    f_ixx, f_iyy, f_izz = _box_inertia(frame_mass_kg, deck_len, deck_wid, 0.90)
    sw_ixx, sw_iyy, sw_izz = _box_inertia(swivel_mass_kg, 0.090, 0.065, max(0.05, drop))
    wh_ixx, wh_iyy, wh_izz = _cylinder_inertia_y(wheel_mass_kg, wheel_r, wheel_w)

    leg_top_z = -0.023
    leg_bot_z = -drop
    leg_dx = -off
    leg_dz = leg_bot_z - leg_top_z
    leg_len = math.hypot(leg_dx, leg_dz)
    leg_mid_x = leg_dx * 0.5
    leg_mid_z = 0.5 * (leg_top_z + leg_bot_z)
    leg_pitch = math.atan2(off, abs(leg_dz))
    leg_y = wheel_w * 0.5 + 0.0095
    leg_chord_w = 0.042
    leg_thick_y = 0.007

    frame_caster_mounts: list[str] = []
    caster_links_xml: list[str] = []
    for idx, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        cx = sx * hl
        cy = sy * hw
        syaw = yaws[idx]
        wh_x = cx - off * math.cos(syaw)
        wh_y = cy - off * math.sin(syaw)
        wheel_cols_xml = render_caster_wheel_collisions_xml(
            idx, wheel_r, wheel_w, hub_span_y_m=round(2.0 * (leg_y - leg_thick_y * 0.5), 4)
        )

        # Rigid corner strut + top mounting plate bolted to rack_frame_link (strictly above z=caster_height_m).
        frame_caster_mounts.append(
            f"""        <collision name="caster_{idx}_strut_col">
          <pose>{cx:.4f} {cy:.4f} {strut_z:.4f} 0 0 0</pose>
          <geometry><box><size>0.0600 0.0600 {strut_h:.4f}</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_strut">
          <pose>{cx:.4f} {cy:.4f} {strut_z:.4f} 0 0 0</pose>
          <geometry><box><size>0.060 0.060 {strut_h:.4f}</size></box></geometry>
          <material><ambient>0.38 0.42 0.46 1</ambient><diffuse>0.38 0.42 0.46 1</diffuse></material>
        </visual>
        <collision name="caster_{idx}_mount_plate_col">
          <pose>{cx:.4f} {cy:.4f} {ch + 0.004:.4f} 0 0 0</pose>
          <geometry><box><size>0.0950 0.0800 0.0080</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_mount_plate_vis">
          <pose>{cx:.4f} {cy:.4f} {ch + 0.004:.4f} 0 0 0</pose>
          <geometry><box><size>0.0950 0.0800 0.0080</size></box></geometry>
          <material><ambient>0.55 0.58 0.62 1</ambient><diffuse>0.60 0.63 0.67 1</diffuse></material>
        </visual>"""
        )

        # Dynamic 2-joint swivel caster: vertical kingpin swivel + trailing fork + rolling PU wheel.
        caster_links_xml.append(
            f"""      <link name="caster_{idx}_swivel">
        <pose>{cx:.4f} {cy:.4f} {ch:.4f} 0 0 {syaw:.5f}</pose>
        <inertial>
          <pose>{-off * 0.5:.4f} 0 {-drop * 0.45:.4f} 0 0 0</pose>
          <mass>{swivel_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{sw_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{sw_iyy:.6f}</iyy><iyz>0</iyz><izz>{sw_izz:.6f}</izz>
          </inertia>
        </inertial>
        <collision name="caster_{idx}_bearing_col">
          <pose>0 0 -0.0090 0 0 0</pose>
          <geometry><cylinder><radius>0.0320</radius><length>0.0180</length></cylinder></geometry>
        </collision>
        <visual name="caster_{idx}_bearing_vis">
          <pose>0 0 -0.0090 0 0 0</pose>
          <geometry><cylinder><radius>0.0320</radius><length>0.0180</length></cylinder></geometry>
          <material><ambient>0.62 0.65 0.68 1</ambient><diffuse>0.68 0.71 0.74 1</diffuse></material>
        </visual>
        <collision name="caster_{idx}_crown_col">
          <pose>{-off * 0.30:.4f} 0 -0.0230 0 0 0</pose>
          <geometry><box><size>0.0560 {leg_y * 2.0 + leg_thick_y:.4f} 0.0120</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_crown_vis">
          <pose>{-off * 0.30:.4f} 0 -0.0230 0 0 0</pose>
          <geometry><box><size>0.0560 {leg_y * 2.0 + leg_thick_y:.4f} 0.0120</size></box></geometry>
          <material><ambient>0.62 0.65 0.68 1</ambient><diffuse>0.68 0.71 0.74 1</diffuse></material>
        </visual>
        <collision name="caster_{idx}_fork_leg_l_col">
          <pose>{leg_mid_x:.4f} {leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_fork_leg_l_vis">
          <pose>{leg_mid_x:.4f} {leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
          <material><ambient>0.62 0.65 0.68 1</ambient><diffuse>0.68 0.71 0.74 1</diffuse></material>
        </visual>
        <collision name="caster_{idx}_fork_leg_r_col">
          <pose>{leg_mid_x:.4f} {-leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_fork_leg_r_vis">
          <pose>{leg_mid_x:.4f} {-leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
          <material><ambient>0.62 0.65 0.68 1</ambient><diffuse>0.68 0.71 0.74 1</diffuse></material>
        </visual>
        <visual name="caster_{idx}_axle_vis">
          <pose>{-off:.4f} 0 {-drop:.4f} 1.5707963 0 0</pose>
          <geometry><cylinder><radius>0.0080</radius><length>{leg_y * 2.0 + leg_thick_y + 0.012:.4f}</length></cylinder></geometry>
          <material><ambient>0.28 0.30 0.32 1</ambient><diffuse>0.32 0.34 0.36 1</diffuse></material>
        </visual>
      </link>
      <joint name="caster_{idx}_swivel_joint" type="revolute">
        <parent>rack_frame_link</parent>
        <child>caster_{idx}_swivel</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 0 1</xyz>
          <limit><lower>-1e16</lower><upper>1e16</upper></limit>
          <dynamics><damping>{caster_swivel_dynamics(idx)[0]:g}</damping><friction>{caster_swivel_dynamics(idx)[1]:g}</friction></dynamics>
        </axis>
      </joint>
      <link name="caster_{idx}_wheel">
        <pose>{wh_x:.4f} {wh_y:.4f} {wheel_r:.4f} 0 0 {syaw:.5f}</pose>
        <inertial>
          <mass>{wheel_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{wh_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{wh_iyy:.6f}</iyy><iyz>0</iyz><izz>{wh_izz:.6f}</izz>
          </inertia>
        </inertial>
{wheel_cols_xml}
        <visual name="caster_{idx}_wheel_vis">
          <pose>0 0 0 1.5707963 0 0</pose>
          <geometry><cylinder><radius>{wheel_r:.4f}</radius><length>{wheel_w:.4f}</length></cylinder></geometry>
          <material><ambient>0.92 0.74 0.08 1</ambient><diffuse>0.92 0.74 0.08 1</diffuse></material>
        </visual>
        <visual name="caster_{idx}_hub_vis">
          <pose>0 0 0 1.5707963 0 0</pose>
          <geometry><cylinder><radius>{wheel_r * 0.62:.4f}</radius><length>{wheel_w + 0.002:.4f}</length></cylinder></geometry>
          <material><ambient>0.26 0.28 0.30 1</ambient><diffuse>0.30 0.32 0.35 1</diffuse></material>
        </visual>
      </link>
      <joint name="caster_{idx}_wheel_joint" type="revolute">
        <parent>caster_{idx}_swivel</parent>
        <child>caster_{idx}_wheel</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-1e16</lower><upper>1e16</upper></limit>
          <dynamics><damping>{WHEEL_DAMPING_NMS:g}</damping><friction>{WHEEL_FRICTION_NM:g}</friction></dynamics>
        </axis>
      </joint>"""
        )

    deck_surface = (
        "<surface><friction><ode><mu>1.4</mu><mu2>1.4</mu2></ode></friction>"
        "<contact><ode><kp>1000000.0</kp><kd>1000.0</kd>"
        "<min_depth>0.0005</min_depth><max_vel>0.01</max_vel></ode></contact></surface>"
    )

    # Corner posts + rails leave the robot's entry face visually open.
    cage_parts = [
        f"""        <!-- Upper steel base deck (strictly above z={preset.underside_z_m:.3f} m; outside 2D scan plane) -->
        <collision name="deck_col">
          <pose>0 0 {deck_z:.4f} 0 0 0</pose>
          <geometry><box><size>{deck_len:.4f} {deck_wid:.4f} {deck_thick:.4f}</size></box></geometry>
          {deck_surface}
        </collision>
        <visual name="deck_vis">
          <pose>0 0 {deck_z:.4f} 0 0 0</pose>
          <geometry><box><size>{deck_len:.4f} {deck_wid:.4f} {deck_thick:.4f}</size></box></geometry>
          <material><ambient>0.18 0.38 0.62 1</ambient><diffuse>0.18 0.38 0.62 1</diffuse></material>
        </visual>"""
    ]
    for pidx, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        cage_parts.append(
            f"""        <visual name="cage_post_{pidx}">
          <pose>{sx * px:.4f} {sy * py:.4f} {post_z:.4f} 0 0 0</pose>
          <geometry><box><size>0.035 0.035 {post_h:.4f}</size></box></geometry>
          <material><ambient>0.68 0.72 0.76 1</ambient><diffuse>0.68 0.72 0.76 1</diffuse></material>
        </visual>"""
        )
    for ridx, rz in enumerate((rail_mid_z, rail_top_z)):
        if preset.entry_side == "long":
            # Long-side entry (cart yaw +pi/2): robot enters through cart +Y (world -X); leave +Y open.
            for side_name, rx in (("near_end", -px), ("far_end", px)):
                cage_parts.append(
                    f"""        <visual name="cage_rail_{side_name}_{ridx}">
          <pose>{rx:.4f} 0 {rz:.4f} 0 0 0</pose>
          <geometry><box><size>0.025 {deck_wid:.4f} 0.025</size></box></geometry>
          <material><ambient>0.68 0.72 0.76 1</ambient><diffuse>0.68 0.72 0.76 1</diffuse></material>
        </visual>"""
                )
            cage_parts.append(
                f"""        <visual name="cage_rail_far_{ridx}">
          <pose>0 {-py:.4f} {rz:.4f} 0 0 0</pose>
          <geometry><box><size>{deck_len:.4f} 0.025 0.025</size></box></geometry>
          <material><ambient>0.68 0.72 0.76 1</ambient><diffuse>0.68 0.72 0.76 1</diffuse></material>
        </visual>"""
            )
        else:
            for side_name, ry in (("left", py), ("right", -py)):
                cage_parts.append(
                    f"""        <visual name="cage_rail_{side_name}_{ridx}">
          <pose>0 {ry:.4f} {rz:.4f} 0 0 0</pose>
          <geometry><box><size>{deck_len:.4f} 0.025 0.025</size></box></geometry>
          <material><ambient>0.68 0.72 0.76 1</ambient><diffuse>0.68 0.72 0.76 1</diffuse></material>
        </visual>"""
                )
            # Back rail closes the far +X end; the -X entry end stays open.
            cage_parts.append(
                f"""        <visual name="cage_rail_far_{ridx}">
          <pose>{px:.4f} 0 {rz:.4f} 0 0 0</pose>
          <geometry><box><size>0.025 {deck_wid:.4f} 0.025</size></box></geometry>
          <material><ambient>0.68 0.72 0.76 1</ambient><diffuse>0.68 0.72 0.76 1</diffuse></material>
        </visual>"""
            )

    frame_mounts_xml = "\n".join(frame_caster_mounts)
    casters_xml = "\n".join(caster_links_xml)
    cage_xml = "\n".join(cage_parts)

    return f"""<?xml version="1.0"?>
<!-- Primitive-only rolltainer pick room (preset={preset.name}: {preset.description}). -->
<sdf version="1.9">
  <world name="rolltainer_pick">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.58 0.58 0.58</ambient_light>
        <background_color>0.86 0.89 0.93</background_color>
        <camera_pose>-2.4 -3.6 2.9 0 0.52 0.82</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui><property type="string" key="state">docked</property></gz-gui>
      </plugin>
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85</diffuse>
      <specular>0.2 0.2 0.2</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.74 0.76 0.78 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Asymmetric 12 m x 10 m hall (inner walls x in [-3.90, +7.90], y in [-4.90, +4.90]). -->
    <model name="room_walls">
      <static>true</static>
      <link name="walls">
        <collision name="north_col"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="north_vis"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry>
          <material><ambient>0.82 0.82 0.80 1</ambient><diffuse>0.82 0.82 0.80 1</diffuse></material></visual>

        <collision name="south_col"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="south_vis"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry>
          <material><ambient>0.82 0.82 0.80 1</ambient><diffuse>0.82 0.82 0.80 1</diffuse></material></visual>

        <collision name="east_col"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="east_vis"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry>
          <material><ambient>0.78 0.80 0.84 1</ambient><diffuse>0.78 0.80 0.84 1</diffuse></material></visual>

        <collision name="west_col"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="west_vis"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry>
          <material><ambient>0.78 0.80 0.84 1</ambient><diffuse>0.78 0.80 0.84 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric SLAM localization pillars well clear of the rolltainer bay. -->
    <model name="ref_pillar_ne">
      <static>true</static>
      <pose>6.6 3.7 0.8 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry></collision>
        <visual name="vis"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry>
          <material><ambient>0.78 0.28 0.22 1</ambient><diffuse>0.78 0.28 0.22 1</diffuse></material></visual>
      </link>
    </model>

    <model name="ref_pillar_se">
      <static>true</static>
      <pose>5.8 -3.8 0.8 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>0.45 0.35 1.6</size></box></geometry></collision>
        <visual name="vis"><geometry><box><size>0.45 0.35 1.6</size></box></geometry>
          <material><ambient>0.32 0.48 0.68 1</ambient><diffuse>0.32 0.48 0.68 1</diffuse></material></visual>
      </link>
    </model>

    <model name="ref_pillar_nw">
      <static>true</static>
      <pose>-2.7 3.4 0.8 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>0.35 0.55 1.6</size></box></geometry></collision>
        <visual name="vis"><geometry><box><size>0.35 0.55 1.6</size></box></geometry>
          <material><ambient>0.46 0.62 0.44 1</ambient><diffuse>0.46 0.62 0.44 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Dynamic rolltainer with 4 free-swivel rolling casters (excluded from static map.pcd; only casters cross z=0.12 m). -->
    <model name="rolltainer_0">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{preset.cart_x_m:.4f} {preset.cart_y_m:.4f} {caster_z_offset_m:.4f} 0 0 {preset.cart_yaw_rad:.7f}</pose>
      <link name="rack_frame_link">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <pose>0 0 {deck_z + 0.25:.4f} 0 0 0</pose>
          <mass>{frame_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{f_ixx:.4f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{f_iyy:.4f}</iyy><iyz>0</iyz><izz>{f_izz:.4f}</izz>
          </inertia>
        </inertial>
{frame_mounts_xml}
{cage_xml}
      </link>
{casters_xml}
    </model>
  </world>
</sdf>
"""


def render_rolltainer_tool_yaml(preset: CartPreset) -> str:
    """Render rolltainer_pose/config.yaml matching the chosen cart preset and lifter deck."""
    return (
        f"# rolltainer_pose Gazebo seed ({preset.name}: {preset.description}).\n"
        f"width: {preset.width_m:.4f}\n"
        f"length_nom: {preset.length_nom_m:.4f}\n"
        f"block_len: {preset.block_len_m:.4f}\n"
        f"block_wid: {preset.block_wid_m:.4f}\n"
        f"swivel_offset: {preset.swivel_offset_m:.4f}\n"
        f"entry_distance: {preset.entry_distance_m:.4f}\n"
        f"entry_side: {preset.entry_side}\n"
        f"deck_length: {DEFAULT_RIG.deck_len_m:.4f}\n"
        f"deck_width: {DEFAULT_RIG.deck_wid_m:.4f}\n"
        f"deck_rest_top_z: {DEFAULT_RIG.deck_down_top_z_m:.4f}\n"
        f"deck_center_x: {DEFAULT_RIG.deck_center_x_m:.4f}\n"
        f"deck_center_y: 0.0000\n"
    )
