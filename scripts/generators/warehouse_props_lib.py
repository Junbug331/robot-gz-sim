#!/usr/bin/env python3
"""Shared offline primitive-SDF prop builders for large industrial warehouse worlds.

Zero external dependencies (Python stdlib only). Every collision geometry is strictly
a <box>, <cylinder>, or <sphere>, and every texture/mesh URI resolves under
file:///opt/gazebo_sim/models/ for 100% --network=none execution.
"""

from __future__ import annotations

import math

TEX_BASE_URI = "file:///opt/gazebo_sim/models/warehouse_props/textures"
HUMAN_ACTOR_WALK_URI = "file:///opt/gazebo_sim/models/human_actor/walk.dae"
HUMAN_ACTOR_STAND_URI = "file:///opt/gazebo_sim/models/human_actor/stand.dae"
# Gazebo SceneManager zeroes the skeleton root joint's translation during skeletal
# animation; lifting actor trajectory z by 0.900 m places shoes on z = 0.0 m.
HUMAN_ACTOR_Z_OFFSET_M = 0.900

LEG_RADIUS_M = 0.065
LEG_LENGTH_M = 0.84
HIP_Z_M = 0.86
HIP_HALF_SEP_Y_M = 0.11
TORSO_RADIUS_M = 0.17
TORSO_LENGTH_M = 0.60
TORSO_CENTER_Z_M = 1.16
HEAD_RADIUS_M = 0.11
HEAD_CENTER_Z_M = 1.59
ARM_RADIUS_M = 0.045
ARM_LENGTH_M = 0.58
SHOULDER_Z_M = 1.42
SHOULDER_HALF_SEP_Y_M = 0.23


def mat_xml(
    rgba: str,
    *,
    spec: str = "0.14 0.14 0.14 1",
    emissive: str | None = None,
) -> str:
    em = f"<emissive>{emissive}</emissive>" if emissive else ""
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>{spec}</specular>{em}</material>"


def tex_mat_xml(
    tex_filename: str,
    *,
    tint_rgba: str = "1 1 1 1",
    roughness: float = 0.60,
    metalness: float = 0.05,
    spec: str = "0.16 0.16 0.16 1",
    emissive: str | None = None,
) -> str:
    em = f"<emissive>{emissive}</emissive>" if emissive else ""
    uri = f"{TEX_BASE_URI}/{tex_filename}"
    return (
        f"<material>"
        f"<ambient>{tint_rgba}</ambient>"
        f"<diffuse>{tint_rgba}</diffuse>"
        f"<specular>{spec}</specular>"
        f"{em}"
        f"<pbr><metal>"
        f"<albedo_map>{uri}</albedo_map>"
        f"<roughness>{roughness:.2f}</roughness>"
        f"<metalness>{metalness:.2f}</metalness>"
        f"</metal></pbr>"
        f"</material>"
    )


def col_box_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    *,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> str:
    return (
        f'        <collision name="{name}">'
        f"<pose>{cx:.3f} {cy:.3f} {cz:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>"
        f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
        f"</collision>"
    )


def vis_box_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    *,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
    spec: str = "0.14 0.14 0.14 1",
    emissive: str | None = None,
    tex: str | None = None,
    roughness: float = 0.60,
    metalness: float = 0.05,
) -> str:
    mat = (
        tex_mat_xml(tex, tint_rgba=rgba, roughness=roughness, metalness=metalness, spec=spec, emissive=emissive)
        if tex
        else mat_xml(rgba, spec=spec, emissive=emissive)
    )
    return (
        f'        <visual name="{name}">'
        f"<pose>{cx:.3f} {cy:.3f} {cz:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>"
        f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
        f"{mat}</visual>"
    )


def col_cyl_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
    *,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> str:
    return (
        f'        <collision name="{name}">'
        f"<pose>{cx:.3f} {cy:.3f} {cz:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>"
        f"<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>"
        f"</collision>"
    )


def vis_cyl_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
    rgba: str,
    *,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
    spec: str = "0.18 0.18 0.18 1",
) -> str:
    return (
        f'        <visual name="{name}">'
        f"<pose>{cx:.3f} {cy:.3f} {cz:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>"
        f"<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>"
        f"{mat_xml(rgba, spec=spec)}</visual>"
    )


def render_gui_block_xml(
    *,
    camera_pose: str,
    ambient_light: str = "0.52 0.53 0.55",
    background_color: str = "0.24 0.27 0.31",
) -> str:
    return f"""    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>{ambient_light}</ambient_light>
        <background_color>{background_color}</background_color>
        <camera_pose>{camera_pose}</camera_pose>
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
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
    </gui>"""


def render_counterbalance_forklift_xml(
    model_name: str,
    x: float,
    y: float,
    yaw: float,
    *,
    carrying_pallet: bool = False,
) -> str:
    """Detailed yellow/black industrial counterbalance forklift (+X = forks forward).

    Uses 2 clean primitive box collisions (chassis + fork/load envelope).
    """
    yellow = "0.95 0.72 0.06 1"
    dark = "0.14 0.15 0.18 1"
    steel = "0.24 0.26 0.30 1"
    tire = "0.10 0.10 0.11 1"
    hub = "0.72 0.74 0.76 1"
    amber = "0.98 0.56 0.05 1"

    parts: list[str] = [
        # Clean bounding colliders: chassis body + fork/load zone.
        col_box_xml("chassis_col", -0.25, 0.0, 1.08, 2.25, 1.24, 2.16),
        col_box_xml(
            "forks_col",
            1.45,
            0.0,
            0.55 if carrying_pallet else 0.14,
            1.22,
            1.16 if carrying_pallet else 0.90,
            1.10 if carrying_pallet else 0.28,
        ),
        # Lower chassis body + sculpted rear counterweight + engine hood.
        vis_box_xml("body_main", -0.22, 0.0, 0.56, 1.92, 1.14, 0.62, yellow, spec="0.28 0.26 0.18 1"),
        vis_box_xml("counterweight", -1.16, 0.0, 0.64, 0.42, 1.16, 0.80, yellow, spec="0.26 0.24 0.16 1"),
        vis_box_xml("counterweight_trim", -1.36, 0.0, 0.42, 0.06, 1.08, 0.26, dark),
        vis_box_xml("front_cowl", 0.62, 0.0, 0.76, 0.34, 1.06, 0.52, dark),
        vis_box_xml("floorboard", 0.12, 0.0, 0.46, 0.74, 0.96, 0.06, dark),
        # Operator seat + steering column + steering wheel.
        vis_box_xml("seat_base", -0.36, 0.0, 0.96, 0.48, 0.52, 0.14, dark),
        vis_box_xml("seat_back", -0.58, 0.0, 1.24, 0.12, 0.48, 0.52, dark),
        vis_cyl_xml("steer_col", 0.40, 0.0, 1.02, 0.04, 0.56, dark, pitch=-0.32),
        vis_cyl_xml("steer_wheel", 0.30, 0.0, 1.28, 0.17, 0.04, dark, pitch=-0.45),
        # 4-post ROPS overhead safety guard cage + roof bars + amber strobe beacon.
        vis_box_xml("rops_fl", 0.50, 0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_fr", 0.50, -0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_rl", -0.90, 0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_rr", -0.90, -0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_top_l", -0.20, 0.48, 2.13, 1.48, 0.07, 0.07, dark),
        vis_box_xml("rops_top_r", -0.20, -0.48, 2.13, 1.48, 0.07, 0.07, dark),
        vis_box_xml("rops_top_f", 0.50, 0.0, 2.13, 0.08, 1.04, 0.07, dark),
        vis_box_xml("rops_top_b", -0.90, 0.0, 2.13, 0.08, 1.04, 0.07, dark),
        vis_box_xml("rops_grid_1", -0.20, 0.20, 2.13, 1.38, 0.04, 0.04, dark),
        vis_box_xml("rops_grid_2", -0.20, 0.00, 2.13, 1.38, 0.04, 0.04, dark),
        vis_box_xml("rops_grid_3", -0.20, -0.20, 2.13, 1.38, 0.04, 0.04, dark),
        vis_cyl_xml("beacon", -0.82, 0.0, 2.24, 0.065, 0.14, amber),
        # Dual vertical steel mast rails + hydraulic cylinder + load backrest.
        vis_box_xml("mast_l", 0.84, 0.34, 1.48, 0.12, 0.10, 2.66, dark, spec="0.25 0.25 0.28 1"),
        vis_box_xml("mast_r", 0.84, -0.34, 1.48, 0.12, 0.10, 2.66, dark, spec="0.25 0.25 0.28 1"),
        vis_box_xml("mast_top", 0.84, 0.0, 2.78, 0.12, 0.78, 0.10, dark),
        vis_box_xml("mast_mid", 0.84, 0.0, 1.60, 0.08, 0.62, 0.10, dark),
        vis_cyl_xml("mast_cyl", 0.80, 0.0, 1.25, 0.055, 1.80, steel, spec="0.45 0.45 0.50 1"),
        vis_box_xml("carriage", 0.94, 0.0, 0.66 if carrying_pallet else 0.52, 0.07, 1.02, 0.68, dark),
        # Tapered steel forks.
        vis_box_xml("fork_l", 1.50, 0.28, 0.22 if carrying_pallet else 0.08, 1.12, 0.12, 0.05, steel),
        vis_box_xml("fork_r", 1.50, -0.28, 0.22 if carrying_pallet else 0.08, 1.12, 0.12, 0.05, steel),
        # 4 rubber tires (larger front drive wheels, smaller rear steer wheels) + hubs.
        vis_cyl_xml("wheel_fl", 0.52, 0.58, 0.31, 0.31, 0.22, tire, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_fr", 0.52, -0.58, 0.31, 0.31, 0.22, tire, roll=math.pi / 2.0),
        vis_cyl_xml("hub_fl", 0.52, 0.60, 0.31, 0.15, 0.20, hub, roll=math.pi / 2.0),
        vis_cyl_xml("hub_fr", 0.52, -0.60, 0.31, 0.15, 0.20, hub, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rl", -0.88, 0.54, 0.24, 0.24, 0.18, tire, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rr", -0.88, -0.54, 0.24, 0.24, 0.18, tire, roll=math.pi / 2.0),
        vis_cyl_xml("hub_rl", -0.88, 0.56, 0.24, 0.11, 0.16, hub, roll=math.pi / 2.0),
        vis_cyl_xml("hub_rr", -0.88, -0.56, 0.24, 0.11, 0.16, hub, roll=math.pi / 2.0),
    ]
    if carrying_pallet:
        wood = "0.66 0.50 0.28 1"
        wrap = "0.88 0.90 0.92 1"
        parts.extend(
            [
                vis_box_xml("load_pallet", 1.52, 0.0, 0.31, 1.14, 1.10, 0.13, wood),
                vis_box_xml("load_cargo_bot", 1.52, 0.0, 0.66, 1.04, 1.02, 0.56, wrap, spec="0.28 0.30 0.32 1"),
                vis_box_xml("load_cargo_top", 1.52, 0.0, 1.14, 0.98, 0.96, 0.38, wrap, spec="0.28 0.30 0.32 1"),
            ]
        )

    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.000 0 0 {yaw:.4f}</pose>
      <link name="body">
{body}
      </link>
    </model>"""


def render_staged_rolltainer_xml(
    model_name: str,
    x: float,
    y: float,
    yaw: float,
    *,
    loaded: bool = True,
) -> str:
    """Static industrial steel rolltainer cage (blue deck, 3-sided tubular mesh walls, optional cartons)."""
    deck_blue = "0.14 0.38 0.68 1"
    steel = "0.62 0.65 0.69 1"
    caster = "0.18 0.19 0.21 1"
    kraft_a = "0.75 0.59 0.39 1"
    kraft_b = "0.66 0.50 0.31 1"

    w_x, w_y, h_cage = 0.82, 1.12, 1.68
    parts: list[str] = [
        col_box_xml("col", 0.0, 0.0, 0.5 * h_cage, w_x + 0.04, w_y + 0.04, h_cage),
        # Steel deck + 4 swivel caster wheels.
        vis_box_xml("deck", 0.0, 0.0, 0.16, w_x, w_y, 0.06, deck_blue, spec="0.25 0.28 0.32 1"),
        vis_cyl_xml("wheel_fl", 0.30, 0.44, 0.065, 0.065, 0.04, caster, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_fr", 0.30, -0.44, 0.065, 0.065, 0.04, caster, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rl", -0.30, 0.44, 0.065, 0.065, 0.04, caster, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rr", -0.30, -0.44, 0.065, 0.065, 0.04, caster, roll=math.pi / 2.0),
        # 4 vertical corner posts + top rails on 3 sides (left, right, back; +X open).
        vis_box_xml("post_fl", 0.39, 0.54, 0.92, 0.032, 0.032, 1.52, steel, spec="0.35 0.36 0.38 1"),
        vis_box_xml("post_fr", 0.39, -0.54, 0.92, 0.032, 0.032, 1.52, steel, spec="0.35 0.36 0.38 1"),
        vis_box_xml("post_rl", -0.39, 0.54, 0.92, 0.032, 0.032, 1.52, steel, spec="0.35 0.36 0.38 1"),
        vis_box_xml("post_rr", -0.39, -0.54, 0.92, 0.032, 0.032, 1.52, steel, spec="0.35 0.36 0.38 1"),
    ]
    for z_idx, rz in enumerate((0.52, 0.92, 1.32, 1.66)):
        parts.append(vis_box_xml(f"rail_l_{z_idx}", 0.0, 0.54, rz, w_x - 0.04, 0.025, 0.025, steel))
        parts.append(vis_box_xml(f"rail_r_{z_idx}", 0.0, -0.54, rz, w_x - 0.04, 0.025, 0.025, steel))
        parts.append(vis_box_xml(f"rail_b_{z_idx}", -0.39, 0.0, rz, 0.025, w_y - 0.04, 0.025, steel))
    if loaded:
        parts.extend(
            [
                vis_box_xml("box_1", -0.02, -0.22, 0.44, 0.62, 0.48, 0.48, kraft_a),
                vis_box_xml("box_2", -0.04, 0.25, 0.41, 0.58, 0.42, 0.42, kraft_b),
                vis_box_xml("box_3", -0.02, -0.18, 0.88, 0.54, 0.44, 0.38, kraft_b),
                vis_box_xml("box_4", -0.03, 0.24, 0.80, 0.50, 0.40, 0.34, kraft_a),
            ]
        )
    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.000 0 0 {yaw:.4f}</pose>
      <link name="cage">
{body}
      </link>
    </model>"""


def render_pallet_jack_xml(model_name: str, x: float, y: float, yaw: float) -> str:
    """Manual safety-yellow hydraulic pallet jack."""
    yellow = "0.95 0.72 0.06 1"
    dark = "0.18 0.20 0.23 1"
    parts = [
        col_box_xml("col", 0.0, 0.0, 0.56, 1.44, 0.58, 1.12),
        vis_box_xml("fork_l", 0.14, 0.19, 0.055, 1.12, 0.16, 0.09, yellow),
        vis_box_xml("fork_r", 0.14, -0.19, 0.055, 1.12, 0.16, 0.09, yellow),
        vis_box_xml("pump", -0.52, 0.0, 0.25, 0.34, 0.52, 0.48, yellow),
        vis_box_xml("tiller", -0.62, 0.0, 0.80, 0.05, 0.05, 0.66, dark),
        vis_box_xml("handle", -0.62, 0.0, 1.14, 0.05, 0.34, 0.05, dark),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.000 0 0 {yaw:.4f}</pose>
      <link name="jack">
{body}
      </link>
    </model>"""


def render_safety_cone_parts(prefix: str, cx: float, cy: float) -> list[str]:
    """Stepped orange traffic safety cone with white reflective collar (visual parts)."""
    black = "0.12 0.13 0.15 1"
    orange = "0.96 0.36 0.04 1"
    white = "0.94 0.95 0.96 1"
    return [
        vis_box_xml(f"{prefix}_base", cx, cy, 0.02, 0.32, 0.32, 0.04, black),
        vis_cyl_xml(f"{prefix}_c1", cx, cy, 0.13, 0.125, 0.18, orange),
        vis_cyl_xml(f"{prefix}_c2", cx, cy, 0.30, 0.095, 0.16, orange),
        vis_cyl_xml(f"{prefix}_band", cx, cy, 0.43, 0.075, 0.10, white, spec="0.40 0.40 0.40 1"),
        vis_cyl_xml(f"{prefix}_tip", cx, cy, 0.57, 0.048, 0.18, orange),
    ]


def render_wet_floor_aframe_parts(prefix: str, cx: float, cy: float, yaw: float = 0.0) -> list[str]:
    """Yellow A-frame wet-floor caution sign with textured warning faces."""
    dx_f = 0.10 * math.cos(yaw)
    dy_f = 0.10 * math.sin(yaw)
    yellow = "0.95 0.78 0.08 1"
    return [
        vis_box_xml(
            f"{prefix}_front",
            cx + dx_f,
            cy + dy_f,
            0.31,
            0.025,
            0.34,
            0.62,
            "1 1 1 1",
            pitch=-0.26,
            yaw=yaw,
            tex="wet_floor_sign.png",
            roughness=0.50,
        ),
        vis_box_xml(
            f"{prefix}_back",
            cx - dx_f,
            cy - dy_f,
            0.31,
            0.025,
            0.34,
            0.62,
            "1 1 1 1",
            pitch=0.26,
            yaw=yaw,
            tex="wet_floor_sign.png",
            roughness=0.50,
        ),
        vis_box_xml(f"{prefix}_hinge", cx, cy, 0.61, 0.06, 0.34, 0.05, yellow, yaw=yaw),
    ]


def render_fire_extinguisher_parts(prefix: str, cx: float, cy: float, cz: float = 1.15) -> list[str]:
    """Post-mounted red fire extinguisher cylinder + black nozzle."""
    red = "0.84 0.11 0.10 1"
    black = "0.14 0.15 0.17 1"
    white = "0.92 0.92 0.90 1"
    return [
        vis_cyl_xml(f"{prefix}_tank", cx, cy, cz, 0.085, 0.52, red, spec="0.32 0.24 0.24 1"),
        vis_cyl_xml(f"{prefix}_lbl", cx, cy, cz + 0.02, 0.088, 0.16, white),
        vis_cyl_xml(f"{prefix}_head", cx, cy, cz + 0.31, 0.04, 0.10, black),
        vis_box_xml(f"{prefix}_lever", cx - 0.04, cy, cz + 0.35, 0.12, 0.03, 0.03, black),
    ]


def render_electrical_cabinet_parts(
    prefix: str,
    cx: float,
    cy: float,
    *,
    facing_axis: str = "+y",
    wall_height_m: float = 7.0,
) -> list[str]:
    """Industrial wall-mounted steel electrical cabinet + vertical conduit pipes + 480V sign."""
    cab = "0.52 0.56 0.60 1"
    trim = "0.34 0.37 0.41 1"
    conduit = "0.58 0.61 0.64 1"
    parts: list[str] = []
    if facing_axis in ("+y", "-y"):
        sign = 1.0 if facing_axis == "+y" else -1.0
        parts.append(vis_box_xml(f"{prefix}_box", cx, cy, 1.55, 0.92, 0.26, 1.18, cab, spec="0.25 0.25 0.28 1"))
        parts.append(vis_box_xml(f"{prefix}_trim", cx, cy + sign * 0.132, 1.55, 0.84, 0.015, 1.08, trim))
        parts.append(
            vis_box_xml(
                f"{prefix}_hv",
                cx,
                cy + sign * 0.142,
                1.72,
                0.22,
                0.012,
                0.22,
                "1 1 1 1",
                tex="high_voltage_sign.png",
                roughness=0.45,
            )
        )
        for c_idx, dx in enumerate((-0.24, 0.0, 0.24)):
            ch = wall_height_m - 2.14
            parts.append(vis_cyl_xml(f"{prefix}_pipe_{c_idx}", cx + dx, cy - sign * 0.04, 2.14 + 0.5 * ch, 0.024, ch, conduit))
    else:
        sign = 1.0 if facing_axis == "+x" else -1.0
        parts.append(vis_box_xml(f"{prefix}_box", cx, cy, 1.55, 0.26, 0.92, 1.18, cab, spec="0.25 0.25 0.28 1"))
        parts.append(vis_box_xml(f"{prefix}_trim", cx + sign * 0.132, cy, 1.55, 0.015, 0.84, 1.08, trim))
        parts.append(
            vis_box_xml(
                f"{prefix}_hv",
                cx + sign * 0.142,
                cy,
                1.72,
                0.012,
                0.22,
                0.22,
                "1 1 1 1",
                tex="high_voltage_sign.png",
                roughness=0.45,
            )
        )
        for c_idx, dy in enumerate((-0.24, 0.0, 0.24)):
            ch = wall_height_m - 2.14
            parts.append(vis_cyl_xml(f"{prefix}_pipe_{c_idx}", cx - sign * 0.04, cy + dy, 2.14 + 0.5 * ch, 0.024, ch, conduit))
    return parts


def _limb_link_xml(name: str, pivot_y: float, pivot_z: float, radius: float, length: float, mass_kg: float) -> str:
    half_len = length * 0.5
    ixx = mass_kg * (3.0 * radius * radius + length * length) / 12.0
    izz = 0.5 * mass_kg * radius * radius
    return f"""      <link name="{name}">
        <pose>0.000 {pivot_y:.3f} {pivot_z:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {-half_len:.3f} 0 0 0</pose>
          <mass>{mass_kg:.2f}</mass>
          <inertia><ixx>{ixx:.4f}</ixx><iyy>{ixx:.4f}</iyy><izz>{izz:.4f}</izz></inertia>
        </inertial>
        <collision name="{name}_col">
          <pose>0 0 {-half_len:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
        </collision>
      </link>"""


def _revolute_joint_xml(name: str, child: str, limit_rad: float) -> str:
    return f"""      <joint name="{name}" type="revolute">
        <parent>torso</parent>
        <child>{child}</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>{-limit_rad:.3f}</lower><upper>{limit_rad:.3f}</upper></limit>
        </axis>
      </joint>"""


def render_human_worker_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    *,
    static_model: bool,
    waypoints: tuple[tuple[float, float, float], ...] | None = None,
    speed_mps: float = 0.95,
) -> str:
    """Offline animated 3D human <actor> + synchronized primitive collision model."""
    x0, y0, z0, yaw0 = pose_xyz_yaw
    actor_z = z0 + HUMAN_ACTOR_Z_OFFSET_M
    trajs: list[str] = []
    if static_model or not waypoints:
        trajs.append(
            f"""        <trajectory id="0" type="stand">
          <waypoint><time>0.000</time><pose>{x0:.3f} {y0:.3f} {actor_z:.3f} 0 0 {yaw0:.4f}</pose></waypoint>
          <waypoint><time>2.000</time><pose>{x0:.3f} {y0:.3f} {actor_z:.3f} 0 0 {yaw0:.4f}</pose></waypoint>
        </trajectory>"""
        )
    else:
        n = len(waypoints)
        current_yaw = yaw0
        for i in range(n):
            ax, ay, _ = waypoints[i]
            bx, by, _ = waypoints[(i + 1) % n]
            if math.hypot(bx - ax, by - ay) > 1e-9:
                current_yaw = math.atan2(by - ay, bx - ax)
                break
        tid = 0
        for i in range(n):
            ax, ay, pause_s = waypoints[i]
            bx, by, _ = waypoints[(i + 1) % n]
            dist = math.hypot(bx - ax, by - ay)
            seg_yaw = math.atan2(by - ay, bx - ax) if dist > 1e-9 else current_yaw
            if pause_s > 0.0:
                pyaw = seg_yaw if i == 0 else current_yaw
                trajs.append(
                    f"""        <trajectory id="{tid}" type="stand">
          <waypoint><time>0.000</time><pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {pyaw:.4f}</pose></waypoint>
          <waypoint><time>{pause_s:.3f}</time><pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {pyaw:.4f}</pose></waypoint>
        </trajectory>"""
                )
                tid += 1
            if dist > 1e-9:
                dur = dist / speed_mps
                trajs.append(
                    f"""        <trajectory id="{tid}" type="walk">
          <waypoint><time>0.000</time><pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {seg_yaw:.4f}</pose></waypoint>
          <waypoint><time>{dur:.3f}</time><pose>{bx:.3f} {by:.3f} {actor_z:.3f} 0 0 {seg_yaw:.4f}</pose></waypoint>
        </trajectory>"""
                )
                tid += 1
                current_yaw = seg_yaw

    actor_xml = f"""    <actor name="{model_name}_actor">
      <skin>
        <filename>{HUMAN_ACTOR_WALK_URI}</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walk">
        <filename>{HUMAN_ACTOR_WALK_URI}</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>{HUMAN_ACTOR_STAND_URI}</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.000</delay_start>
        <auto_start>true</auto_start>
{chr(10).join(trajs)}
      </script>
    </actor>"""

    if static_model:
        leg_cz = HIP_Z_M - 0.5 * LEG_LENGTH_M
        arm_cz = SHOULDER_Z_M - 0.5 * ARM_LENGTH_M
        return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x0:.3f} {y0:.3f} {z0:.3f} 0 0 {yaw0:.4f}</pose>
      <link name="body">
        <collision name="left_leg_col"><pose>0 {HIP_HALF_SEP_Y_M:.3f} {leg_cz:.3f} 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <collision name="right_leg_col"><pose>0 {-HIP_HALF_SEP_Y_M:.3f} {leg_cz:.3f} 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <collision name="torso_col"><pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose><geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <collision name="head_col"><pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose><geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry></collision>
        <collision name="left_arm_col"><pose>0 {SHOULDER_HALF_SEP_Y_M:.3f} {arm_cz:.3f} 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <collision name="right_arm_col"><pose>0 {-SHOULDER_HALF_SEP_Y_M:.3f} {arm_cz:.3f} 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry></collision>
      </link>
    </model>

{actor_xml}"""

    wp_lines = "\n".join(f"        <waypoint>{wx:.3f} {wy:.3f} {wp:.2f}</waypoint>" for wx, wy, wp in (waypoints or ()))
    left_leg = _limb_link_xml("left_leg", HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, 11.0)
    right_leg = _limb_link_xml("right_leg", -HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, 11.0)
    left_arm = _limb_link_xml("left_arm", SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, 4.0)
    right_arm = _limb_link_xml("right_arm", -SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, 4.0)
    joints = "\n".join(
        [
            _revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
            _revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
            _revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
            _revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
        ]
    )
    return f"""    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} {z0:.3f} 0 0 {yaw0:.4f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col"><pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose><geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <collision name="head_col"><pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose><geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry></collision>
      </link>
{left_leg}
{right_leg}
{left_arm}
{right_arm}
{joints}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>true</loop>
{wp_lines}
      </plugin>
    </model>

{actor_xml}"""
