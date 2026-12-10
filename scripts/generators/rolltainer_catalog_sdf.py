#!/usr/bin/env python3
"""Parametric Gazebo Harmonic SDF builder for catalog rolltainer presets and parked rows.

Zero external dependencies (Python stdlib only). Reuses the existing caster meshes
(rack_caster_fork.stl, rack_caster_wheel_tire.stl, rack_caster_wheel_hub.stl) plus the unit
rack_wire_panel.stl visual mesh. All collision shapes are strictly <box> or <cylinder>.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from rolltainer_catalog_presets import (  # noqa: E402
    CATALOG_PRESETS,
    DEFAULT_PARKED_ROW,
    DEFAULT_PARKED_ROW_GAP_M,
    CasterSpec,
    CatalogRolltainerSpec,
    get_catalog_preset,
)
from rolltainer_real_rack_sdf import (  # noqa: E402
    DEFAULT_REAL_RACK,
    DEFAULT_RIG,
    RACK_MESH_ROOT,
    _box_inertia,
    _check_finite,
    _cylinder_inertia_y,
    render_real_rack_model_xml,
    resolve_swivel_yaws,
    verify_rack_meshes_present,
)

CATALOG_REQUIRED_MESHES = (
    "rack_caster_fork.stl",
    "rack_caster_wheel_tire.stl",
    "rack_caster_wheel_hub.stl",
    "rack_wire_panel.stl",
)

# Reference dimensions of the shared real_rack caster meshes used for uniform visual scaling.
_REF_WHEEL_DIAM_M = 0.125
_REF_WHEEL_WIDTH_M = 0.036
_REF_FORK_OUTER_W_M = 0.062
_REF_FORK_TRAIL_M = 0.045
_REF_FORK_DROP_M = 0.1175


def _rgba_str(rgba: tuple[float, float, float, float]) -> str:
    return f"{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}"


def _mat_xml(rgba: tuple[float, float, float, float], spec: float = 0.22) -> str:
    amb = (max(0.0, rgba[0] * 0.90), max(0.0, rgba[1] * 0.90), max(0.0, rgba[2] * 0.90), rgba[3])
    return (
        f"<material><ambient>{_rgba_str(amb)}</ambient>"
        f"<diffuse>{_rgba_str(rgba)}</diffuse>"
        f"<specular>{spec:.2f} {spec:.2f} {spec:.2f} 1</specular></material>"
    )


def verify_catalog_meshes_present(mesh_dir: Path | None = None) -> None:
    """Fail closed if any reusable caster or wire-panel STL mesh is missing or corrupt."""
    _sim_root = _SCRIPT_DIR.parent if (_SCRIPT_DIR.parent / "models").is_dir() else _SCRIPT_DIR.parents[1]
    root = mesh_dir or (_sim_root / "models" / "rolltainers" / "meshes")
    missing: list[str] = []
    for name in CATALOG_REQUIRED_MESHES:
        path = root / name
        if not path.is_file() or path.stat().st_size <= 84 or (path.stat().st_size - 84) % 50 != 0:
            missing.append(str(path))
    if missing:
        raise FileNotFoundError(
            "missing or invalid rolltainer STL mesh(es): "
            + ", ".join(missing)
            + " (run python3 sim/robot-gz-sim/models/lifter_amr/generate_rig_cart_meshes.py)"
        )


def _render_base_xml(spec: CatalogRolltainerSpec) -> tuple[list[str], list[str]]:
    """Build primitive base collisions and visuals strictly at z >= spec.underside_z_m."""
    ol, ow = spec.outer_len_m, spec.outer_wid_m
    uz, bt = spec.underside_z_m, spec.base_thick_m
    zc = uz + bt * 0.5
    mat_base = _mat_xml(spec.base_rgba, spec=0.18)
    mat_steel = _mat_xml((0.72, 0.75, 0.78, 1.0), spec=0.30)
    surf = (
        "<surface><friction><ode><mu>1.4</mu><mu2>1.4</mu2></ode></friction>"
        "<contact><ode><kp>500000.0</kp><kd>100.0</kd></ode></contact></surface>"
    )
    cols: list[str] = []
    vis: list[str] = []

    if spec.base_style == "open_frame":
        rail = min(0.055, ow * 0.08)
        hy = ow * 0.5 - rail * 0.5
        hx = ol * 0.5 - rail * 0.5
        parts = [
            ("side_neg", 0.0, -hy, ol, rail),
            ("side_pos", 0.0, hy, ol, rail),
            ("end_neg", -hx, 0.0, rail, ow - 2.0 * rail),
            ("end_pos", hx, 0.0, rail, ow - 2.0 * rail),
            ("cross_mid", 0.0, 0.0, rail, ow - 2.0 * rail),
        ]
        for pname, px, py, sx, sy in parts:
            cols.append(
                f'        <collision name="base_{pname}_col"><pose>{px:.4f} {py:.4f} {zc:.4f} 0 0 0</pose>'
                f"<geometry><box><size>{sx:.4f} {sy:.4f} {bt:.4f}</size></box></geometry>{surf}</collision>"
            )
            vis.append(
                f'        <visual name="base_{pname}_vis"><pose>{px:.4f} {py:.4f} {zc:.4f} 0 0 0</pose>'
                f"<geometry><box><size>{sx:.4f} {sy:.4f} {bt:.4f}</size></box></geometry>{mat_base}</visual>"
            )
        return cols, vis

    if spec.base_style == "aframe_mesh":
        rear_w = spec.aframe_rear_wid_m or (ow * 0.65)
        rail_w = 0.040
        hl = ol * 0.5
        hf = ow * 0.5 - rail_w * 0.5
        hr = rear_w * 0.5 - rail_w * 0.5
        taper_yaw = math.atan2(hr - hf, ol)
        rail_len = math.hypot(ol, hr - hf)
        ym = 0.5 * (hf + hr)
        # Tapered A-frame side rails + front/rear bars strictly above underside_z_m.
        for side, sy, yaw in (("neg", -1.0, -taper_yaw), ("pos", 1.0, taper_yaw)):
            cols.append(
                f'        <collision name="aframe_rail_{side}_col"><pose>0 {sy * ym:.4f} {zc:.4f} 0 0 {yaw:.5f}</pose>'
                f"<geometry><box><size>{rail_len:.4f} {rail_w:.4f} {bt:.4f}</size></box></geometry>{surf}</collision>"
            )
            vis.append(
                f'        <visual name="aframe_rail_{side}_vis"><pose>0 {sy * ym:.4f} {zc:.4f} 0 0 {yaw:.5f}</pose>'
                f"<geometry><box><size>{rail_len:.4f} {rail_w:.4f} {bt:.4f}</size></box></geometry>{mat_base}</visual>"
            )
        cols.append(
            f'        <collision name="aframe_front_col"><pose>{-hl + rail_w * 0.5:.4f} 0 {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{rail_w:.4f} {ow:.4f} {bt:.4f}</size></box></geometry>{surf}</collision>"
        )
        vis.append(
            f'        <visual name="aframe_front_vis"><pose>{-hl + rail_w * 0.5:.4f} 0 {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{rail_w:.4f} {ow:.4f} {bt:.4f}</size></box></geometry>{mat_base}</visual>"
        )
        vis.append(
            f'        <visual name="aframe_rear_vis"><pose>{hl - rail_w * 0.5:.4f} 0 {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{rail_w:.4f} {rear_w:.4f} {bt:.4f}</size></box></geometry>{mat_base}</visual>"
        )
        vis.append(
            f'        <visual name="aframe_deck_mesh_vis"><pose>0 0 {uz + bt - 0.011:.4f} 1.5707963 0 0</pose>'
            f"<geometry><mesh><uri>{RACK_MESH_ROOT}/rack_wire_panel.stl</uri>"
            f"<scale>{ol - 0.04:.4f} 1.0000 {rear_w:.4f}</scale></mesh></geometry>{mat_steel}</visual>"
        )
        return cols, vis

    # Plate or horizontal mesh deck (single solid collider at z >= underside_z_m for reliable lift contact).
    cols.append(
        f'        <collision name="frame_base_col"><pose>0 0 {zc:.4f} 0 0 0</pose>'
        f"<geometry><box><size>{ol:.4f} {ow:.4f} {bt:.4f}</size></box></geometry>{surf}</collision>"
    )
    if spec.base_style == "mesh":
        vis.append(
            f'        <visual name="base_mesh_vis"><pose>0 0 {zc:.4f} 1.5707963 0 0</pose>'
            f"<geometry><mesh><uri>{RACK_MESH_ROOT}/rack_wire_panel.stl</uri>"
            f"<scale>{ol:.4f} 1.0000 {ow:.4f}</scale></mesh></geometry>{mat_base}</visual>"
        )
    else:
        vis.append(
            f'        <visual name="base_plate_vis"><pose>0 0 {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{ol:.4f} {ow:.4f} {bt:.4f}</size></box></geometry>{mat_base}</visual>"
        )
        # Perimeter steel lip for visual clarity on taller rolltainers (skipped on low HDPE dolly).
        if spec.top_z_m > uz + bt + 0.05:
            lip_h = min(0.025, bt * 0.6)
            lip_z = uz + lip_h * 0.5
            for sy in (-1.0, 1.0):
                vis.append(
                    f'        <visual name="base_rail_{"p" if sy > 0 else "n"}_vis">'
                    f"<pose>0 {sy * (ow * 0.5 - 0.012):.4f} {lip_z:.4f} 0 0 0</pose>"
                    f"<geometry><box><size>{ol:.4f} 0.024 {lip_h:.4f}</size></box></geometry>{mat_steel}</visual>"
                )
    return cols, vis


def _render_sides_xml(spec: CatalogRolltainerSpec) -> tuple[list[str], list[str]]:
    """Build upper wire-cage panels, door panel, or Danish corner posts + shelves strictly above base."""
    cols: list[str] = []
    vis: list[str] = []
    z0 = spec.underside_z_m + spec.base_thick_m
    panel_h = spec.top_z_m - z0
    if spec.sides_style == "none" or panel_h <= 0.05:
        return cols, vis

    ol, ow = spec.outer_len_m, spec.outer_wid_m
    zc = z0 + panel_h * 0.5
    wall_t = 0.024
    hx, hy = ol * 0.5 - wall_t * 0.5, ow * 0.5 - wall_t * 0.5
    mat_cage = _mat_xml(spec.cage_rgba, spec=0.28)

    if spec.sides_style == "posts_shelves":
        post_w = 0.028
        px, py = ol * 0.5 - post_w * 0.5, ow * 0.5 - post_w * 0.5
        for idx, (sx, sy) in enumerate(((-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0))):
            cols.append(
                f'        <collision name="post_{idx}_col"><pose>{sx * px:.4f} {sy * py:.4f} {zc:.4f} 0 0 0</pose>'
                f"<geometry><box><size>{post_w:.4f} {post_w:.4f} {panel_h:.4f}</size></box></geometry></collision>"
            )
            vis.append(
                f'        <visual name="post_{idx}_vis"><pose>{sx * px:.4f} {sy * py:.4f} {zc:.4f} 0 0 0</pose>'
                f"<geometry><box><size>{post_w:.4f} {post_w:.4f} {panel_h:.4f}</size></box></geometry>{mat_cage}</visual>"
            )
        mat_shelf = _mat_xml(spec.base_rgba, spec=0.10)
        n_shelves = max(1, spec.shelf_count)
        for sidx in range(1, n_shelves + 1):
            sz = z0 + (panel_h - 0.08) * (sidx / float(n_shelves))
            vis.append(
                f'        <visual name="shelf_{sidx}_vis"><pose>0 0 {sz:.4f} 0 0 0</pose>'
                f"<geometry><box><size>{ol - 0.04:.4f} {ow - 0.04:.4f} 0.022</size></box></geometry>{mat_shelf}</visual>"
            )
        return cols, vis

    def add_panel(name: str, px: float, py: float, yaw: float, span: float) -> None:
        sx = span if abs(math.cos(yaw)) > 0.5 else wall_t
        sy = wall_t if abs(math.cos(yaw)) > 0.5 else span
        cols.append(
            f'        <collision name="panel_{name}_col"><pose>{px:.4f} {py:.4f} {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{sx:.4f} {sy:.4f} {panel_h:.4f}</size></box></geometry></collision>"
        )
        vis.append(
            f'        <visual name="panel_{name}_vis"><pose>{px:.4f} {py:.4f} {zc:.4f} 0 0 {yaw:.6f}</pose>'
            f"<geometry><mesh><uri>{RACK_MESH_ROOT}/rack_wire_panel.stl</uri>"
            f"<scale>{span:.4f} 1.0000 {panel_h:.4f}</scale></mesh></geometry>{mat_cage}</visual>"
        )

    # End panels (-X and +X).
    add_panel("end_neg", -hx, 0.0, math.pi * 0.5, ow)
    add_panel("end_pos", hx, 0.0, math.pi * 0.5, ow)
    if spec.sides_style in ("3_sided", "4_sided", "4_door"):
        # Far long side (-Y); robot long-side entry approaches from +Y.
        add_panel("back_neg_y", 0.0, -hy, 0.0, ol)
    if spec.sides_style in ("4_sided", "4_door"):
        add_panel("front_pos_y", 0.0, hy, 0.0, ol)
    if spec.sides_style == "4_door":
        # Security door center stile and latch handle on +Y face.
        mat_lock = _mat_xml((0.85, 0.45, 0.10, 1.0), spec=0.25)
        vis.append(
            f'        <visual name="door_stile_vis"><pose>0 {hy + 0.014:.4f} {zc:.4f} 0 0 0</pose>'
            f"<geometry><box><size>0.032 0.018 {panel_h:.4f}</size></box></geometry>{mat_cage}</visual>"
        )
        vis.append(
            f'        <visual name="door_latch_vis"><pose>0.06 {hy + 0.026:.4f} {z0 + panel_h * 0.55:.4f} 0 0 0</pose>'
            f"<geometry><box><size>0.090 0.020 0.045</size></box></geometry>{mat_lock}</visual>"
        )
    return cols, vis


def _render_casters_xml(
    spec: CatalogRolltainerSpec,
    swivel_yaws: tuple[float, float, float, float],
) -> tuple[list[str], list[str], str]:
    """Build fixed (no swivel joint) and swivel (revolute Z) casters; returns (frame_cols, frame_vis, links_xml)."""
    uz = spec.underside_z_m
    mat_fork = _mat_xml((0.66, 0.69, 0.72, 1.0), spec=0.35)
    mat_tire = _mat_xml(spec.wheel_rgba, spec=0.18)
    mat_hub = _mat_xml((0.26, 0.28, 0.30, 1.0), spec=0.25)

    frame_cols: list[str] = []
    frame_vis: list[str] = []
    parts: list[str] = []

    for idx, c in enumerate(spec.casters):
        wr = c.wheel_diam_m * 0.5
        ww = c.wheel_width_m
        leg_thick_y = 0.007
        leg_y = ww * 0.5 + 0.006 + leg_thick_y * 0.5
        fork_outer_w = leg_y * 2.0 + leg_thick_y
        leg_chord_w = round(max(0.034, min(0.065, c.wheel_diam_m * 0.34)), 4)
        wh_mass = round(max(0.25, min(1.5, 0.5 * (c.wheel_diam_m / 0.125) ** 2)), 3)
        wh_ixx, wh_iyy, wh_izz = _cylinder_inertia_y(wh_mass, wr, ww)
        s_diam = c.wheel_diam_m / _REF_WHEEL_DIAM_M
        s_wid = ww / _REF_WHEEL_WIDTH_M

        if not c.swivel:
            # Fixed caster: rigid fork directly on frame_link, NO swivel joint.
            clear = uz - c.wheel_diam_m
            crown_h = min(0.014, max(0.006, clear * 0.50))
            crown_z = uz - crown_h * 0.5
            leg_top_z = uz - crown_h
            leg_len = max(0.020, leg_top_z - wr)
            leg_mid_z = 0.5 * (leg_top_z + wr)
            frame_cols.append(
                f'        <collision name="caster_{idx}_fixed_crown_col">'
                f"<pose>{c.x_m:.4f} {c.y_m:.4f} {crown_z:.4f} 0 0 0</pose>"
                f"<geometry><box><size>{leg_chord_w + 0.014:.4f} {fork_outer_w:.4f} {crown_h:.4f}</size></box></geometry></collision>"
            )
            frame_vis.append(
                f'        <visual name="caster_{idx}_fixed_plate_vis">'
                f"<pose>{c.x_m:.4f} {c.y_m:.4f} {crown_z:.4f} 0 0 0</pose>"
                f"<geometry><box><size>{leg_chord_w + 0.024:.4f} {fork_outer_w + 0.012:.4f} {crown_h:.4f}</size></box></geometry>{mat_fork}</visual>"
            )
            for side, sy in (("l", 1.0), ("r", -1.0)):
                frame_cols.append(
                    f'        <collision name="caster_{idx}_fork_leg_{side}_col">'
                    f"<pose>{c.x_m:.4f} {c.y_m + sy * leg_y:.4f} {leg_mid_z:.4f} 0 0 0</pose>"
                    f"<geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry></collision>"
                )
                frame_vis.append(
                    f'        <visual name="caster_{idx}_fork_leg_{side}_vis">'
                    f"<pose>{c.x_m:.4f} {c.y_m + sy * leg_y:.4f} {leg_mid_z:.4f} 0 0 0</pose>"
                    f"<geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>{mat_fork}</visual>"
                )
            parts.append(
                f"""      <link name="caster_{idx}_wheel">
        <pose>{c.x_m:.4f} {c.y_m:.4f} {wr:.4f} 0 0 0</pose>
        <inertial><mass>{wh_mass:.3f}</mass><inertia><ixx>{wh_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{wh_iyy:.6f}</iyy><iyz>0</iyz><izz>{wh_izz:.6f}</izz></inertia></inertial>
        <collision name="caster_{idx}_wheel_col">
          <pose>0 0 0 1.5707963 0 0</pose>
          <geometry><cylinder><radius>{wr:.4f}</radius><length>{ww:.4f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction><contact><ode><kp>500000.0</kp><kd>50.0</kd></ode></contact></surface>
        </collision>
        <visual name="caster_{idx}_tire_vis"><geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_tire.stl</uri><scale>{s_diam:.4f} {s_wid:.4f} {s_diam:.4f}</scale></mesh></geometry>{mat_tire}</visual>
        <visual name="caster_{idx}_hub_vis"><geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_hub.stl</uri><scale>{s_diam:.4f} {s_wid:.4f} {s_diam:.4f}</scale></mesh></geometry>{mat_hub}</visual>
      </link>
      <joint name="caster_{idx}_wheel_joint" type="revolute">
        <parent>rack_frame_link</parent><child>caster_{idx}_wheel</child>
        <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>0.01</damping><friction>0.01</friction></dynamics></axis>
      </joint>"""
            )
            continue

        # Swivel caster: optional drop riser (e.g. 6-wheel U-boat) + revolute Z swivel + revolute Y wheel.
        syaw = swivel_yaws[idx % 4]
        if uz - c.wheel_diam_m > 0.065:
            z_mount = c.wheel_diam_m + 0.028
            riser_h = uz - z_mount
            riser_zc = z_mount + riser_h * 0.5
            frame_cols.append(
                f'        <collision name="caster_{idx}_riser_col">'
                f"<pose>{c.x_m:.4f} {c.y_m:.4f} {riser_zc:.4f} 0 0 0</pose>"
                f"<geometry><box><size>0.0680 {fork_outer_w:.4f} {riser_h:.4f}</size></box></geometry></collision>"
            )
            frame_vis.append(
                f'        <visual name="caster_{idx}_riser_vis">'
                f"<pose>{c.x_m:.4f} {c.y_m:.4f} {riser_zc:.4f} 0 0 0</pose>"
                f"<geometry><box><size>0.0680 {fork_outer_w:.4f} {riser_h:.4f}</size></box></geometry>{mat_fork}</visual>"
            )
        else:
            z_mount = uz

        drop = z_mount - wr
        clear = z_mount - c.wheel_diam_m
        bearing_r = round(max(0.022, min(0.048, c.wheel_diam_m * 0.256)), 4)
        bearing_h = round(min(0.022, max(0.008, clear * 0.55)), 4)
        crown_h = round(min(0.014, max(0.006, clear * 0.35)), 4)
        crown_z = -(bearing_h + crown_h * 0.5)
        leg_top_z = crown_z
        leg_bot_z = -drop
        leg_dx = -c.trail_m
        leg_dz = leg_bot_z - leg_top_z
        leg_len = math.hypot(leg_dx, leg_dz)
        leg_mid_x = leg_dx * 0.5
        leg_mid_z = 0.5 * (leg_top_z + leg_bot_z)
        leg_pitch = math.atan2(c.trail_m, abs(leg_dz))
        sw_mass = round(max(0.25, min(1.2, 0.5 * (c.wheel_diam_m / 0.125))), 3)
        sw_ixx, sw_iyy, sw_izz = _box_inertia(sw_mass, 0.09, 0.065, max(0.05, drop))
        sx_fork = max(0.3, c.trail_m / _REF_FORK_TRAIL_M)
        sy_fork = fork_outer_w / _REF_FORK_OUTER_W_M
        sz_fork = drop / _REF_FORK_DROP_M
        wh_x = c.x_m - c.trail_m * math.cos(syaw)
        wh_y = c.y_m - c.trail_m * math.sin(syaw)

        parts.append(
            f"""      <link name="caster_{idx}_swivel">
        <pose>{c.x_m:.4f} {c.y_m:.4f} {z_mount:.4f} 0 0 {syaw:.5f}</pose>
        <inertial><pose>{-c.trail_m * 0.5:.4f} 0 {-drop * 0.45:.4f} 0 0 0</pose><mass>{sw_mass:.3f}</mass><inertia><ixx>{sw_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{sw_iyy:.6f}</iyy><iyz>0</iyz><izz>{sw_izz:.6f}</izz></inertia></inertial>
        <collision name="caster_{idx}_bearing_col"><pose>0 0 {-bearing_h * 0.5:.4f} 0 0 0</pose><geometry><cylinder><radius>{bearing_r:.4f}</radius><length>{bearing_h:.4f}</length></cylinder></geometry></collision>
        <collision name="caster_{idx}_crown_col"><pose>{-c.trail_m * 0.30:.4f} 0 {crown_z:.4f} 0 0 0</pose><geometry><box><size>{max(0.044, c.trail_m + 0.015):.4f} {fork_outer_w:.4f} {crown_h:.4f}</size></box></geometry></collision>
        <collision name="caster_{idx}_fork_leg_l_col"><pose>{leg_mid_x:.4f} {leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose><geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry></collision>
        <collision name="caster_{idx}_fork_leg_r_col"><pose>{leg_mid_x:.4f} {-leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose><geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry></collision>
        <visual name="caster_{idx}_fork_vis"><geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_fork.stl</uri><scale>{sx_fork:.4f} {sy_fork:.4f} {sz_fork:.4f}</scale></mesh></geometry>{mat_fork}</visual>
      </link>
      <joint name="caster_{idx}_swivel_joint" type="revolute">
        <parent>rack_frame_link</parent><child>caster_{idx}_swivel</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>0.08</damping><friction>0.02</friction></dynamics></axis>
      </joint>
      <link name="caster_{idx}_wheel">
        <pose>{wh_x:.4f} {wh_y:.4f} {wr:.4f} 0 0 {syaw:.5f}</pose>
        <inertial><mass>{wh_mass:.3f}</mass><inertia><ixx>{wh_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{wh_iyy:.6f}</iyy><iyz>0</iyz><izz>{wh_izz:.6f}</izz></inertia></inertial>
        <collision name="caster_{idx}_wheel_col">
          <pose>0 0 0 1.5707963 0 0</pose>
          <geometry><cylinder><radius>{wr:.4f}</radius><length>{ww:.4f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction><contact><ode><kp>500000.0</kp><kd>50.0</kd></ode></contact></surface>
        </collision>
        <visual name="caster_{idx}_tire_vis"><geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_tire.stl</uri><scale>{s_diam:.4f} {s_wid:.4f} {s_diam:.4f}</scale></mesh></geometry>{mat_tire}</visual>
        <visual name="caster_{idx}_hub_vis"><geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_hub.stl</uri><scale>{s_diam:.4f} {s_wid:.4f} {s_diam:.4f}</scale></mesh></geometry>{mat_hub}</visual>
      </link>
      <joint name="caster_{idx}_wheel_joint" type="revolute">
        <parent>caster_{idx}_swivel</parent><child>caster_{idx}_wheel</child>
        <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>0.01</damping><friction>0.01</friction></dynamics></axis>
      </joint>"""
        )

    return frame_cols, frame_vis, "\n".join(parts)


def render_catalog_model_xml(
    spec: CatalogRolltainerSpec,
    model_name: str = "rolltainer_0",
    cart_x_m: float = 1.500,
    cart_y_m: float = 0.000,
    cart_yaw_rad: float = math.pi / 2.0,
    caster_z_offset_m: float = 0.0,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    check_meshes: bool = True,
) -> str:
    """Render a dynamic <model> XML block for any CatalogRolltainerSpec."""
    for name, val in (("cart_x_m", cart_x_m), ("cart_y_m", cart_y_m), ("cart_yaw_rad", cart_yaw_rad), ("caster_z_offset_m", caster_z_offset_m)):
        _check_finite(name, val)
    if caster_z_offset_m < 0.0 or caster_z_offset_m > 0.5:
        raise ValueError(f"caster_z_offset_m={caster_z_offset_m} must lie in [0.0, 0.5]")
    yaws = resolve_swivel_yaws(
        swivel_yaws_rad=swivel_yaws_rad,
        swivel_pattern=swivel_pattern,
        swivel_seed=swivel_seed,
        length_nom_m=spec.wheel_rect_len_m,
        width_m=spec.wheel_rect_wid_m,
    )
    if check_meshes:
        verify_catalog_meshes_present()

    base_cols, base_vis = _render_base_xml(spec)
    side_cols, side_vis = _render_sides_xml(spec)
    c_cols, c_vis, casters_xml = _render_casters_xml(spec, yaws)

    caster_mass_est = sum(
        round(max(0.25, min(1.5, 0.5 * (c.wheel_diam_m / 0.125) ** 2)), 3)
        + (round(max(0.25, min(1.2, 0.5 * (c.wheel_diam_m / 0.125))), 3) if c.swivel else 0.0)
        for c in spec.casters
    )
    frame_mass = max(2.0, spec.total_mass_kg - caster_mass_est)
    body_h = max(0.05, spec.top_z_m - spec.underside_z_m)
    com_z = spec.underside_z_m + spec.base_thick_m * 0.5 + 0.30 * max(0.0, body_h - spec.base_thick_m)
    f_ixx, f_iyy, f_izz = _box_inertia(frame_mass, spec.outer_len_m, spec.outer_wid_m, body_h)

    frame_cols_xml = "\n".join(base_cols + side_cols + c_cols)
    frame_vis_xml = "\n".join(base_vis + side_vis + c_vis)
    return f"""    <!-- Dynamic catalog rolltainer ({spec.name} / {spec.catalog_id}; primitive collisions only). -->
    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{cart_x_m:.4f} {cart_y_m:.4f} {caster_z_offset_m:.4f} 0 0 {cart_yaw_rad:.7f}</pose>
      <link name="rack_frame_link">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <pose>0 0 {com_z:.4f} 0 0 0</pose>
          <mass>{frame_mass:.3f}</mass>
          <inertia><ixx>{f_ixx:.4f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{f_iyy:.4f}</iyy><iyz>0</iyz><izz>{f_izz:.4f}</izz></inertia>
        </inertial>
{frame_cols_xml}
{frame_vis_xml}
      </link>
{casters_xml}
    </model>"""


def _wrap_hall_world(
    header_label: str,
    models_xml: str,
    robot_spawn_xyz: tuple[float, float, float] = (0.0, 0.0, 0.02),
    robot_spawn_yaw_rad: float = 0.0,
    lift_height_m: float = 0.0,
) -> str:
    if len(robot_spawn_xyz) != 3 or any(not math.isfinite(float(v)) for v in robot_spawn_xyz):
        raise ValueError(f"robot_spawn_xyz={robot_spawn_xyz!r} must have 3 finite numbers")
    _check_finite("robot_spawn_yaw_rad", robot_spawn_yaw_rad)
    _check_finite("lift_height_m", lift_height_m)
    if lift_height_m < 0.0 or lift_height_m > DEFAULT_RIG.deck_stroke_m + 1e-9:
        raise ValueError(f"lift_height_m={lift_height_m} must lie in [0.0, {DEFAULT_RIG.deck_stroke_m:.3f}]")
    sx, sy, sz = (float(v) for v in robot_spawn_xyz)
    pose_comment = (
        f"<!-- rig_pose_spec: spawn_x={sx:.4f} spawn_y={sy:.4f} spawn_z={sz:.4f} "
        f"spawn_yaw={robot_spawn_yaw_rad:.6f} lift_height_m={lift_height_m:.4f} -->"
    )
    return f"""<?xml version="1.0"?>
<!-- Primitive-collision rolltainer pick room ({header_label}). -->
<sdf version="1.9">
  <world name="rolltainer_pick">
    {pose_comment}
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
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.62 0.62 0.62</ambient_light><background_color>0.88 0.90 0.93</background_color>
        <camera_pose>-1.8 -2.6 1.8 0 0.42 0.78</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="CameraTracking" name="Camera Tracking"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
      <plugin filename="WorldControl" name="World control"><play_pause>true</play_pause><step>true</step></plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar"><gz-gui><property type="string" key="state">docked</property></gz-gui></plugin>
      <plugin filename="Screenshot" name="Screenshot"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.88</diffuse><specular>0.22 0.22 0.22</specular><direction>-0.35 0.25 -0.90</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric 12 m x 10 m hall (inner walls x in [-3.90, +7.90], y in [-4.90, +4.90]). -->
    <model name="room_walls">
      <static>true</static>
      <link name="walls">
        <collision name="north_col"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="north_vis"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="south_col"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="south_vis"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="east_col"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="east_vis"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
        <collision name="west_col"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="west_vis"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric SLAM localization pillars well clear of the rolltainer bay. -->
    <model name="ref_pillar_ne"><static>true</static><pose>6.6 3.7 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry></collision><visual name="vis"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry><material><ambient>0.78 0.28 0.22 1</ambient><diffuse>0.78 0.28 0.22 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_se"><static>true</static><pose>5.8 -3.8 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.45 0.35 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.45 0.35 1.6</size></box></geometry><material><ambient>0.32 0.48 0.68 1</ambient><diffuse>0.32 0.48 0.68 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_nw"><static>true</static><pose>-2.7 3.4 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.35 0.55 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.35 0.55 1.6</size></box></geometry><material><ambient>0.46 0.62 0.44 1</ambient><diffuse>0.46 0.62 0.44 1</diffuse></material></visual></link></model>

{models_xml}
  </world>
</sdf>
"""


def render_catalog_world_sdf(
    spec: CatalogRolltainerSpec,
    cart_x_m: float = 1.500,
    cart_y_m: float = 0.000,
    cart_yaw_rad: float = math.pi / 2.0,
    caster_z_offset_m: float = 0.0,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    check_meshes: bool = True,
    robot_spawn_xyz: tuple[float, float, float] = (0.0, 0.0, 0.02),
    robot_spawn_yaw_rad: float = 0.0,
    lift_height_m: float = 0.0,
) -> str:
    """Wrap one catalog rolltainer preset in the asymmetric 12 x 10 m Gazebo Harmonic hall."""
    model_xml = render_catalog_model_xml(
        spec=spec,
        model_name="rolltainer_0",
        cart_x_m=cart_x_m,
        cart_y_m=cart_y_m,
        cart_yaw_rad=cart_yaw_rad,
        caster_z_offset_m=caster_z_offset_m,
        swivel_yaws_rad=swivel_yaws_rad,
        swivel_pattern=swivel_pattern,
        swivel_seed=swivel_seed,
        check_meshes=check_meshes,
    )
    return _wrap_hall_world(
        header_label=f"preset={spec.name}: {spec.description}",
        models_xml=model_xml,
        robot_spawn_xyz=robot_spawn_xyz,
        robot_spawn_yaw_rad=robot_spawn_yaw_rad,
        lift_height_m=lift_height_m,
    )


def render_parked_row_world_sdf(
    preset_names: tuple[str, ...] | list[str] = DEFAULT_PARKED_ROW,
    gap_m: float = DEFAULT_PARKED_ROW_GAP_M,
    row_x_m: float = 1.600,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    check_meshes: bool = True,
) -> str:
    """Render a parked row of mixed rolltainers standing gap_m apart along Y at x=row_x_m."""
    names = tuple(preset_names)
    if len(names) < 2:
        raise ValueError(f"parked row requires at least 2 presets (got {len(names)})")
    _check_finite("gap_m", gap_m)
    _check_finite("row_x_m", row_x_m)
    if gap_m < 0.05 or gap_m > 2.0:
        raise ValueError(f"gap_m={gap_m} must lie in [0.05, 2.0] m")

    lengths: list[float] = []
    for pname in names:
        if pname == "real_rack":
            lengths.append(DEFAULT_REAL_RACK.frame_len_m)
        else:
            lengths.append(get_catalog_preset(pname).outer_len_m)

    total_span = sum(lengths) + gap_m * (len(lengths) - 1)
    if total_span > 9.0:
        raise ValueError(f"parked row total span {total_span:.3f} m exceeds 9.0 m hall clearance")

    # Place rolltainers sequentially along Y, centered on the middle unit for odd counts.
    centers_y: list[float] = []
    cursor = 0.0
    for length in lengths:
        centers_y.append(cursor + length * 0.5)
        cursor += length + gap_m
    anchor = centers_y[len(names) // 2] if len(names) % 2 == 1 else (total_span * 0.5)
    centers_y = [cy - anchor for cy in centers_y]

    models: list[str] = []
    for idx, (pname, cy) in enumerate(zip(names, centers_y)):
        item_seed = (swivel_seed + idx) if swivel_seed is not None else None
        if pname == "real_rack":
            if check_meshes:
                verify_rack_meshes_present()
            xml = render_real_rack_model_xml(
                cart=DEFAULT_REAL_RACK,
                cart_x_m=row_x_m,
                cart_y_m=cy,
                cart_yaw_rad=math.pi / 2.0,
                swivel_pattern=swivel_pattern,
                swivel_seed=item_seed,
                check_meshes=check_meshes,
            ).replace('<model name="rolltainer_0">', f'<model name="rolltainer_{idx}">', 1)
        else:
            spec = get_catalog_preset(pname)
            xml = render_catalog_model_xml(
                spec=spec,
                model_name=f"rolltainer_{idx}",
                cart_x_m=row_x_m,
                cart_y_m=cy,
                cart_yaw_rad=math.pi / 2.0,
                swivel_pattern=swivel_pattern,
                swivel_seed=item_seed,
                check_meshes=check_meshes,
            )
        models.append(xml)

    label = f"parked_row={','.join(names)} gap_m={gap_m:.3f}"
    return _wrap_hall_world(header_label=label, models_xml="\n\n".join(models))
