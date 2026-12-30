#!/usr/bin/env python3
"""Deterministic generator for Wave-2 realism test worlds in robot-gz-sim (2026-12-30).

Zero external dependencies (Python stdlib only). Generates three primitive-only SDF
worlds plus companion JSON route/metadata descriptors:

  1. worlds/human_interaction/smart_cart_1230_glass_corridor.{sdf,_route.json}
     - Ordinary Smart-Cart worker-following corridor (1.2 m/s worker, >= 3.1 m clear
       aisle, unique non-repeating wall/pillar geometry so SLAM does not alias).
     - Visual-only translucent tinted glass partitions & glass sliding doors
       (alpha 0.28..0.30, ZERO collision so LiDAR rays pass straight through to real
       furnished rooms/lobby behind the glass), flanked by solid 0.08 m metal mullions.
     - Dark / shiny low-remission wall panels & cabinets named with `dark`/`black`/`rubber`
       tokens matching `SweptLidarRaycaster`'s `dark|black|rubber|tire|mat` pattern.
     - Realistic lit industrial ceiling + irregular retro-reflective ceiling blobs.

  2. worlds/warehouse/floor_slope_and_seams_1230.{sdf,_meta.json}
     - Multi-robot warehouse test loop suitable for BOTH Smart-Cart and Lifter:
       flat start spawn zone -> 0.5 deg longitudinal gentle ramp UP -> flat upper deck
       (z = 0.0480 m) with 3 beveled 3.5..4.5 mm metal expansion-joint seams -> 0.8 deg
       gentle cross-slope section (snag-free < 1 mm transition strips) -> 0.5 deg ramp
       DOWN -> flat east/north/west return loop.
     - Strictly `<box>` floor primitives under `floor_`-prefixed models so
       `ContactMonitorPlugin` recognizes floor rolling contact and `check_world_primitives.py`
       passes with zero meshes.

  3. worlds/human_interaction/smart_cart_1230_glare_and_doorway_light.{sdf,_route.json}
     - Ordinary Smart-Cart worker-following corridor (1.2 m/s worker, >= 3.4 m clear
       aisle, unique non-repeating geometry) combining:
       * Visual-only bright overhead ceiling glare troffers (`render_ceiling_glare_panels_xml`,
         zero collisions, disjoint from ceiling blobs) + controlled sparse-marker dead zone
         (`< 3` blobs visible in upward ceiling camera FOV over a ~5.5 m aisle segment).
       * Dim indoor corridor ambient (0.28) transitioning past a sunlit open doorway &
         large bright backlit window bay with strong directional sun, localized doorway/window
         lights, and reflective sunlit exterior apron, then back into shade.
       * 3 subtle 3.5 mm beveled floor expansion-joint seams along the corridor.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

import ceiling_blobs_lib as cbl  # noqa: E402
import floor_surface_lib as fsl  # noqa: E402
import worker_follow_realistic_scenes as rwf  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
HUMAN_DIR_DEFAULT = REPO_ROOT / "worlds" / "human_interaction"
WAREHOUSE_DIR_DEFAULT = REPO_ROOT / "worlds" / "warehouse"

CEILING_Z_M = 3.85
WALL_H_M = 3.85
WALL_T_M = 0.20


def _solid_box_parts(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    *,
    yaw: float = 0.0,
    specular: str = "0.10 0.10 0.10 1",
    roughness: float | None = None,
    metalness: float | None = None,
    emissive: str | None = None,
    cast_shadows: bool = True,
    col_name: str | None = None,
) -> str:
    cname = col_name or f"{name}_col"
    pbr = ""
    if roughness is not None or metalness is not None:
        r_val = 0.65 if roughness is None else float(roughness)
        m_val = 0.05 if metalness is None else float(metalness)
        pbr = f"<pbr><metal><roughness>{r_val:.2f}</roughness><metalness>{m_val:.2f}</metalness></metal></pbr>"
    em_xml = f"<emissive>{emissive}</emissive>" if emissive else ""
    sh_xml = "<cast_shadows>true</cast_shadows>" if cast_shadows else "<cast_shadows>false</cast_shadows>"
    pose = f"{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.6f}"
    size = f"{sx:.4f} {sy:.4f} {sz:.4f}"
    return (
        f'        <collision name="{cname}">\n'
        f"          <pose>{pose}</pose>\n"
        f"          <geometry><box><size>{size}</size></box></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          {sh_xml}\n"
        f"          <pose>{pose}</pose>\n"
        f"          <geometry><box><size>{size}</size></box></geometry>\n"
        f"          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
        f"<specular>{specular}</specular>{em_xml}{pbr}</material>\n"
        f"        </visual>"
    )


def _visual_box_part(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    *,
    yaw: float = 0.0,
    specular: str = "0.10 0.10 0.10 1",
    emissive: str | None = None,
    roughness: float | None = None,
    metalness: float | None = None,
    cast_shadows: bool = False,
) -> str:
    pbr = ""
    if roughness is not None or metalness is not None:
        r_val = 0.50 if roughness is None else float(roughness)
        m_val = 0.05 if metalness is None else float(metalness)
        pbr = f"<pbr><metal><roughness>{r_val:.2f}</roughness><metalness>{m_val:.2f}</metalness></metal></pbr>"
    em_xml = f"<emissive>{emissive}</emissive>" if emissive else ""
    sh_xml = "<cast_shadows>true</cast_shadows>" if cast_shadows else "<cast_shadows>false</cast_shadows>"
    pose = f"{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.6f}"
    size = f"{sx:.4f} {sy:.4f} {sz:.4f}"
    return (
        f'        <visual name="{name}">\n'
        f"          {sh_xml}\n"
        f"          <pose>{pose}</pose>\n"
        f"          <geometry><box><size>{size}</size></box></geometry>\n"
        f"          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
        f"<specular>{specular}</specular>{em_xml}{pbr}</material>\n"
        f"        </visual>"
    )


def _solid_cyl_parts(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
    rgba: str,
    *,
    cast_shadows: bool = True,
) -> str:
    sh_xml = "<cast_shadows>true</cast_shadows>" if cast_shadows else "<cast_shadows>false</cast_shadows>"
    pose = f"{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0"
    return (
        f'        <collision name="{name}_col">\n'
        f"          <pose>{pose}</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          {sh_xml}\n"
        f"          <pose>{pose}</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>\n"
        f"          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
        f"<specular>0.12 0.12 0.12 1</specular></material>\n"
        f"        </visual>"
    )


def _static_model(model_name: str, link_name: str, parts: list[str]) -> str:
    return (
        f'    <model name="{model_name}">\n'
        f"      <static>true</static>\n"
        f'      <link name="{link_name}">\n'
        + "\n".join(parts)
        + "\n      </link>\n"
        f"    </model>"
    )


def _ground_plane_xml(size_xy: float = 90.0, mu: float = 1.10, rgba: str = "0.42 0.44 0.47 1") -> str:
    return f"""    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{size_xy:.1f} {size_xy:.1f}</size></plane></geometry>
          <surface><friction><ode><mu>{mu:.2f}</mu><mu2>{mu:.2f}</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{size_xy:.1f} {size_xy:.1f}</size></plane></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>"""


# ---------------------------------------------------------------------------
# World 1 (Item 5): Glass partitions, sliding glass doors & low-remission dark corridor
# ---------------------------------------------------------------------------

def build_glass_corridor_world() -> tuple[str, dict[str, Any]]:
    """Build `smart_cart_1230_glass_corridor` (ordinary Smart-Cart person-following world)."""
    world_name = "smart_cart_1230_glass_corridor"
    wall_rgba = "0.74 0.76 0.79 1"
    dado_rgba = "0.52 0.55 0.59 1"
    frame_rgba = "0.28 0.31 0.35 1"
    wood_rgba = "0.56 0.42 0.28 1"
    office_wall_rgba = "0.80 0.82 0.84 1"
    lobby_wall_rgba = "0.84 0.83 0.79 1"
    dark_gloss_rgba = "0.05 0.05 0.06 1"
    dark_matte_rgba = "0.08 0.08 0.09 1"
    glass_north_rgba = "0.66 0.84 0.90 0.28"
    glass_south_rgba = "0.72 0.88 0.94 0.30"

    hz = 0.5 * WALL_H_M
    wall_parts: list[str] = []

    # West end wall and East end wall (x = -3.5 and x = +23.5, spanning main corridor y in [-2.0, 2.0])
    wall_parts.append(_solid_box_parts("wall_west", -3.60, 0.0, hz, WALL_T_M, 4.40, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_east", 23.60, 0.0, hz, WALL_T_M, 4.40, WALL_H_M, wall_rgba))

    # Zone 1 (x in [-3.5, 4.0]): solid entry corridor with asymmetric pilaster + south alcove
    wall_parts.append(_solid_box_parts("wall_n_entry", 0.25, 2.10, hz, 7.50, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("pilaster_n_entry", 1.40, 1.88, hz, 0.36, 0.24, WALL_H_M, dado_rgba))
    wall_parts.append(_solid_box_parts("wall_s_entry_w", -1.50, -2.10, hz, 4.00, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_s_entry_e", 4.15, -2.10, hz, 2.90, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("alcove_s_back", 1.60, -3.30, hz, 2.40, WALL_T_M, WALL_H_M, dado_rgba))
    wall_parts.append(_solid_box_parts("alcove_s_w", 0.50, -2.70, hz, WALL_T_M, 1.20, WALL_H_M, dado_rgba))
    wall_parts.append(_solid_box_parts("alcove_s_e", 2.70, -2.70, hz, WALL_T_M, 1.20, WALL_H_M, dado_rgba))
    wall_parts.append(_solid_box_parts("pilaster_s_4p8", 4.80, -1.86, hz, 0.36, 0.28, WALL_H_M, dado_rgba))

    # Zone 4 (x in [19.5, 23.5]): solid exit bay with asymmetric northeast niche box
    wall_parts.append(_solid_box_parts("wall_n_exit", 21.50, 2.10, hz, 4.00, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_s_exit", 21.50, -2.10, hz, 4.00, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("end_bay_crate_ne", 22.40, 1.45, 1.00, 1.10, 0.90, 2.00, dado_rgba))
    # Contrasting light-grey structural pillar inside Zone 3 (breaks symmetry for SLAM)
    wall_parts.append(_solid_box_parts("corridor_pillar_s_contrast", 15.30, -1.78, hz, 0.38, 0.38, WALL_H_M, wall_rgba))

    # Back rooms visible behind the north glass office partition (y in [2.0, 6.0], x in [4.0, 12.5])
    office_parts: list[str] = [
        _solid_box_parts("office_back_wall_n", 8.25, 6.05, hz, 8.70, WALL_T_M, WALL_H_M, office_wall_rgba),
        _solid_box_parts("office_div_w", 3.95, 4.05, hz, WALL_T_M, 4.10, WALL_H_M, office_wall_rgba),
        _solid_box_parts("office_div_e", 12.55, 4.05, hz, WALL_T_M, 4.10, WALL_H_M, office_wall_rgba),
        # Conference table with 4 physical legs (2D LiDAR at z=0.135 m sees legs behind glass!)
        _solid_box_parts("office_table_top", 7.30, 4.10, 0.74, 2.50, 1.10, 0.06, wood_rgba),
        _solid_box_parts("office_table_leg_sw", 6.18, 3.65, 0.36, 0.08, 0.08, 0.72, frame_rgba),
        _solid_box_parts("office_table_leg_se", 8.42, 3.65, 0.36, 0.08, 0.08, 0.72, frame_rgba),
        _solid_box_parts("office_table_leg_nw", 6.18, 4.55, 0.36, 0.08, 0.08, 0.72, frame_rgba),
        _solid_box_parts("office_table_leg_ne", 8.42, 4.55, 0.36, 0.08, 0.08, 0.72, frame_rgba),
        # Credenza & bookshelf against office back wall + cylindrical column
        _solid_box_parts("office_credenza", 10.70, 5.45, 0.65, 2.20, 0.56, 1.30, wood_rgba),
        _solid_box_parts("office_bookshelf", 4.65, 5.45, 1.05, 0.90, 0.50, 2.10, dado_rgba),
        _solid_cyl_parts("office_planter_col", 5.20, 3.45, 0.60, 0.24, 1.20, "0.28 0.50 0.30 1"),
    ]

    # Sunlit foyer / lobby visible behind the south glass sliding doors (y in [-6.0, -2.0], x in [5.6, 11.6])
    lobby_parts: list[str] = [
        _solid_box_parts("lobby_back_wall_s", 8.60, -6.05, hz, 6.20, WALL_T_M, WALL_H_M, lobby_wall_rgba),
        _solid_box_parts("lobby_div_w", 5.55, -4.05, hz, WALL_T_M, 4.10, WALL_H_M, lobby_wall_rgba),
        _solid_box_parts("lobby_div_e", 11.65, -4.05, hz, WALL_T_M, 4.10, WALL_H_M, lobby_wall_rgba),
        _solid_box_parts("lobby_reception_desk", 8.50, -4.35, 0.52, 2.30, 0.72, 1.04, wood_rgba),
        _solid_cyl_parts("lobby_pillar_w", 6.55, -3.70, hz, 0.22, WALL_H_M, lobby_wall_rgba),
        _solid_box_parts("lobby_pillar_e", 10.65, -4.60, hz, 0.44, 0.44, WALL_H_M, lobby_wall_rgba),
    ]

    # Solid anodized aluminum mullions & jambs framing the glass partitions and sliding doors (0.08 m wide)
    north_mullion_xs = (4.00, 6.00, 8.30, 10.10, 12.50)
    south_mullion_xs = (5.60, 7.30, 9.70, 11.60)
    mullion_parts: list[str] = []
    for idx, mx in enumerate(north_mullion_xs, start=1):
        mullion_parts.append(
            _solid_box_parts(
                f"glass_mullion_n_{idx}", mx, 2.00, hz, 0.08, 0.08, WALL_H_M, frame_rgba,
                specular="0.45 0.48 0.52 1", roughness=0.32, metalness=0.70,
            )
        )
    # Transom header above north glass (z in [3.05, 3.85], clear of 2D LiDAR plane)
    mullion_parts.append(
        _solid_box_parts("glass_header_n", 8.25, 2.00, 3.45, 8.58, 0.10, 0.80, frame_rgba, roughness=0.35, metalness=0.65)
    )
    for idx, mx in enumerate(south_mullion_xs, start=1):
        mullion_parts.append(
            _solid_box_parts(
                f"glass_jamb_s_{idx}", mx, -2.00, hz, 0.08, 0.10, WALL_H_M, frame_rgba,
                specular="0.45 0.48 0.52 1", roughness=0.32, metalness=0.70,
            )
        )
    mullion_parts.append(
        _solid_box_parts("glass_header_s", 8.60, -2.00, 3.40, 6.08, 0.12, 0.90, frame_rgba, roughness=0.35, metalness=0.65)
    )

    # Physically solid, LiDAR-transparent translucent tinted glass panes:
    # `<collision name="*glass_pane*">` blocks robot chassis & triggers ContactMonitor on impact,
    # while SweptLidarWorldCache and generate_world_map.py treat `glass_pane` colliders as
    # optically transparent so 2D LiDAR rays pass straight through to solid mullions & rooms behind.
    north_glass_bays = ((4.04, 5.96), (6.04, 8.26), (8.34, 10.06), (10.14, 12.46))
    south_glass_bays = (
        ("sidelite_w", 5.64, 7.26, -2.00),
        ("sliding_leaf_w", 7.34, 8.50, -2.015),
        ("sliding_leaf_e", 8.50, 9.66, -1.985),
        ("sidelite_e", 9.74, 11.56, -2.00),
    )
    glass_vis_parts: list[str] = []
    for idx, (xa, xb) in enumerate(north_glass_bays, start=1):
        glass_vis_parts.append(
            _solid_box_parts(
                f"glass_pane_n_{idx}", 0.5 * (xa + xb), 2.00, 1.525, xb - xa, 0.016, 3.05,
                glass_north_rgba, specular="0.88 0.94 0.98 0.35", roughness=0.05, metalness=0.12,
                col_name=f"glass_pane_n_{idx}_col",
            ).replace(
                f'<visual name="glass_pane_n_{idx}_vis">',
                f'<visual name="glass_pane_n_{idx}_vis"><cast_shadows>false</cast_shadows>',
            )
        )
    for tag, xa, xb, gy in south_glass_bays:
        glass_vis_parts.append(
            _solid_box_parts(
                f"glass_pane_door_{tag}", 0.5 * (xa + xb), gy, 1.475, xb - xa, 0.016, 2.95,
                glass_south_rgba, specular="0.90 0.95 1.00 0.35", roughness=0.05, metalness=0.14,
                col_name=f"glass_pane_door_{tag}_col",
            ).replace(
                f'<visual name="glass_pane_door_{tag}_vis">',
                f'<visual name="glass_pane_door_{tag}_vis"><cast_shadows>false</cast_shadows>',
            )
        )
    # Visual-only chrome sliding door handles on the two center door leaves
    glass_vis_parts.append(
        _visual_box_part("sliding_handle_w_vis", 8.42, -1.97, 1.05, 0.03, 0.05, 0.45, frame_rgba, roughness=0.25, metalness=0.80)
    )
    glass_vis_parts.append(
        _visual_box_part("sliding_handle_e_vis", 8.58, -1.94, 1.05, 0.03, 0.05, 0.45, frame_rgba, roughness=0.25, metalness=0.80)
    )

    # Zone 3: Low-remission dark / shiny panels & cabinets
    # Model and collision names contain `dark` / `black` / `rubber` matching
    # SweptLidarRaycaster's `dark|black|rubber|tire|mat` pattern on all robot URDFs.
    low_rem_parts: list[str] = [
        _solid_box_parts(
            "dark_black_wall_panel_n1", 14.15, 2.10, hz, 3.30, WALL_T_M, WALL_H_M, dark_gloss_rgba,
            specular="0.78 0.80 0.84 1", roughness=0.14, metalness=0.35, col_name="dark_black_wall_panel_n1_col",
        ),
        _solid_box_parts(
            "black_cabinet_n1", 14.20, 1.79, 0.925, 1.45, 0.42, 1.85, dark_gloss_rgba,
            specular="0.82 0.84 0.88 1", roughness=0.12, metalness=0.45, col_name="black_cabinet_n1_col",
        ),
        _solid_box_parts(
            "dark_black_wall_panel_n2", 17.65, 2.10, hz, 3.70, WALL_T_M, WALL_H_M, dark_matte_rgba,
            specular="0.30 0.32 0.35 1", roughness=0.52, metalness=0.15, col_name="dark_black_wall_panel_n2_col",
        ),
        _solid_box_parts(
            "black_cabinet_n2", 17.80, 1.79, 0.925, 1.75, 0.42, 1.85, dark_gloss_rgba,
            specular="0.80 0.82 0.86 1", roughness=0.14, metalness=0.42, col_name="black_cabinet_n2_col",
        ),
        _solid_box_parts(
            "dark_rubber_wall_s1", 13.55, -2.10, hz, 3.90, WALL_T_M, WALL_H_M, dark_matte_rgba,
            specular="0.22 0.22 0.24 1", roughness=0.68, metalness=0.05, col_name="dark_rubber_wall_s1_col",
        ),
        _solid_box_parts(
            "black_switchgear_s1", 13.30, -1.79, 1.00, 1.50, 0.42, 2.00, dark_gloss_rgba,
            specular="0.84 0.86 0.90 1", roughness=0.12, metalness=0.50, col_name="black_switchgear_s1_col",
        ),
        _solid_box_parts(
            "dark_black_wall_panel_s2", 17.50, -2.10, hz, 4.00, WALL_T_M, WALL_H_M, dark_gloss_rgba,
            specular="0.76 0.78 0.82 1", roughness=0.15, metalness=0.35, col_name="dark_black_wall_panel_s2_col",
        ),
        _solid_box_parts(
            "black_cabinet_s2", 17.50, -1.81, 0.85, 1.30, 0.38, 1.70, dark_matte_rgba,
            specular="0.45 0.48 0.52 1", roughness=0.25, metalness=0.30, col_name="black_cabinet_s2_col",
        ),
    ]

    # Ceiling & irregular retro-reflective ceiling blobs over the drivable corridor
    ceiling_xml = cbl.render_warehouse_ceiling_xml(
        -4.0, 24.0, -6.4, 6.4, CEILING_Z_M,
        ambient_rgba=cbl.REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=cbl.REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs = cbl.generate_sparse_ceiling_blobs(
        -3.5, 23.5, -2.2, 2.2, CEILING_Z_M,
        seed=12306, min_dist_m=0.95, margin_m=0.35, fill_ratio=0.50,
    )
    blobs_xml = cbl.render_ceiling_blobs_xml(blobs)

    # Tracked worker walking at 1.20 m/s through glass partition, sliding doors, and dark cabinet corridor
    worker_wps = (
        (1.80, 0.00, 0.0, rwf.LOCK_DWELL_S, 1.20),
        (5.50, 0.35, 0.0, 0.0, 1.20),
        (9.50, -0.35, 0.0, 0.0, 1.20),
        (14.50, 0.30, 0.0, 0.0, 1.20),
        (18.50, -0.20, 0.0, 0.0, 1.20),
        (20.50, 0.00, 0.0, rwf.FINAL_DWELL_S, 1.20),
    )
    worker_xml = rwf._render_realistic_person_xml(
        "tracked_worker",
        (1.80, 0.00, 0.0, 0.0),
        worker_wps,
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="worker",
        truth_role="target",
        corner_radius_m=0.80,
        accel_mps2=2.0,
        decel_mps2=2.0,
    )

    body_models = "\n\n".join(
        [
            _static_model("corridor_walls", "walls", wall_parts),
            _static_model("north_office_behind_glass", "office", office_parts),
            _static_model("south_lobby_behind_glass", "lobby", lobby_parts),
            _static_model("glass_metal_mullions", "mullions", mullion_parts),
            _static_model("glass_partitions_and_doors", "glass_panes", glass_vis_parts),
            _static_model("dark_low_remission_panels_and_cabinets", "dark_panels", low_rem_parts),
            worker_xml,
        ]
    )

    lights_xml = "\n".join(
        f"""    <light type="point" name="corridor_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.60 0 0 0</pose>
      <diffuse>{diff}</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <attenuation><range>18</range><constant>0.42</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly, diff) in enumerate(
            [
                (0.5, 0.0, "0.48 0.49 0.52 1"),
                (8.5, 0.0, "0.52 0.55 0.58 1"),
                (8.5, 4.0, "0.62 0.64 0.66 1"),
                (8.5, -4.0, "0.78 0.80 0.76 1"),
                (16.0, 0.0, "0.46 0.47 0.50 1"),
                (21.5, 0.0, "0.48 0.49 0.52 1"),
            ],
            start=1,
        )
    )

    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/wave2_realism_worlds_1230_gen.py ({world_name}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>

    <scene>
      <ambient>0.52 0.54 0.56 1</ambient>
      <background>0.46 0.50 0.54 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>8 0 14 0 0 0</pose>
      <diffuse>0.72 0.73 0.74 1</diffuse>
      <specular>0.16 0.16 0.16 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{lights_xml}

{_ground_plane_xml()}

{ceiling_xml}

{blobs_xml}

{body_models}
  </world>
</sdf>
"""

    route = {
        "world": world_name,
        "category": "ordinary_pass_mark",
        "pass_mark": True,
        "provenance": "Wave-2 realism corridor: physically solid, LiDAR-transparent translucent glass partitions & sliding doors (`glass_pane` colliders) with solid metal mullions + dark/black low-remission cabinets",
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "clear_aisle_min_width_m": 3.16,
        "worker_start_xy": [1.8, 0.0],
        "worker_speed_mps": 1.20,
        "worker_waypoints_xy": [[wp[0], wp[1]] for wp in worker_wps],
        "ceiling_blobs": len(blobs),
        "glass_zones": [
            {
                "name": "north_office_glass_partition",
                "x_range_m": [4.0, 12.5],
                "y_m": 2.0,
                "alpha": 0.28,
                "lidar_transparent_solid_glass": True,
                "mullion_xs_m": list(north_mullion_xs),
                "mullion_width_m": 0.08,
                "backdrop_room_y_range_m": [2.0, 6.0],
            },
            {
                "name": "south_glass_sliding_doors",
                "x_range_m": [5.6, 11.6],
                "y_m": -2.0,
                "alpha": 0.30,
                "lidar_transparent_solid_glass": True,
                "mullion_xs_m": list(south_mullion_xs),
                "mullion_width_m": 0.08,
                "backdrop_room_y_range_m": [-6.0, -2.0],
            },
        ],
        "low_remission_zones": [
            {
                "name": "north_dark_panels_and_cabinets",
                "x_range_m": [12.5, 19.5],
                "y_range_m": [1.58, 2.20],
                "swept_lidar_pattern_tokens": ["dark", "black"],
            },
            {
                "name": "south_dark_rubber_and_switchgear",
                "x_range_m": [11.6, 19.5],
                "y_range_m": [-2.20, -1.58],
                "swept_lidar_pattern_tokens": ["dark", "black", "rubber"],
            },
        ],
        "truth_note": rwf.TRUTH_NOTE,
    }
    return sdf, route


# ---------------------------------------------------------------------------
# World 2 (Item 6): Floor slope (0.5 deg ramp + 0.8 deg cross-slope) & beveled expansion seams
# ---------------------------------------------------------------------------

def build_floor_slope_and_seams_world() -> tuple[str, dict[str, Any]]:
    """Build `floor_slope_and_seams_1230` (multi-robot warehouse loop for Smart-Cart & Lifter)."""
    world_name = "floor_slope_and_seams_1230"
    hx_min, hx_max = -16.0, 22.0
    hy_min, hy_max = -9.0, 9.0
    lane_y_center = -4.50
    deck_width_y = 5.00
    ramp_deg = 0.50
    cross_deg = 0.80
    ramp_rad = math.radians(ramp_deg)
    cross_rad = math.radians(cross_deg)

    # South test lane floor profile along X:
    #   [-15.5, -10.0]: flat ground_plane spawn apron (z = 0.0000 m)
    #   [-10.0,  -4.5]: 0.5 deg ramp UP (dx = 5.5 m -> z = 0.04800 m)
    #   [ -4.5,  +1.5]: flat upper deck (z = 0.04800 m) with 3 beveled expansion-joint seams
    #   [ +1.5,  +3.6]: cross-slope twist-in (0.0 -> +0.8 deg roll, < 1 mm edge step)
    #   [ +3.6,  +7.4]: steady +0.8 deg cross-slope slab (z in [0.0131, 0.0829] m, strictly > 0 & < 0.120 m)
    #   [ +7.4,  +9.5]: cross-slope twist-out (+0.8 -> 0.0 deg roll, < 1 mm edge step)
    #   [ +9.5, +15.0]: 0.5 deg ramp DOWN (dx = 5.5 m -> z = 0.0000 m)
    #   [+15.0, +21.5]: flat east turnaround apron -> north flat return lane (y = +4.5 m) -> west apron
    ramp_dx = 5.50
    upper_deck_z_m = round(ramp_dx * math.tan(ramp_rad), 6)

    slabs: list[fsl.FloorSlabSpec] = []
    slabs.append(
        fsl.make_longitudinal_ramp_slab(
            "floor_ramp_up_0p5deg", -10.0, -4.5, lane_y_center, deck_width_y, 0.0, upper_deck_z_m,
        )
    )
    slabs.append(
        fsl.make_flat_floor_slab(
            "floor_upper_deck_flat", -4.5, 1.5, lane_y_center, deck_width_y, upper_deck_z_m,
        )
    )
    slabs.extend(
        fsl.build_cross_slope_transition_slabs(
            "floor_cross_twist_in", 1.5, 3.6, lane_y_center, deck_width_y, upper_deck_z_m,
            0.0, cross_rad, max_edge_step_m=0.00085,
        )
    )
    slabs.append(
        fsl.make_cross_slope_slab(
            "floor_cross_slope_0p8deg", 3.6, 7.4, lane_y_center, deck_width_y, upper_deck_z_m, cross_rad,
        )
    )
    slabs.extend(
        fsl.build_cross_slope_transition_slabs(
            "floor_cross_twist_out", 7.4, 9.5, lane_y_center, deck_width_y, upper_deck_z_m,
            cross_rad, 0.0, max_edge_step_m=0.00085,
        )
    )
    slabs.append(
        fsl.make_longitudinal_ramp_slab(
            "floor_ramp_down_0p5deg", 9.5, 15.0, lane_y_center, deck_width_y, upper_deck_z_m, 0.0,
        )
    )

    seams = [
        fsl.ExpansionSeamSpec(
            "floor_seam_1", -3.00, lane_y_center, span_m=4.80,
            base_z_m=upper_deck_z_m, height_m=0.0035, total_width_m=0.060, crown_width_m=0.024, mu=0.65, mu2=0.65,
        ),
        fsl.ExpansionSeamSpec(
            "floor_seam_2", -1.50, lane_y_center, span_m=4.80,
            base_z_m=upper_deck_z_m, height_m=0.0040, total_width_m=0.060, crown_width_m=0.024, mu=0.65, mu2=0.65,
        ),
        fsl.ExpansionSeamSpec(
            "floor_seam_3", 0.00, lane_y_center, span_m=4.80,
            base_z_m=upper_deck_z_m, height_m=0.0045, total_width_m=0.060, crown_width_m=0.024, mu=0.65, mu2=0.65,
        ),
    ]

    slabs_xml = fsl.render_floor_slabs_xml(slabs, model_name="floor_slope_slabs")
    seams_xml = fsl.render_expansion_seam_xml(seams, model_name="floor_expansion_seams")

    # Visual-only yellow safety lane stripes along north/south return lane & zone indicators
    lane_stripe_rgba = "0.90 0.74 0.12 1"
    markings_parts = [
        _visual_box_part("return_lane_line_s", 3.0, 2.50, 0.001, 28.0, 0.08, 0.002, lane_stripe_rgba),
        _visual_box_part("return_lane_line_n", 3.0, 6.50, 0.001, 28.0, 0.08, 0.002, lane_stripe_rgba),
        _visual_box_part("start_pad_line_n", -12.8, -2.50, 0.001, 5.2, 0.08, 0.002, lane_stripe_rgba),
        _visual_box_part("start_pad_line_s", -12.8, -6.50, 0.001, 5.2, 0.08, 0.002, lane_stripe_rgba),
        _visual_box_part("deck_line_n", -1.5, -2.50, upper_deck_z_m + 0.001, 6.0, 0.08, 0.002, lane_stripe_rgba),
        _visual_box_part("deck_line_s", -1.5, -6.50, upper_deck_z_m + 0.001, 6.0, 0.08, 0.002, lane_stripe_rgba),
    ]

    # Perimeter walls + unique non-repeating asymmetric buttresses, central island racks & pillars
    hz = 0.5 * WALL_H_M
    wall_rgba = "0.74 0.76 0.79 1"
    pillar_rgba = "0.42 0.46 0.50 1"
    rack_rgba = "0.20 0.36 0.58 1"
    crate_rgba = "0.64 0.48 0.28 1"

    wall_parts = [
        _solid_box_parts("wall_north", 3.0, hy_max + 0.5 * WALL_T_M, hz, (hx_max - hx_min) + 2.0 * WALL_T_M, WALL_T_M, WALL_H_M, wall_rgba),
        _solid_box_parts("wall_south", 3.0, hy_min - 0.5 * WALL_T_M, hz, (hx_max - hx_min) + 2.0 * WALL_T_M, WALL_T_M, WALL_H_M, wall_rgba),
        _solid_box_parts("wall_west", hx_min - 0.5 * WALL_T_M, 0.0, hz, WALL_T_M, (hy_max - hy_min) + 2.0 * WALL_T_M, WALL_H_M, wall_rgba),
        _solid_box_parts("wall_east", hx_max + 0.5 * WALL_T_M, 0.0, hz, WALL_T_M, (hy_max - hy_min) + 2.0 * WALL_T_M, WALL_H_M, wall_rgba),
        # Asymmetric wall pilasters (non-repeating spacing for SLAM uniqueness)
        _solid_box_parts("pilaster_w_1", -15.65, 1.40, hz, 0.70, 0.90, WALL_H_M, pillar_rgba),
        _solid_box_parts("pilaster_e_1", 21.60, -1.80, hz, 0.80, 1.10, WALL_H_M, pillar_rgba),
        _solid_box_parts("pilaster_e_2", 21.70, 5.20, hz, 0.60, 0.70, WALL_H_M, pillar_rgba),
    ]

    # Central spine island (x in [-8.5, +13.5], y in [-1.5, +1.5], strictly outside south slab y in [-7.0, -2.0])
    fixture_parts = [
        _solid_box_parts("island_rack_1", -7.0, 0.25, 1.15, 2.80, 1.30, 2.30, rack_rgba),
        _solid_cyl_parts("island_pillar_1", -4.6, -0.75, hz, 0.28, WALL_H_M, pillar_rgba),
        _solid_box_parts("island_crate_1", -2.5, 0.40, 0.65, 1.60, 1.15, 1.30, crate_rgba, yaw=0.14),
        _solid_box_parts("island_rack_2", 1.0, -0.20, 1.15, 3.10, 1.25, 2.30, rack_rgba),
        _solid_cyl_parts("island_pillar_2", 4.1, 0.80, hz, 0.30, WALL_H_M, pillar_rgba),
        _solid_box_parts("island_rack_3", 7.4, -0.15, 1.15, 3.40, 1.20, 2.30, rack_rgba),
        _solid_box_parts("island_crate_2", 10.6, 0.35, 0.60, 1.40, 1.10, 1.20, crate_rgba, yaw=-0.18),
        _solid_box_parts("island_pillar_3", 12.8, -0.45, hz, 0.55, 0.65, WALL_H_M, pillar_rgba),
        # South outer perimeter racks/pilasters (strictly south of y = -7.2 m, clear of slab edge y = -7.0 m)
        _solid_box_parts("south_rack_w", -11.5, -8.25, 1.10, 3.20, 1.10, 2.20, rack_rgba),
        _solid_box_parts("south_crate_mid", -3.8, -8.20, 0.65, 2.10, 1.10, 1.30, crate_rgba),
        _solid_cyl_parts("south_pillar_mid", 2.4, -8.15, hz, 0.26, WALL_H_M, pillar_rgba),
        _solid_box_parts("south_rack_e", 8.8, -8.25, 1.10, 4.20, 1.10, 2.20, rack_rgba),
        _solid_box_parts("south_crate_far_e", 16.4, -8.15, 0.70, 2.40, 1.10, 1.40, crate_rgba),
        # North outer perimeter racks/pilasters (strictly north of y = +7.2 m, clear of return lane y in [2.5, 6.5])
        _solid_box_parts("north_rack_w", -9.2, 8.20, 1.10, 3.60, 1.10, 2.20, rack_rgba),
        _solid_cyl_parts("north_pillar_w", -4.1, 8.10, hz, 0.28, WALL_H_M, pillar_rgba),
        _solid_box_parts("north_rack_mid", 0.6, 8.20, 1.10, 2.90, 1.10, 2.20, rack_rgba),
        _solid_box_parts("north_crate_mid", 6.2, 8.15, 0.65, 2.30, 1.10, 1.30, crate_rgba),
        _solid_box_parts("north_rack_e", 13.8, 8.20, 1.10, 4.40, 1.10, 2.20, rack_rgba),
    ]

    # Ceiling & irregular retro-reflective ceiling blobs
    ceiling_xml = cbl.render_warehouse_ceiling_xml(
        hx_min - 0.5, hx_max + 0.5, hy_min - 0.5, hy_max + 0.5, CEILING_Z_M,
        ambient_rgba=cbl.REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=cbl.REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs = cbl.generate_sparse_ceiling_blobs(
        hx_min, hx_max, hy_min, hy_max, CEILING_Z_M,
        seed=12307, min_dist_m=1.05, margin_m=0.80, fill_ratio=0.38,
    )
    blobs_xml = cbl.render_ceiling_blobs_xml(blobs)

    lights_xml = "\n".join(
        f"""    <light type="point" name="hall_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.62 0 0 0</pose>
      <diffuse>0.48 0.49 0.51 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>24</range><constant>0.45</constant><linear>0.035</linear><quadratic>0.0018</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(
            [(-11.0, -4.5), (-1.0, -4.5), (9.0, -4.5), (18.0, -4.5), (-11.0, 4.5), (2.0, 4.5), (14.0, 4.5)],
            start=1,
        )
    )

    body_models = "\n\n".join(
        [
            slabs_xml,
            seams_xml,
            _static_model("floor_lane_markings", "markings", markings_parts),
            _static_model("warehouse_walls", "walls", wall_parts),
            _static_model("warehouse_fixtures", "fixtures", fixture_parts),
        ]
    )

    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/wave2_realism_worlds_1230_gen.py ({world_name}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>

    <scene>
      <ambient>0.55 0.56 0.58 1</ambient>
      <background>0.46 0.49 0.53 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>3 0 14 0 0 0</pose>
      <diffuse>0.78 0.78 0.76 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.25 0.20 -0.94</direction>
    </light>
{lights_xml}

{_ground_plane_xml(size_xy=100.0, mu=1.05, rgba="0.56 0.58 0.61 1")}

{ceiling_xml}

{blobs_xml}

{body_models}
  </world>
</sdf>
"""

    spawn_floor_z, _ = fsl.evaluate_floor_height_and_normal(slabs, -12.5, lane_y_center)
    deck_floor_z, _ = fsl.evaluate_floor_height_and_normal(slabs, -3.75, lane_y_center)
    return_floor_z, _ = fsl.evaluate_floor_height_and_normal(slabs, 18.0, 4.5)

    meta = {
        "world": world_name,
        "provenance": "Wave-2 floor slope (0.5 deg longitudinal ramp, 0.8 deg cross-slope) & beveled 3.5..4.5 mm expansion-joint seams for Smart-Cart and Lifter",
        "suitable_robots": ["trolley_cart", "lifter_amr"],
        "hall_bounds_m": {"x_min": hx_min, "x_max": hx_max, "y_min": hy_min, "y_max": hy_max, "ceiling_z": CEILING_Z_M},
        "spawn": {"x": -12.5, "y": lane_y_center, "z": round(spawn_floor_z + 0.02, 5), "yaw": 0.0, "floor_z_m": round(spawn_floor_z, 6)},
        "robot_spawns": {
            "trolley_cart": {"x": -12.5, "y": lane_y_center, "z": round(spawn_floor_z + 0.02, 5), "yaw": 0.0, "floor_z_m": round(spawn_floor_z, 6)},
            "lifter_amr": {"x": -12.5, "y": lane_y_center, "z": round(spawn_floor_z + 0.02, 5), "yaw": 0.0, "floor_z_m": round(spawn_floor_z, 6)},
            "upper_deck_start": {"x": -3.75, "y": lane_y_center, "z": round(deck_floor_z + 0.02, 5), "yaw": 0.0, "floor_z_m": round(deck_floor_z, 6)},
            "north_return_lane": {"x": 18.0, "y": 4.5, "z": round(return_floor_z + 0.02, 5), "yaw": round(math.pi, 6), "floor_z_m": round(return_floor_z, 6)},
        },
        "floor_sections": {
            "flat_start_zone": {"x_range_m": [-15.5, -10.0], "y_range_m": [-7.0, -2.0], "z_top_m": 0.0},
            "longitudinal_ramp_up": {"x_range_m": [-10.0, -4.5], "y_range_m": [-7.0, -2.0], "slope_deg": ramp_deg, "z_start_m": 0.0, "z_end_m": upper_deck_z_m},
            "flat_upper_deck": {"x_range_m": [-4.5, 1.5], "y_range_m": [-7.0, -2.0], "z_top_m": upper_deck_z_m},
            "cross_slope_twist_in": {"x_range_m": [1.5, 3.6], "y_range_m": [-7.0, -2.0], "roll_start_deg": 0.0, "roll_end_deg": cross_deg, "max_edge_step_m": 0.00085},
            "cross_slope_steady": {"x_range_m": [3.6, 7.4], "y_range_m": [-7.0, -2.0], "roll_deg": cross_deg, "center_z_m": upper_deck_z_m, "z_min_m": round(upper_deck_z_m - 0.5 * deck_width_y * math.tan(cross_rad), 6), "z_max_m": round(upper_deck_z_m + 0.5 * deck_width_y * math.tan(cross_rad), 6)},
            "cross_slope_twist_out": {"x_range_m": [7.4, 9.5], "y_range_m": [-7.0, -2.0], "roll_start_deg": cross_deg, "roll_end_deg": 0.0, "max_edge_step_m": 0.00085},
            "longitudinal_ramp_down": {"x_range_m": [9.5, 15.0], "y_range_m": [-7.0, -2.0], "slope_deg": -ramp_deg, "z_start_m": upper_deck_z_m, "z_end_m": 0.0},
            "flat_return_loop": {"north_lane_y_range_m": [2.5, 6.5], "east_apron_x_range_m": [15.0, 21.5], "west_apron_x_range_m": [-15.5, -10.0], "z_top_m": 0.0},
        },
        "expansion_seams": [
            {
                "name": s.name,
                "x_m": s.world_cx_m,
                "y_center_m": s.world_cy_m,
                "span_m": s.span_m,
                "base_z_m": s.base_z_m,
                "height_m": s.height_m,
                "total_width_m": s.total_width_m,
                "crown_width_m": s.crown_width_m,
                "mu": s.mu,
            }
            for s in seams
        ],
        "loop_waypoints_xy": [
            [-12.5, -4.5], [-4.5, -4.5], [1.5, -4.5], [7.4, -4.5], [15.0, -4.5],
            [18.5, -4.5], [18.5, 4.5], [-12.5, 4.5], [-12.5, -4.5],
        ],
        "ceiling_blobs": len(blobs),
    }
    return sdf, meta


# ---------------------------------------------------------------------------
# World 3 (Item 7 + Item 2): Overhead ceiling glare panels, sparse-marker dead zone,
# sunlit open doorway & backlit bright window bay, subtle floor expansion seams
# ---------------------------------------------------------------------------

def build_glare_and_doorway_light_world() -> tuple[str, dict[str, Any]]:
    """Build `smart_cart_1230_glare_and_doorway_light` (ordinary Smart-Cart person-following world)."""
    world_name = "smart_cart_1230_glare_and_doorway_light"
    wall_rgba = "0.66 0.68 0.71 1"
    dado_rgba = "0.46 0.49 0.53 1"
    frame_rgba = "0.26 0.29 0.33 1"
    sunlit_apron_rgba = "0.92 0.90 0.85 1"
    daylight_backdrop_rgba = "0.95 0.97 1.00 1"
    window_glass_rgba = "0.82 0.92 0.98 0.26"

    hz = 0.5 * WALL_H_M
    wall_parts: list[str] = []

    # West & East corridor end walls (x = -3.5 and x = +27.5, corridor y in [-2.2, +2.2])
    wall_parts.append(_solid_box_parts("wall_west", -3.60, 0.0, hz, WALL_T_M, 4.80, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_east", 27.60, 0.0, hz, WALL_T_M, 4.80, WALL_H_M, wall_rgba))

    # North wall (y = +2.2): solid except large sunlit window bay at x in [12.4, 16.6], z in [0.95, 3.15]
    wall_parts.append(_solid_box_parts("wall_n_west", 4.45, 2.30, hz, 15.90, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_n_east", 22.05, 2.30, hz, 10.90, WALL_T_M, WALL_H_M, wall_rgba))
    # Window sill (solid below z = 0.95 so 2D LiDAR sees continuous north wall below window) + lintel header
    wall_parts.append(_solid_box_parts("window_bay_n_sill", 14.50, 2.30, 0.475, 4.20, WALL_T_M, 0.95, dado_rgba))
    wall_parts.append(_solid_box_parts("window_bay_n_header", 14.50, 2.30, 3.50, 4.20, WALL_T_M, 0.70, wall_rgba))
    for idx, mx in enumerate((12.40, 13.80, 15.20, 16.60), start=1):
        wall_parts.append(_solid_box_parts(f"window_mullion_n_{idx}", mx, 2.26, 2.05, 0.07, 0.08, 2.20, frame_rgba))

    # South wall (y = -2.2): solid except open sunlit doorway at x in [12.0, 15.8], z in [0.0, 3.20]
    wall_parts.append(_solid_box_parts("wall_s_west", 4.25, -2.30, hz, 15.50, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("wall_s_east", 21.65, -2.30, hz, 11.70, WALL_T_M, WALL_H_M, wall_rgba))
    wall_parts.append(_solid_box_parts("doorway_s_lintel", 13.90, -2.30, 3.525, 3.80, WALL_T_M, 0.65, frame_rgba))
    wall_parts.append(_solid_box_parts("doorway_s_jamb_w", 11.96, -2.26, 1.60, 0.08, 0.24, 3.20, frame_rgba))
    wall_parts.append(_solid_box_parts("doorway_s_jamb_e", 15.84, -2.26, 1.60, 0.08, 0.24, 3.20, frame_rgba))

    # Unique non-repeating pilasters, recessed racks & pillars along corridor so SLAM never aliases
    # (all keep y in [-1.75, +1.75] = 3.50 m clear aisle!)
    landmark_parts = [
        _solid_box_parts("pilaster_n_1p2", 1.20, 1.98, hz, 0.36, 0.44, WALL_H_M, dado_rgba),
        _solid_box_parts("cabinet_s_3p4", 3.40, -1.96, 0.90, 1.15, 0.44, 1.80, "0.32 0.44 0.56 1"),
        _solid_cyl_parts("pillar_n_6p2", 6.20, 1.96, hz, 0.22, WALL_H_M, dado_rgba),
        _solid_box_parts("pilaster_s_8p9", 8.90, -1.96, hz, 0.52, 0.44, WALL_H_M, dado_rgba),
        _solid_box_parts("cabinet_n_10p4", 10.40, 1.96, 0.85, 1.30, 0.44, 1.70, "0.52 0.44 0.34 1"),
        _solid_box_parts("pilaster_s_18p2", 18.20, -1.96, hz, 0.40, 0.44, WALL_H_M, dado_rgba),
        _solid_cyl_parts("pillar_n_20p6", 20.60, 1.96, hz, 0.22, WALL_H_M, dado_rgba),
        _solid_box_parts("cabinet_s_22p8", 22.80, -1.96, 0.95, 1.40, 0.44, 1.90, "0.32 0.44 0.56 1"),
        _solid_box_parts("end_niche_n_26p2", 26.20, 1.65, 1.00, 1.10, 0.90, 2.00, dado_rgba),
    ]

    # Sunlit exterior courtyard & doorway apron (south of open doorway, y in [-8.6, -2.2])
    exterior_parts = [
        # Physical exterior boundary wall & bollards far back (LiDAR sees real open exterior depth)
        _solid_box_parts("exterior_courtyard_wall_s", 13.90, -8.80, 2.10, 10.0, WALL_T_M, 4.20, sunlit_apron_rgba, cast_shadows=False),
        _solid_box_parts("exterior_courtyard_wall_w", 9.00, -5.50, 2.10, WALL_T_M, 6.60, 4.20, sunlit_apron_rgba, cast_shadows=False),
        _solid_box_parts("exterior_courtyard_wall_e", 18.80, -5.50, 2.10, WALL_T_M, 6.60, 4.20, sunlit_apron_rgba, cast_shadows=False),
        _solid_cyl_parts("exterior_bollard_w", 11.40, -5.40, 0.55, 0.12, 1.10, "0.88 0.70 0.12 1", cast_shadows=False),
        _solid_cyl_parts("exterior_bollard_e", 16.40, -5.90, 0.55, 0.12, 1.10, "0.88 0.70 0.12 1", cast_shadows=False),
    ]

    # Visual-only sunlit exterior apron, backlit sky/window backdrops, translucent window glazing & sunlit floor spill
    sunlit_visual_parts = [
        _visual_box_part(
            "sunlit_exterior_apron_vis", 13.90, -5.40, 0.002, 9.40, 6.40, 0.004,
            sunlit_apron_rgba, emissive="0.24 0.23 0.19 1", specular="0.32 0.30 0.26 1", cast_shadows=False,
        ),
        _visual_box_part(
            "sunlit_doorway_sky_backdrop_vis", 13.90, -8.62, 2.10, 9.40, 0.04, 4.20,
            daylight_backdrop_rgba, emissive="0.92 0.95 1.00 1", specular="0.02 0.02 0.02 1", cast_shadows=False,
        ),
        _visual_box_part(
            "sunlit_doorway_floor_spill_vis", 13.90, -0.65, 0.0015, 3.70, 3.10, 0.003,
            "0.86 0.84 0.78 0.65", emissive="0.16 0.15 0.12 1", cast_shadows=False,
        ),
        _visual_box_part(
            "sunlit_window_n_backdrop_vis", 14.50, 2.40, 2.05, 4.16, 0.04, 2.18,
            daylight_backdrop_rgba, emissive="0.95 0.97 1.00 1", specular="0.02 0.02 0.02 1", cast_shadows=False,
        ),
        _visual_box_part(
            "sunlit_window_n_glazing_vis", 14.50, 2.24, 2.05, 4.16, 0.016, 2.18,
            window_glass_rgba, specular="0.88 0.94 1.00 0.30", roughness=0.06, metalness=0.10, cast_shadows=False,
        ),
    ]

    # Overhead ceiling glare panels (visual-only linear LED/fluorescent troffers, 0 collisions)
    glare_panels = (
        cbl.CeilingGlarePanel(6.80, -0.75, 1.20, 0.30, name="glare_troffer_01"),
        cbl.CeilingGlarePanel(8.20, 0.70, 1.20, 0.30, name="glare_troffer_02"),
        cbl.CeilingGlarePanel(10.60, 0.00, 1.20, 0.60, name="glare_troffer_03"),
        cbl.CeilingGlarePanel(13.00, -0.55, 1.20, 0.60, name="glare_troffer_04"),
        cbl.CeilingGlarePanel(14.80, 0.55, 1.20, 0.30, name="glare_troffer_05"),
        cbl.CeilingGlarePanel(17.60, 0.00, 1.20, 0.30, name="glare_troffer_06"),
    )
    panel_ex_boxes = cbl.glare_panel_exclude_boxes(glare_panels, clearance_m=0.25)
    # Controlled sparse-marker dead zone on the ceiling:
    # Excludes dense blobs on x in [8.8, 18.6] and places 1 lone marker at (13.8, 1.25)
    # so upward ceiling camera sees strictly < 3 markers (1..2) across robot x in [7.0, 12.5]
    # (a 5.5 m aisle segment under bright glare panels) while start [0..5] and exit [14..21] hold >= 4!
    ceiling_dead_zone_box = (8.80, 18.60, -2.50, 2.50)
    blobs = cbl.generate_sparse_ceiling_blobs(
        -3.5, 27.5, -2.4, 2.4, CEILING_Z_M,
        seed=12308, min_dist_m=0.95, margin_m=0.35, fill_ratio=0.52,
        exclude_zones=panel_ex_boxes + [ceiling_dead_zone_box],
    )
    lone_dead_zone_marker = (13.80, 1.25, CEILING_Z_M)
    blobs.append(lone_dead_zone_marker)
    blobs.sort(key=lambda p: (p[0], p[1]))

    # Ceiling slab covers interior corridor ONLY (y in [-2.35, +2.35]) so directional sunlight
    # shines naturally into the sunlit exterior courtyard (y < -2.35) and open doorway threshold!
    ceiling_xml = cbl.render_warehouse_ceiling_xml(
        -3.8, 27.8, -2.35, 2.35, CEILING_Z_M,
        ambient_rgba=cbl.REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=cbl.REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs_xml = cbl.render_ceiling_blobs_xml(blobs)
    glare_panels_xml = cbl.render_ceiling_glare_panels_xml(glare_panels, ceiling_z=CEILING_Z_M)

    # Subtle 3.5 mm beveled floor expansion-joint seams along the corridor (reusing floor_surface_lib)
    seam_xs = (5.50, 11.80, 18.20)
    seams = [
        fsl.ExpansionSeamSpec(
            f"floor_corridor_seam_{idx}", sx, 0.0, span_m=4.20,
            base_z_m=0.0, height_m=0.0035, total_width_m=0.060, crown_width_m=0.024, mu=0.65, mu2=0.65,
        )
        for idx, sx in enumerate(seam_xs, start=1)
    ]
    seams_xml = fsl.render_expansion_seam_xml(seams, model_name="floor_expansion_seams")

    # Tracked worker at 1.20 m/s: dim entry -> glare + sparse-marker zone -> sunlit doorway/window -> shaded exit
    worker_wps = (
        (1.80, 0.00, 0.0, rwf.LOCK_DWELL_S, 1.20),
        (6.50, -0.35, 0.0, 0.0, 1.20),
        (11.00, 0.30, 0.0, 0.0, 1.20),
        (14.50, -0.25, 0.0, 0.0, 1.20),
        (18.50, 0.25, 0.0, 0.0, 1.20),
        (23.50, 0.00, 0.0, rwf.FINAL_DWELL_S, 1.20),
    )
    worker_xml = rwf._render_realistic_person_xml(
        "tracked_worker",
        (1.80, 0.00, 0.0, 0.0),
        worker_wps,
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="worker",
        truth_role="target",
        corner_radius_m=0.80,
        accel_mps2=2.0,
        decel_mps2=2.0,
    )

    body_models = "\n\n".join(
        [
            seams_xml,
            _static_model("corridor_walls", "walls", wall_parts),
            _static_model("corridor_landmarks", "landmarks", landmark_parts),
            _static_model("sunlit_exterior_courtyard", "courtyard", exterior_parts),
            _static_model("sunlit_doorway_and_window_visuals", "sunlit_visuals", sunlit_visual_parts),
            worker_xml,
        ]
    )

    lights_xml = """    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>14 -6 14 0 0 0</pose>
      <intensity>1.6</intensity>
      <diffuse>1.00 0.96 0.88 1</diffuse>
      <specular>0.35 0.34 0.30 1</specular>
      <direction>-0.32 0.58 -0.75</direction>
    </light>
    <light type="spot" name="sunlit_doorway_spot">
      <cast_shadows>false</cast_shadows>
      <pose>13.90 -5.40 3.10 0 0 0</pose>
      <intensity>3.5</intensity>
      <diffuse>1.00 0.96 0.86 1</diffuse>
      <specular>0.28 0.26 0.22 1</specular>
      <attenuation><range>12.0</range><constant>0.18</constant><linear>0.06</linear><quadratic>0.012</quadratic></attenuation>
      <direction>0.0 0.882 -0.471</direction>
      <spot><inner_angle>0.45</inner_angle><outer_angle>1.05</outer_angle><falloff>0.7</falloff></spot>
    </light>
    <light type="point" name="sunlit_doorway_glare_pt">
      <cast_shadows>false</cast_shadows>
      <pose>13.90 -1.90 2.15 0 0 0</pose>
      <intensity>2.8</intensity>
      <diffuse>1.00 0.97 0.90 1</diffuse>
      <specular>0.24 0.22 0.20 1</specular>
      <attenuation><range>6.5</range><constant>0.20</constant><linear>0.14</linear><quadratic>0.04</quadratic></attenuation>
    </light>
    <light type="point" name="sunlit_window_glare_pt">
      <cast_shadows>false</cast_shadows>
      <pose>14.50 1.90 2.25 0 0 0</pose>
      <intensity>2.4</intensity>
      <diffuse>0.88 0.95 1.00 1</diffuse>
      <specular>0.22 0.24 0.28 1</specular>
      <attenuation><range>6.0</range><constant>0.22</constant><linear>0.15</linear><quadratic>0.04</quadratic></attenuation>
    </light>
    <light type="point" name="indoor_dim_light_1">
      <cast_shadows>false</cast_shadows>
      <pose>1.50 0.00 3.55 0 0 0</pose>
      <diffuse>0.30 0.31 0.34 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>10.0</range><constant>0.55</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
    </light>
    <light type="point" name="indoor_dim_light_2">
      <cast_shadows>false</cast_shadows>
      <pose>6.80 0.00 3.55 0 0 0</pose>
      <diffuse>0.32 0.33 0.36 1</diffuse>
      <specular>0.06 0.06 0.06 1</specular>
      <attenuation><range>9.0</range><constant>0.55</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
    </light>
    <light type="point" name="indoor_dim_light_3">
      <cast_shadows>false</cast_shadows>
      <pose>22.50 0.00 3.55 0 0 0</pose>
      <diffuse>0.30 0.31 0.34 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>11.0</range><constant>0.55</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
    </light>"""

    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/wave2_realism_worlds_1230_gen.py ({world_name}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>

    <scene>
      <ambient>0.28 0.29 0.31 1</ambient>
      <background>0.72 0.80 0.90 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

{lights_xml}

{_ground_plane_xml(size_xy=90.0, mu=1.10, rgba="0.34 0.36 0.39 1")}

{ceiling_xml}

{blobs_xml}

{glare_panels_xml}

{body_models}
  </world>
</sdf>
"""

    route = {
        "world": world_name,
        "category": "ordinary_pass_mark",
        "pass_mark": True,
        "provenance": "Wave-2 ceiling glare panels + controlled sparse-marker dead zone + dark-to-bright sunlit doorway/window glare transition + floor expansion seams",
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "clear_aisle_min_width_m": 3.48,
        "worker_start_xy": [1.8, 0.0],
        "worker_speed_mps": 1.20,
        "worker_waypoints_xy": [[wp[0], wp[1]] for wp in worker_wps],
        "ceiling_blobs": len(blobs),
        "glare_panels": [
            {
                "name": p.name,
                "cx_m": p.cx_m,
                "cy_m": p.cy_m,
                "length_x_m": p.length_x_m,
                "width_y_m": p.width_y_m,
                "thickness_m": p.thickness_m,
                "ceiling_z_m": CEILING_Z_M,
                "exclude_box_m": list(ex),
            }
            for p, ex in zip(glare_panels, panel_ex_boxes)
        ],
        "sparse_marker_dead_zone": {
            "ceiling_exclude_box_m": list(ceiling_dead_zone_box),
            "lone_marker_xyz_m": list(lone_dead_zone_marker),
            "robot_aisle_x_range_m": [7.0, 12.5],
            "expected_max_visible_blobs_in_camera0_fov": 2,
            "start_lock_robot_x_range_m": [0.0, 4.5],
            "recovery_relock_robot_x_range_m": [14.5, 21.0],
        },
        "sunlit_doorway_zone": {
            "indoor_ambient_rgb": [0.28, 0.29, 0.31],
            "open_doorway_south": {"x_range_m": [12.0, 15.8], "y_m": -2.2, "height_m": 3.2},
            "bright_window_north": {"x_range_m": [12.4, 16.6], "y_m": 2.2, "z_range_m": [0.95, 3.15]},
            "sunlit_exterior_apron": {"x_range_m": [9.2, 18.6], "y_range_m": [-8.6, -2.2]},
            "transition_robot_x_range_m": [10.0, 17.5],
        },
        "expansion_seams_x_m": list(seam_xs),
        "truth_note": rwf.TRUTH_NOTE,
    }
    return sdf, route


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--human-dir", type=Path, default=HUMAN_DIR_DEFAULT)
    parser.add_argument("--warehouse-dir", type=Path, default=WAREHOUSE_DIR_DEFAULT)
    args = parser.parse_args(argv)
    args.human_dir.mkdir(parents=True, exist_ok=True)
    args.warehouse_dir.mkdir(parents=True, exist_ok=True)

    glass_sdf, glass_route = build_glass_corridor_world()
    (args.human_dir / "smart_cart_1230_glass_corridor.sdf").write_text(glass_sdf, encoding="utf-8")
    (args.human_dir / "smart_cart_1230_glass_corridor_route.json").write_text(
        json.dumps(glass_route, indent=2) + "\n", encoding="utf-8"
    )

    slope_sdf, slope_meta = build_floor_slope_and_seams_world()
    (args.warehouse_dir / "floor_slope_and_seams_1230.sdf").write_text(slope_sdf, encoding="utf-8")
    (args.warehouse_dir / "floor_slope_and_seams_1230_meta.json").write_text(
        json.dumps(slope_meta, indent=2) + "\n", encoding="utf-8"
    )

    glare_sdf, glare_route = build_glare_and_doorway_light_world()
    (args.human_dir / "smart_cart_1230_glare_and_doorway_light.sdf").write_text(glare_sdf, encoding="utf-8")
    (args.human_dir / "smart_cart_1230_glare_and_doorway_light_route.json").write_text(
        json.dumps(glare_route, indent=2) + "\n", encoding="utf-8"
    )

    print(
        f"[wave2_realism_worlds_1230_gen] generated 3 worlds: "
        f"{args.human_dir / 'smart_cart_1230_glass_corridor.sdf'}, "
        f"{args.warehouse_dir / 'floor_slope_and_seams_1230.sdf'}, "
        f"{args.human_dir / 'smart_cart_1230_glare_and_doorway_light.sdf'}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
