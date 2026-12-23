#!/usr/bin/env python3
"""Generate frozen precision-docking Gazebo worlds, nav graphs, and metadata.

Ships ONLY frozen primitive SDF worlds, nav-graph nodes.json, and spawn/bay
metadata JSON (NEVER a pre-built .pcd map; SLAM builds its own noisy map in-sim).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = REPO_ROOT / "worlds" / "docking"

ROOM_HALF_X_M = 5.0
ROOM_HALF_Y_M = 4.0
WALL_THICKNESS_M = 0.20
WALL_HEIGHT_M = 2.50

CHARGER_WIDTH_M = 0.50
CHARGER_DEPTH_M = 0.30
CHARGER_HEIGHT_M = 0.40
BAY_SIDE_WALL_CLEARANCE_M = 0.30
BAY_SIDE_WALL_THICK_M = 0.15
BAY_SIDE_WALL_HEIGHT_M = 0.60
DOCK_CONTACT_GAP_M = 0.020


@dataclass(frozen=True)
class BodySideFeature:
    b_x_min_m: float
    b_x_max_m: float
    clearance_from_body_m: float


@dataclass(frozen=True)
class RobotDockSpec:
    slug: str
    robot_model: str
    b_x_min_m: float
    b_x_max_m: float
    b_y_half_m: float
    lidar_z_m: float
    bay_side_depth_m: float
    dock_a_gap_m: float = DOCK_CONTACT_GAP_M
    dock_b_gap_m: float = DOCK_CONTACT_GAP_M
    include_bay_side_walls: bool = True
    free_standing_visual_details: bool = False
    side_left_feature: BodySideFeature | None = None
    side_right_feature: BodySideFeature | None = None


SPECS: tuple[RobotDockSpec, ...] = (
    RobotDockSpec(
        slug="precision_docking_lifter",
        robot_model="lifter_amr",
        b_x_min_m=-0.680,
        b_x_max_m=0.680,
        b_y_half_m=0.360,
        lidar_z_m=0.120,
        bay_side_depth_m=0.80,
    ),
    RobotDockSpec(
        slug="precision_docking_smart_cart",
        robot_model="trolley_cart",
        b_x_min_m=-0.375,
        b_x_max_m=0.440,
        b_y_half_m=0.243,
        lidar_z_m=0.135,
        bay_side_depth_m=0.60,
    ),
    RobotDockSpec(
        slug="precision_docking_lifter_realgap",
        robot_model="lifter_amr",
        b_x_min_m=-0.680,
        b_x_max_m=0.680,
        b_y_half_m=0.360,
        lidar_z_m=0.120,
        bay_side_depth_m=0.80,
        dock_a_gap_m=0.150,
        dock_b_gap_m=0.150,
        include_bay_side_walls=True,
        # Real .93 maps (docking_test_2.pcd / battery_test_map.pcd, node 3 frame):
        # right (-y) structure at 0.36 m along front half & nose (b_x +0.10..+0.75 m),
        # left (+y) open to 0.50 m (nearest cluster b_x -0.30..-0.26 m, forward exit open).
        side_left_feature=BodySideFeature(b_x_min_m=-0.680, b_x_max_m=0.120, clearance_from_body_m=0.500),
        side_right_feature=BodySideFeature(b_x_min_m=0.100, b_x_max_m=0.750, clearance_from_body_m=0.360),
    ),
    RobotDockSpec(
        slug="precision_docking_lifter_nopanels",
        robot_model="lifter_amr",
        b_x_min_m=-0.680,
        b_x_max_m=0.680,
        b_y_half_m=0.360,
        lidar_z_m=0.120,
        bay_side_depth_m=0.80,
        dock_a_gap_m=DOCK_CONTACT_GAP_M,
        dock_b_gap_m=DOCK_CONTACT_GAP_M,
        include_bay_side_walls=False,
        free_standing_visual_details=True,
    ),
    RobotDockSpec(
        slug="precision_docking_smart_cart_realgap",
        robot_model="trolley_cart",
        b_x_min_m=-0.375,
        b_x_max_m=0.440,
        b_y_half_m=0.243,
        lidar_z_m=0.135,
        bay_side_depth_m=0.60,
        dock_a_gap_m=0.917,
        dock_b_gap_m=0.358,
        include_bay_side_walls=False,
    ),
)


@dataclass(frozen=True)
class BoxProp:
    name: str
    w_cx_m: float
    w_cy_m: float
    w_cz_m: float
    sx_m: float
    sy_m: float
    sz_m: float
    rgba: str


STATIC_PROPS: tuple[BoxProp, ...] = (
    # Asymmetric warehouse perimeter racks, crates, and structural columns for all-direction LiDAR localization.
    BoxProp("rack_west_north", -4.40, 2.40, 1.00, 1.10, 2.20, 2.00, "0.28 0.36 0.46 1"),
    BoxProp("pallet_west_mid", -4.35, -0.35, 0.45, 1.20, 1.00, 0.90, "0.58 0.44 0.28 1"),
    BoxProp("rack_west_south", -4.40, -2.75, 1.00, 1.10, 1.80, 2.00, "0.28 0.36 0.46 1"),
    BoxProp("crate_south_west", -2.30, -3.55, 0.50, 1.20, 0.75, 1.00, "0.54 0.42 0.27 1"),
    BoxProp("rack_south_mid", 0.40, -3.55, 0.90, 1.60, 0.75, 1.80, "0.30 0.38 0.48 1"),
    BoxProp("pillar_south_east", 3.50, -3.40, 1.20, 0.60, 0.60, 2.40, "0.48 0.50 0.52 1"),
    BoxProp("column_ne", 3.80, 3.20, 1.20, 0.45, 0.45, 2.40, "0.48 0.50 0.52 1"),
    BoxProp("crate_ne", 2.60, 3.55, 0.475, 0.90, 0.70, 0.95, "0.56 0.43 0.28 1"),
    BoxProp("rack_nw", -2.50, 3.45, 0.90, 1.40, 0.90, 1.80, "0.28 0.36 0.46 1"),
    BoxProp("crate_se", 4.45, -2.20, 0.70, 0.90, 0.70, 1.40, "0.52 0.40 0.26 1"),
    BoxProp("column_sw", -3.20, -1.30, 1.20, 0.35, 0.35, 2.40, "0.48 0.50 0.52 1"),
)


def _charger_visual_details_xml(name: str) -> str:
    """Visual-only low-center charging contacts and rear warehouse shelf frame matching real lifter charger photo.

    Collision geometry stays a single flat-faced box identical to SLAM's no-panels layout.
    """
    if name == "dock_a_charger":
        # Front face at local x = -0.15 m (-X faces robot), rear flush against wall_east at local x = +0.15 m.
        parts = [
            ("vis_contact_recess", -0.146, 0.0, -0.125, 0.010, 0.220, 0.075, "0.24 0.26 0.28 1"),
            ("vis_contact_bar_top", -0.151, 0.0, -0.105, 0.004, 0.080, 0.012, "0.78 0.52 0.30 1"),
            ("vis_contact_bar_mid", -0.151, 0.0, -0.125, 0.004, 0.080, 0.012, "0.78 0.52 0.30 1"),
            ("vis_contact_bar_bot", -0.151, 0.0, -0.145, 0.004, 0.080, 0.012, "0.78 0.52 0.30 1"),
            ("vis_shelf_post_n", 0.130, 0.580, 0.700, 0.040, 0.040, 1.800, "0.80 0.82 0.84 1"),
            ("vis_shelf_post_s", 0.130, -0.580, 0.700, 0.040, 0.040, 1.800, "0.80 0.82 0.84 1"),
            ("vis_shelf_beam_lo", 0.130, 0.0, 0.260, 0.040, 1.200, 0.045, "0.82 0.84 0.86 1"),
            ("vis_shelf_beam_hi", 0.130, 0.0, 0.960, 0.040, 1.200, 0.045, "0.82 0.84 0.86 1"),
        ]
    elif name == "dock_b_charger":
        # Front face at local y = -0.15 m (-Y faces robot), rear flush against wall_north at local y = +0.15 m.
        parts = [
            ("vis_contact_recess", 0.0, -0.146, -0.125, 0.220, 0.010, 0.075, "0.24 0.26 0.28 1"),
            ("vis_contact_bar_top", 0.0, -0.151, -0.105, 0.080, 0.004, 0.012, "0.78 0.52 0.30 1"),
            ("vis_contact_bar_mid", 0.0, -0.151, -0.125, 0.080, 0.004, 0.012, "0.78 0.52 0.30 1"),
            ("vis_contact_bar_bot", 0.0, -0.151, -0.145, 0.080, 0.004, 0.012, "0.78 0.52 0.30 1"),
            ("vis_shelf_post_e", 0.580, 0.130, 0.700, 0.040, 0.040, 1.800, "0.80 0.82 0.84 1"),
            ("vis_shelf_post_w", -0.580, 0.130, 0.700, 0.040, 0.040, 1.800, "0.80 0.82 0.84 1"),
            ("vis_shelf_beam_lo", 0.0, 0.130, 0.260, 1.200, 0.040, 0.045, "0.82 0.84 0.86 1"),
            ("vis_shelf_beam_hi", 0.0, 0.130, 0.960, 1.200, 0.040, 0.045, "0.82 0.84 0.86 1"),
        ]
    else:
        return ""
    lines = []
    for vname, px, py, pz, sx, sy, sz, rgba in parts:
        lines.append(
            f'        <visual name="{vname}">\n'
            f"          <pose>{px:.4f} {py:.4f} {pz:.4f} 0 0 0</pose>\n"
            f"          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>\n"
            f"          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>\n"
            f"        </visual>"
        )
    return "\n" + "\n".join(lines)


def _box_model_xml(prop: BoxProp, extra_visuals_xml: str = "") -> str:
    return (
        f'    <model name="{prop.name}">\n'
        f"      <static>true</static>\n"
        f"      <pose>{prop.w_cx_m:.4f} {prop.w_cy_m:.4f} {prop.w_cz_m:.4f} 0 0 0</pose>\n"
        f'      <link name="link">\n'
        f'        <collision name="col">\n'
        f"          <geometry><box><size>{prop.sx_m:.4f} {prop.sy_m:.4f} {prop.sz_m:.4f}</size></box></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="vis">\n'
        f"          <geometry><box><size>{prop.sx_m:.4f} {prop.sy_m:.4f} {prop.sz_m:.4f}</size></box></geometry>\n"
        f"          <material><ambient>{prop.rgba}</ambient><diffuse>{prop.rgba}</diffuse></material>\n"
        f"        </visual>{extra_visuals_xml}\n"
        f"      </link>\n"
        f"    </model>"
    )


def _box_from_body_frame(
    name: str,
    w_x_b_m: float,
    w_y_b_m: float,
    w_yaw_b_rad: float,
    b_x_min_m: float,
    b_x_max_m: float,
    b_y_min_m: float,
    b_y_max_m: float,
    height_m: float,
    rgba: str,
) -> BoxProp:
    """Transform an axis-aligned body-frame box into world frame (valid for cardinal yaws)."""
    c = round(math.cos(w_yaw_b_rad))
    s = round(math.sin(w_yaw_b_rad))
    w_xs = [w_x_b_m + c * bx - s * by for bx in (b_x_min_m, b_x_max_m) for by in (b_y_min_m, b_y_max_m)]
    w_ys = [w_y_b_m + s * bx + c * by for bx in (b_x_min_m, b_x_max_m) for by in (b_y_min_m, b_y_max_m)]
    w_x_min, w_x_max = min(w_xs), max(w_xs)
    w_y_min, w_y_max = min(w_ys), max(w_ys)
    return BoxProp(
        name=name,
        w_cx_m=round(0.5 * (w_x_min + w_x_max), 6),
        w_cy_m=round(0.5 * (w_y_min + w_y_max), 6),
        w_cz_m=round(0.5 * height_m, 6),
        sx_m=round(w_x_max - w_x_min, 6),
        sy_m=round(w_y_max - w_y_min, 6),
        sz_m=round(height_m, 6),
        rgba=rgba,
    )


def build_world_boxes(spec: RobotDockSpec) -> tuple[list[BoxProp], dict]:
    """Build all static collision/visual boxes and exact docking bay / nav-graph geometry."""
    # Keep dock node coordinates anchored to the baseline 10 m x 8 m room; shift charger faces and
    # outer East/North walls outward when real-robot dock gaps exceed the 0.020 m baseline.
    bay_a_w_x_b_m = (ROOM_HALF_X_M - CHARGER_DEPTH_M) - DOCK_CONTACT_GAP_M - spec.b_x_max_m
    bay_b_w_y_b_m = (ROOM_HALF_Y_M - CHARGER_DEPTH_M) - DOCK_CONTACT_GAP_M - abs(spec.b_x_min_m)

    bay_a_charger_face_x_m = round(bay_a_w_x_b_m + spec.b_x_max_m + spec.dock_a_gap_m, 6)
    bay_b_charger_face_y_m = round(bay_b_w_y_b_m + abs(spec.b_x_min_m) + spec.dock_b_gap_m, 6)

    wall_west_x_m = -ROOM_HALF_X_M
    wall_east_x_m = max(ROOM_HALF_X_M, round(bay_a_charger_face_x_m + CHARGER_DEPTH_M, 6))
    wall_south_y_m = -ROOM_HALF_Y_M
    wall_north_y_m = max(ROOM_HALF_Y_M, round(bay_b_charger_face_y_m + CHARGER_DEPTH_M, 6))

    room_span_x_m = wall_east_x_m - wall_west_x_m
    room_mid_x_m = 0.5 * (wall_west_x_m + wall_east_x_m)
    room_span_y_m = wall_north_y_m - wall_south_y_m
    room_mid_y_m = 0.5 * (wall_south_y_m + wall_north_y_m)

    boxes: list[BoxProp] = [
        # Outer room walls (baseline interior x in [-5, +5], y in [-4, +4]; extended East/North when needed)
        BoxProp("wall_north", room_mid_x_m, wall_north_y_m + 0.5 * WALL_THICKNESS_M, 0.5 * WALL_HEIGHT_M,
                room_span_x_m + 2.0 * WALL_THICKNESS_M, WALL_THICKNESS_M, WALL_HEIGHT_M, "0.78 0.80 0.82 1"),
        BoxProp("wall_south", room_mid_x_m, wall_south_y_m - 0.5 * WALL_THICKNESS_M, 0.5 * WALL_HEIGHT_M,
                room_span_x_m + 2.0 * WALL_THICKNESS_M, WALL_THICKNESS_M, WALL_HEIGHT_M, "0.78 0.80 0.82 1"),
        BoxProp("wall_east", wall_east_x_m + 0.5 * WALL_THICKNESS_M, room_mid_y_m, 0.5 * WALL_HEIGHT_M,
                WALL_THICKNESS_M, room_span_y_m, WALL_HEIGHT_M, "0.78 0.80 0.82 1"),
        BoxProp("wall_west", wall_west_x_m - 0.5 * WALL_THICKNESS_M, room_mid_y_m, 0.5 * WALL_HEIGHT_M,
                WALL_THICKNESS_M, room_span_y_m, WALL_HEIGHT_M, "0.78 0.80 0.82 1"),
    ]

    bay_inner_half_m = spec.b_y_half_m + BAY_SIDE_WALL_CLEARANCE_M
    bay_wall_center_offset_m = bay_inner_half_m + 0.5 * BAY_SIDE_WALL_THICK_M
    has_custom_sides = spec.side_left_feature is not None or spec.side_right_feature is not None

    # Bay A (forward dock on East wall, w_yaw_b = 0 -> left=+y=North, right=-y=South)
    charger_a_rgba = "0.68 0.71 0.74 1" if spec.free_standing_visual_details else "0.14 0.58 0.24 1"
    boxes.append(
        BoxProp(
            "dock_a_charger",
            round(bay_a_charger_face_x_m + 0.5 * CHARGER_DEPTH_M, 6), 0.0, 0.5 * CHARGER_HEIGHT_M,
            CHARGER_DEPTH_M, CHARGER_WIDTH_M, CHARGER_HEIGHT_M, charger_a_rgba,
        )
    )
    if has_custom_sides:
        if spec.side_left_feature is not None:
            lf = spec.side_left_feature
            b_y_in = spec.b_y_half_m + lf.clearance_from_body_m
            boxes.append(
                _box_from_body_frame(
                    "dock_a_side_north",
                    bay_a_w_x_b_m, 0.0, 0.0,
                    lf.b_x_min_m, lf.b_x_max_m,
                    b_y_in, b_y_in + BAY_SIDE_WALL_THICK_M,
                    BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
                )
            )
        if spec.side_right_feature is not None:
            rf = spec.side_right_feature
            b_y_in = -(spec.b_y_half_m + rf.clearance_from_body_m)
            boxes.append(
                _box_from_body_frame(
                    "dock_a_side_south",
                    bay_a_w_x_b_m, 0.0, 0.0,
                    rf.b_x_min_m, rf.b_x_max_m,
                    b_y_in - BAY_SIDE_WALL_THICK_M, b_y_in,
                    BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
                )
            )
    elif spec.include_bay_side_walls:
        boxes.extend([
            BoxProp(
                "dock_a_side_north",
                round(wall_east_x_m - 0.5 * spec.bay_side_depth_m, 6), bay_wall_center_offset_m, 0.5 * BAY_SIDE_WALL_HEIGHT_M,
                spec.bay_side_depth_m, BAY_SIDE_WALL_THICK_M, BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
            ),
            BoxProp(
                "dock_a_side_south",
                round(wall_east_x_m - 0.5 * spec.bay_side_depth_m, 6), -bay_wall_center_offset_m, 0.5 * BAY_SIDE_WALL_HEIGHT_M,
                spec.bay_side_depth_m, BAY_SIDE_WALL_THICK_M, BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
            ),
        ])

    # Bay B (backward dock on North wall, w_yaw_b = -pi/2 -> left=+y=East, right=-y=West)
    charger_b_rgba = "0.68 0.71 0.74 1" if spec.free_standing_visual_details else "0.14 0.42 0.72 1"
    boxes.append(
        BoxProp(
            "dock_b_charger",
            0.0, round(bay_b_charger_face_y_m + 0.5 * CHARGER_DEPTH_M, 6), 0.5 * CHARGER_HEIGHT_M,
            CHARGER_WIDTH_M, CHARGER_DEPTH_M, CHARGER_HEIGHT_M, charger_b_rgba,
        )
    )
    if has_custom_sides:
        if spec.side_left_feature is not None:
            lf = spec.side_left_feature
            b_y_in = spec.b_y_half_m + lf.clearance_from_body_m
            boxes.append(
                _box_from_body_frame(
                    "dock_b_side_east",
                    0.0, bay_b_w_y_b_m, -0.5 * math.pi,
                    lf.b_x_min_m, lf.b_x_max_m,
                    b_y_in, b_y_in + BAY_SIDE_WALL_THICK_M,
                    BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
                )
            )
        if spec.side_right_feature is not None:
            rf = spec.side_right_feature
            b_y_in = -(spec.b_y_half_m + rf.clearance_from_body_m)
            boxes.append(
                _box_from_body_frame(
                    "dock_b_side_west",
                    0.0, bay_b_w_y_b_m, -0.5 * math.pi,
                    rf.b_x_min_m, rf.b_x_max_m,
                    b_y_in - BAY_SIDE_WALL_THICK_M, b_y_in,
                    BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
                )
            )
    elif spec.include_bay_side_walls:
        boxes.extend([
            BoxProp(
                "dock_b_side_east",
                bay_wall_center_offset_m, round(wall_north_y_m - 0.5 * spec.bay_side_depth_m, 6), 0.5 * BAY_SIDE_WALL_HEIGHT_M,
                BAY_SIDE_WALL_THICK_M, spec.bay_side_depth_m, BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
            ),
            BoxProp(
                "dock_b_side_west",
                -bay_wall_center_offset_m, round(wall_north_y_m - 0.5 * spec.bay_side_depth_m, 6), 0.5 * BAY_SIDE_WALL_HEIGHT_M,
                BAY_SIDE_WALL_THICK_M, spec.bay_side_depth_m, BAY_SIDE_WALL_HEIGHT_M, "0.86 0.66 0.10 1",
            ),
        ])

    boxes.extend(STATIC_PROPS)

    nav_graph = {
        "nodes": [
            {
                "id": 1,
                "name": "dock_forward_east",
                "x": round(bay_a_w_x_b_m, 6),
                "y": 0.0,
                "theta": 0.0,
                "type": "charging",
                "dock_direction": "forward",
                "bypass": False,
            },
            {
                "id": 2,
                "name": "dock_backward_north",
                "x": 0.0,
                "y": round(bay_b_w_y_b_m, 6),
                "theta": round(-0.5 * math.pi, 7),
                "type": "charging",
                "dock_direction": "backward",
                "bypass": False,
            },
            {
                "id": 3,
                "name": "gen_hub",
                "x": 0.0,
                "y": 0.0,
                "theta": None,
                "type": "general",
                "dock_direction": "none",
                "bypass": False,
            },
            {
                "id": 4,
                "name": "gen_south_east",
                "x": 1.5,
                "y": -2.0,
                "theta": None,
                "type": "general",
                "dock_direction": "none",
                "bypass": False,
            },
            {
                "id": 5,
                "name": "gen_south_west",
                "x": -1.3,
                "y": -2.0,
                "theta": None,
                "type": "general",
                "dock_direction": "none",
                "bypass": False,
            },
            {
                "id": 6,
                "name": "gen_west",
                "x": -1.7,
                "y": 0.3,
                "theta": None,
                "type": "general",
                "dock_direction": "none",
                "bypass": False,
            },
        ],
        "edges": [
            {"id": 1, "from_id": 3, "to_id": 1, "type": "straight"},
            {"id": 2, "from_id": 3, "to_id": 2, "type": "straight"},
            {"id": 3, "from_id": 3, "to_id": 4, "type": "straight"},
            {"id": 4, "from_id": 4, "to_id": 5, "type": "straight"},
            {"id": 5, "from_id": 5, "to_id": 6, "type": "straight"},
            {"id": 6, "from_id": 6, "to_id": 3, "type": "straight"},
        ],
    }

    def _bay_side_meta() -> dict:
        if has_custom_sides:
            left_c = spec.side_left_feature.clearance_from_body_m if spec.side_left_feature else None
            right_c = spec.side_right_feature.clearance_from_body_m if spec.side_right_feature else None
            clear_w = (
                round(2.0 * spec.b_y_half_m + left_c + right_c, 4)
                if (left_c is not None and right_c is not None)
                else None
            )
            return {
                "side_wall_clear_left_m": left_c,
                "side_wall_clear_right_m": right_c,
                "side_wall_b_x_left_m": (
                    [spec.side_left_feature.b_x_min_m, spec.side_left_feature.b_x_max_m]
                    if spec.side_left_feature
                    else None
                ),
                "side_wall_b_x_right_m": (
                    [spec.side_right_feature.b_x_min_m, spec.side_right_feature.b_x_max_m]
                    if spec.side_right_feature
                    else None
                ),
                "bay_clear_width_m": clear_w,
            }
        return {
            "side_wall_clear_per_side_m": BAY_SIDE_WALL_CLEARANCE_M if spec.include_bay_side_walls else None,
            "bay_clear_width_m": round(2.0 * bay_inner_half_m, 4) if spec.include_bay_side_walls else None,
        }

    meta = {
        "schema_version": 1,
        "world_name": spec.slug,
        "sdf_filename": f"{spec.slug}.sdf",
        "nodes_filename": f"{spec.slug}_nodes.json",
        "no_prebuilt_pcd_map": True,
        "robot_model": spec.robot_model,
        "room_interior_m": {"x": [wall_west_x_m, wall_east_x_m], "y": [wall_south_y_m, wall_north_y_m]},
        "robot_b_bounds_m": {
            "x_min": spec.b_x_min_m,
            "x_max": spec.b_x_max_m,
            "y_min": -spec.b_y_half_m,
            "y_max": spec.b_y_half_m,
            "lidar_z": spec.lidar_z_m,
        },
        "spawn_w_pose_b": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0},
        "bays": {
            "dock_forward_east": {
                "node_id": 1,
                "dock_direction": "forward",
                "charger_face_x_m": bay_a_charger_face_x_m,
                "contact_face_gap_m": spec.dock_a_gap_m,
                **_bay_side_meta(),
                "w_pose_b": {"x": round(bay_a_w_x_b_m, 6), "y": 0.0, "yaw_rad": 0.0},
            },
            "dock_backward_north": {
                "node_id": 2,
                "dock_direction": "backward",
                "charger_face_y_m": bay_b_charger_face_y_m,
                "contact_face_gap_m": spec.dock_b_gap_m,
                **_bay_side_meta(),
                "w_pose_b": {"x": 0.0, "y": round(bay_b_w_y_b_m, 6), "yaw_rad": round(-0.5 * math.pi, 7)},
            },
        },
        "boxes": [
            {
                "name": b.name,
                "w_center_m": [b.w_cx_m, b.w_cy_m, b.w_cz_m],
                "size_m": [b.sx_m, b.sy_m, b.sz_m],
            }
            for b in boxes
        ],
    }
    return boxes, {"nav_graph": nav_graph, "meta": meta}


def render_sdf(spec: RobotDockSpec, boxes: list[BoxProp]) -> str:
    models_xml = "\n\n".join(
        _box_model_xml(
            b,
            _charger_visual_details_xml(b.name) if spec.free_standing_visual_details else "",
        )
        for b in boxes
    )
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{spec.slug}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 8 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>1.0</mu><mu2>1.0</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.62 0.64 0.66 1</ambient><diffuse>0.62 0.64 0.66 1</diffuse></material>
        </visual>
      </link>
    </model>

{models_xml}
  </world>
</sdf>
"""


def write_all(out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    for spec in SPECS:
        boxes, payload = build_world_boxes(spec)
        sdf_text = render_sdf(spec, boxes)
        sdf_path = out_dir / f"{spec.slug}.sdf"
        nodes_path = out_dir / f"{spec.slug}_nodes.json"
        meta_path = out_dir / f"{spec.slug}_meta.json"

        sdf_path.write_text(sdf_text, encoding="utf-8")
        nodes_text = json.dumps(payload["nav_graph"], indent=2) + "\n"
        nodes_path.write_text(nodes_text, encoding="utf-8")

        meta = payload["meta"]
        meta["sdf_sha256"] = hashlib.sha256(sdf_text.encode("utf-8")).hexdigest()
        meta["nodes_sha256"] = hashlib.sha256(nodes_text.encode("utf-8")).hexdigest()
        meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate frozen precision-docking SDF worlds and nav graphs.")
    ap.add_argument("--out-dir", type=Path, default=OUT_DIR)
    args = ap.parse_args()
    write_all(args.out_dir)
    print(f"Wrote precision docking worlds into {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
