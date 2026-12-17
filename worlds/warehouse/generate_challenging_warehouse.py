#!/usr/bin/env python3
"""Deterministic generator for worlds/warehouse/warehouse_challenging_dynamic.sdf.

Builds a dense industrial warehouse (36 m x 26 m x 5.2 m) with:
- Selective pallet racking, narrow shelving aisles, and tight blind T-intersections
- Cluttered rolltainer pickup bay with a dynamic real_rack rolltainer, neighbor
  cage, stacked pallets, stray cartons, bollards, and a dark rubber tire-stop bumper
- Three smart yielding/detouring articulated workers (crossing aisle, return-lap
  corridor, and blind-corner proximity step-out worker behind racking)
- One dynamic motorized electric pallet jack patrolling a cross-aisle loop
- Primitive-only collisions (ContactMonitor & SweptLidar compatible), offline
  assets only, and 3D SLAM retro-reflective ceiling blobs at z = 3.85 m.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

_REPO_ROOT = Path(__file__).resolve().parents[2]
_GEN_DIR = _REPO_ROOT / "scripts" / "generators"
if str(_GEN_DIR) not in sys.path:
    sys.path.insert(0, str(_GEN_DIR))

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from rolltainer_real_rack_sdf import (  # noqa: E402
    REAL_MEASURED_1350X490_RACK,
    render_real_rack_model_xml,
)
from warehouse_props_lib import (  # noqa: E402
    ARM_LENGTH_M,
    ARM_RADIUS_M,
    HEAD_CENTER_Z_M,
    HEAD_RADIUS_M,
    HIP_HALF_SEP_Y_M,
    HIP_Z_M,
    LEG_LENGTH_M,
    LEG_RADIUS_M,
    SHOULDER_HALF_SEP_Y_M,
    SHOULDER_Z_M,
    TORSO_CENTER_Z_M,
    TORSO_LENGTH_M,
    TORSO_RADIUS_M,
    col_box_xml,
    col_cyl_xml,
    render_counterbalance_forklift_xml,
    render_electrical_cabinet_parts,
    render_fire_extinguisher_parts,
    render_gui_block_xml,
    render_pallet_jack_xml,
    render_safety_cone_parts,
    render_staged_rolltainer_xml,
    render_wet_floor_aframe_parts,
    vis_box_xml,
    vis_cyl_xml,
)

# 36 m (X) x 26 m (Y) x 5.2 m (Z) industrial warehouse interior.
HALL_X_MIN_M = -10.0
HALL_X_MAX_M = 26.0
HALL_Y_MIN_M = -13.0
HALL_Y_MAX_M = 13.0
WALL_HEIGHT_M = 5.20
WALL_THICK_M = 0.24
CEILING_Z_M = 3.85
CEILING_BLOBS_SEED = 20261217
CEILING_BLOB_MIN_DIST_M = 1.05
CEILING_BLOB_MARGIN_M = 0.75

# Spawn pose in the main spine / west cross-aisle intersection (world frame).
WORLD_T_ROBOT_SPAWN = (0.0, 0.0, 0.02, 0.0)
ROBOT_HALF_LENGTH_M = 0.68
ROBOT_HALF_WIDTH_M = 0.36
WORKER_FOOTPRINT_RADIUS_M = 0.30
PALLET_JACK_FOOTPRINT_RADIUS_M = 0.78

# Rolltainer pickup bay (dynamic real_rack rolltainer_0).
WORLD_T_ROLLTAINER0 = (6.20, -8.50, 0.0)


@dataclass(frozen=True)
class WorldAabb2D:
    name: str
    world_cx_m: float
    world_cy_m: float
    len_x_m: float
    len_y_m: float

    @property
    def x_min_m(self) -> float:
        return self.world_cx_m - 0.5 * self.len_x_m

    @property
    def x_max_m(self) -> float:
        return self.world_cx_m + 0.5 * self.len_x_m

    @property
    def y_min_m(self) -> float:
        return self.world_cy_m - 0.5 * self.len_y_m

    @property
    def y_max_m(self) -> float:
        return self.world_cy_m + 0.5 * self.len_y_m


@dataclass(frozen=True)
class RackBlockSpec:
    name: str
    aisle_label: str
    world_cx_m: float
    world_cy_m: float
    len_x_m: float
    depth_y_m: float
    num_bays: int
    height_m: float = 3.40


@dataclass(frozen=True)
class YieldingWorkerSpec:
    name: str
    speed_mps: float
    loop: bool
    vest_rgba: str
    band_rgba: str
    helmet_rgba: str
    # (world_x_m, world_y_m, pause_s)
    waypoints: tuple[tuple[float, float, float], ...]
    yield_stop_radius_m: float = 1.15
    yield_detour_offset_m: float = 0.95
    yield_wait_before_detour_s: float = 1.5
    yield_corridor_half_width_m: float = 1.30
    trigger_robot_within_m: float = 0.0


@dataclass(frozen=True)
class DynamicPalletJackSpec:
    name: str
    speed_mps: float
    loop: bool
    waypoints: tuple[tuple[float, float, float], ...]
    yield_stop_radius_m: float = 1.50
    yield_detour_offset_m: float = 1.10
    yield_wait_before_detour_s: float = 2.0
    yield_corridor_half_width_m: float = 1.25


# Selective pallet rack blocks forming narrow aisles and a blind T-intersection at X = 11.5 m.
RACK_BLOCKS: tuple[RackBlockSpec, ...] = (
    RackBlockSpec("rack_nw_south", "01", 6.20, 3.35, 7.20, 1.50, 3),
    RackBlockSpec("rack_nw_north", "02", 6.20, 8.15, 7.20, 1.50, 3),
    RackBlockSpec("rack_ne_south", "03", 17.40, 3.35, 7.20, 1.50, 3),
    RackBlockSpec("rack_ne_north", "04", 17.40, 8.15, 7.20, 1.50, 3),
    RackBlockSpec("rack_sw_north", "05", 6.20, -3.35, 7.20, 1.50, 3),
    RackBlockSpec("rack_se_north", "06", 17.40, -3.35, 7.20, 1.50, 3),
    RackBlockSpec("rack_se_south", "04", 17.40, -8.15, 7.20, 1.50, 3),
    RackBlockSpec("rack_west_north", "01", -5.60, 3.80, 6.00, 1.40, 2),
    RackBlockSpec("rack_west_south", "02", -5.60, -3.80, 6.00, 1.40, 2),
)

YIELDING_WORKERS: tuple[YieldingWorkerSpec, ...] = (
    # Crossing-aisle worker traversing the blind T-intersection across the main spine.
    YieldingWorkerSpec(
        name="worker_crossing_aisle",
        speed_mps=0.90,
        loop=True,
        vest_rgba="0.88 0.92 0.12 1",
        band_rgba="0.95 0.42 0.05 1",
        helmet_rgba="0.95 0.80 0.08 1",
        waypoints=(
            (10.90, -5.60, 1.80),
            (10.90, 5.60, 1.80),
        ),
        yield_stop_radius_m=1.15,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.5,
        yield_corridor_half_width_m=1.05,
    ),
    # Return-lap corridor worker looping main spine -> east lane -> north lane -> west cross-aisle.
    YieldingWorkerSpec(
        name="worker_return_corridor",
        speed_mps=1.00,
        loop=True,
        vest_rgba="0.96 0.46 0.08 1",
        band_rgba="0.94 0.94 0.22 1",
        helmet_rgba="0.94 0.94 0.94 1",
        waypoints=(
            (5.00, 0.00, 1.50),
            (23.10, 0.00, 1.20),
            (23.10, 10.60, 1.20),
            (0.00, 10.60, 1.20),
            (0.00, 0.00, 1.00),
        ),
        yield_stop_radius_m=1.20,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.5,
        yield_corridor_half_width_m=1.40,
    ),
    # Blind-corner step-out worker hidden behind rack_nw_south until robot approaches within 6.5 m.
    YieldingWorkerSpec(
        name="worker_blind_stepout",
        speed_mps=0.85,
        loop=False,
        vest_rgba="0.18 0.72 0.44 1",
        band_rgba="0.94 0.94 0.18 1",
        helmet_rgba="0.15 0.45 0.82 1",
        waypoints=(
            (3.80, 5.20, 0.00),
            (1.20, 5.20, 0.00),
            (1.20, -1.80, 1.50),
            (1.20, -5.00, 0.00),
        ),
        yield_stop_radius_m=1.15,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.5,
        yield_corridor_half_width_m=1.15,
        trigger_robot_within_m=6.50,
    ),
)

MOTORIZED_PALLET_JACK = DynamicPalletJackSpec(
    name="motorized_pallet_jack_1",
    speed_mps=0.80,
    loop=True,
    waypoints=(
        (12.10, -5.75, 2.00),
        (23.10, -5.75, 1.50),
        (23.10, -10.80, 1.50),
        (12.10, -10.80, 2.00),
    ),
    yield_stop_radius_m=1.50,
    yield_detour_offset_m=1.10,
    yield_wait_before_detour_s=2.0,
    yield_corridor_half_width_m=1.25,
)

# Floor clutter, parked vehicles, and rolltainer bay surround props (world frame).
BAY_NEIGHBOR_ROLLTAINER = (8.55, -8.50, 0.0)
PARKED_FORKLIFT_WORLD = (-6.80, -9.20, 0.35)
PARKED_PALLET_JACK_EAST = (25.00, 7.60, -math.pi / 2.0)

FLOOR_CLUTTER_BOXES: tuple[tuple[str, float, float, float, float, float, float, str], ...] = (
    # Cluttered rolltainer pickup bay flanks & rear stop (clean >= 2.4 m approach mouth at X in [4.9, 7.5]).
    # Names include DEFAULT_MOVABLE_KEYWORDS so static 2D/3D PCD maps contain only walls, columns, and fixed racking.
    ("movable_staged_freight_pallet_bay_west", 3.65, -8.65, 1.20, 1.10, 0.88, 0.0, "0.66 0.50 0.30 1"),
    ("movable_staged_freight_pallet_bay_rear", 6.20, -11.45, 1.40, 1.10, 0.90, 0.0, "0.72 0.56 0.36 1"),
    ("movable_dark_rubber_bumper_obstacle", 6.20, -10.30, 2.20, 0.16, 0.18, 0.0, "0.10 0.11 0.12 1"),
    ("movable_cargo_box_bay_west", 3.65, -6.85, 0.52, 0.44, 0.48, 0.25, "0.75 0.59 0.39 1"),
    ("movable_cargo_box_bay_east", 8.85, -6.75, 0.56, 0.42, 0.56, -0.20, "0.16 0.34 0.64 1"),
    # Staggered aisle floor boxes & staged dock pallets clear of all dynamic lanes.
    ("movable_staged_freight_pallet_aisle_north", 17.20, 5.20, 1.10, 0.90, 0.72, 0.08, "0.70 0.54 0.34 1"),
    ("movable_cargo_box_aisle_nw", 6.80, 6.25, 0.85, 0.70, 0.58, -0.15, "0.76 0.60 0.40 1"),
    ("movable_dock_pallet_west_1", -8.40, 8.60, 1.20, 1.20, 0.86, 0.0, "0.64 0.48 0.28 1"),
    ("movable_dock_pallet_west_2", -8.40, 10.60, 1.20, 1.20, 0.92, 0.12, "0.74 0.58 0.38 1"),
    ("movable_dock_pallet_east_1", 24.90, 3.60, 1.10, 1.10, 0.84, 0.0, "0.68 0.52 0.32 1"),
    ("movable_dock_pallet_east_2", 24.90, -3.40, 1.10, 1.10, 0.78, -0.10, "0.74 0.58 0.38 1"),
)

BAY_BOLLARDS_XY: tuple[tuple[str, float, float], ...] = (
    ("bay_bollard_obstacle_w", 4.40, -6.55),
    ("bay_bollard_obstacle_e", 8.15, -6.55),
)

SPILL_ZONE_CENTER_XY = (-5.50, 9.20)


def list_static_obstacle_aabbs_2d() -> list[WorldAabb2D]:
    """Return 2D world-frame AABBs of all static walls, racks, clutter, and parked equipment."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    obs: list[WorldAabb2D] = [
        WorldAabb2D("west_wall", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M),
        WorldAabb2D("east_wall", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M),
        WorldAabb2D("north_wall", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
        WorldAabb2D("south_wall", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
    ]
    for rb in RACK_BLOCKS:
        obs.append(WorldAabb2D(rb.name, rb.world_cx_m, rb.world_cy_m, rb.len_x_m + 0.44, rb.depth_y_m + 0.22))
    for name, cx, cy, sx, sy, _, yaw, _ in FLOOR_CLUTTER_BOXES:
        cc, ss = abs(math.cos(yaw)), abs(math.sin(yaw))
        obs.append(WorldAabb2D(name, cx, cy, sx * cc + sy * ss, sx * ss + sy * cc))
    for bname, bx, by in BAY_BOLLARDS_XY:
        obs.append(WorldAabb2D(bname, bx, by, 0.16, 0.16))
    obs.append(WorldAabb2D("staged_rolltainer_neighbor", BAY_NEIGHBOR_ROLLTAINER[0], BAY_NEIGHBOR_ROLLTAINER[1], 0.86, 1.16))
    obs.append(WorldAabb2D("parked_forklift", PARKED_FORKLIFT_WORLD[0], PARKED_FORKLIFT_WORLD[1], 3.40, 1.90))
    obs.append(WorldAabb2D("parked_pallet_jack_east", PARKED_PALLET_JACK_EAST[0], PARKED_PALLET_JACK_EAST[1], 0.64, 1.48))
    obs.append(WorldAabb2D("aisle_spill_zone", SPILL_ZONE_CENTER_XY[0], SPILL_ZONE_CENTER_XY[1], 1.70, 1.40))
    return obs


def aabbs_overlap(a: WorldAabb2D, b: WorldAabb2D, pad_m: float = 0.0) -> bool:
    return (
        (a.x_min_m - pad_m) < b.x_max_m
        and (a.x_max_m + pad_m) > b.x_min_m
        and (a.y_min_m - pad_m) < b.y_max_m
        and (a.y_max_m + pad_m) > b.y_min_m
    )


def check_challenging_warehouse_clearances(margin_m: float = 0.25) -> list[str]:
    """Verify zero static overlaps at robot spawn, rolltainer bay approach, and all dynamic routes."""
    obstacles = list_static_obstacle_aabbs_2d()
    issues: list[str] = []

    rx, ry, _, _ = WORLD_T_ROBOT_SPAWN
    robot_box = WorldAabb2D("robot_spawn", rx, ry, 2.0 * ROBOT_HALF_LENGTH_M, 2.0 * ROBOT_HALF_WIDTH_M)
    for obs in obstacles:
        if aabbs_overlap(robot_box, obs, pad_m=1.20):
            issues.append(f"robot spawn too close to {obs.name}")

    # Verify rolltainer_0 and its long-side entry corridor (from Y=-6.0 down to Y=-8.5) stay clear.
    rt_x, rt_y, _ = WORLD_T_ROLLTAINER0
    rt_box = WorldAabb2D("rolltainer_0", rt_x, rt_y, 2.20, 0.60)
    for obs in obstacles:
        if aabbs_overlap(rt_box, obs, pad_m=0.45):
            issues.append(f"rolltainer_0 overlaps/crowds {obs.name}")
    bay_approach = WorldAabb2D("rolltainer_approach_lane", rt_x, -6.90, 2.20, 2.60)
    for obs in obstacles:
        if aabbs_overlap(bay_approach, obs, pad_m=0.10):
            issues.append(f"rolltainer approach lane overlaps {obs.name}")

    def _check_route(name: str, wps: tuple[tuple[float, float, float], ...], loop: bool, rad_m: float) -> None:
        if math.hypot(wps[0][0] - rx, wps[0][1] - ry) < 2.0:
            issues.append(f"{name} starts too close to robot spawn")
        seg_count = len(wps) if loop else len(wps) - 1
        for i in range(seg_count):
            x0, y0, _ = wps[i]
            x1, y1, _ = wps[(i + 1) % len(wps)]
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(2, int(math.ceil(dist / 0.15)))
            for k in range(steps + 1):
                alpha = k / float(steps)
                px = x0 + (x1 - x0) * alpha
                py = y0 + (y1 - y0) * alpha
                probe = WorldAabb2D(name, px, py, 2.0 * rad_m, 2.0 * rad_m)
                for obs in obstacles:
                    if aabbs_overlap(probe, obs, pad_m=margin_m):
                        issues.append(f"{name} seg {i} ({px:.2f},{py:.2f}) overlaps {obs.name}")
                        return

    for worker in YIELDING_WORKERS:
        _check_route(worker.name, worker.waypoints, worker.loop, WORKER_FOOTPRINT_RADIUS_M)
    _check_route(
        MOTORIZED_PALLET_JACK.name,
        MOTORIZED_PALLET_JACK.waypoints,
        MOTORIZED_PALLET_JACK.loop,
        PALLET_JACK_FOOTPRINT_RADIUS_M,
    )
    return issues


def _render_building_shell_xml() -> str:
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_h = 2.00
    trim_h = 0.10
    upper_h = WALL_HEIGHT_M - dado_h - trim_h
    upper_cz = dado_h + trim_h + 0.5 * upper_h

    dado_rgba = "0.49 0.52 0.55 1"
    trim_rgba = "0.26 0.29 0.33 1"
    upper_rgba = "0.87 0.89 0.91 1"
    col_steel = "0.24 0.27 0.31 1"

    parts: list[str] = [
        col_box_xml("west_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("east_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("north_wall_col", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("south_wall_col", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx, WALL_THICK_M, WALL_HEIGHT_M),
    ]
    wall_defs = (
        ("west", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M),
        ("east", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly + 2.0 * WALL_THICK_M),
        ("north", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
        ("south", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx, WALL_THICK_M),
    )
    for wname, wx, wy, lx, ly in wall_defs:
        parts.append(vis_box_xml(f"{wname}_dado", wx, wy, 0.5 * dado_h, lx, ly, dado_h, dado_rgba))
        parts.append(vis_box_xml(f"{wname}_trim", wx, wy, dado_h + 0.5 * trim_h, lx, ly, trim_h, trim_rgba))
        parts.append(vis_box_xml(f"{wname}_upper", wx, wy, upper_cz, lx, ly, upper_h, upper_rgba))

    for idx, px in enumerate((-6.0, 2.0, 11.5, 20.0), start=1):
        parts.append(vis_box_xml(f"pil_n_{idx}", px, HALL_Y_MAX_M - 0.14, wall_cz, 0.28, 0.28, WALL_HEIGHT_M, col_steel))
        parts.append(vis_box_xml(f"pil_s_{idx}", px, HALL_Y_MIN_M + 0.14, wall_cz, 0.28, 0.28, WALL_HEIGHT_M, col_steel))

    parts.extend(render_electrical_cabinet_parts("elec_south_1", 10.5, HALL_Y_MIN_M + 0.14, facing_axis="+y", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_east_1", HALL_X_MAX_M - 0.14, 0.0, facing_axis="-x", wall_height_m=WALL_HEIGHT_M))

    body = "\n".join(parts)
    return f"""    <model name="warehouse_shell">
      <static>true</static>
      <link name="structure">
{body}
      </link>
    </model>"""


def _render_floor_markings_xml() -> str:
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M

    yellow_line = "0.94 0.76 0.08 1"
    white_zebra = "0.92 0.93 0.95 1"
    stage_green = "0.20 0.64 0.36 1"

    parts: list[str] = [
        vis_box_xml(
            "slate_floor_finish",
            hall_cx,
            hall_cy,
            0.0005,
            hall_lx,
            hall_ly,
            0.001,
            "0.86 0.90 0.95 1",
            tex="concrete_slate_floor.png",
            roughness=0.52,
            metalness=0.06,
            spec="0.22 0.24 0.28 1",
        ),
        # Main spine lane borders along Y = +-1.95 m.
        vis_box_xml("spine_line_n", 8.0, 1.95, 0.0020, 32.0, 0.08, 0.0016, yellow_line),
        vis_box_xml("spine_line_s", 8.0, -1.95, 0.0020, 32.0, 0.08, 0.0016, yellow_line),
        # Robot spawn staging bay around (0.0, 0.0).
        vis_box_xml("spawn_bay_n", 0.0, 0.85, 0.0020, 1.70, 0.06, 0.0016, stage_green),
        vis_box_xml("spawn_bay_s", 0.0, -0.85, 0.0020, 1.70, 0.06, 0.0016, stage_green),
        # Cluttered rolltainer pickup bay floor box around (6.20, -8.50).
        vis_box_xml("rt_bay_w", 4.75, -8.50, 0.0020, 0.08, 2.40, 0.0016, yellow_line),
        vis_box_xml("rt_bay_e", 7.65, -8.50, 0.0020, 0.08, 2.40, 0.0016, yellow_line),
        vis_box_xml("rt_bay_s", 6.20, -9.70, 0.0020, 2.98, 0.08, 0.0016, yellow_line),
    ]
    # Pedestrian crosswalk zebra stripes at the blind T-intersection (X = 10.90 m).
    for idx, zy in enumerate((-1.40, -0.84, -0.28, 0.28, 0.84, 1.40)):
        parts.append(vis_box_xml(f"zebra_t_{idx}", 10.90, zy, 0.0022, 1.10, 0.26, 0.0016, white_zebra))

    body = "\n".join(parts)
    return f"""    <model name="warehouse_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_rack_block_xml(spec: RackBlockSpec, block_idx: int) -> str:
    upright_steel = "0.24 0.27 0.31 1"
    beam_orange = "0.94 0.36 0.05 1"
    deck_grey = "0.48 0.51 0.55 1"
    guard_yellow = "0.96 0.76 0.06 1"
    wood = "0.62 0.46 0.25 1"
    kraft_a = "0.76 0.60 0.39 1"
    kraft_b = "0.65 0.49 0.31 1"
    bin_blue = "0.14 0.42 0.78 1"
    wrap_grey = "0.84 0.86 0.88 1"

    x_start = spec.world_cx_m - 0.5 * spec.len_x_m
    x_end = spec.world_cx_m + 0.5 * spec.len_x_m
    bay_len = spec.len_x_m / float(spec.num_bays)
    half_d = 0.5 * (spec.depth_y_m - 0.09)
    tier_zs = (1.15, 2.25)

    parts: list[str] = [
        col_box_xml(
            f"{spec.name}_col",
            spec.world_cx_m,
            spec.world_cy_m,
            0.5 * spec.height_m,
            spec.len_x_m + 0.44,
            spec.depth_y_m + 0.22,
            spec.height_m,
        )
    ]

    for f_idx in range(spec.num_bays + 1):
        fx = x_start + f_idx * bay_len
        for s_tag, dy in (("l", +half_d), ("r", -half_d)):
            parts.append(vis_box_xml(f"{spec.name}_up_{f_idx}_{s_tag}", fx, spec.world_cy_m + dy, 0.5 * spec.height_m, 0.09, 0.09, spec.height_m, upright_steel))
            parts.append(vis_box_xml(f"{spec.name}_shoe_{f_idx}_{s_tag}", fx, spec.world_cy_m + dy, 0.20, 0.14, 0.14, 0.40, guard_yellow))

    for t_idx, tz in enumerate(tier_zs):
        for s_tag, dy in (("l", +half_d), ("r", -half_d)):
            parts.append(vis_box_xml(f"{spec.name}_bm_{t_idx}_{s_tag}", spec.world_cx_m, spec.world_cy_m + dy, tz, spec.len_x_m, 0.07, 0.11, beam_orange))
        parts.append(vis_box_xml(f"{spec.name}_dk_{t_idx}", spec.world_cx_m, spec.world_cy_m, tz + 0.04, spec.len_x_m - 0.06, spec.depth_y_m - 0.14, 0.025, deck_grey))

    for end_tag, gx in (("front", x_start - 0.16), ("rear", x_end + 0.16)):
        parts.append(vis_box_xml(f"{spec.name}_{end_tag}_guard", gx, spec.world_cy_m, 0.16, 0.10, spec.depth_y_m + 0.16, 0.32, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.48))
        parts.append(vis_box_xml(f"{spec.name}_{end_tag}_sign", gx, spec.world_cy_m, 2.85, 0.03, 0.58, 0.42, "1 1 1 1", tex=f"aisle_{spec.aisle_label}.png", roughness=0.42))

    if block_idx in (0, 4):
        parts.extend(render_fire_extinguisher_parts(f"{spec.name}_ext", x_start - 0.14, spec.world_cy_m + half_d + 0.05, cz=1.15))

    level_bases = (0.0, 1.21, 2.31)
    for b_idx in range(spec.num_bays):
        bay_cx = x_start + (b_idx + 0.5) * bay_len
        for l_idx, base_z in enumerate(level_bases):
            variant = (block_idx * 3 + b_idx * 2 + l_idx) % 4
            parts.append(vis_box_xml(f"{spec.name}_pal_{b_idx}_{l_idx}", bay_cx, spec.world_cy_m, base_z + 0.06, bay_len * 0.78, spec.depth_y_m * 0.80, 0.12, wood))
            cargo_col = (kraft_a, kraft_b, wrap_grey, bin_blue)[variant]
            cargo_h = 0.72 + 0.06 * (variant % 3)
            parts.append(vis_box_xml(f"{spec.name}_cg_{b_idx}_{l_idx}", bay_cx, spec.world_cy_m, base_z + 0.12 + 0.5 * cargo_h, bay_len * 0.68, spec.depth_y_m * 0.72, cargo_h, cargo_col))

    body = "\n".join(parts)
    return f"""    <model name="{spec.name}">
      <static>true</static>
      <link name="rack">
{body}
      </link>
    </model>"""


def _render_floor_clutter_xml() -> str:
    models: list[str] = []
    for name, cx, cy, sx, sy, sz, yaw, rgba in FLOOR_CLUTTER_BOXES:
        models.append(
            f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {0.5 * sz:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="{name}_col"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="{name}_vis"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""
        )
    for bname, bx, by in BAY_BOLLARDS_XY:
        models.append(
            f"""    <model name="{bname}">
      <static>true</static>
      <pose>{bx:.3f} {by:.3f} 0.440 0 0 0</pose>
      <link name="link">
        <collision name="{bname}_col"><geometry><cylinder><radius>0.075</radius><length>0.880</length></cylinder></geometry></collision>
        <visual name="{bname}_vis"><geometry><cylinder><radius>0.075</radius><length>0.880</length></cylinder></geometry>
          <material><ambient>0.94 0.74 0.08 1</ambient><diffuse>0.94 0.74 0.08 1</diffuse></material></visual>
      </link>
    </model>"""
        )
    sx, sy = SPILL_ZONE_CENTER_XY
    spill_parts: list[str] = [
        col_box_xml("spill_zone_col", sx, sy, 0.32, 1.70, 1.40, 0.64),
        *render_safety_cone_parts("spill_cone_1", sx - 0.55, sy - 0.45),
        *render_safety_cone_parts("spill_cone_2", sx + 0.55, sy - 0.40),
        *render_wet_floor_aframe_parts("spill_sign", sx, sy - 0.35, yaw=0.20),
        vis_box_xml("spill_box_a", sx - 0.15, sy + 0.25, 0.22, 0.54, 0.44, 0.44, "0.75 0.59 0.39 1", yaw=0.30),
        vis_box_xml("spill_box_b", sx + 0.35, sy + 0.20, 0.18, 0.46, 0.38, 0.36, "0.66 0.50 0.31 1", yaw=-0.25),
    ]
    models.append(
        f"""    <model name="aisle_spill_zone">
      <static>true</static>
      <link name="props">
{chr(10).join(spill_parts)}
      </link>
    </model>"""
    )
    models.append(
        render_staged_rolltainer_xml(
            "staged_rolltainer_neighbor",
            BAY_NEIGHBOR_ROLLTAINER[0],
            BAY_NEIGHBOR_ROLLTAINER[1],
            BAY_NEIGHBOR_ROLLTAINER[2],
            loaded=True,
        )
    )
    models.append(
        render_counterbalance_forklift_xml(
            "parked_forklift",
            PARKED_FORKLIFT_WORLD[0],
            PARKED_FORKLIFT_WORLD[1],
            PARKED_FORKLIFT_WORLD[2],
            carrying_pallet=True,
        )
    )
    models.append(
        render_pallet_jack_xml(
            "parked_pallet_jack_east",
            PARKED_PALLET_JACK_EAST[0],
            PARKED_PALLET_JACK_EAST[1],
            PARKED_PALLET_JACK_EAST[2],
        )
    )
    return "\n\n".join(models)


def _render_yielding_worker_xml(spec: YieldingWorkerSpec) -> str:
    """Articulated visual+collision kinematic worker with WalkingPersonPlugin yield & detour."""
    x0, y0, _ = spec.waypoints[0]
    x1, y1, _ = spec.waypoints[1]
    yaw0 = math.atan2(y1 - y0, x1 - x0)
    wp_lines = "\n".join(
        f"        <waypoint>{wx:.3f} {wy:.3f} {pause_s:.2f}</waypoint>"
        for wx, wy, pause_s in spec.waypoints
    )
    loop_str = "true" if spec.loop else "false"
    trigger_xml = (
        f"        <trigger_robot_within_m>{spec.trigger_robot_within_m:.2f}</trigger_robot_within_m>\n"
        if spec.trigger_robot_within_m > 0.0
        else ""
    )
    pants = "0.16 0.18 0.22 1"
    shirt = "0.22 0.26 0.32 1"
    skin = "0.88 0.72 0.58 1"
    return f"""    <model name="{spec.name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} 0.000 0 0 {yaw0:.4f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="torso_vis">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
          <material><ambient>{spec.vest_rgba}</ambient><diffuse>{spec.vest_rgba}</diffuse></material>
        </visual>
        <visual name="vest_band_vis">
          <pose>0 0 1.200 0 0 0</pose>
          <geometry><cylinder><radius>0.174</radius><length>0.100</length></cylinder></geometry>
          <material><ambient>{spec.band_rgba}</ambient><diffuse>{spec.band_rgba}</diffuse></material>
        </visual>
        <collision name="head_col">
          <pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
        </collision>
        <visual name="head_vis">
          <pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
          <material><ambient>{skin}</ambient><diffuse>{skin}</diffuse></material>
        </visual>
        <visual name="helmet_vis">
          <pose>0 0 1.640 0 0 0</pose>
          <geometry><cylinder><radius>0.120</radius><length>0.060</length></cylinder></geometry>
          <material><ambient>{spec.helmet_rgba}</ambient><diffuse>{spec.helmet_rgba}</diffuse></material>
        </visual>
      </link>
      <link name="left_leg">
        <pose>0.000 {HIP_HALF_SEP_Y_M:.3f} {HIP_Z_M:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial><pose>0 0 -0.420 0 0 0</pose><mass>11.00</mass><inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia></inertial>
        <collision name="left_leg_col"><pose>0 0 -0.420 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <visual name="left_leg_vis"><pose>0 0 -0.420 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry><material><ambient>{pants}</ambient><diffuse>{pants}</diffuse></material></visual>
      </link>
      <link name="right_leg">
        <pose>0.000 {-HIP_HALF_SEP_Y_M:.3f} {HIP_Z_M:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial><pose>0 0 -0.420 0 0 0</pose><mass>11.00</mass><inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia></inertial>
        <collision name="right_leg_col"><pose>0 0 -0.420 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <visual name="right_leg_vis"><pose>0 0 -0.420 0 0 0</pose><geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry><material><ambient>{pants}</ambient><diffuse>{pants}</diffuse></material></visual>
      </link>
      <link name="left_arm">
        <pose>0.000 {SHOULDER_HALF_SEP_Y_M:.3f} {SHOULDER_Z_M:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial><pose>0 0 -0.290 0 0 0</pose><mass>4.00</mass><inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia></inertial>
        <collision name="left_arm_col"><pose>0 0 -0.290 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <visual name="left_arm_vis"><pose>0 0 -0.290 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry><material><ambient>{shirt}</ambient><diffuse>{shirt}</diffuse></material></visual>
      </link>
      <link name="right_arm">
        <pose>0.000 {-SHOULDER_HALF_SEP_Y_M:.3f} {SHOULDER_Z_M:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial><pose>0 0 -0.290 0 0 0</pose><mass>4.00</mass><inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia></inertial>
        <collision name="right_arm_col"><pose>0 0 -0.290 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry></collision>
        <visual name="right_arm_vis"><pose>0 0 -0.290 0 0 0</pose><geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry><material><ambient>{shirt}</ambient><diffuse>{shirt}</diffuse></material></visual>
      </link>
      <joint name="left_hip_joint" type="revolute"><parent>torso</parent><child>left_leg</child><axis><xyz>0 1 0</xyz><limit><lower>-0.700</lower><upper>0.700</upper></limit></axis></joint>
      <joint name="right_hip_joint" type="revolute"><parent>torso</parent><child>right_leg</child><axis><xyz>0 1 0</xyz><limit><lower>-0.700</lower><upper>0.700</upper></limit></axis></joint>
      <joint name="left_shoulder_joint" type="revolute"><parent>torso</parent><child>left_arm</child><axis><xyz>0 1 0</xyz><limit><lower>-0.700</lower><upper>0.700</upper></limit></axis></joint>
      <joint name="right_shoulder_joint" type="revolute"><parent>torso</parent><child>right_arm</child><axis><xyz>0 1 0</xyz><limit><lower>-0.700</lower><upper>0.700</upper></limit></axis></joint>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{spec.speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>{loop_str}</loop>
        <yield_enabled>true</yield_enabled>
        <yield_stop_radius_m>{spec.yield_stop_radius_m:.2f}</yield_stop_radius_m>
        <yield_detour_offset_m>{spec.yield_detour_offset_m:.2f}</yield_detour_offset_m>
        <yield_robot_half_length_m>{ROBOT_HALF_LENGTH_M:.2f}</yield_robot_half_length_m>
        <yield_robot_half_width_m>{ROBOT_HALF_WIDTH_M:.2f}</yield_robot_half_width_m>
        <yield_wait_before_detour_s>{spec.yield_wait_before_detour_s:.2f}</yield_wait_before_detour_s>
        <yield_corridor_half_width_m>{spec.yield_corridor_half_width_m:.2f}</yield_corridor_half_width_m>
{trigger_xml}{wp_lines}
      </plugin>
    </model>"""


def _render_motorized_pallet_jack_xml(spec: DynamicPalletJackSpec) -> str:
    """Dynamic motorized electric pallet jack with wrapped cargo driven by WalkingPersonPlugin."""
    x0, y0, _ = spec.waypoints[0]
    x1, y1, _ = spec.waypoints[1]
    yaw0 = math.atan2(y1 - y0, x1 - x0)
    wp_lines = "\n".join(
        f"        <waypoint>{wx:.3f} {wy:.3f} {pause_s:.2f}</waypoint>"
        for wx, wy, pause_s in spec.waypoints
    )
    loop_str = "true" if spec.loop else "false"
    yellow = "0.95 0.72 0.06 1"
    dark = "0.16 0.18 0.22 1"
    wood = "0.64 0.48 0.28 1"
    wrap = "0.86 0.88 0.90 1"
    amber = "0.98 0.56 0.05 1"
    parts = [
        col_box_xml("chassis_col", 0.0, 0.0, 0.56, 1.48, 0.72, 1.12),
        vis_box_xml("drive_unit", -0.50, 0.0, 0.36, 0.46, 0.68, 0.68, yellow),
        vis_box_xml("fork_l", 0.22, 0.20, 0.06, 1.06, 0.16, 0.09, yellow),
        vis_box_xml("fork_r", 0.22, -0.20, 0.06, 1.06, 0.16, 0.09, yellow),
        vis_box_xml("tiller_arm", -0.62, 0.0, 0.90, 0.06, 0.06, 0.54, dark),
        vis_box_xml("tiller_grip", -0.62, 0.0, 1.18, 0.06, 0.36, 0.06, dark),
        vis_cyl_xml("beacon", -0.50, 0.0, 0.76, 0.055, 0.12, amber),
        vis_box_xml("carried_pallet", 0.22, 0.0, 0.17, 1.04, 0.70, 0.12, wood),
        vis_box_xml("carried_cargo", 0.22, 0.0, 0.56, 0.96, 0.66, 0.66, wrap),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{spec.name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} 0.000 0 0 {yaw0:.4f}</pose>
      <link name="body">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 0.45 0 0 0</pose>
          <mass>180.0</mass>
          <inertia><ixx>18.0</ixx><iyy>36.0</iyy><izz>38.0</izz></inertia>
        </inertial>
{body}
      </link>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{spec.speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.00</max_leg_swing_rad>
        <max_arm_swing_rad>0.00</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>{loop_str}</loop>
        <yield_enabled>true</yield_enabled>
        <yield_stop_radius_m>{spec.yield_stop_radius_m:.2f}</yield_stop_radius_m>
        <yield_detour_offset_m>{spec.yield_detour_offset_m:.2f}</yield_detour_offset_m>
        <yield_robot_half_length_m>{ROBOT_HALF_LENGTH_M:.2f}</yield_robot_half_length_m>
        <yield_robot_half_width_m>{ROBOT_HALF_WIDTH_M:.2f}</yield_robot_half_width_m>
        <yield_person_radius_m>{PALLET_JACK_FOOTPRINT_RADIUS_M:.2f}</yield_person_radius_m>
        <yield_wait_before_detour_s>{spec.yield_wait_before_detour_s:.2f}</yield_wait_before_detour_s>
        <yield_corridor_half_width_m>{spec.yield_corridor_half_width_m:.2f}</yield_corridor_half_width_m>
{wp_lines}
      </plugin>
    </model>"""


def render_challenging_warehouse_sdf() -> str:
    shell_xml = _render_building_shell_xml()
    ceiling_xml = render_warehouse_ceiling_xml(
        HALL_X_MIN_M, HALL_X_MAX_M, HALL_Y_MIN_M, HALL_Y_MAX_M, CEILING_Z_M
    )
    ceiling_blobs = generate_sparse_ceiling_blobs(
        HALL_X_MIN_M,
        HALL_X_MAX_M,
        HALL_Y_MIN_M,
        HALL_Y_MAX_M,
        CEILING_Z_M,
        seed=CEILING_BLOBS_SEED,
        min_dist_m=CEILING_BLOB_MIN_DIST_M,
        margin_m=CEILING_BLOB_MARGIN_M,
    )
    ceiling_blobs_xml = render_ceiling_blobs_xml(ceiling_blobs)
    floor_xml = _render_floor_markings_xml()
    racks_xml = "\n\n".join(
        _render_rack_block_xml(spec, idx) for idx, spec in enumerate(RACK_BLOCKS)
    )
    clutter_xml = _render_floor_clutter_xml()
    rolltainer_xml = render_real_rack_model_xml(
        cart=REAL_MEASURED_1350X490_RACK,
        cart_x_m=WORLD_T_ROLLTAINER0[0],
        cart_y_m=WORLD_T_ROLLTAINER0[1],
        cart_yaw_rad=WORLD_T_ROLLTAINER0[2],
        swivel_pattern="mixed",
        check_meshes=False,
        brake_lug_casters=(0, 2),
    )
    workers_xml = "\n\n".join(_render_yielding_worker_xml(w) for w in YIELDING_WORKERS)
    pallet_jack_xml = _render_motorized_pallet_jack_xml(MOTORIZED_PALLET_JACK)
    gui_xml = render_gui_block_xml(
        camera_pose="-6.5 -9.5 4.2 0 0.24 0.56",
        ambient_light="0.52 0.53 0.56",
        background_color="0.18 0.21 0.25",
    )

    sx, sy, sz, syaw = WORLD_T_ROBOT_SPAWN
    return f"""<?xml version="1.0"?>
<!-- Generated by worlds/warehouse/generate_challenging_warehouse.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="warehouse_challenging_dynamic">
    <!-- rig_pose_spec: spawn_x={sx:.4f} spawn_y={sy:.4f} spawn_z={sz:.4f} spawn_yaw={syaw:.6f} lift_height_m=0.0000 -->
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>

    <scene>
      <ambient>0.48 0.50 0.53 1</ambient>
      <background>0.18 0.21 0.25 1</background>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>8 0 16 0 0 0</pose>
      <diffuse>0.84 0.82 0.78 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.32 0.24 -0.92</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.22 0.26 0.31 1</ambient><diffuse>0.25 0.30 0.36 1</diffuse></material>
        </visual>
      </link>
    </model>

{shell_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_xml}

{racks_xml}

{clutter_xml}

{rolltainer_xml}

{workers_xml}

{pallet_jack_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parent / "warehouse_challenging_dynamic.sdf"
    parser.add_argument("--out-sdf", type=Path, default=default_out)
    args = parser.parse_args()

    issues = check_challenging_warehouse_clearances()
    if issues:
        for msg in issues:
            print(f"CLEARANCE ERROR: {msg}", file=sys.stderr)
        return 1

    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_challenging_warehouse_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf} ({args.out_sdf.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
