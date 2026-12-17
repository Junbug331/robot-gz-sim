#!/usr/bin/env python3
"""Deterministic generator (v2) for worlds/warehouse/warehouse_challenging_dynamic.sdf and .pcd.

Builds a 36 m x 26 m x 5.2 m industrial warehouse with:
- Permanent static architecture (walls, structural pilasters, 9 shadow-casting selective pallet racks)
- Cluttered rolltainer pickup bay (`rolltainer_0`, neighbor cage, pallets, boxes, bollards, rubber bumper)
- Three distinct dynamic pedestrian behaviors (`WalkingPersonPlugin` with reactive yield/detour):
    1. `worker_blind_stepout`   — blind rack-corner emergence with proximity trigger + sudden stop & pause
    2. `worker_crossing_aisle`  — cross-aisle walker who pauses mid-aisle and reverses direction
    3. `worker_return_corridor` — aisle-sharing walker sharing the east main spine corridor
- Two moving industrial vehicles on wide, spatially disjoint logistics lanes:
    1. `moving_forklift_1`       — counterbalance forklift patrolling the north wide logistics highway
    2. `motorized_pallet_jack_1` — electric pallet jack patrolling the south-east logistics loop
- Four documented floor realism test zones (coordinates in SDF header comment & embedded JSON):
    1. `floor_dock_plate_bay`           — 3 mm bevelled-lip steel dock plate in the west-south side bay
    2. `floor_expansion_seams`          — 3 subtle 2 mm expansion seam strips across the main spine
    3. `floor_epoxy_slip_patch_markers` — marked low-friction glossy epoxy patch (mu=0.35, mu2=0.35)
    4. `floor_ramp_pad_2deg`            — gentle 2.0-degree ramp pad in the dedicated north-east test lane
- Varied warm/cool overhead bay lighting, shadow-casting racks, offline PBR textures, floor vision markings,
  and 3D SLAM retro-reflective ceiling blobs at z = 3.85 m.
- Static-only 2D ASCII PCD generation via `generate_world_map.py` (ZERO dynamic/moving objects in PCD).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Any

_SCRIPT_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _SCRIPT_DIR.parents[1]
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
import generate_world_map as gwm  # noqa: E402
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

# 36 m (X) x 26 m (Y) x 5.2 m (Z) industrial warehouse interior (world frame).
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
PILASTER_XS_M: tuple[float, ...] = (-6.0, 2.0, 11.5, 20.0)
PILASTER_SIZE_M = 0.28

# Explicit world-frame robot spawn pose: (world_t_x_m, world_t_y_m, world_t_z_m, world_yaw_rad).
WORLD_T_ROBOT_SPAWN: tuple[float, float, float, float] = (0.0, 0.0, 0.02, 0.0)
ROBOT_HALF_LENGTH_M = 0.68
ROBOT_HALF_WIDTH_M = 0.36
WORKER_FOOTPRINT_RADIUS_M = 0.30
PALLET_JACK_FOOTPRINT_RADIUS_M = 0.78
FORKLIFT_HALF_LENGTH_M = 1.72
FORKLIFT_HALF_WIDTH_M = 0.62
FORKLIFT_FOOTPRINT_RADIUS_M = 1.35

# Rolltainer pickup bay (dynamic real_rack rolltainer_0).
WORLD_T_ROLLTAINER0: tuple[float, float, float] = (6.20, -8.50, 0.0)
WORLD_T_BAY_NEIGHBOR_ROLLTAINER: tuple[float, float, float] = (8.55, -8.50, 0.0)
WORLD_T_PARKED_FORKLIFT: tuple[float, float, float] = (-7.20, -10.80, 0.0)
WORLD_T_PARKED_PALLET_JACK_EAST: tuple[float, float, float] = (25.00, 7.60, -math.pi / 2.0)
WORLD_PT_SPILL_ZONE_CENTER: tuple[float, float] = (-5.50, 10.60)

# Floor realism test zone constants (world frame).
WORLD_T_DOCK_PLATE: tuple[float, float, float] = (-5.20, -6.80, 0.0)
DOCK_PLATE_CORE_LEN_X_M = 2.00
DOCK_PLATE_CORE_LEN_Y_M = 2.20
DOCK_PLATE_HEIGHT_M = 0.003
DOCK_PLATE_BEVEL_WIDTH_M = 0.100
DOCK_PLATE_MU = 0.72

EXPANSION_SEAM_XS_M: tuple[float, ...] = (3.20, 5.20, 7.20)
EXPANSION_SEAM_Y_SPAN_M = 4.40
EXPANSION_SEAM_WIDTH_X_M = 0.030
EXPANSION_SEAM_HEIGHT_M = 0.002
EXPANSION_SEAM_MU = 0.90

WORLD_T_EPOXY_PATCH: tuple[float, float, float] = (-5.20, 7.40, 0.0)
EPOXY_PATCH_LEN_X_M = 3.60
EPOXY_PATCH_LEN_Y_M = 2.60
EPOXY_PATCH_HEIGHT_M = 0.002
EPOXY_PATCH_MU = 0.35

WORLD_T_RAMP_PAD: tuple[float, float, float] = (17.40, 5.75, 0.0)
RAMP_ANGLE_DEG = 2.0
RAMP_ANGLE_RAD = math.radians(RAMP_ANGLE_DEG)
RAMP_SLOPE_LEN_M = 1.60
RAMP_FLAT_LEN_M = 1.60
RAMP_WIDTH_Y_M = 2.20
RAMP_DECK_THICK_M = 0.020
RAMP_MU = 1.05

METADATA_JSON_BEGIN = "CHALLENGING_WAREHOUSE_V2_METADATA_JSON_BEGIN"
METADATA_JSON_END = "CHALLENGING_WAREHOUSE_V2_METADATA_JSON_END"


@dataclass(frozen=True)
class WorldAabb2D:
    name: str
    world_pt_center_x_m: float
    world_pt_center_y_m: float
    len_x_m: float
    len_y_m: float

    @property
    def x_min_m(self) -> float:
        return self.world_pt_center_x_m - 0.5 * self.len_x_m

    @property
    def x_max_m(self) -> float:
        return self.world_pt_center_x_m + 0.5 * self.len_x_m

    @property
    def y_min_m(self) -> float:
        return self.world_pt_center_y_m - 0.5 * self.len_y_m

    @property
    def y_max_m(self) -> float:
        return self.world_pt_center_y_m + 0.5 * self.len_y_m


@dataclass(frozen=True)
class RackBlockSpec:
    name: str
    aisle_label: str
    world_pt_center_x_m: float
    world_pt_center_y_m: float
    len_x_m: float
    depth_y_m: float
    num_bays: int
    height_m: float = 3.40


@dataclass(frozen=True)
class YieldingWorkerSpec:
    name: str
    behavior: str
    speed_mps: float
    loop: bool
    vest_rgba: str
    band_rgba: str
    helmet_rgba: str
    # (world_pt_x_m, world_pt_y_m, pause_s)
    waypoints: tuple[tuple[float, float, float], ...]
    yield_stop_radius_m: float = 1.15
    yield_detour_offset_m: float = 0.95
    yield_wait_before_detour_s: float = 1.5
    yield_corridor_half_width_m: float = 1.30
    trigger_robot_within_m: float = 0.0


@dataclass(frozen=True)
class DynamicVehicleSpec:
    name: str
    vehicle_kind: str
    speed_mps: float
    loop: bool
    waypoints: tuple[tuple[float, float, float], ...]
    footprint_half_x_m: float
    footprint_half_y_m: float
    yield_person_radius_m: float
    yield_stop_radius_m: float
    yield_detour_offset_m: float
    yield_wait_before_detour_s: float
    yield_corridor_half_width_m: float


@dataclass(frozen=True)
class OverheadLightSpec:
    name: str
    tone: str
    world_pt_x_m: float
    world_pt_y_m: float
    world_pt_z_m: float
    diffuse_rgba: str
    specular_rgba: str
    fixture_emissive_rgba: str
    cast_shadows: bool
    attenuation_range_m: float = 24.0


# Selective pallet rack blocks forming narrow aisles and blind T-intersections.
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
    # (a) Blind rack-corner emergence behind rack_nw_south with proximity trigger + sudden stop & pause.
    # Starts at (4.20, 5.25) -> 6.72 m from robot spawn (0, 0), holding behind rack until robot enters 6.00 m.
    YieldingWorkerSpec(
        name="worker_blind_stepout",
        behavior="blind_corner_emergence_sudden_stop_pause",
        speed_mps=0.95,
        loop=False,
        vest_rgba="0.18 0.72 0.44 1",
        band_rgba="0.94 0.94 0.18 1",
        helmet_rgba="0.15 0.45 0.82 1",
        waypoints=(
            (4.20, 5.25, 0.00),
            (1.45, 5.25, 0.25),
            (1.45, 1.35, 3.20),
            (1.45, -1.60, 1.50),
            (1.45, -5.20, 0.00),
        ),
        yield_stop_radius_m=1.15,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.50,
        yield_corridor_half_width_m=1.10,
        trigger_robot_within_m=6.00,
    ),
    # (b) Cross-aisle walker along X = 10.75 m who pauses mid-aisle and reverses direction.
    YieldingWorkerSpec(
        name="worker_crossing_aisle",
        behavior="cross_aisle_mid_pause_and_reverse",
        speed_mps=0.90,
        loop=True,
        vest_rgba="0.88 0.92 0.12 1",
        band_rgba="0.95 0.42 0.05 1",
        helmet_rgba="0.95 0.80 0.08 1",
        waypoints=(
            (10.75, -5.40, 1.40),
            (10.75, 0.00, 2.80),
            (10.75, -3.40, 1.20),
            (10.75, 5.40, 1.80),
            (10.75, 0.20, 2.40),
            (10.75, 3.40, 1.00),
        ),
        yield_stop_radius_m=1.15,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.50,
        yield_corridor_half_width_m=0.85,
    ),
    # (c) Aisle-sharing walker patrolling the east main spine (offset y = +/-1.05 m to share the 5 m aisle).
    YieldingWorkerSpec(
        name="worker_return_corridor",
        behavior="aisle_sharing_walker",
        speed_mps=1.00,
        loop=True,
        vest_rgba="0.96 0.46 0.08 1",
        band_rgba="0.94 0.94 0.22 1",
        helmet_rgba="0.94 0.94 0.94 1",
        waypoints=(
            (12.60, 1.05, 1.20),
            (22.80, 1.05, 1.40),
            (22.80, -1.05, 1.20),
            (12.60, -1.05, 1.40),
        ),
        yield_stop_radius_m=1.20,
        yield_detour_offset_m=0.95,
        yield_wait_before_detour_s=1.50,
        yield_corridor_half_width_m=1.25,
    ),
)

MOVING_FORKLIFT = DynamicVehicleSpec(
    name="moving_forklift_1",
    vehicle_kind="forklift",
    speed_mps=1.15,
    loop=True,
    waypoints=(
        (22.00, 10.95, 2.50),
        (4.20, 10.95, 2.50),
    ),
    footprint_half_x_m=FORKLIFT_HALF_LENGTH_M,
    footprint_half_y_m=FORKLIFT_HALF_WIDTH_M,
    yield_person_radius_m=FORKLIFT_FOOTPRINT_RADIUS_M,
    yield_stop_radius_m=2.00,
    yield_detour_offset_m=0.90,
    yield_wait_before_detour_s=2.50,
    yield_corridor_half_width_m=0.95,
)

MOTORIZED_PALLET_JACK = DynamicVehicleSpec(
    name="motorized_pallet_jack_1",
    vehicle_kind="pallet_jack",
    speed_mps=0.80,
    loop=True,
    waypoints=(
        (12.25, -5.75, 2.00),
        (23.00, -5.75, 1.50),
        (23.00, -10.85, 1.50),
        (12.25, -10.85, 2.00),
    ),
    footprint_half_x_m=0.74,
    footprint_half_y_m=0.36,
    yield_person_radius_m=PALLET_JACK_FOOTPRINT_RADIUS_M,
    yield_stop_radius_m=1.50,
    yield_detour_offset_m=1.10,
    yield_wait_before_detour_s=2.00,
    yield_corridor_half_width_m=1.20,
)

DYNAMIC_VEHICLES: tuple[DynamicVehicleSpec, ...] = (
    MOVING_FORKLIFT,
    MOTORIZED_PALLET_JACK,
)

OVERHEAD_LIGHTS: tuple[OverheadLightSpec, ...] = (
    # Warm 3000K high-bay fixtures (west dock bay, spawn junction, rolltainer bay, SE logistics aisle).
    OverheadLightSpec(
        name="bay_light_warm_sw",
        tone="warm",
        world_pt_x_m=-5.20,
        world_pt_y_m=-6.80,
        world_pt_z_m=3.70,
        diffuse_rgba="0.92 0.78 0.58 1",
        specular_rgba="0.24 0.20 0.15 1",
        fixture_emissive_rgba="0.98 0.84 0.62 1",
        cast_shadows=False,
    ),
    OverheadLightSpec(
        name="bay_light_warm_spine_w",
        tone="warm",
        world_pt_x_m=0.00,
        world_pt_y_m=0.00,
        world_pt_z_m=3.70,
        diffuse_rgba="0.90 0.77 0.60 1",
        specular_rgba="0.22 0.19 0.15 1",
        fixture_emissive_rgba="0.96 0.82 0.64 1",
        cast_shadows=True,
    ),
    OverheadLightSpec(
        name="bay_light_warm_rt",
        tone="warm",
        world_pt_x_m=6.20,
        world_pt_y_m=-8.20,
        world_pt_z_m=3.70,
        diffuse_rgba="0.92 0.78 0.58 1",
        specular_rgba="0.24 0.20 0.15 1",
        fixture_emissive_rgba="0.98 0.84 0.62 1",
        cast_shadows=False,
    ),
    OverheadLightSpec(
        name="bay_light_warm_se",
        tone="warm",
        world_pt_x_m=17.40,
        world_pt_y_m=-5.80,
        world_pt_z_m=3.70,
        diffuse_rgba="0.90 0.76 0.56 1",
        specular_rgba="0.22 0.18 0.14 1",
        fixture_emissive_rgba="0.96 0.82 0.60 1",
        cast_shadows=False,
    ),
    # Cool 5500K LED high-bay fixtures (epoxy patch bay, blind T-junction, 2-deg ramp lane, north forklift highway).
    OverheadLightSpec(
        name="bay_light_cool_nw",
        tone="cool",
        world_pt_x_m=-5.20,
        world_pt_y_m=7.40,
        world_pt_z_m=3.70,
        diffuse_rgba="0.76 0.86 0.98 1",
        specular_rgba="0.28 0.30 0.34 1",
        fixture_emissive_rgba="0.82 0.92 1.00 1",
        cast_shadows=False,
    ),
    OverheadLightSpec(
        name="bay_light_cool_spine_e",
        tone="cool",
        world_pt_x_m=12.00,
        world_pt_y_m=0.00,
        world_pt_z_m=3.70,
        diffuse_rgba="0.78 0.87 0.98 1",
        specular_rgba="0.26 0.28 0.32 1",
        fixture_emissive_rgba="0.84 0.92 1.00 1",
        cast_shadows=True,
    ),
    OverheadLightSpec(
        name="bay_light_cool_ramp",
        tone="cool",
        world_pt_x_m=17.40,
        world_pt_y_m=5.75,
        world_pt_z_m=3.70,
        diffuse_rgba="0.76 0.86 0.98 1",
        specular_rgba="0.26 0.28 0.32 1",
        fixture_emissive_rgba="0.82 0.92 1.00 1",
        cast_shadows=False,
    ),
    OverheadLightSpec(
        name="bay_light_cool_north_hwy",
        tone="cool",
        world_pt_x_m=13.00,
        world_pt_y_m=10.95,
        world_pt_z_m=3.70,
        diffuse_rgba="0.76 0.86 0.98 1",
        specular_rgba="0.26 0.28 0.32 1",
        fixture_emissive_rgba="0.82 0.92 1.00 1",
        cast_shadows=False,
    ),
)

# Floor clutter boxes (names include DEFAULT_MOVABLE_KEYWORDS so static PCD excludes them).
# Tuple: (name, world_cx, world_cy, sx, sy, sz, yaw_rad, rgba)
FLOOR_CLUTTER_BOXES: tuple[tuple[str, float, float, float, float, float, float, str], ...] = (
    # Cluttered rolltainer pickup bay flanks & rear stop (clean >= 2.4 m approach mouth at X in [4.9, 7.5]).
    ("movable_staged_freight_pallet_bay_west", 3.65, -8.65, 1.20, 1.10, 0.88, 0.0, "0.66 0.50 0.30 1"),
    ("movable_staged_freight_pallet_bay_rear", 6.20, -11.45, 1.40, 1.10, 0.90, 0.0, "0.72 0.56 0.36 1"),
    ("movable_dark_rubber_bumper_obstacle", 6.20, -10.30, 2.20, 0.16, 0.18, 0.0, "0.10 0.11 0.12 1"),
    ("movable_cargo_box_bay_west", 3.65, -6.85, 0.52, 0.44, 0.48, 0.25, "0.75 0.59 0.39 1"),
    ("movable_cargo_box_bay_east", 8.85, -6.75, 0.56, 0.42, 0.56, -0.20, "0.16 0.34 0.64 1"),
    # Staggered dock/aisle boxes clear of all dynamic lanes & floor test zones.
    ("movable_cargo_box_aisle_nw", 6.80, 6.25, 0.85, 0.70, 0.58, -0.15, "0.76 0.60 0.40 1"),
    ("movable_dock_pallet_west_1", -8.45, 8.60, 1.20, 1.20, 0.86, 0.0, "0.64 0.48 0.28 1"),
    ("movable_dock_pallet_west_2", -8.45, 10.60, 1.20, 1.20, 0.92, 0.12, "0.74 0.58 0.38 1"),
    ("movable_dock_pallet_east_1", 24.90, 3.60, 1.10, 1.10, 0.84, 0.0, "0.68 0.52 0.32 1"),
    ("movable_dock_pallet_east_2", 24.90, -3.40, 1.10, 1.10, 0.78, -0.10, "0.74 0.58 0.38 1"),
    ("movable_staged_freight_pallet_east_dock", 24.90, 1.20, 1.10, 1.00, 0.76, 0.05, "0.70 0.54 0.34 1"),
)

BAY_BOLLARDS_WORLD_XY: tuple[tuple[str, float, float], ...] = (
    ("bay_bollard_obstacle_w", 4.40, -6.55),
    ("bay_bollard_obstacle_e", 8.15, -6.55),
)


def _with_cast_shadows(vis_xml: str, cast_shadows: bool = True) -> str:
    flag = "true" if cast_shadows else "false"
    return vis_xml.replace("</visual>", f"<cast_shadows>{flag}</cast_shadows></visual>", 1)


def _col_box_surface_xml(
    name: str,
    world_cx_m: float,
    world_cy_m: float,
    world_cz_m: float,
    sx_m: float,
    sy_m: float,
    sz_m: float,
    *,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
    mu: float = 1.20,
    mu2: float = 1.20,
) -> str:
    return (
        f'        <collision name="{name}">'
        f"<pose>{world_cx_m:.4f} {world_cy_m:.4f} {world_cz_m:.5f} "
        f"{roll_rad:.6f} {pitch_rad:.6f} {yaw_rad:.6f}</pose>"
        f"<geometry><box><size>{sx_m:.4f} {sy_m:.4f} {sz_m:.5f}</size></box></geometry>"
        f"<surface><friction><ode><mu>{mu:.2f}</mu><mu2>{mu2:.2f}</mu2></ode></friction></surface>"
        f"</collision>"
    )


def _ramp_geometry_metrics() -> dict[str, float]:
    """Compute exact world-frame geometry of the 2.0-degree ramp pad."""
    cos_a = math.cos(RAMP_ANGLE_RAD)
    sin_a = math.sin(RAMP_ANGLE_RAD)
    horiz_slope_m = RAMP_SLOPE_LEN_M * cos_a
    plateau_top_z_m = RAMP_SLOPE_LEN_M * sin_a
    total_len_x_m = 2.0 * horiz_slope_m + RAMP_FLAT_LEN_M
    world_cx_m, world_cy_m, _ = WORLD_T_RAMP_PAD
    x_start_m = world_cx_m - 0.5 * total_len_x_m
    x_flat_start_m = x_start_m + horiz_slope_m
    x_flat_end_m = x_flat_start_m + RAMP_FLAT_LEN_M
    x_end_m = x_flat_end_m + horiz_slope_m
    return {
        "world_cx_m": world_cx_m,
        "world_cy_m": world_cy_m,
        "horiz_slope_m": horiz_slope_m,
        "plateau_top_z_m": plateau_top_z_m,
        "total_len_x_m": total_len_x_m,
        "x_start_m": x_start_m,
        "x_flat_start_m": x_flat_start_m,
        "x_flat_end_m": x_flat_end_m,
        "x_end_m": x_end_m,
        "y_min_m": world_cy_m - 0.5 * RAMP_WIDTH_Y_M,
        "y_max_m": world_cy_m + 0.5 * RAMP_WIDTH_Y_M,
    }


def build_world_metadata() -> dict[str, Any]:
    """Return exact world-frame coordinates & parameters for all test zones, movers, and lights."""
    ramp = _ramp_geometry_metrics()
    dock_cx, dock_cy, _ = WORLD_T_DOCK_PLATE
    dock_tot_x = DOCK_PLATE_CORE_LEN_X_M + 2.0 * DOCK_PLATE_BEVEL_WIDTH_M
    dock_tot_y = DOCK_PLATE_CORE_LEN_Y_M + 2.0 * DOCK_PLATE_BEVEL_WIDTH_M
    epoxy_cx, epoxy_cy, _ = WORLD_T_EPOXY_PATCH
    sx, sy, sz, syaw = WORLD_T_ROBOT_SPAWN
    return {
        "schema_version": "2.0",
        "world_name": "warehouse_challenging_dynamic",
        "frame": "world",
        "hall_bounds_m": {
            "x_min_m": HALL_X_MIN_M,
            "x_max_m": HALL_X_MAX_M,
            "y_min_m": HALL_Y_MIN_M,
            "y_max_m": HALL_Y_MAX_M,
            "ceiling_z_m": CEILING_Z_M,
        },
        "world_T_robot_spawn": {
            "x_m": sx,
            "y_m": sy,
            "z_m": sz,
            "yaw_rad": syaw,
        },
        "world_T_rolltainer0": {
            "x_m": WORLD_T_ROLLTAINER0[0],
            "y_m": WORLD_T_ROLLTAINER0[1],
            "yaw_rad": WORLD_T_ROLLTAINER0[2],
        },
        "floor_realism_zones": {
            "dock_plate": {
                "model_name": "floor_dock_plate_bay",
                "world_t_center_m": [dock_cx, dock_cy, 0.0],
                "x_range_m": [round(dock_cx - 0.5 * dock_tot_x, 4), round(dock_cx + 0.5 * dock_tot_x, 4)],
                "y_range_m": [round(dock_cy - 0.5 * dock_tot_y, 4), round(dock_cy + 0.5 * dock_tot_y, 4)],
                "height_m": DOCK_PLATE_HEIGHT_M,
                "bevel_width_m": DOCK_PLATE_BEVEL_WIDTH_M,
                "mu": DOCK_PLATE_MU,
                "mu2": DOCK_PLATE_MU,
            },
            "expansion_seams": {
                "model_name": "floor_expansion_seams",
                "seam_world_xs_m": list(EXPANSION_SEAM_XS_M),
                "x_range_m": [
                    round(min(EXPANSION_SEAM_XS_M) - 0.5 * EXPANSION_SEAM_WIDTH_X_M, 4),
                    round(max(EXPANSION_SEAM_XS_M) + 0.5 * EXPANSION_SEAM_WIDTH_X_M, 4),
                ],
                "y_range_m": [round(-0.5 * EXPANSION_SEAM_Y_SPAN_M, 4), round(0.5 * EXPANSION_SEAM_Y_SPAN_M, 4)],
                "strip_width_x_m": EXPANSION_SEAM_WIDTH_X_M,
                "height_m": EXPANSION_SEAM_HEIGHT_M,
                "mu": EXPANSION_SEAM_MU,
                "mu2": EXPANSION_SEAM_MU,
            },
            "glossy_epoxy_patch": {
                "model_name": "floor_epoxy_slip_patch_markers",
                "world_t_center_m": [epoxy_cx, epoxy_cy, 0.0],
                "x_range_m": [
                    round(epoxy_cx - 0.5 * EPOXY_PATCH_LEN_X_M, 4),
                    round(epoxy_cx + 0.5 * EPOXY_PATCH_LEN_X_M, 4),
                ],
                "y_range_m": [
                    round(epoxy_cy - 0.5 * EPOXY_PATCH_LEN_Y_M, 4),
                    round(epoxy_cy + 0.5 * EPOXY_PATCH_LEN_Y_M, 4),
                ],
                "height_m": EPOXY_PATCH_HEIGHT_M,
                "mu": EPOXY_PATCH_MU,
                "mu2": EPOXY_PATCH_MU,
            },
            "ramp_pad_2deg": {
                "model_name": "floor_ramp_pad_2deg",
                "world_t_center_m": [ramp["world_cx_m"], ramp["world_cy_m"], 0.0],
                "x_range_m": [round(ramp["x_start_m"], 4), round(ramp["x_end_m"], 4)],
                "y_range_m": [round(ramp["y_min_m"], 4), round(ramp["y_max_m"], 4)],
                "slope_deg": RAMP_ANGLE_DEG,
                "plateau_x_range_m": [round(ramp["x_flat_start_m"], 4), round(ramp["x_flat_end_m"], 4)],
                "plateau_top_z_m": round(ramp["plateau_top_z_m"], 5),
                "mu": RAMP_MU,
                "mu2": RAMP_MU,
            },
        },
        "dynamic_pedestrians": [
            {
                "model_name": w.name,
                "behavior": w.behavior,
                "speed_mps": w.speed_mps,
                "loop": w.loop,
                "trigger_robot_within_m": w.trigger_robot_within_m,
                "waypoints_world_x_y_pause": [list(wp) for wp in w.waypoints],
            }
            for w in YIELDING_WORKERS
        ],
        "dynamic_vehicles": [
            {
                "model_name": v.name,
                "vehicle_kind": v.vehicle_kind,
                "speed_mps": v.speed_mps,
                "loop": v.loop,
                "waypoints_world_x_y_pause": [list(wp) for wp in v.waypoints],
            }
            for v in DYNAMIC_VEHICLES
        ],
        "overhead_lights": [
            {
                "name": lt.name,
                "tone": lt.tone,
                "world_pt_m": [lt.world_pt_x_m, lt.world_pt_y_m, lt.world_pt_z_m],
                "cast_shadows": lt.cast_shadows,
            }
            for lt in OVERHEAD_LIGHTS
        ],
        "static_pcd_contract": {
            "pcd_file": "worlds/warehouse/warehouse_challenging_dynamic.pcd",
            "slice_z_m": 0.120,
            "step_m": 0.005,
            "allowed_static_models": ["warehouse_shell"] + [rb.name for rb in RACK_BLOCKS],
            "zero_dynamic_objects": True,
        },
    }


def list_permanent_architecture_aabbs_2d() -> list[WorldAabb2D]:
    """Return 2D world-frame AABBs of ONLY permanent walls, fixed columns, and fixed racking."""
    hall_cx_m = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy_m = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx_m = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly_m = HALL_Y_MAX_M - HALL_Y_MIN_M
    arch: list[WorldAabb2D] = [
        WorldAabb2D("west_wall", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M),
        WorldAabb2D("east_wall", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M),
        WorldAabb2D("north_wall", hall_cx_m, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx_m, WALL_THICK_M),
        WorldAabb2D("south_wall", hall_cx_m, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx_m, WALL_THICK_M),
    ]
    for idx, world_px_m in enumerate(PILASTER_XS_M, start=1):
        arch.append(WorldAabb2D(f"pil_n_{idx}", world_px_m, HALL_Y_MAX_M - 0.5 * PILASTER_SIZE_M, PILASTER_SIZE_M, PILASTER_SIZE_M))
        arch.append(WorldAabb2D(f"pil_s_{idx}", world_px_m, HALL_Y_MIN_M + 0.5 * PILASTER_SIZE_M, PILASTER_SIZE_M, PILASTER_SIZE_M))
    for rb in RACK_BLOCKS:
        arch.append(WorldAabb2D(rb.name, rb.world_pt_center_x_m, rb.world_pt_center_y_m, rb.len_x_m + 0.44, rb.depth_y_m + 0.22))
    return arch


def list_static_obstacle_aabbs_2d() -> list[WorldAabb2D]:
    """Return 2D world-frame AABBs of all walls, columns, racks, clutter, and parked equipment."""
    obs = list_permanent_architecture_aabbs_2d()
    for name, world_cx_m, world_cy_m, sx_m, sy_m, _, yaw_rad, _ in FLOOR_CLUTTER_BOXES:
        cc, ss = abs(math.cos(yaw_rad)), abs(math.sin(yaw_rad))
        obs.append(WorldAabb2D(name, world_cx_m, world_cy_m, sx_m * cc + sy_m * ss, sx_m * ss + sy_m * cc))
    for bname, world_bx_m, world_by_m in BAY_BOLLARDS_WORLD_XY:
        obs.append(WorldAabb2D(bname, world_bx_m, world_by_m, 0.16, 0.16))
    obs.append(WorldAabb2D("staged_rolltainer_neighbor", WORLD_T_BAY_NEIGHBOR_ROLLTAINER[0], WORLD_T_BAY_NEIGHBOR_ROLLTAINER[1], 0.86, 1.16))
    obs.append(WorldAabb2D("parked_forklift", WORLD_T_PARKED_FORKLIFT[0], WORLD_T_PARKED_FORKLIFT[1], 3.44, 1.24))
    obs.append(WorldAabb2D("parked_pallet_jack_east", WORLD_T_PARKED_PALLET_JACK_EAST[0], WORLD_T_PARKED_PALLET_JACK_EAST[1], 0.64, 1.48))
    obs.append(WorldAabb2D("aisle_spill_zone", WORLD_PT_SPILL_ZONE_CENTER[0], WORLD_PT_SPILL_ZONE_CENTER[1], 1.70, 1.40))
    return obs


def aabbs_overlap(a: WorldAabb2D, b: WorldAabb2D, pad_m: float = 0.0) -> bool:
    return (
        (a.x_min_m - pad_m) < b.x_max_m
        and (a.x_max_m + pad_m) > b.x_min_m
        and (a.y_min_m - pad_m) < b.y_max_m
        and (a.y_max_m + pad_m) > b.y_min_m
    )


def _swept_route_aabb(
    name: str,
    waypoints: tuple[tuple[float, float, float], ...],
    half_x_m: float,
    half_y_m: float,
) -> WorldAabb2D:
    xs = [wp[0] for wp in waypoints]
    ys = [wp[1] for wp in waypoints]
    x_min_m = min(xs) - half_x_m
    x_max_m = max(xs) + half_x_m
    y_min_m = min(ys) - half_y_m
    y_max_m = max(ys) + half_y_m
    return WorldAabb2D(
        name=name,
        world_pt_center_x_m=0.5 * (x_min_m + x_max_m),
        world_pt_center_y_m=0.5 * (y_min_m + y_max_m),
        len_x_m=x_max_m - x_min_m,
        len_y_m=y_max_m - y_min_m,
    )


def check_challenging_warehouse_v2_clearances(margin_m: float = 0.25) -> list[str]:
    """Verify zero static overlaps at spawn, rolltainer bay, floor zones, and all dynamic routes."""
    obstacles = list_static_obstacle_aabbs_2d()
    issues: list[str] = []

    world_rx_m, world_ry_m, _, _ = WORLD_T_ROBOT_SPAWN
    robot_box = WorldAabb2D("robot_spawn", world_rx_m, world_ry_m, 2.0 * ROBOT_HALF_LENGTH_M, 2.0 * ROBOT_HALF_WIDTH_M)
    for obs in obstacles:
        if aabbs_overlap(robot_box, obs, pad_m=1.20):
            issues.append(f"robot spawn too close to {obs.name}")

    # Verify rolltainer_0 and its long-side entry corridor stay clear.
    world_rt_x_m, world_rt_y_m, _ = WORLD_T_ROLLTAINER0
    rt_box = WorldAabb2D("rolltainer_0", world_rt_x_m, world_rt_y_m, 2.20, 0.60)
    for obs in obstacles:
        if aabbs_overlap(rt_box, obs, pad_m=0.45):
            issues.append(f"rolltainer_0 overlaps/crowds {obs.name}")
    bay_approach = WorldAabb2D("rolltainer_approach_lane", world_rt_x_m, -6.90, 2.20, 2.60)
    for obs in obstacles:
        if aabbs_overlap(bay_approach, obs, pad_m=0.10):
            issues.append(f"rolltainer approach lane overlaps {obs.name}")

    # Verify all 4 floor realism test zones are clear of static obstacles and robot spawn.
    ramp = _ramp_geometry_metrics()
    floor_zone_boxes = (
        WorldAabb2D(
            "floor_dock_plate_bay",
            WORLD_T_DOCK_PLATE[0],
            WORLD_T_DOCK_PLATE[1],
            DOCK_PLATE_CORE_LEN_X_M + 2.0 * DOCK_PLATE_BEVEL_WIDTH_M,
            DOCK_PLATE_CORE_LEN_Y_M + 2.0 * DOCK_PLATE_BEVEL_WIDTH_M,
        ),
        WorldAabb2D(
            "floor_epoxy_slip_patch_markers",
            WORLD_T_EPOXY_PATCH[0],
            WORLD_T_EPOXY_PATCH[1],
            EPOXY_PATCH_LEN_X_M,
            EPOXY_PATCH_LEN_Y_M,
        ),
        WorldAabb2D(
            "floor_ramp_pad_2deg",
            ramp["world_cx_m"],
            ramp["world_cy_m"],
            ramp["total_len_x_m"],
            RAMP_WIDTH_Y_M,
        ),
    )
    for fz in floor_zone_boxes:
        if aabbs_overlap(fz, robot_box, pad_m=0.50):
            issues.append(f"{fz.name} overlaps robot spawn")
        for obs in obstacles:
            if aabbs_overlap(fz, obs, pad_m=0.20):
                issues.append(f"{fz.name} overlaps {obs.name}")

    def _check_route(
        name: str,
        waypoints: tuple[tuple[float, float, float], ...],
        loop: bool,
        half_along_m: float,
        half_across_m: float,
    ) -> None:
        if math.hypot(waypoints[0][0] - world_rx_m, waypoints[0][1] - world_ry_m) < 3.0:
            issues.append(f"{name} starts too close to robot spawn")
        seg_count = len(waypoints) if loop else len(waypoints) - 1
        for i in range(seg_count):
            world_x0_m, world_y0_m, _ = waypoints[i]
            world_x1_m, world_y1_m, _ = waypoints[(i + 1) % len(waypoints)]
            world_vec_dx_m = world_x1_m - world_x0_m
            world_vec_dy_m = world_y1_m - world_y0_m
            dist_m = math.hypot(world_vec_dx_m, world_vec_dy_m)
            if dist_m <= 1e-9:
                continue
            seg_yaw_rad = math.atan2(world_vec_dy_m, world_vec_dx_m)
            cc, ss = abs(math.cos(seg_yaw_rad)), abs(math.sin(seg_yaw_rad))
            probe_lx_m = 2.0 * (half_along_m * cc + half_across_m * ss)
            probe_ly_m = 2.0 * (half_along_m * ss + half_across_m * cc)
            steps = max(2, int(math.ceil(dist_m / 0.15)))
            for k in range(steps + 1):
                alpha = k / float(steps)
                world_px_m = world_x0_m + world_vec_dx_m * alpha
                world_py_m = world_y0_m + world_vec_dy_m * alpha
                probe = WorldAabb2D(name, world_px_m, world_py_m, probe_lx_m, probe_ly_m)
                for obs in obstacles:
                    if aabbs_overlap(probe, obs, pad_m=margin_m):
                        issues.append(f"{name} seg {i} ({world_px_m:.2f},{world_py_m:.2f}) overlaps {obs.name}")
                        return

    mover_envelopes: list[WorldAabb2D] = []
    for worker in YIELDING_WORKERS:
        _check_route(worker.name, worker.waypoints, worker.loop, WORKER_FOOTPRINT_RADIUS_M, WORKER_FOOTPRINT_RADIUS_M)
        mover_envelopes.append(_swept_route_aabb(worker.name, worker.waypoints, WORKER_FOOTPRINT_RADIUS_M, WORKER_FOOTPRINT_RADIUS_M))

    for veh in DYNAMIC_VEHICLES:
        _check_route(veh.name, veh.waypoints, veh.loop, veh.footprint_half_x_m, veh.footprint_half_y_m)
        env_r = max(veh.footprint_half_x_m, veh.footprint_half_y_m)
        mover_envelopes.append(_swept_route_aabb(veh.name, veh.waypoints, env_r, veh.footprint_half_y_m))

    # Pairwise non-overlapping check across all dynamic movers.
    for i in range(len(mover_envelopes)):
        for j in range(i + 1, len(mover_envelopes)):
            if aabbs_overlap(mover_envelopes[i], mover_envelopes[j], pad_m=0.20):
                issues.append(
                    f"dynamic mover routes overlap: {mover_envelopes[i].name} vs {mover_envelopes[j].name}"
                )
    return issues


def _render_building_shell_xml() -> str:
    hall_cx_m = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy_m = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx_m = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly_m = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz_m = 0.5 * WALL_HEIGHT_M

    dado_h_m = 2.00
    trim_h_m = 0.10
    upper_h_m = WALL_HEIGHT_M - dado_h_m - trim_h_m
    upper_cz_m = dado_h_m + trim_h_m + 0.5 * upper_h_m

    dado_rgba = "0.49 0.52 0.55 1"
    trim_rgba = "0.26 0.29 0.33 1"
    upper_rgba = "0.87 0.89 0.91 1"
    col_steel = "0.24 0.27 0.31 1"

    parts: list[str] = [
        col_box_xml("west_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy_m, wall_cz_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("east_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy_m, wall_cz_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("north_wall_col", hall_cx_m, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz_m, hall_lx_m, WALL_THICK_M, WALL_HEIGHT_M),
        col_box_xml("south_wall_col", hall_cx_m, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz_m, hall_lx_m, WALL_THICK_M, WALL_HEIGHT_M),
    ]
    wall_defs = (
        ("west", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M),
        ("east", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy_m, WALL_THICK_M, hall_ly_m + 2.0 * WALL_THICK_M),
        ("north", hall_cx_m, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx_m, WALL_THICK_M),
        ("south", hall_cx_m, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx_m, WALL_THICK_M),
    )
    for wname, world_wx_m, world_wy_m, lx_m, ly_m in wall_defs:
        parts.append(vis_box_xml(f"{wname}_dado", world_wx_m, world_wy_m, 0.5 * dado_h_m, lx_m, ly_m, dado_h_m, dado_rgba))
        parts.append(vis_box_xml(f"{wname}_trim", world_wx_m, world_wy_m, dado_h_m + 0.5 * trim_h_m, lx_m, ly_m, trim_h_m, trim_rgba))
        parts.append(vis_box_xml(f"{wname}_upper", world_wx_m, world_wy_m, upper_cz_m, lx_m, ly_m, upper_h_m, upper_rgba))

    # Fixed structural columns (wall pilasters) with both collision and shadow-casting visuals.
    for idx, world_px_m in enumerate(PILASTER_XS_M, start=1):
        world_py_n_m = HALL_Y_MAX_M - 0.5 * PILASTER_SIZE_M
        world_py_s_m = HALL_Y_MIN_M + 0.5 * PILASTER_SIZE_M
        parts.append(col_box_xml(f"pil_n_{idx}_col", world_px_m, world_py_n_m, wall_cz_m, PILASTER_SIZE_M, PILASTER_SIZE_M, WALL_HEIGHT_M))
        parts.append(_with_cast_shadows(vis_box_xml(f"pil_n_{idx}", world_px_m, world_py_n_m, wall_cz_m, PILASTER_SIZE_M, PILASTER_SIZE_M, WALL_HEIGHT_M, col_steel)))
        parts.append(col_box_xml(f"pil_s_{idx}_col", world_px_m, world_py_s_m, wall_cz_m, PILASTER_SIZE_M, PILASTER_SIZE_M, WALL_HEIGHT_M))
        parts.append(_with_cast_shadows(vis_box_xml(f"pil_s_{idx}", world_px_m, world_py_s_m, wall_cz_m, PILASTER_SIZE_M, PILASTER_SIZE_M, WALL_HEIGHT_M, col_steel)))

    # Wall bay signs for vision tests.
    for idx, (world_bx_m, tex_name) in enumerate(((-5.20, "bay_1.png"), (6.20, "bay_2.png"), (17.40, "bay_3.png"), (22.00, "bay_4.png")), start=1):
        parts.append(vis_box_xml(f"north_bay_sign_{idx}", world_bx_m, HALL_Y_MAX_M - 0.02, 2.75, 0.85, 0.02, 0.65, "1 1 1 1", tex=tex_name, roughness=0.42))

    parts.extend(render_electrical_cabinet_parts("elec_south_1", 10.5, HALL_Y_MIN_M + 0.14, facing_axis="+y", wall_height_m=WALL_HEIGHT_M))
    parts.extend(render_electrical_cabinet_parts("elec_east_1", HALL_X_MAX_M - 0.14, 0.0, facing_axis="-x", wall_height_m=WALL_HEIGHT_M))

    body = "\n".join(parts)
    return f"""    <model name="warehouse_shell">
      <static>true</static>
      <link name="structure">
{body}
      </link>
    </model>"""


def _render_overhead_lights_xml() -> tuple[str, str]:
    """Render warm/cool overhead bay <light> tags and visual-only ceiling luminaire housings."""
    light_blocks: list[str] = []
    fixture_parts: list[str] = []
    housing_rgba = "0.20 0.22 0.25 1"

    for lt in OVERHEAD_LIGHTS:
        shadow_str = "true" if lt.cast_shadows else "false"
        light_blocks.append(
            f"""    <light type="point" name="{lt.name}">
      <cast_shadows>{shadow_str}</cast_shadows>
      <pose>{lt.world_pt_x_m:.2f} {lt.world_pt_y_m:.2f} {lt.world_pt_z_m:.2f} 0 0 0</pose>
      <diffuse>{lt.diffuse_rgba}</diffuse>
      <specular>{lt.specular_rgba}</specular>
      <attenuation>
        <range>{lt.attenuation_range_m:.1f}</range>
        <constant>0.42</constant>
        <linear>0.028</linear>
        <quadratic>0.0018</quadratic>
      </attenuation>
    </light>"""
        )
        fixture_parts.append(
            vis_box_xml(f"{lt.name}_housing", lt.world_pt_x_m, lt.world_pt_y_m, 3.81, 1.30, 0.42, 0.06, housing_rgba)
        )
        fixture_parts.append(
            vis_box_xml(
                f"{lt.name}_panel",
                lt.world_pt_x_m,
                lt.world_pt_y_m,
                3.775,
                1.18,
                0.34,
                0.012,
                lt.diffuse_rgba,
                emissive=lt.fixture_emissive_rgba,
            )
        )

    fixtures_model = f"""    <model name="warehouse_overhead_fixtures">
      <static>true</static>
      <link name="fixtures">
{chr(10).join(fixture_parts)}
      </link>
    </model>"""
    return "\n".join(light_blocks), fixtures_model


def _render_floor_markings_xml() -> str:
    hall_cx_m = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy_m = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx_m = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly_m = HALL_Y_MAX_M - HALL_Y_MIN_M

    yellow_line = "0.94 0.76 0.08 1"
    white_zebra = "0.92 0.93 0.95 1"
    stage_green = "0.20 0.64 0.36 1"
    blue_lane = "0.18 0.46 0.80 1"
    red_caution = "0.86 0.18 0.14 1"

    parts: list[str] = [
        # Base textured slate concrete floor finish.
        vis_box_xml(
            "slate_floor_finish",
            hall_cx_m,
            hall_cy_m,
            0.0004,
            hall_lx_m,
            hall_ly_m,
            0.0008,
            "0.86 0.90 0.95 1",
            tex="concrete_slate_floor.png",
            roughness=0.55,
            metalness=0.05,
            spec="0.22 0.24 0.28 1",
        ),
        # Polished concrete texture strip along the wide north forklift highway for visual contrast.
        vis_box_xml(
            "north_highway_polished_strip",
            13.00,
            10.95,
            0.0009,
            23.00,
            3.10,
            0.0006,
            "0.92 0.94 0.96 1",
            tex="concrete_polished_floor.png",
            roughness=0.32,
            metalness=0.08,
            spec="0.34 0.36 0.40 1",
        ),
        # Main spine lane borders along Y = +-1.95 m + center dashed vision guidance stripes.
        vis_box_xml("spine_line_n", 8.0, 1.95, 0.0014, 32.0, 0.08, 0.0010, yellow_line),
        vis_box_xml("spine_line_s", 8.0, -1.95, 0.0014, 32.0, 0.08, 0.0010, yellow_line),
        # North forklift highway boundary markings.
        vis_box_xml("north_hwy_line_s", 13.00, 9.35, 0.0014, 23.0, 0.08, 0.0010, yellow_line),
        vis_box_xml("north_hwy_line_n", 13.00, 12.50, 0.0014, 23.0, 0.08, 0.0010, yellow_line),
        # SE pallet jack loop lane markers.
        vis_box_xml("se_lane_border_n", 17.60, -4.55, 0.0014, 11.6, 0.07, 0.0010, blue_lane),
        vis_box_xml("se_lane_border_s", 17.60, -12.10, 0.0014, 11.6, 0.07, 0.0010, blue_lane),
        # Robot spawn staging bay around (0.0, 0.0).
        vis_box_xml("spawn_bay_n", 0.0, 0.85, 0.0015, 1.70, 0.06, 0.0010, stage_green),
        vis_box_xml("spawn_bay_s", 0.0, -0.85, 0.0015, 1.70, 0.06, 0.0010, stage_green),
        vis_box_xml("spawn_bay_w", -0.85, 0.0, 0.0015, 0.06, 1.76, 0.0010, stage_green),
        vis_box_xml("spawn_bay_e", 0.85, 0.0, 0.0015, 0.06, 1.76, 0.0010, stage_green),
        # Cluttered rolltainer pickup bay floor box around (6.20, -8.50).
        vis_box_xml("rt_bay_w", 4.75, -8.50, 0.0015, 0.08, 2.40, 0.0010, yellow_line),
        vis_box_xml("rt_bay_e", 7.65, -8.50, 0.0015, 0.08, 2.40, 0.0010, yellow_line),
        vis_box_xml("rt_bay_s", 6.20, -9.70, 0.0015, 2.98, 0.08, 0.0010, yellow_line),
        # High-contrast camera vision test floor markers near blind corners and floor test bays.
        vis_box_xml("vision_marker_dock_bay", -5.20, -5.20, 0.0015, 1.60, 0.24, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.45),
        vis_box_xml("vision_marker_epoxy_bay", -5.20, 5.70, 0.0015, 1.80, 0.24, 0.0010, "1 1 1 1", tex="hazard_red_white.png", roughness=0.45),
        vis_box_xml("vision_marker_ramp_entry_w", 14.35, 5.75, 0.0015, 0.24, 2.20, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.45),
        vis_box_xml("vision_marker_ramp_entry_e", 20.45, 5.75, 0.0015, 0.24, 2.20, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.45),
        vis_box_xml("vision_stop_bar_blind_w", 2.15, 2.25, 0.0015, 1.40, 0.14, 0.0010, red_caution),
    ]

    # Centerline dashed vision guidance ticks along the main spine.
    for idx, world_dx_m in enumerate((-6.0, -3.5, 4.2, 6.2, 8.2, 14.2, 16.6, 19.0, 21.4)):
        parts.append(vis_box_xml(f"spine_center_dash_{idx}", world_dx_m, 0.0, 0.0014, 0.90, 0.06, 0.0010, white_zebra))

    # Pedestrian crosswalk zebra stripes at BOTH blind crossing zones (X = 1.45 m and X = 10.75 m).
    for idx, world_zy_m in enumerate((-1.40, -0.84, -0.28, 0.28, 0.84, 1.40)):
        parts.append(vis_box_xml(f"zebra_t_{idx}", 10.75, world_zy_m, 0.0016, 1.10, 0.26, 0.0010, white_zebra))
        parts.append(vis_box_xml(f"zebra_blind_w_{idx}", 1.45, world_zy_m, 0.0016, 0.95, 0.24, 0.0010, white_zebra))

    body = "\n".join(parts)
    return f"""    <model name="warehouse_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_floor_realism_zones_xml() -> str:
    """Render all 4 floor realism test zones with primitive box collisions and calibrated friction."""
    models: list[str] = []

    # 1. Low-profile 3 mm bevelled-lip steel dock plate in West-South side bay.
    dock_cx_m, dock_cy_m, _ = WORLD_T_DOCK_PLATE
    h_m = DOCK_PLATE_HEIGHT_M
    w_bev_m = DOCK_PLATE_BEVEL_WIDTH_M
    bevel_rad = math.atan2(h_m, w_bev_m)
    cos_b = math.cos(bevel_rad)
    sin_b = math.sin(bevel_rad)
    bevel_slope_len_m = math.hypot(w_bev_m, h_m)
    bevel_cz_m = 0.5 * h_m - 0.5 * h_m * cos_b
    bevel_shift_m = 0.5 * h_m * sin_b

    steel_rgba = "0.42 0.46 0.50 1"
    steel_spec = "0.42 0.44 0.48 1"
    lip_rgba = "0.94 0.74 0.08 1"

    dock_parts: list[str] = [
        _col_box_surface_xml(
            "dock_plate_core_col",
            dock_cx_m,
            dock_cy_m,
            0.5 * h_m,
            DOCK_PLATE_CORE_LEN_X_M,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            mu=DOCK_PLATE_MU,
            mu2=DOCK_PLATE_MU,
        ),
        vis_box_xml(
            "dock_plate_core_vis",
            dock_cx_m,
            dock_cy_m,
            0.5 * h_m,
            DOCK_PLATE_CORE_LEN_X_M,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            steel_rgba,
            spec=steel_spec,
            roughness=0.35,
            metalness=0.65,
        ),
        # West bevel lip (rises toward +X -> pitch = -bevel_rad).
        _col_box_surface_xml(
            "dock_plate_bevel_west_col",
            dock_cx_m - 0.5 * DOCK_PLATE_CORE_LEN_X_M - 0.5 * w_bev_m + bevel_shift_m,
            dock_cy_m,
            bevel_cz_m,
            bevel_slope_len_m,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            pitch_rad=-bevel_rad,
            mu=DOCK_PLATE_MU,
            mu2=DOCK_PLATE_MU,
        ),
        vis_box_xml(
            "dock_plate_bevel_west_vis",
            dock_cx_m - 0.5 * DOCK_PLATE_CORE_LEN_X_M - 0.5 * w_bev_m + bevel_shift_m,
            dock_cy_m,
            bevel_cz_m,
            bevel_slope_len_m,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            lip_rgba,
            pitch=-bevel_rad,
        ),
        # East bevel lip (falls toward +X -> pitch = +bevel_rad).
        _col_box_surface_xml(
            "dock_plate_bevel_east_col",
            dock_cx_m + 0.5 * DOCK_PLATE_CORE_LEN_X_M + 0.5 * w_bev_m - bevel_shift_m,
            dock_cy_m,
            bevel_cz_m,
            bevel_slope_len_m,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            pitch_rad=+bevel_rad,
            mu=DOCK_PLATE_MU,
            mu2=DOCK_PLATE_MU,
        ),
        vis_box_xml(
            "dock_plate_bevel_east_vis",
            dock_cx_m + 0.5 * DOCK_PLATE_CORE_LEN_X_M + 0.5 * w_bev_m - bevel_shift_m,
            dock_cy_m,
            bevel_cz_m,
            bevel_slope_len_m,
            DOCK_PLATE_CORE_LEN_Y_M,
            h_m,
            lip_rgba,
            pitch=+bevel_rad,
        ),
        # North bevel lip (falls toward +Y -> roll = -bevel_rad).
        _col_box_surface_xml(
            "dock_plate_bevel_north_col",
            dock_cx_m,
            dock_cy_m + 0.5 * DOCK_PLATE_CORE_LEN_Y_M + 0.5 * w_bev_m - bevel_shift_m,
            bevel_cz_m,
            DOCK_PLATE_CORE_LEN_X_M,
            bevel_slope_len_m,
            h_m,
            roll_rad=-bevel_rad,
            mu=DOCK_PLATE_MU,
            mu2=DOCK_PLATE_MU,
        ),
        vis_box_xml(
            "dock_plate_bevel_north_vis",
            dock_cx_m,
            dock_cy_m + 0.5 * DOCK_PLATE_CORE_LEN_Y_M + 0.5 * w_bev_m - bevel_shift_m,
            bevel_cz_m,
            DOCK_PLATE_CORE_LEN_X_M,
            bevel_slope_len_m,
            h_m,
            lip_rgba,
            roll=-bevel_rad,
        ),
        # South bevel lip (rises toward +Y -> roll = +bevel_rad).
        _col_box_surface_xml(
            "dock_plate_bevel_south_col",
            dock_cx_m,
            dock_cy_m - 0.5 * DOCK_PLATE_CORE_LEN_Y_M - 0.5 * w_bev_m + bevel_shift_m,
            bevel_cz_m,
            DOCK_PLATE_CORE_LEN_X_M,
            bevel_slope_len_m,
            h_m,
            roll_rad=+bevel_rad,
            mu=DOCK_PLATE_MU,
            mu2=DOCK_PLATE_MU,
        ),
        vis_box_xml(
            "dock_plate_bevel_south_vis",
            dock_cx_m,
            dock_cy_m - 0.5 * DOCK_PLATE_CORE_LEN_Y_M - 0.5 * w_bev_m + bevel_shift_m,
            bevel_cz_m,
            DOCK_PLATE_CORE_LEN_X_M,
            bevel_slope_len_m,
            h_m,
            lip_rgba,
            roll=+bevel_rad,
        ),
    ]
    models.append(
        f"""    <model name="floor_dock_plate_bay">
      <static>true</static>
      <link name="dock_plate">
{chr(10).join(dock_parts)}
      </link>
    </model>"""
    )

    # 2. Subtle 2 mm expansion seam strips across the main spine aisle.
    seam_parts: list[str] = []
    seam_dark = "0.18 0.20 0.23 1"
    seam_edge = "0.38 0.41 0.45 1"
    for idx, world_sx_m in enumerate(EXPANSION_SEAM_XS_M, start=1):
        seam_parts.append(
            _col_box_surface_xml(
                f"expansion_seam_{idx}_col",
                world_sx_m,
                0.0,
                0.5 * EXPANSION_SEAM_HEIGHT_M,
                EXPANSION_SEAM_WIDTH_X_M,
                EXPANSION_SEAM_Y_SPAN_M,
                EXPANSION_SEAM_HEIGHT_M,
                mu=EXPANSION_SEAM_MU,
                mu2=EXPANSION_SEAM_MU,
            )
        )
        seam_parts.append(
            vis_box_xml(
                f"expansion_seam_{idx}_core_vis",
                world_sx_m,
                0.0,
                0.5 * EXPANSION_SEAM_HEIGHT_M,
                EXPANSION_SEAM_WIDTH_X_M,
                EXPANSION_SEAM_Y_SPAN_M,
                EXPANSION_SEAM_HEIGHT_M,
                seam_dark,
            )
        )
        seam_parts.append(
            vis_box_xml(
                f"expansion_seam_{idx}_chamfer_w",
                world_sx_m - 0.025,
                0.0,
                0.0012,
                0.020,
                EXPANSION_SEAM_Y_SPAN_M,
                0.0008,
                seam_edge,
            )
        )
        seam_parts.append(
            vis_box_xml(
                f"expansion_seam_{idx}_chamfer_e",
                world_sx_m + 0.025,
                0.0,
                0.0012,
                0.020,
                EXPANSION_SEAM_Y_SPAN_M,
                0.0008,
                seam_edge,
            )
        )
    models.append(
        f"""    <model name="floor_expansion_seams">
      <static>true</static>
      <link name="seams">
{chr(10).join(seam_parts)}
      </link>
    </model>"""
    )

    # 3. Marked low-friction glossy epoxy patch (mu = 0.35, mu2 = 0.35).
    epoxy_cx_m, epoxy_cy_m, _ = WORLD_T_EPOXY_PATCH
    epoxy_border_z_m = EPOXY_PATCH_HEIGHT_M + 0.0006
    epoxy_parts: list[str] = [
        _col_box_surface_xml(
            "glossy_epoxy_patch_col",
            epoxy_cx_m,
            epoxy_cy_m,
            0.5 * EPOXY_PATCH_HEIGHT_M,
            EPOXY_PATCH_LEN_X_M,
            EPOXY_PATCH_LEN_Y_M,
            EPOXY_PATCH_HEIGHT_M,
            mu=EPOXY_PATCH_MU,
            mu2=EPOXY_PATCH_MU,
        ),
        (
            f'        <visual name="glossy_epoxy_patch_vis">'
            f"<pose>{epoxy_cx_m:.3f} {epoxy_cy_m:.3f} {0.5 * EPOXY_PATCH_HEIGHT_M:.4f} 0 0 0</pose>"
            f"<geometry><box><size>{EPOXY_PATCH_LEN_X_M:.3f} {EPOXY_PATCH_LEN_Y_M:.3f} {EPOXY_PATCH_HEIGHT_M:.4f}</size></box></geometry>"
            f"<material><ambient>0.14 0.44 0.56 1</ambient><diffuse>0.18 0.52 0.66 1</diffuse>"
            f"<specular>0.72 0.78 0.84 1</specular>"
            f"<pbr><metal><roughness>0.12</roughness><metalness>0.15</metalness></metal></pbr></material></visual>"
        ),
        vis_box_xml("epoxy_border_n", epoxy_cx_m, epoxy_cy_m + 0.5 * EPOXY_PATCH_LEN_Y_M, epoxy_border_z_m, EPOXY_PATCH_LEN_X_M + 0.12, 0.10, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.35),
        vis_box_xml("epoxy_border_s", epoxy_cx_m, epoxy_cy_m - 0.5 * EPOXY_PATCH_LEN_Y_M, epoxy_border_z_m, EPOXY_PATCH_LEN_X_M + 0.12, 0.10, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.35),
        vis_box_xml("epoxy_border_w", epoxy_cx_m - 0.5 * EPOXY_PATCH_LEN_X_M, epoxy_cy_m, epoxy_border_z_m, 0.10, EPOXY_PATCH_LEN_Y_M, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.35),
        vis_box_xml("epoxy_border_e", epoxy_cx_m + 0.5 * EPOXY_PATCH_LEN_X_M, epoxy_cy_m, epoxy_border_z_m, 0.10, EPOXY_PATCH_LEN_Y_M, 0.0010, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.35),
    ]
    models.append(
        f"""    <model name="floor_epoxy_slip_patch_markers">
      <static>true</static>
      <link name="epoxy_patch">
{chr(10).join(epoxy_parts)}
      </link>
    </model>"""
    )

    # 4. Gentle 2.0-degree ramp pad in the dedicated North-East test lane.
    ramp = _ramp_geometry_metrics()
    cos_a = math.cos(RAMP_ANGLE_RAD)
    sin_a = math.sin(RAMP_ANGLE_RAD)
    world_ramp_y_m = ramp["world_cy_m"]
    up_top_mid_x_m = ramp["x_start_m"] + 0.5 * ramp["horiz_slope_m"]
    down_top_mid_x_m = ramp["x_flat_end_m"] + 0.5 * ramp["horiz_slope_m"]
    slope_top_mid_z_m = 0.5 * ramp["plateau_top_z_m"]

    # Shift box center by -0.5 * thickness along outward top normal so leading/trailing edges sit at z = 0.000 m.
    up_cx_m = up_top_mid_x_m + 0.5 * RAMP_DECK_THICK_M * sin_a
    down_cx_m = down_top_mid_x_m - 0.5 * RAMP_DECK_THICK_M * sin_a
    slope_cz_m = slope_top_mid_z_m - 0.5 * RAMP_DECK_THICK_M * cos_a
    flat_cx_m = ramp["world_cx_m"]
    flat_h_m = ramp["plateau_top_z_m"]

    ramp_deck_rgba = "0.28 0.31 0.35 1"
    ramp_stripe_rgba = "0.94 0.76 0.08 1"
    ramp_parts: list[str] = [
        _col_box_surface_xml(
            "ramp_up_2deg_col",
            up_cx_m,
            world_ramp_y_m,
            slope_cz_m,
            RAMP_SLOPE_LEN_M,
            RAMP_WIDTH_Y_M,
            RAMP_DECK_THICK_M,
            pitch_rad=-RAMP_ANGLE_RAD,
            mu=RAMP_MU,
            mu2=RAMP_MU,
        ),
        vis_box_xml(
            "ramp_up_2deg_vis",
            up_cx_m,
            world_ramp_y_m,
            slope_cz_m,
            RAMP_SLOPE_LEN_M,
            RAMP_WIDTH_Y_M,
            RAMP_DECK_THICK_M,
            ramp_deck_rgba,
            pitch=-RAMP_ANGLE_RAD,
            roughness=0.72,
        ),
        _col_box_surface_xml(
            "ramp_plateau_col",
            flat_cx_m,
            world_ramp_y_m,
            0.5 * flat_h_m,
            RAMP_FLAT_LEN_M,
            RAMP_WIDTH_Y_M,
            flat_h_m,
            mu=RAMP_MU,
            mu2=RAMP_MU,
        ),
        vis_box_xml(
            "ramp_plateau_vis",
            flat_cx_m,
            world_ramp_y_m,
            0.5 * flat_h_m,
            RAMP_FLAT_LEN_M,
            RAMP_WIDTH_Y_M,
            flat_h_m,
            ramp_deck_rgba,
            roughness=0.72,
        ),
        _col_box_surface_xml(
            "ramp_down_2deg_col",
            down_cx_m,
            world_ramp_y_m,
            slope_cz_m,
            RAMP_SLOPE_LEN_M,
            RAMP_WIDTH_Y_M,
            RAMP_DECK_THICK_M,
            pitch_rad=+RAMP_ANGLE_RAD,
            mu=RAMP_MU,
            mu2=RAMP_MU,
        ),
        vis_box_xml(
            "ramp_down_2deg_vis",
            down_cx_m,
            world_ramp_y_m,
            slope_cz_m,
            RAMP_SLOPE_LEN_M,
            RAMP_WIDTH_Y_M,
            RAMP_DECK_THICK_M,
            ramp_deck_rgba,
            pitch=+RAMP_ANGLE_RAD,
            roughness=0.72,
        ),
        # Painted flush yellow side guidance stripes along plateau edges.
        vis_box_xml("ramp_stripe_n", flat_cx_m, world_ramp_y_m + 0.5 * RAMP_WIDTH_Y_M - 0.06, flat_h_m + 0.0008, RAMP_FLAT_LEN_M, 0.08, 0.0012, ramp_stripe_rgba),
        vis_box_xml("ramp_stripe_s", flat_cx_m, world_ramp_y_m - 0.5 * RAMP_WIDTH_Y_M + 0.06, flat_h_m + 0.0008, RAMP_FLAT_LEN_M, 0.08, 0.0012, ramp_stripe_rgba),
    ]
    models.append(
        f"""    <model name="floor_ramp_pad_2deg">
      <static>true</static>
      <link name="ramp_pad">
{chr(10).join(ramp_parts)}
      </link>
    </model>"""
    )

    return "\n\n".join(models)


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

    x_start_m = spec.world_pt_center_x_m - 0.5 * spec.len_x_m
    x_end_m = spec.world_pt_center_x_m + 0.5 * spec.len_x_m
    bay_len_m = spec.len_x_m / float(spec.num_bays)
    half_d_m = 0.5 * (spec.depth_y_m - 0.09)
    tier_zs_m = (1.15, 2.25)

    parts: list[str] = [
        col_box_xml(
            f"{spec.name}_col",
            spec.world_pt_center_x_m,
            spec.world_pt_center_y_m,
            0.5 * spec.height_m,
            spec.len_x_m + 0.44,
            spec.depth_y_m + 0.22,
            spec.height_m,
        )
    ]

    for f_idx in range(spec.num_bays + 1):
        fx_m = x_start_m + f_idx * bay_len_m
        for s_tag, dy_m in (("l", +half_d_m), ("r", -half_d_m)):
            parts.append(_with_cast_shadows(vis_box_xml(f"{spec.name}_up_{f_idx}_{s_tag}", fx_m, spec.world_pt_center_y_m + dy_m, 0.5 * spec.height_m, 0.09, 0.09, spec.height_m, upright_steel)))
            parts.append(vis_box_xml(f"{spec.name}_shoe_{f_idx}_{s_tag}", fx_m, spec.world_pt_center_y_m + dy_m, 0.20, 0.14, 0.14, 0.40, guard_yellow))

    for t_idx, tz_m in enumerate(tier_zs_m):
        for s_tag, dy_m in (("l", +half_d_m), ("r", -half_d_m)):
            parts.append(_with_cast_shadows(vis_box_xml(f"{spec.name}_bm_{t_idx}_{s_tag}", spec.world_pt_center_x_m, spec.world_pt_center_y_m + dy_m, tz_m, spec.len_x_m, 0.07, 0.11, beam_orange)))
        parts.append(_with_cast_shadows(vis_box_xml(f"{spec.name}_dk_{t_idx}", spec.world_pt_center_x_m, spec.world_pt_center_y_m, tz_m + 0.04, spec.len_x_m - 0.06, spec.depth_y_m - 0.14, 0.025, deck_grey)))

    for end_tag, gx_m in (("front", x_start_m - 0.16), ("rear", x_end_m + 0.16)):
        parts.append(vis_box_xml(f"{spec.name}_{end_tag}_guard", gx_m, spec.world_pt_center_y_m, 0.16, 0.10, spec.depth_y_m + 0.16, 0.32, "1 1 1 1", tex="hazard_yellow_black.png", roughness=0.48))
        parts.append(vis_box_xml(f"{spec.name}_{end_tag}_sign", gx_m, spec.world_pt_center_y_m, 2.85, 0.03, 0.58, 0.42, "1 1 1 1", tex=f"aisle_{spec.aisle_label}.png", roughness=0.42))
        parts.append(vis_box_xml(f"{spec.name}_{end_tag}_load_sign", gx_m, spec.world_pt_center_y_m, 1.85, 0.025, 0.46, 0.34, "1 1 1 1", tex="rack_load_sign.png", roughness=0.45))

    if block_idx in (0, 4):
        parts.extend(render_fire_extinguisher_parts(f"{spec.name}_ext", x_start_m - 0.14, spec.world_pt_center_y_m + half_d_m + 0.05, cz=1.15))

    level_bases_m = (0.0, 1.21, 2.31)
    for b_idx in range(spec.num_bays):
        bay_cx_m = x_start_m + (b_idx + 0.5) * bay_len_m
        for l_idx, base_z_m in enumerate(level_bases_m):
            variant = (block_idx * 3 + b_idx * 2 + l_idx) % 4
            parts.append(vis_box_xml(f"{spec.name}_pal_{b_idx}_{l_idx}", bay_cx_m, spec.world_pt_center_y_m, base_z_m + 0.06, bay_len_m * 0.78, spec.depth_y_m * 0.80, 0.12, wood))
            cargo_col = (kraft_a, kraft_b, wrap_grey, bin_blue)[variant]
            cargo_h_m = 0.72 + 0.06 * (variant % 3)
            cargo_vis = vis_box_xml(
                f"{spec.name}_cg_{b_idx}_{l_idx}",
                bay_cx_m,
                spec.world_pt_center_y_m,
                base_z_m + 0.12 + 0.5 * cargo_h_m,
                bay_len_m * 0.68,
                spec.depth_y_m * 0.72,
                cargo_h_m,
                cargo_col,
            )
            parts.append(_with_cast_shadows(cargo_vis))
            if l_idx == 0 and variant in (0, 1):
                parts.append(
                    vis_box_xml(
                        f"{spec.name}_lbl_{b_idx}",
                        bay_cx_m,
                        spec.world_pt_center_y_m - 0.5 * spec.depth_y_m * 0.72 - 0.008,
                        base_z_m + 0.45,
                        0.30,
                        0.01,
                        0.22,
                        "1 1 1 1",
                        tex="box_shipping_label.png",
                        roughness=0.50,
                    )
                )

    body = "\n".join(parts)
    return f"""    <model name="{spec.name}">
      <static>true</static>
      <link name="rack">
{body}
      </link>
    </model>"""


def _render_floor_clutter_xml() -> str:
    models: list[str] = []
    for name, world_cx_m, world_cy_m, sx_m, sy_m, sz_m, yaw_rad, rgba in FLOOR_CLUTTER_BOXES:
        models.append(
            f"""    <model name="{name}">
      <static>true</static>
      <pose>{world_cx_m:.3f} {world_cy_m:.3f} {0.5 * sz_m:.3f} 0 0 {yaw_rad:.4f}</pose>
      <link name="link">
        <collision name="{name}_col"><geometry><box><size>{sx_m:.3f} {sy_m:.3f} {sz_m:.3f}</size></box></geometry></collision>
        <visual name="{name}_vis"><geometry><box><size>{sx_m:.3f} {sy_m:.3f} {sz_m:.3f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""
        )
    for bname, world_bx_m, world_by_m in BAY_BOLLARDS_WORLD_XY:
        models.append(
            f"""    <model name="{bname}">
      <static>true</static>
      <pose>{world_bx_m:.3f} {world_by_m:.3f} 0.440 0 0 0</pose>
      <link name="link">
        <collision name="{bname}_col"><geometry><cylinder><radius>0.075</radius><length>0.880</length></cylinder></geometry></collision>
        <visual name="{bname}_vis"><geometry><cylinder><radius>0.075</radius><length>0.880</length></cylinder></geometry>
          <material><ambient>0.94 0.74 0.08 1</ambient><diffuse>0.94 0.74 0.08 1</diffuse></material></visual>
      </link>
    </model>"""
        )
    world_sx_m, world_sy_m = WORLD_PT_SPILL_ZONE_CENTER
    spill_parts: list[str] = [
        col_box_xml("spill_zone_col", world_sx_m, world_sy_m, 0.32, 1.70, 1.40, 0.64),
        *render_safety_cone_parts("spill_cone_1", world_sx_m - 0.55, world_sy_m - 0.45),
        *render_safety_cone_parts("spill_cone_2", world_sx_m + 0.55, world_sy_m - 0.40),
        *render_wet_floor_aframe_parts("spill_sign", world_sx_m, world_sy_m - 0.35, yaw=0.20),
        vis_box_xml("spill_box_a", world_sx_m - 0.15, world_sy_m + 0.25, 0.22, 0.54, 0.44, 0.44, "0.75 0.59 0.39 1", yaw=0.30),
        vis_box_xml("spill_box_b", world_sx_m + 0.35, world_sy_m + 0.20, 0.18, 0.46, 0.38, 0.36, "0.66 0.50 0.31 1", yaw=-0.25),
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
            WORLD_T_BAY_NEIGHBOR_ROLLTAINER[0],
            WORLD_T_BAY_NEIGHBOR_ROLLTAINER[1],
            WORLD_T_BAY_NEIGHBOR_ROLLTAINER[2],
            loaded=True,
        )
    )
    models.append(
        render_counterbalance_forklift_xml(
            "parked_forklift",
            WORLD_T_PARKED_FORKLIFT[0],
            WORLD_T_PARKED_FORKLIFT[1],
            WORLD_T_PARKED_FORKLIFT[2],
            carrying_pallet=True,
        )
    )
    models.append(
        render_pallet_jack_xml(
            "parked_pallet_jack_east",
            WORLD_T_PARKED_PALLET_JACK_EAST[0],
            WORLD_T_PARKED_PALLET_JACK_EAST[1],
            WORLD_T_PARKED_PALLET_JACK_EAST[2],
        )
    )
    return "\n\n".join(models)


def _render_yielding_worker_xml(spec: YieldingWorkerSpec) -> str:
    """Articulated visual+collision kinematic worker driven by WalkingPersonPlugin."""
    world_x0_m, world_y0_m, _ = spec.waypoints[0]
    world_x1_m, world_y1_m, _ = spec.waypoints[1]
    world_yaw0_rad = math.atan2(world_y1_m - world_y0_m, world_x1_m - world_x0_m)
    wp_lines = "\n".join(
        f"        <waypoint>{world_wx_m:.3f} {world_wy_m:.3f} {pause_s:.2f}</waypoint>"
        for world_wx_m, world_wy_m, pause_s in spec.waypoints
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
    return f"""    <!-- pedestrian_behavior: {spec.behavior} -->
    <model name="{spec.name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{world_x0_m:.3f} {world_y0_m:.3f} 0.000 0 0 {world_yaw0_rad:.4f}</pose>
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


def _render_moving_forklift_xml(spec: DynamicVehicleSpec) -> str:
    """Dynamic counterbalance forklift carrying a wrapped pallet, driven by WalkingPersonPlugin."""
    world_x0_m, world_y0_m, _ = spec.waypoints[0]
    world_x1_m, world_y1_m, _ = spec.waypoints[1]
    world_yaw0_rad = math.atan2(world_y1_m - world_y0_m, world_x1_m - world_x0_m)
    wp_lines = "\n".join(
        f"        <waypoint>{world_wx_m:.3f} {world_wy_m:.3f} {pause_s:.2f}</waypoint>"
        for world_wx_m, world_wy_m, pause_s in spec.waypoints
    )
    loop_str = "true" if spec.loop else "false"
    # Center forklift geometry around local X = 0 (shift -0.34 m from rear counterweight/front fork span).
    x_shift_m = -0.34
    yellow = "0.95 0.72 0.06 1"
    dark = "0.14 0.15 0.18 1"
    steel = "0.24 0.26 0.30 1"
    tire = "0.10 0.10 0.11 1"
    amber = "0.98 0.56 0.05 1"
    wood = "0.66 0.50 0.28 1"
    wrap = "0.88 0.90 0.92 1"

    parts: list[str] = [
        col_box_xml("chassis_col", -0.25 + x_shift_m, 0.0, 1.08, 2.25, 1.24, 2.16),
        col_box_xml("forks_load_col", 1.45 + x_shift_m, 0.0, 0.55, 1.22, 1.16, 1.10),
        vis_box_xml("body_main", -0.22 + x_shift_m, 0.0, 0.56, 1.92, 1.14, 0.62, yellow, spec="0.28 0.26 0.18 1"),
        vis_box_xml("counterweight", -1.16 + x_shift_m, 0.0, 0.64, 0.42, 1.16, 0.80, yellow),
        vis_box_xml("front_cowl", 0.62 + x_shift_m, 0.0, 0.76, 0.34, 1.06, 0.52, dark),
        vis_box_xml("rops_fl", 0.50 + x_shift_m, 0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_fr", 0.50 + x_shift_m, -0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_rl", -0.90 + x_shift_m, 0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_rr", -0.90 + x_shift_m, -0.48, 1.56, 0.065, 0.065, 1.16, dark),
        vis_box_xml("rops_roof", -0.20 + x_shift_m, 0.0, 2.13, 1.48, 1.04, 0.07, dark),
        vis_cyl_xml("beacon", -0.82 + x_shift_m, 0.0, 2.24, 0.065, 0.14, amber),
        vis_box_xml("mast_l", 0.84 + x_shift_m, 0.34, 1.48, 0.12, 0.10, 2.66, dark),
        vis_box_xml("mast_r", 0.84 + x_shift_m, -0.34, 1.48, 0.12, 0.10, 2.66, dark),
        vis_box_xml("mast_top", 0.84 + x_shift_m, 0.0, 2.78, 0.12, 0.78, 0.10, dark),
        vis_box_xml("fork_l", 1.50 + x_shift_m, 0.28, 0.22, 1.12, 0.12, 0.05, steel),
        vis_box_xml("fork_r", 1.50 + x_shift_m, -0.28, 0.22, 1.12, 0.12, 0.05, steel),
        vis_cyl_xml("wheel_fl", 0.52 + x_shift_m, 0.58, 0.31, 0.31, 0.22, tire, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_fr", 0.52 + x_shift_m, -0.58, 0.31, 0.31, 0.22, tire, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rl", -0.88 + x_shift_m, 0.54, 0.24, 0.24, 0.18, tire, roll=math.pi / 2.0),
        vis_cyl_xml("wheel_rr", -0.88 + x_shift_m, -0.54, 0.24, 0.24, 0.18, tire, roll=math.pi / 2.0),
        vis_box_xml("load_pallet", 1.52 + x_shift_m, 0.0, 0.31, 1.14, 1.10, 0.13, wood),
        vis_box_xml("load_cargo", 1.52 + x_shift_m, 0.0, 0.76, 1.02, 1.00, 0.78, wrap),
    ]
    body = "\n".join(parts)
    return f"""    <model name="{spec.name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{world_x0_m:.3f} {world_y0_m:.3f} 0.000 0 0 {world_yaw0_rad:.4f}</pose>
      <link name="body">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 0.75 0 0 0</pose>
          <mass>2400.0</mass>
          <inertia><ixx>620.0</ixx><iyy>1800.0</iyy><izz>1950.0</izz></inertia>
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
        <yield_person_radius_m>{spec.yield_person_radius_m:.2f}</yield_person_radius_m>
        <yield_wait_before_detour_s>{spec.yield_wait_before_detour_s:.2f}</yield_wait_before_detour_s>
        <yield_corridor_half_width_m>{spec.yield_corridor_half_width_m:.2f}</yield_corridor_half_width_m>
{wp_lines}
      </plugin>
    </model>"""


def _render_motorized_pallet_jack_xml(spec: DynamicVehicleSpec) -> str:
    """Dynamic motorized electric pallet jack with wrapped cargo driven by WalkingPersonPlugin."""
    world_x0_m, world_y0_m, _ = spec.waypoints[0]
    world_x1_m, world_y1_m, _ = spec.waypoints[1]
    world_yaw0_rad = math.atan2(world_y1_m - world_y0_m, world_x1_m - world_x0_m)
    wp_lines = "\n".join(
        f"        <waypoint>{world_wx_m:.3f} {world_wy_m:.3f} {pause_s:.2f}</waypoint>"
        for world_wx_m, world_wy_m, pause_s in spec.waypoints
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
      <pose>{world_x0_m:.3f} {world_y0_m:.3f} 0.000 0 0 {world_yaw0_rad:.4f}</pose>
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
        <yield_person_radius_m>{spec.yield_person_radius_m:.2f}</yield_person_radius_m>
        <yield_wait_before_detour_s>{spec.yield_wait_before_detour_s:.2f}</yield_wait_before_detour_s>
        <yield_corridor_half_width_m>{spec.yield_corridor_half_width_m:.2f}</yield_corridor_half_width_m>
{wp_lines}
      </plugin>
    </model>"""


def render_challenging_warehouse_v2_sdf() -> str:
    """Render the complete deterministic v2 challenging dynamic warehouse SDF string."""
    metadata_json = json.dumps(build_world_metadata(), indent=2, sort_keys=True)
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
    lights_xml, fixtures_xml = _render_overhead_lights_xml()
    floor_markings_xml = _render_floor_markings_xml()
    floor_realism_xml = _render_floor_realism_zones_xml()
    racks_xml = "\n\n".join(_render_rack_block_xml(spec, idx) for idx, spec in enumerate(RACK_BLOCKS))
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
    forklift_xml = _render_moving_forklift_xml(MOVING_FORKLIFT)
    pallet_jack_xml = _render_motorized_pallet_jack_xml(MOTORIZED_PALLET_JACK)
    gui_xml = render_gui_block_xml(
        camera_pose="-6.5 -9.5 4.2 0 0.24 0.56",
        ambient_light="0.48 0.50 0.54",
        background_color="0.18 0.21 0.25",
    )

    world_sx_m, world_sy_m, world_sz_m, world_syaw_rad = WORLD_T_ROBOT_SPAWN
    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_challenging_warehouse_v2.py; edit the generator, not this file. -->
<!--
{METADATA_JSON_BEGIN}
{metadata_json}
{METADATA_JSON_END}
-->
<sdf version="1.9">
  <world name="warehouse_challenging_dynamic">
    <!-- rig_pose_spec: spawn_x={world_sx_m:.4f} spawn_y={world_sy_m:.4f} spawn_z={world_sz_m:.4f} spawn_yaw={world_syaw_rad:.6f} lift_height_m=0.0000 -->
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
      <ambient>0.42 0.44 0.48 1</ambient>
      <background>0.18 0.21 0.25 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

{gui_xml}

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>8 0 16 0 0 0</pose>
      <diffuse>0.64 0.64 0.62 1</diffuse>
      <specular>0.16 0.16 0.16 1</specular>
      <direction>-0.32 0.24 -0.92</direction>
    </light>

{lights_xml}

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

{fixtures_xml}

{floor_markings_xml}

{floor_realism_xml}

{racks_xml}

{clutter_xml}

{rolltainer_xml}

{workers_xml}

{forklift_xml}

{pallet_jack_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_sdf = _REPO_ROOT / "worlds" / "warehouse" / "warehouse_challenging_dynamic.sdf"
    default_pcd = _REPO_ROOT / "worlds" / "warehouse" / "warehouse_challenging_dynamic.pcd"
    parser.add_argument("--out-sdf", type=Path, default=default_sdf)
    parser.add_argument("--out-pcd", type=Path, default=default_pcd)
    parser.add_argument("--skip-pcd", action="store_true", help="Write only the SDF without regenerating the static PCD")
    parser.add_argument("--out-metadata-json", type=Path, default=None, help="Optional standalone metadata JSON output path")
    args = parser.parse_args()

    issues = check_challenging_warehouse_v2_clearances()
    if issues:
        for msg in issues:
            print(f"CLEARANCE ERROR: {msg}", file=sys.stderr)
        return 1

    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_challenging_warehouse_v2_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf} ({args.out_sdf.stat().st_size} bytes)")

    if not args.skip_pcd:
        n_pts = gwm.generate_map_pcd_from_world(
            str(args.out_sdf),
            str(args.out_pcd),
            slice_z_m=0.120,
            step_m=0.005,
        )
        print(f"Wrote static-only PCD {args.out_pcd} ({n_pts} points)")

    if args.out_metadata_json is not None:
        args.out_metadata_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_metadata_json.write_text(
            json.dumps(build_world_metadata(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        print(f"Wrote metadata JSON {args.out_metadata_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
