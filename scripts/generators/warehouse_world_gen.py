#!/usr/bin/env python3
"""Primitive-only Gazebo Jetty warehouse world and nav-graph generator.

Zero external dependencies (Python stdlib only). Rebuilds a warehouse hall from
measured Isaac Sim full_warehouse.usd dimensions plus stated standard values,
using only <box>, <cylinder>, and ground_plane <plane> collisions so
SweptLidarPlugin raycasts every surface and check_world_primitives.py passes.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from generate_world_map import generate_map_pcd_from_world  # noqa: E402
from rolltainer_real_rack_sdf import DEFAULT_REAL_RACK, render_real_rack_model_xml  # noqa: E402

WAREHOUSE_CEILING_BLOBS_SEED = 20261218
WAREHOUSE_CEILING_BLOB_MIN_DIST_M = 1.15
WAREHOUSE_CEILING_BLOB_MARGIN_M = 0.75

# Top-level warehouse parameters (metres, radians).
# Source: Isaac full_warehouse.usd probe (isaac_sim_task/runs/warehouse_open_floor.txt)
# for hall width (~31.5 m) and rack row pitch (5.0 m, 3.5-4.0 m aisles);
# remaining dimensions are ASSUMED from EN 15512 / EPAL EUR-1 (EN 13698-1) standards.
DEFAULT_HALL_LEN_X_M = 32.0         # Matches Isaac interior width (~31.5 m)
DEFAULT_HALL_WID_Y_M = 26.0         # ASSUMED: fits 25 m LiDAR range from main lane
DEFAULT_WALL_HEIGHT_M = 6.0         # ASSUMED: matches Isaac demo_hall_layout.py
DEFAULT_WALL_THICK_M = 0.20         # ASSUMED: matches calibration_room.sdf
DEFAULT_DOORWAY_WIDTH_M = 3.60      # ASSUMED: industrial rolling bay door (3.0-3.6 m)
DEFAULT_DOORWAY_HEIGHT_M = 4.00     # ASSUMED: industrial rolling bay door height
DEFAULT_MAIN_LANE_WIDTH_M = 4.00    # ASSUMED: two-way AMR corridor (wide enough for lifted cart)
DEFAULT_RACK_AISLE_COUNT = 4        # Interior aisles between (count + 1) parallel rack rows
DEFAULT_RACK_AISLE_WIDTH_M = 3.90   # Matches Isaac 3.5-4.0 m aisles (5.0 m pitch - 1.1 m depth)
DEFAULT_RACK_DEPTH_X_M = 1.10       # ASSUMED: EN 15512 single-deep selective pallet rack
DEFAULT_RACK_BAYS_PER_ROW = 3       # ASSUMED: 3 x 2.6 m = 7.8 m row length
DEFAULT_RACK_BAY_LEN_Y_M = 2.60     # ASSUMED: EN 15512 2-Euro-pallet selective bay
DEFAULT_RACK_UPRIGHT_SIZE_M = 0.08  # ASSUMED: 80 x 80 mm steel upright post
DEFAULT_RACK_HEIGHT_M = 4.00        # ASSUMED: two-level selective pallet racking
DEFAULT_PALLET_LEN_M = 1.20         # ASSUMED: EPAL / EUR-1 standard (EN 13698-1)
DEFAULT_PALLET_WID_M = 0.80         # ASSUMED: EPAL / EUR-1 standard (EN 13698-1)
DEFAULT_PALLET_DECK_H_M = 0.15      # ASSUMED: EPAL / EUR-1 height (144 mm rounded)
DEFAULT_OCCUPIED_ROLLTAINER_BAYS = (0,)  # Bay indices holding a dynamic real_rack rolltainer

_FALLBACK_ROBOT_FOOTPRINTS_M: dict[str, tuple[float, float]] = {
    "arm_amr": (0.800, 0.600),
    "trolley_cart": (0.750, 0.450),
    "lifter_amr": (1.360, 0.720),
}
_FOOTPRINT_KEY_PAIRS: tuple[tuple[str, str], ...] = (
    ("footprint_length_m", "footprint_width_m"),
    ("chassis_length_m", "chassis_width_m"),
    ("deck_length_m", "deck_width_m"),
    ("hull_length_m", "hull_width_m"),
)
DEFAULT_MODELS_ROOT = Path(_SCRIPT_DIR).parents[1] / "models"


def _parse_model_geometry_scalars(model_yaml: Path) -> dict[str, float]:
    """Stdlib-only parser for numeric scalar keys inside top-level `geometry:` of model.yaml."""
    geom: dict[str, float] = {}
    in_geometry = False
    child_indent: int | None = None
    for raw in model_yaml.read_text(encoding="utf-8").splitlines():
        no_comment = raw.split("#", 1)[0].rstrip()
        stripped = no_comment.strip()
        if not stripped:
            continue
        indent = len(no_comment) - len(no_comment.lstrip(" "))
        if indent == 0:
            in_geometry = stripped == "geometry:"
            child_indent = None
            continue
        if in_geometry and ":" in stripped:
            if child_indent is None:
                child_indent = indent
            if indent != child_indent:
                continue
            key, _, val = stripped.partition(":")
            val = val.strip()
            try:
                fval = float(val)
            except ValueError:
                continue
            if math.isfinite(fval) and fval > 0.0:
                geom[key.strip()] = fval
    return geom


def load_robot_footprint(robot: str, models_root: Path | None = None) -> tuple[float, float] | None:
    """Load (length_m, width_m) footprint for one robot stem from models/<robot>/model.yaml."""
    if not robot or "/" in robot or "\\" in robot or robot in (".", ".."):
        return None
    root = Path(models_root) if models_root is not None else DEFAULT_MODELS_ROOT
    model_yaml = root / robot / "model.yaml"
    if not model_yaml.is_file():
        return None
    geom = _parse_model_geometry_scalars(model_yaml)
    for len_k, wid_k in _FOOTPRINT_KEY_PAIRS:
        if len_k in geom and wid_k in geom:
            return (geom[len_k], geom[wid_k])
    return None


def load_robot_footprints(models_root: Path | None = None) -> dict[str, tuple[float, float]]:
    """Discover robot footprints dynamically from models/<stem>/model.yaml (fallback only when default root)."""
    root = Path(models_root) if models_root is not None else DEFAULT_MODELS_ROOT
    found: dict[str, tuple[float, float]] = {}
    if root.is_dir():
        for entry in sorted(root.iterdir()):
            if not entry.is_dir():
                continue
            fp = load_robot_footprint(entry.name, models_root=root)
            if fp is not None:
                found[entry.name] = fp
    if found or models_root is not None:
        return found
    return dict(_FALLBACK_ROBOT_FOOTPRINTS_M)


# Collision-free robot start poses (x_m, y_m, z_m, yaw_rad) and dynamically loaded footprints (len_m, wid_m).
ROBOT_FOOTPRINTS_M: dict[str, tuple[float, float]] = load_robot_footprints()
ROBOT_START_POSES: dict[str, tuple[float, float, float, float]] = {
    "arm_amr": (-4.0, 0.0, 0.02, 0.0),
    "trolley_cart": (0.0, 0.0, 0.02, 0.0),
    "lifter_amr": (5.0, -9.70, 0.02, -math.pi / 2.0),
}


@dataclass(frozen=True)
class WarehouseParams:
    hall_len_x_m: float = DEFAULT_HALL_LEN_X_M
    hall_wid_y_m: float = DEFAULT_HALL_WID_Y_M
    wall_height_m: float = DEFAULT_WALL_HEIGHT_M
    wall_thick_m: float = DEFAULT_WALL_THICK_M
    doorway_width_m: float = DEFAULT_DOORWAY_WIDTH_M
    doorway_height_m: float = DEFAULT_DOORWAY_HEIGHT_M
    main_lane_width_m: float = DEFAULT_MAIN_LANE_WIDTH_M
    rack_aisle_count: int = DEFAULT_RACK_AISLE_COUNT
    rack_aisle_width_m: float = DEFAULT_RACK_AISLE_WIDTH_M
    rack_depth_x_m: float = DEFAULT_RACK_DEPTH_X_M
    rack_bays_per_row: int = DEFAULT_RACK_BAYS_PER_ROW
    rack_bay_len_y_m: float = DEFAULT_RACK_BAY_LEN_Y_M
    rack_upright_size_m: float = DEFAULT_RACK_UPRIGHT_SIZE_M
    rack_height_m: float = DEFAULT_RACK_HEIGHT_M
    pallet_len_m: float = DEFAULT_PALLET_LEN_M
    pallet_wid_m: float = DEFAULT_PALLET_WID_M
    pallet_deck_h_m: float = DEFAULT_PALLET_DECK_H_M
    occupied_rolltainer_bays: tuple[int, ...] = DEFAULT_OCCUPIED_ROLLTAINER_BAYS

    def __post_init__(self) -> None:
        float_fields = (
            "hall_len_x_m", "hall_wid_y_m", "wall_height_m", "wall_thick_m",
            "doorway_width_m", "doorway_height_m", "main_lane_width_m",
            "rack_aisle_width_m", "rack_depth_x_m", "rack_bay_len_y_m",
            "rack_upright_size_m", "rack_height_m", "pallet_len_m",
            "pallet_wid_m", "pallet_deck_h_m",
        )
        for name in float_fields:
            val = getattr(self, name)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name}={val!r} must be a finite number > 0")
        for name in ("rack_aisle_count", "rack_bays_per_row"):
            val = getattr(self, name)
            if isinstance(val, bool) or not isinstance(val, int) or val < 1:
                raise ValueError(f"{name}={val!r} must be an integer >= 1")
        if self.rack_aisle_count < 4:
            raise ValueError(f"rack_aisle_count={self.rack_aisle_count} must be >= 4")
        if self.doorway_width_m >= self.hall_len_x_m - 2.0:
            raise ValueError(f"doorway_width_m={self.doorway_width_m} exceeds hall width")
        if self.doorway_height_m >= self.wall_height_m:
            raise ValueError(f"doorway_height_m={self.doorway_height_m} must be < wall_height_m")
        if self.rack_upright_size_m >= self.rack_depth_x_m * 0.4:
            raise ValueError("rack_upright_size_m too large for rack_depth_x_m")
        total_rack_span_x = self.rack_aisle_count * self.rack_pitch_x_m + self.rack_depth_x_m
        if total_rack_span_x > self.hall_len_x_m - 4.0:
            raise ValueError(
                f"rack span {total_rack_span_x:.2f} m leaves < 4.0 m perimeter aisles in {self.hall_len_x_m:.2f} m hall"
            )
        rack_y_end = self.rack_y_start_m + self.rack_bays_per_row * self.rack_bay_len_y_m
        if rack_y_end > self.hall_wid_y_m * 0.5 - 2.0:
            raise ValueError(f"rack north end {rack_y_end:.2f} m leaves < 2.0 m north cross aisle")
        if any(isinstance(b, bool) or not isinstance(b, int) or b < 0 or b > 2 for b in self.occupied_rolltainer_bays):
            raise ValueError(f"occupied_rolltainer_bays={self.occupied_rolltainer_bays!r} must contain indices in 0..2")
        if len(set(self.occupied_rolltainer_bays)) != len(self.occupied_rolltainer_bays):
            raise ValueError(f"duplicate bay index in occupied_rolltainer_bays={self.occupied_rolltainer_bays!r}")

    @property
    def rack_row_count(self) -> int:
        return self.rack_aisle_count + 1

    @property
    def rack_pitch_x_m(self) -> float:
        return self.rack_aisle_width_m + self.rack_depth_x_m

    @property
    def rack_y_start_m(self) -> float:
        return self.main_lane_width_m * 0.5 + 0.40

    @property
    def rack_row_xs_m(self) -> tuple[float, ...]:
        span = (self.rack_row_count - 1) * self.rack_pitch_x_m
        x0 = -0.5 * span
        return tuple(round(x0 + i * self.rack_pitch_x_m, 4) for i in range(self.rack_row_count))

    @property
    def rack_aisle_xs_m(self) -> tuple[float, ...]:
        rows = self.rack_row_xs_m
        return tuple(round(0.5 * (rows[i] + rows[i + 1]), 4) for i in range(len(rows) - 1))

    @property
    def rolltainer_bay_poses(self) -> tuple[tuple[float, float, float], ...]:
        return ((5.0, -11.20, 0.0), (8.5, -11.20, 0.0), (12.0, -11.20, 0.0))


DEFAULT_WAREHOUSE = WarehouseParams()


@dataclass(frozen=True)
class OrientedBox2D:
    name: str
    cx_m: float
    cy_m: float
    sx_m: float
    sy_m: float
    yaw_rad: float


def _mat(rgb: tuple[float, float, float], spec: float = 0.15) -> str:
    r, g, b = rgb
    ar, ag, ab = r * 0.85, g * 0.85, b * 0.85
    return (
        f"<material><ambient>{ar:.2f} {ag:.2f} {ab:.2f} 1</ambient>"
        f"<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>"
        f"<specular>{spec:.2f} {spec:.2f} {spec:.2f} 1</specular></material>"
    )


def _box_col(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, yaw: float = 0.0) -> str:
    return (
        f'        <collision name="{name}"><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.6f}</pose>'
        f"<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>"
    )


def _box_vis(
    name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float,
    rgb: tuple[float, float, float], yaw: float = 0.0,
) -> str:
    return (
        f'        <visual name="{name}"><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.6f}</pose>'
        f"<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>{_mat(rgb)}</visual>"
    )


def _walls_xml(p: WarehouseParams) -> str:
    hx = p.hall_len_x_m * 0.5
    hy = p.hall_wid_y_m * 0.5
    t = p.wall_thick_m
    h = p.wall_height_m
    dw = p.doorway_width_m
    dh = p.doorway_height_m
    wall_rgb = (0.84, 0.85, 0.86)
    side_rgb = (0.80, 0.82, 0.85)
    jamb_rgb = (0.90, 0.72, 0.08)

    south_seg_len = hx - dw * 0.5 + t
    south_w_cx = -0.5 * (hx + t + dw * 0.5)
    south_e_cx = 0.5 * (hx + t + dw * 0.5)
    lintel_h = h - dh

    parts = [
        _box_col("north_col", 0.0, hy + t * 0.5, h * 0.5, p.hall_len_x_m + 2.0 * t, t, h),
        _box_vis("north_vis", 0.0, hy + t * 0.5, h * 0.5, p.hall_len_x_m + 2.0 * t, t, h, wall_rgb),
        _box_col("west_col", -(hx + t * 0.5), 0.0, h * 0.5, t, p.hall_wid_y_m + 2.0 * t, h),
        _box_vis("west_vis", -(hx + t * 0.5), 0.0, h * 0.5, t, p.hall_wid_y_m + 2.0 * t, h, side_rgb),
        _box_col("east_col", hx + t * 0.5, 0.0, h * 0.5, t, p.hall_wid_y_m + 2.0 * t, h),
        _box_vis("east_vis", hx + t * 0.5, 0.0, h * 0.5, t, p.hall_wid_y_m + 2.0 * t, h, side_rgb),
        _box_col("south_w_col", south_w_cx, -(hy + t * 0.5), h * 0.5, south_seg_len, t, h),
        _box_vis("south_w_vis", south_w_cx, -(hy + t * 0.5), h * 0.5, south_seg_len, t, h, wall_rgb),
        _box_col("south_e_col", south_e_cx, -(hy + t * 0.5), h * 0.5, south_seg_len, t, h),
        _box_vis("south_e_vis", south_e_cx, -(hy + t * 0.5), h * 0.5, south_seg_len, t, h, wall_rgb),
        # Doorway lintel and safety jamb trim (visual only; wall faces keep the doorway opening sharp).
        _box_vis("door_lintel_vis", 0.0, -(hy + t * 0.5), dh + lintel_h * 0.5, dw, t, lintel_h, (0.58, 0.62, 0.68)),
        _box_vis("door_jamb_w_vis", -dw * 0.5 - 0.02, -(hy + t * 0.5), dh * 0.5, 0.06, t + 0.04, dh, jamb_rgb),
        _box_vis("door_jamb_e_vis", dw * 0.5 + 0.02, -(hy + t * 0.5), dh * 0.5, 0.06, t + 0.04, dh, jamb_rgb),
    ]
    return (
        '    <model name="warehouse_walls">\n'
        "      <static>true</static>\n"
        '      <link name="walls">\n'
        + "\n".join(parts)
        + "\n      </link>\n    </model>"
    )


def _floor_markings_xml(p: WarehouseParams) -> str:
    """Visual-only floor paint for main lane, cross aisles, dock apron, and 3 rolltainer bays."""
    lane_rgb = (0.88, 0.72, 0.12)
    dock_rgb = (0.64, 0.68, 0.72)
    bay_rgb = (0.92, 0.76, 0.10)
    hx = p.hall_len_x_m * 0.5 - 0.3
    ml_hy = p.main_lane_width_m * 0.5
    parts = [
        _box_vis("main_lane_n", 0.0, ml_hy, 0.001, 2.0 * hx, 0.10, 0.002, lane_rgb),
        _box_vis("main_lane_s", 0.0, -ml_hy, 0.001, 2.0 * hx, 0.10, 0.002, lane_rgb),
        _box_vis("dock_apron", -9.8, -11.4, 0.001, 10.6, 2.6, 0.002, dock_rgb),
    ]
    # Three rolltainer bay rectangles (2.10 x 0.90 m outlines, open on the +Y approach face).
    for idx, (bx, by, _) in enumerate(p.rolltainer_bay_poses):
        parts.append(_box_vis(f"rt_bay_{idx}_back", bx, by - 0.45, 0.001, 2.10, 0.07, 0.002, bay_rgb))
        parts.append(_box_vis(f"rt_bay_{idx}_left", bx - 1.05, by, 0.001, 0.07, 0.90, 0.002, bay_rgb))
        parts.append(_box_vis(f"rt_bay_{idx}_right", bx + 1.05, by, 0.001, 0.07, 0.90, 0.002, bay_rgb))
    return (
        '    <model name="floor_markings">\n'
        "      <static>true</static>\n"
        '      <link name="markings">\n'
        + "\n".join(parts)
        + "\n      </link>\n    </model>"
    )


def _racks_xml(p: WarehouseParams) -> str:
    """Parallel selective pallet racks: thin upright leg colliders (open underneath), visual upper beams & loads."""
    u = p.rack_upright_size_m
    h = p.rack_height_m
    dx = (p.rack_depth_x_m - u) * 0.5
    y0 = p.rack_y_start_m
    bay_len = p.rack_bay_len_y_m
    row_len = p.rack_bays_per_row * bay_len
    row_yc = y0 + row_len * 0.5
    upright_rgb = (0.12, 0.28, 0.58)
    beam_rgb = (0.88, 0.38, 0.08)
    pallet_rgb = (0.62, 0.45, 0.24)
    cargo_rgbs = ((0.76, 0.56, 0.34), (0.28, 0.44, 0.62), (0.80, 0.42, 0.14))

    models: list[str] = []
    for r_idx, rx in enumerate(p.rack_row_xs_m):
        parts: list[str] = []
        # Upright legs are the ONLY colliders on a rack so 2D LiDAR sees real thin rack posts, open underneath.
        for f_idx in range(p.rack_bays_per_row + 1):
            uy = y0 + f_idx * bay_len
            for s_idx, sx_off in enumerate((-dx, dx)):
                cname = f"r{r_idx}_f{f_idx}_p{s_idx}"
                parts.append(_box_col(f"{cname}_col", sx_off, uy, h * 0.5, u, u, h))
                parts.append(_box_vis(f"{cname}_vis", sx_off, uy, h * 0.5, u, u, h, upright_rgb))
            # Horizontal cross-brace visual at z = 1.35 m and 2.70 m (above all robot/LiDAR heights).
            for lv, bz in enumerate((1.35, 2.70)):
                parts.append(_box_vis(f"r{r_idx}_f{f_idx}_brace{lv}", 0.0, uy, bz, p.rack_depth_x_m, 0.05, 0.05, upright_rgb))
        # Longitudinal orange load beams + elevated pallets/boxes (visual only, z >= 1.35 m).
        for lv, bz in enumerate((1.35, 2.70)):
            for s_idx, sx_off in enumerate((-dx, dx)):
                parts.append(_box_vis(f"r{r_idx}_beam_{lv}_{s_idx}", sx_off, row_yc, bz, 0.06, row_len, 0.10, beam_rgb))
            for b_idx in range(p.rack_bays_per_row):
                bay_yc = y0 + (b_idx + 0.5) * bay_len
                for slot, y_off in enumerate((-0.55, 0.55)):
                    py = bay_yc + y_off
                    parts.append(_box_vis(f"r{r_idx}_l{lv}_b{b_idx}_p{slot}", 0.0, py, bz + 0.125, 1.12, 0.80, 0.15, pallet_rgb))
                    cargo_h = 0.65 + 0.15 * ((r_idx + b_idx + slot + lv) % 3)
                    rgb = cargo_rgbs[(r_idx + b_idx + slot) % len(cargo_rgbs)]
                    parts.append(_box_vis(f"r{r_idx}_l{lv}_b{b_idx}_c{slot}", 0.0, py, bz + 0.20 + cargo_h * 0.5, 1.02, 0.72, cargo_h, rgb))
        models.append(
            f'    <model name="rack_row_{r_idx}">\n'
            f"      <static>true</static>\n"
            f"      <pose>{rx:.4f} 0.0000 0.0000 0 0 0</pose>\n"
            f'      <link name="rack_link">\n'
            + "\n".join(parts)
            + "\n      </link>\n    </model>"
        )
    return "\n\n".join(models)


def _loaded_pallet_specs(p: WarehouseParams) -> list[tuple[str, float, float, float, float, tuple[float, float, float]]]:
    """(model_name, cx_m, cy_m, yaw_rad, cargo_height_m, cargo_rgb) for dock and aisle pallets."""
    aisle2_x = p.rack_aisle_xs_m[1]
    return [
        # Dock area pallets (South-West dock wall and staging cluster).
        ("dock_pallet_0", -13.20, -11.40, 0.0, 0.65, (0.76, 0.56, 0.34)),
        ("dock_pallet_1", -11.00, -11.40, 0.0, 0.55, (0.80, 0.44, 0.16)),
        ("dock_pallet_2", -8.80, -11.40, 0.0, 0.70, (0.28, 0.46, 0.64)),
        ("dock_pallet_3", -6.60, -11.40, 0.0, 0.50, (0.76, 0.56, 0.34)),
        ("dock_pallet_4", -11.20, -4.20, 0.0, 0.60, (0.78, 0.52, 0.28)),
        ("dock_pallet_5", -9.20, -4.20, 0.0, 0.55, (0.34, 0.52, 0.40)),
        # Two pallets left in Rack Aisle 2 (staggered along rack edges, leaving 0.93 m centreline clearance).
        ("aisle_pallet_0", aisle2_x - 1.35, 4.80, math.pi * 0.5 + 0.05, 0.55, (0.84, 0.46, 0.14)),
        ("aisle_pallet_1", aisle2_x + 1.35, 8.20, math.pi * 0.5 - 0.06, 0.45, (0.76, 0.56, 0.34)),
    ]


def _pallets_xml(p: WarehouseParams) -> str:
    wood_rgb = (0.62, 0.45, 0.24)
    models: list[str] = []
    for name, cx, cy, yaw, cargo_h, cargo_rgb in _loaded_pallet_specs(p):
        tot_h = p.pallet_deck_h_m + cargo_h
        col = _box_col("pallet_load_col", 0.0, 0.0, tot_h * 0.5, p.pallet_len_m, p.pallet_wid_m, tot_h)
        vis_deck = _box_vis("pallet_vis", 0.0, 0.0, p.pallet_deck_h_m * 0.5, p.pallet_len_m, p.pallet_wid_m, p.pallet_deck_h_m, wood_rgb)
        vis_cargo = _box_vis(
            "cargo_vis", 0.0, 0.0, p.pallet_deck_h_m + cargo_h * 0.5,
            p.pallet_len_m - 0.10, p.pallet_wid_m - 0.08, cargo_h, cargo_rgb,
        )
        models.append(
            f'    <model name="{name}">\n'
            f"      <static>true</static>\n"
            f"      <pose>{cx:.4f} {cy:.4f} 0.0000 0 0 {yaw:.6f}</pose>\n"
            f'      <link name="link">\n{col}\n{vis_deck}\n{vis_cargo}\n      </link>\n'
            f"    </model>"
        )
    return "\n\n".join(models)


def _pallet_jack_pose() -> tuple[float, float, float]:
    return (-13.20, -4.20, 0.25)


def _pallet_jack_xml() -> str:
    """Static parked manual pallet jack (ASSUMED: 1.15 m forks, 0.54 m width, 0.48 m pump chassis, 1.20 m tiller)."""
    cx, cy, yaw = _pallet_jack_pose()
    yellow = (0.94, 0.72, 0.08)
    dark = (0.20, 0.22, 0.25)
    parts = [
        _box_col("pump_col", -0.68, 0.0, 0.24, 0.38, 0.54, 0.48),
        _box_vis("pump_vis", -0.68, 0.0, 0.24, 0.38, 0.54, 0.48, yellow),
        _box_col("fork_l_col", 0.08, 0.19, 0.0425, 1.15, 0.16, 0.085),
        _box_vis("fork_l_vis", 0.08, 0.19, 0.0425, 1.15, 0.16, 0.085, yellow),
        _box_col("fork_r_col", 0.08, -0.19, 0.0425, 1.15, 0.16, 0.085),
        _box_vis("fork_r_vis", 0.08, -0.19, 0.0425, 1.15, 0.16, 0.085, yellow),
        _box_vis("tiller_shaft_vis", -0.78, 0.0, 0.82, 0.05, 0.05, 0.68, dark),
        _box_vis("tiller_handle_vis", -0.78, 0.0, 1.18, 0.05, 0.34, 0.05, dark),
    ]
    return (
        '    <model name="parked_pallet_jack">\n'
        "      <static>true</static>\n"
        f"      <pose>{cx:.4f} {cy:.4f} 0.0000 0 0 {yaw:.6f}</pose>\n"
        '      <link name="link">\n'
        + "\n".join(parts)
        + "\n      </link>\n    </model>"
    )


def _rolltainers_xml(p: WarehouseParams, check_meshes: bool = True) -> str:
    """Place real_rack dynamic rolltainers in occupied bays via the unmodified rolltainer generator."""
    blocks: list[str] = []
    bays = p.rolltainer_bay_poses
    for bay_idx in p.occupied_rolltainer_bays:
        bx, by, byaw = bays[bay_idx]
        xml = render_real_rack_model_xml(
            cart=DEFAULT_REAL_RACK,
            cart_x_m=bx,
            cart_y_m=by,
            cart_yaw_rad=byaw,
            check_meshes=check_meshes,
        )
        if bay_idx != 0:
            xml = xml.replace('<model name="rolltainer_0">', f'<model name="rolltainer_{bay_idx}">', 1)
        blocks.append(xml)
    return "\n\n".join(blocks)


def render_warehouse_world_sdf(params: WarehouseParams = DEFAULT_WAREHOUSE, check_meshes: bool = True) -> str:
    """Render the complete primitive-only Gazebo Jetty warehouse SDF."""
    if not isinstance(params, WarehouseParams):
        raise ValueError(f"params must be WarehouseParams, got {type(params).__name__}")
    walls_xml = _walls_xml(params)
    hx = params.hall_len_x_m * 0.5
    hy = params.hall_wid_y_m * 0.5
    ceiling_z_m = round(min(params.wall_height_m - 0.15, max(params.rack_height_m, params.doorway_height_m) + 0.50), 3)
    ceiling_xml = render_warehouse_ceiling_xml(-hx, hx, -hy, hy, ceiling_z_m)
    ceiling_blobs = generate_sparse_ceiling_blobs(
        -hx,
        hx,
        -hy,
        hy,
        ceiling_z_m,
        seed=WAREHOUSE_CEILING_BLOBS_SEED,
        min_dist_m=WAREHOUSE_CEILING_BLOB_MIN_DIST_M,
        margin_m=WAREHOUSE_CEILING_BLOB_MARGIN_M,
    )
    ceiling_blobs_xml = render_ceiling_blobs_xml(ceiling_blobs)
    light_z = ceiling_z_m - 0.15
    bay_lights_xml = "\n".join(
        f"""    <light type="point" name="warehouse_bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} {light_z:.2f} 0 0 0</pose>
      <diffuse>0.65 0.65 0.65 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <attenuation><range>26</range><constant>0.4</constant><linear>0.025</linear><quadratic>0.0015</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(((-8.0, -6.0), (8.0, -6.0), (-8.0, 6.0), (8.0, 6.0)), start=1)
    )
    markings_xml = _floor_markings_xml(params)
    racks_xml = _racks_xml(params)
    pallets_xml = _pallets_xml(params)
    jack_xml = _pallet_jack_xml()
    rolltainers_xml = _rolltainers_xml(params, check_meshes=check_meshes)

    return f"""<?xml version="1.0"?>
<!-- Primitive-only Gazebo Jetty warehouse world (static obstacles only; no moving-path plugin in gazebo_sim). -->
<sdf version="1.9">
  <world name="warehouse">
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
        <ambient_light>0.60 0.60 0.60</ambient_light><background_color>0.86 0.89 0.93</background_color>
        <camera_pose>-20.0 -18.0 16.0 0 0.523 0.733</camera_pose>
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
      <cast_shadows>false</cast_shadows><pose>0 0 14 0 0 0</pose>
      <diffuse>0.88 0.88 0.88</diffuse><specular>0.20 0.20 0.20</specular><direction>-0.35 0.25 -0.90</direction>
    </light>
{bay_lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material></visual>
      </link>
    </model>

{walls_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{markings_xml}

{racks_xml}

{pallets_xml}

{jack_xml}

{rolltainers_xml}
  </world>
</sdf>
"""


def build_warehouse_nav_graph(params: WarehouseParams = DEFAULT_WAREHOUSE) -> dict:
    """Build a 2D waypoint navigation graph (nodes + edges JSON schema) covering all aisles, dock, and bays."""
    west_x = round(-params.hall_len_x_m * 0.5 + 2.8, 3)
    east_x = round(params.hall_len_x_m * 0.5 - 2.8, 3)
    north_y = round(params.hall_wid_y_m * 0.5 - 1.4, 3)
    mid_rack_y = round(params.rack_y_start_m + params.rack_bays_per_row * params.rack_bay_len_y_m * 0.5, 3)
    south_cross_y = -7.8
    bay_approach_y = -9.7

    aisle_xs = [west_x, *params.rack_aisle_xs_m, east_x]
    nodes_list: list[tuple[int, float, float, float | None, str, str]] = []
    edges_list: list[tuple[int, int]] = []
    next_id = 1

    def add_node(x: float, y: float, theta: float | None = None, ntype: str = "general", dock: str = "none") -> int:
        nonlocal next_id
        nid = next_id
        next_id += 1
        nodes_list.append((nid, x, y, theta, ntype, dock))
        return nid

    # Main lane (y = 0.0) including origin (0.0, 0.0) for central doorway and robot starts.
    main_xs = sorted({*aisle_xs, 0.0})
    main_ids = {x: add_node(x, 0.0) for x in main_xs}
    for a, b in zip(main_xs, main_xs[1:]):
        edges_list.append((main_ids[a], main_ids[b]))

    # North cross aisle and mid-rack waypoints along every parallel aisle.
    north_ids = {x: add_node(x, north_y) for x in aisle_xs}
    for a, b in zip(aisle_xs, aisle_xs[1:]):
        edges_list.append((north_ids[a], north_ids[b]))
    for x in aisle_xs:
        mid_id = add_node(x, mid_rack_y)
        edges_list.append((main_ids[x], mid_id))
        edges_list.append((mid_id, north_ids[x]))

    # South cross aisle (y = -7.8) connecting west dock, doorway corridor, and all 3 rolltainer bays.
    bay_xs = [b[0] for b in params.rolltainer_bay_poses]
    dock_x = params.rack_aisle_xs_m[0]
    south_xs = sorted({west_x, dock_x, 0.0, *bay_xs, east_x})
    south_ids = {x: add_node(x, south_cross_y) for x in south_xs}
    for a, b in zip(south_xs, south_xs[1:]):
        edges_list.append((south_ids[a], south_ids[b]))
    # North-south connectors into South half (avoids parked pallet jack at (-13.2, -4.2)).
    for x in (dock_x, 0.0, east_x):
        edges_list.append((main_ids[x], south_ids[x]))

    # Doorway, 3 rolltainer bay approach stations, and dock staging station.
    door_id = add_node(0.0, -11.6)
    edges_list.append((south_ids[0.0], door_id))
    face_south = round(-math.pi / 2.0, 6)
    for idx, bx in enumerate(bay_xs):
        ntype = "pickup" if idx < 2 else "dropoff"
        bid = add_node(bx, bay_approach_y, face_south, ntype, "forward")
        edges_list.append((south_ids[bx], bid))
    dock_id = add_node(dock_x, bay_approach_y, face_south, "dropoff", "forward")
    edges_list.append((south_ids[dock_x], dock_id))

    nodes = [
        {"id": nid, "name": str(nid), "x": x, "y": y, "theta": theta, "type": ntype, "dock_direction": dock}
        for nid, x, y, theta, ntype, dock in nodes_list
    ]
    edges = [{"id": idx + 1, "from_id": a, "to_id": b, "type": "straight"} for idx, (a, b) in enumerate(edges_list)]
    return {"nodes": nodes, "edges": edges}


def render_warehouse_nav_graph_json(params: WarehouseParams = DEFAULT_WAREHOUSE) -> str:
    return json.dumps(build_warehouse_nav_graph(params), indent=2) + "\n"


def list_obstacle_boxes_2d(params: WarehouseParams = DEFAULT_WAREHOUSE) -> list[OrientedBox2D]:
    """Return every 2D obstacle footprint (walls, rack legs, pallets, pallet jack, occupied rolltainers)."""
    hx = params.hall_len_x_m * 0.5
    hy = params.hall_wid_y_m * 0.5
    t = params.wall_thick_m
    dw = params.doorway_width_m
    south_seg_len = hx - dw * 0.5 + t
    boxes = [
        OrientedBox2D("wall_north", 0.0, hy + t * 0.5, params.hall_len_x_m + 2.0 * t, t, 0.0),
        OrientedBox2D("wall_west", -(hx + t * 0.5), 0.0, t, params.hall_wid_y_m + 2.0 * t, 0.0),
        OrientedBox2D("wall_east", hx + t * 0.5, 0.0, t, params.hall_wid_y_m + 2.0 * t, 0.0),
        OrientedBox2D("wall_south_w", -0.5 * (hx + t + dw * 0.5), -(hy + t * 0.5), south_seg_len, t, 0.0),
        OrientedBox2D("wall_south_e", 0.5 * (hx + t + dw * 0.5), -(hy + t * 0.5), south_seg_len, t, 0.0),
    ]
    u = params.rack_upright_size_m
    dx = (params.rack_depth_x_m - u) * 0.5
    for r_idx, rx in enumerate(params.rack_row_xs_m):
        for f_idx in range(params.rack_bays_per_row + 1):
            uy = params.rack_y_start_m + f_idx * params.rack_bay_len_y_m
            for s_idx, sx_off in enumerate((-dx, dx)):
                boxes.append(OrientedBox2D(f"rack_{r_idx}_f{f_idx}_p{s_idx}", rx + sx_off, uy, u, u, 0.0))
    for name, cx, cy, yaw, _, _ in _loaded_pallet_specs(params):
        boxes.append(OrientedBox2D(name, cx, cy, params.pallet_len_m, params.pallet_wid_m, yaw))
    jx, jy, jyaw = _pallet_jack_pose()
    boxes.append(OrientedBox2D("parked_pallet_jack", jx - 0.15 * math.cos(jyaw), jy - 0.15 * math.sin(jyaw), 1.60, 0.56, jyaw))
    for bay_idx in params.occupied_rolltainer_bays:
        bx, by, byaw = params.rolltainer_bay_poses[bay_idx]
        boxes.append(OrientedBox2D(f"rolltainer_{bay_idx}", bx, by, DEFAULT_REAL_RACK.frame_len_m, DEFAULT_REAL_RACK.frame_wid_m, byaw))
    return boxes


def _obb_corners(box: OrientedBox2D, pad_m: float = 0.0) -> list[tuple[float, float]]:
    hx, hy = box.sx_m * 0.5 + pad_m, box.sy_m * 0.5 + pad_m
    c, s = math.cos(box.yaw_rad), math.sin(box.yaw_rad)
    return [(box.cx_m + c * sx - s * sy, box.cy_m + s * sx + c * sy) for sx, sy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def obbs_overlap(a: OrientedBox2D, b: OrientedBox2D, pad_m: float = 0.0) -> bool:
    """Separating Axis Theorem overlap check between two 2D oriented boxes (grown by pad_m)."""
    ca, cb = _obb_corners(a, pad_m), _obb_corners(b, 0.0)
    axes = []
    for box in (a, b):
        c, s = math.cos(box.yaw_rad), math.sin(box.yaw_rad)
        axes.append((c, s))
        axes.append((-s, c))
    for ax, ay in axes:
        pa = [x * ax + y * ay for x, y in ca]
        pb = [x * ax + y * ay for x, y in cb]
        if max(pa) <= min(pb) or max(pb) <= min(pa):
            return False
    return True


def check_robot_pose_clearance(
    robot: str,
    pose_xyzyaw: tuple[float, float, float, float],
    params: WarehouseParams = DEFAULT_WAREHOUSE,
    margin_m: float = 0.20,
    models_root: Path | None = None,
) -> list[str]:
    """Return list of colliding obstacle names for robot at pose_xyzyaw (empty when clear)."""
    footprints = load_robot_footprints(models_root) if models_root is not None else ROBOT_FOOTPRINTS_M
    fp = footprints.get(robot)
    if fp is None and models_root is None:
        fp = load_robot_footprint(robot)
    if fp is None:
        raise ValueError(f"unknown robot '{robot}' (available: {', '.join(sorted(footprints))})")
    if len(pose_xyzyaw) != 4 or any(not math.isfinite(float(v)) for v in pose_xyzyaw):
        raise ValueError(f"invalid pose {pose_xyzyaw!r}")
    if not math.isfinite(margin_m) or margin_m < 0.0:
        raise ValueError(f"margin_m={margin_m!r} must be finite and >= 0")
    flen, fwid = fp
    rx, ry, _, ryaw = pose_xyzyaw
    robot_box = OrientedBox2D(robot, rx, ry, flen, fwid, ryaw)
    return [obs.name for obs in list_obstacle_boxes_2d(params) if obbs_overlap(robot_box, obs, pad_m=margin_m)]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write-world", default="", help="Write generated warehouse SDF to this path")
    parser.add_argument("--write-nodes", default="", help="Write matching nav graph JSON to this path")
    parser.add_argument("--write-map", default="", help="Write deterministic 2D ASCII PCD map to this path")
    parser.add_argument("--slice-z", type=float, default=0.120, help="2D map slice height [m] (default: 0.120)")
    parser.add_argument("--step-m", type=float, default=0.005, help="2D map perimeter step [m] (default: 0.005)")
    args = parser.parse_args(argv)

    did_work = False
    world_path = args.write_world
    if world_path:
        sdf_text = render_warehouse_world_sdf(DEFAULT_WAREHOUSE)
        Path(world_path).parent.mkdir(parents=True, exist_ok=True)
        Path(world_path).write_text(sdf_text, encoding="utf-8")
        did_work = True

    if args.write_nodes:
        Path(args.write_nodes).parent.mkdir(parents=True, exist_ok=True)
        Path(args.write_nodes).write_text(render_warehouse_nav_graph_json(DEFAULT_WAREHOUSE), encoding="utf-8")
        did_work = True

    if args.write_map:
        src_world = world_path or str(Path(_SCRIPT_DIR).parents[1] / "worlds" / "warehouse" / "warehouse.sdf")
        if not os.path.isfile(src_world):
            parser.error(f"world SDF not found for --write-map: {src_world}")
        n_pts = generate_map_pcd_from_world(src_world, args.write_map, slice_z_m=args.slice_z, step_m=args.step_m)
        print(f"WAREHOUSE_MAP: points={n_pts} slice_z={args.slice_z:.3f} path={args.write_map}")
        did_work = True

    if not did_work:
        parser.error("specify at least one of --write-world, --write-nodes, or --write-map")
    return 0


if __name__ == "__main__":
    sys.exit(main())
