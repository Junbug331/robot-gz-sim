#!/usr/bin/env python3
"""Extrude a 2D/3D PCD map point cloud into a primitive-only Gazebo Jetty SDF world.

Zero external dependencies (Python stdlib only). Reads an ASCII or binary `.pcd`
file (read-only), crops points near an optional bounding box or reference segment,
rasterizes occupied cells onto a grid, merges adjacent cells into maximal axis-aligned
static `<box>` primitives, and writes a Gazebo Jetty SDF world (plus an optional
matching open-hall control world sharing the same outer footprint).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import sys

WALL_HEIGHT_M = 2.40
OUTER_WALL_THICK_M = 0.20


@dataclass(frozen=True)
class ExtrudedBox:
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    height_m: float = WALL_HEIGHT_M


def _struct_fmt(field_type: str, size: int) -> str:
    ft = field_type.upper()
    if ft == "F":
        if size == 4:
            return "f"
        if size == 8:
            return "d"
    elif ft == "I":
        return {1: "b", 2: "h", 4: "i", 8: "q"}.get(size, "")
    elif ft == "U":
        return {1: "B", 2: "H", 4: "I", 8: "Q"}.get(size, "")
    return ""


def load_pcd_xy(pcd_path: Path) -> list[tuple[float, float]]:
    """Read finite (x, y) coordinates from an ASCII or binary PCD file."""
    if not pcd_path.is_file():
        raise FileNotFoundError(f"PCD file not found: {pcd_path}")
    raw = pcd_path.read_bytes()
    if not raw:
        raise ValueError(f"PCD file is empty: {pcd_path}")
    data_idx = raw.find(b"\nDATA ")
    if data_idx < 0:
        if raw.startswith(b"DATA "):
            data_idx = 0
        else:
            raise ValueError(f"PCD header missing DATA line: {pcd_path}")
    else:
        data_idx += 1
    line_end = raw.find(b"\n", data_idx)
    if line_end < 0:
        raise ValueError(f"PCD DATA line is unterminated: {pcd_path}")

    header = raw[:line_end].decode("ascii", errors="replace").splitlines()
    body = raw[line_end + 1 :]

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_n: int | None = None
    data_mode = ""

    for ln in header:
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        parts = ln.split()
        key = parts[0].upper()
        if key == "FIELDS":
            fields = [p.lower() for p in parts[1:]]
        elif key == "SIZE":
            sizes = [int(p) for p in parts[1:]]
        elif key == "TYPE":
            types = [p.upper() for p in parts[1:]]
        elif key == "COUNT":
            counts = [int(p) for p in parts[1:]]
        elif key == "POINTS":
            points_n = int(parts[1])
        elif key == "DATA":
            data_mode = parts[1].lower() if len(parts) > 1 else ""

    if "x" not in fields or "y" not in fields:
        raise ValueError(f"PCD missing x/y fields (found {fields}): {pcd_path}")
    ix = fields.index("x")
    iy = fields.index("y")
    pts: list[tuple[float, float]] = []

    if data_mode == "ascii":
        for ln in body.decode("ascii", errors="replace").splitlines():
            parts = ln.split()
            if len(parts) <= max(ix, iy):
                continue
            try:
                x = float(parts[ix])
                y = float(parts[iy])
            except ValueError:
                continue
            if math.isfinite(x) and math.isfinite(y):
                pts.append((x, y))
    elif data_mode == "binary":
        if not counts:
            counts = [1] * len(fields)
        if not (len(fields) == len(sizes) == len(types) == len(counts)):
            raise ValueError(f"PCD binary header field metadata mismatch: {pcd_path}")
        offsets: list[int] = []
        off = 0
        for s, c in zip(sizes, counts):
            offsets.append(off)
            off += s * c
        stride = off
        if stride <= 0:
            raise ValueError(f"PCD binary stride is invalid: {pcd_path}")
        fx = _struct_fmt(types[ix], sizes[ix])
        fy = _struct_fmt(types[iy], sizes[iy])
        if not fx or not fy:
            raise ValueError(f"Unsupported binary PCD x/y types: {types[ix]}/{sizes[ix]}, {types[iy]}/{sizes[iy]}")
        max_pts = len(body) // stride
        n = min(points_n, max_pts) if points_n is not None else max_pts
        ox, oy = offsets[ix], offsets[iy]
        for i in range(n):
            base = i * stride
            x = float(struct.unpack_from("<" + fx, body, base + ox)[0])
            y = float(struct.unpack_from("<" + fy, body, base + oy)[0])
            if math.isfinite(x) and math.isfinite(y):
                pts.append((x, y))
    else:
        raise ValueError(f"Unsupported PCD DATA mode '{data_mode}': {pcd_path}")

    if not pts:
        raise ValueError(f"PCD contains zero finite x/y points: {pcd_path}")
    return pts


def _point_to_segment_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def filter_points(
    pts: list[tuple[float, float]],
    *,
    bbox: tuple[float, float, float, float] | None = None,
    segment: tuple[float, float, float, float] | None = None,
    segment_margin_m: float = 4.0,
    keepouts: list[tuple[float, float, float]] | None = None,
) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    ko = keepouts or []
    for x, y in pts:
        if bbox is not None:
            if not (bbox[0] <= x <= bbox[1] and bbox[2] <= y <= bbox[3]):
                continue
        if segment is not None:
            if _point_to_segment_dist(x, y, *segment) > segment_margin_m:
                continue
        if any(math.hypot(x - kx, y - ky) < kr for kx, ky, kr in ko):
            continue
        out.append((x, y))
    return out


def merge_occupied_grid_to_boxes(
    pts: list[tuple[float, float]],
    *,
    cell_m: float = 0.10,
    min_points_per_cell: int = 1,
    wall_height_m: float = WALL_HEIGHT_M,
) -> tuple[list[ExtrudedBox], tuple[float, float, float, float]]:
    """Rasterize points onto a cell_m grid and merge contiguous occupied runs into maximal boxes."""
    if cell_m <= 0.0:
        raise ValueError(f"cell_m must be > 0, got {cell_m}")
    if not pts:
        raise ValueError("No points remaining after filtering")

    counts: dict[tuple[int, int], int] = {}
    for x, y in pts:
        ix = math.floor(x / cell_m)
        iy = math.floor(y / cell_m)
        counts[(ix, iy)] = counts.get((ix, iy), 0) + 1

    occupied = {cell for cell, cnt in counts.items() if cnt >= max(1, min_points_per_cell)}
    if not occupied:
        raise ValueError("No grid cells met min_points_per_cell threshold")

    ixs = [c[0] for c in occupied]
    iys = [c[1] for c in occupied]
    ix_min, ix_max = min(ixs), max(ixs)
    iy_min, iy_max = min(iys), max(iys)

    remaining = set(occupied)
    boxes: list[ExtrudedBox] = []
    idx = 0

    for iy in range(iy_min, iy_max + 1):
        ix = ix_min
        while ix <= ix_max:
            if (ix, iy) not in remaining:
                ix += 1
                continue
            # Maximal horizontal run starting at (ix, iy).
            x_end = ix
            while (x_end + 1, iy) in remaining:
                x_end += 1
            # Extend vertically while every cell in [ix, x_end] is occupied.
            y_end = iy
            while True:
                ny = y_end + 1
                if all((cx_i, ny) in remaining for cx_i in range(ix, x_end + 1)):
                    y_end = ny
                else:
                    break
            for cy_i in range(iy, y_end + 1):
                for cx_i in range(ix, x_end + 1):
                    remaining.remove((cx_i, cy_i))

            sx = (x_end - ix + 1) * cell_m
            sy = (y_end - iy + 1) * cell_m
            cx = (ix + x_end + 1) * 0.5 * cell_m
            cy = (iy + y_end + 1) * 0.5 * cell_m
            idx += 1
            boxes.append(ExtrudedBox(name=f"map_wall_{idx:04d}", cx=cx, cy=cy, sx=sx, sy=sy, height_m=wall_height_m))
            ix = x_end + 1

    bounds = (
        ix_min * cell_m,
        (ix_max + 1) * cell_m,
        iy_min * cell_m,
        (iy_max + 1) * cell_m,
    )
    return boxes, bounds


def _outer_enclosure_boxes(
    bounds: tuple[float, float, float, float],
    *,
    pad_m: float,
    wall_height_m: float = WALL_HEIGHT_M,
) -> tuple[list[ExtrudedBox], tuple[float, float, float, float]]:
    xmin, xmax, ymin, ymax = bounds
    ex0 = xmin - pad_m
    ex1 = xmax + pad_m
    ey0 = ymin - pad_m
    ey1 = ymax + pad_m
    t = OUTER_WALL_THICK_M
    w = ex1 - ex0
    h = ey1 - ey0
    cx = 0.5 * (ex0 + ex1)
    cy = 0.5 * (ey0 + ey1)
    walls = [
        ExtrudedBox("outer_north", cx, ey1 + 0.5 * t, w + 2.0 * t, t, wall_height_m),
        ExtrudedBox("outer_south", cx, ey0 - 0.5 * t, w + 2.0 * t, t, wall_height_m),
        ExtrudedBox("outer_east", ex1 + 0.5 * t, cy, t, h, wall_height_m),
        ExtrudedBox("outer_west", ex0 - 0.5 * t, cy, t, h, wall_height_m),
    ]
    return walls, (ex0, ex1, ey0, ey1)


def _render_boxes_model(model_name: str, boxes: list[ExtrudedBox], rgba: str = "0.78 0.80 0.82 1") -> str:
    parts: list[str] = []
    for b in boxes:
        cz = 0.5 * b.height_m
        parts.append(
            f"""        <collision name="{b.name}_col">
          <pose>{b.cx:.4f} {b.cy:.4f} {cz:.4f} 0 0 0</pose>
          <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.height_m:.4f}</size></box></geometry>
        </collision>
        <visual name="{b.name}_vis">
          <pose>{b.cx:.4f} {b.cy:.4f} {cz:.4f} 0 0 0</pose>
          <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.height_m:.4f}</size></box></geometry>
          <material>
            <ambient>{rgba}</ambient>
            <diffuse>{rgba}</diffuse>
            <specular>0.06 0.06 0.06 1</specular>
          </material>
        </visual>"""
        )
    body = "\n".join(parts)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <link name="walls">
{body}
      </link>
    </model>"""


def render_extruded_world_sdf(
    world_name: str,
    outer_boxes: list[ExtrudedBox],
    interior_boxes: list[ExtrudedBox],
    outer_bounds: tuple[float, float, float, float],
) -> str:
    ex0, ex1, ey0, ey1 = outer_bounds
    cx = 0.5 * (ex0 + ex1)
    cy = 0.5 * (ey0 + ey1)
    ground_sx = max(24.0, (ex1 - ex0) + 12.0)
    ground_sy = max(24.0, (ey1 - ey0) + 12.0)
    cam_pose = f"{cx:.2f} {cy - 9.0:.2f} 9.5 0 0.78 1.57"

    models_xml = []
    if outer_boxes:
        models_xml.append(_render_boxes_model("outer_walls", outer_boxes, rgba="0.70 0.73 0.76 1"))
    if interior_boxes:
        models_xml.append(_render_boxes_model("map_extrusion_walls", interior_boxes, rgba="0.82 0.83 0.85 1"))
    models_block = "\n\n".join(models_xml)

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/map_extrusion_world_gen.py -->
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

    <scene>
      <ambient>0.54 0.55 0.57 1</ambient>
      <background>0.26 0.29 0.33 1</background>
      <grid>false</grid>
    </scene>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.54 0.55 0.57</ambient_light>
        <background_color>0.26 0.29 0.33</background_color>
        <camera_pose>{cam_pose}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>{cx:.2f} {cy:.2f} 14 0 0 0</pose>
      <diffuse>0.82 0.82 0.80 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{ground_sx:.1f} {ground_sy:.1f}</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>0.85</mu><mu2>0.85</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{ground_sx:.1f} {ground_sy:.1f}</size></plane></geometry>
          <material>
            <ambient>0.48 0.50 0.52 1</ambient>
            <diffuse>0.52 0.54 0.56 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

{models_block}
  </world>
</sdf>
"""


def _parse_keepout(spec: str) -> tuple[float, float, float]:
    parts = [p.strip() for p in spec.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(f"keepout must be x,y,r, got '{spec}'")
    x, y, r = float(parts[0]), float(parts[1]), float(parts[2])
    if r <= 0.0:
        raise argparse.ArgumentTypeError(f"keepout radius must be > 0, got '{spec}'")
    return (x, y, r)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Extrude a 2D/3D PCD map into a primitive-only Gazebo SDF world.")
    ap.add_argument("--pcd", required=True, type=Path, help="Input .pcd file (ASCII or binary; read-only)")
    ap.add_argument("--out", required=True, type=Path, help="Output SDF path for the extruded world")
    ap.add_argument("--world-name", default="map_extrusion_world", help="SDF <world name=...> identifier")
    ap.add_argument("--open-hall-out", type=Path, default=None, help="Optional output SDF path for matching open-hall twin")
    ap.add_argument("--open-hall-name", default="map_extrusion_open_hall", help="SDF world name for the open-hall twin")
    ap.add_argument("--cell-m", type=float, default=0.10, help="Rasterization cell size in meters (default: 0.10)")
    ap.add_argument("--min-points-per-cell", type=int, default=1, help="Minimum PCD points to mark a cell occupied")
    ap.add_argument("--wall-height-m", type=float, default=WALL_HEIGHT_M, help="Extruded wall height in meters")
    ap.add_argument("--outer-pad-m", type=float, default=1.0, help="Outer enclosure padding beyond map bounds (<=0 disables)")
    ap.add_argument("--bbox", nargs=4, type=float, metavar=("XMIN", "XMAX", "YMIN", "YMAX"), default=None)
    ap.add_argument("--segment", nargs=4, type=float, metavar=("X1", "Y1", "X2", "Y2"), default=None)
    ap.add_argument("--segment-margin-m", type=float, default=4.0, help="Max distance from --segment in meters")
    ap.add_argument("--keepout", action="append", type=_parse_keepout, default=[], help="Clear disk x,y,r (repeatable)")
    args = ap.parse_args(argv)

    pts = load_pcd_xy(args.pcd)
    filtered = filter_points(
        pts,
        bbox=tuple(args.bbox) if args.bbox is not None else None,
        segment=tuple(args.segment) if args.segment is not None else None,
        segment_margin_m=args.segment_margin_m,
        keepouts=args.keepout,
    )
    boxes, bounds = merge_occupied_grid_to_boxes(
        filtered,
        cell_m=args.cell_m,
        min_points_per_cell=args.min_points_per_cell,
        wall_height_m=args.wall_height_m,
    )
    if args.outer_pad_m > 0.0:
        outer_boxes, outer_bounds = _outer_enclosure_boxes(bounds, pad_m=args.outer_pad_m, wall_height_m=args.wall_height_m)
    else:
        outer_boxes, outer_bounds = [], bounds

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        render_extruded_world_sdf(args.world_name, outer_boxes, boxes, outer_bounds),
        encoding="utf-8",
    )
    print(
        f"[map_extrusion] wrote {args.out} "
        f"(raw_pts={len(pts)} kept_pts={len(filtered)} interior_boxes={len(boxes)} outer_boxes={len(outer_boxes)} "
        f"bounds=[{bounds[0]:.2f},{bounds[1]:.2f}]x[{bounds[2]:.2f},{bounds[3]:.2f}])"
    )

    if args.open_hall_out is not None:
        args.open_hall_out.parent.mkdir(parents=True, exist_ok=True)
        hall_outer, hall_bounds = _outer_enclosure_boxes(
            bounds, pad_m=max(1.5, args.outer_pad_m), wall_height_m=args.wall_height_m
        )
        args.open_hall_out.write_text(
            render_extruded_world_sdf(args.open_hall_name, hall_outer, [], hall_bounds),
            encoding="utf-8",
        )
        print(f"[map_extrusion] wrote open-hall twin {args.open_hall_out} (outer_boxes={len(hall_outer)})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
