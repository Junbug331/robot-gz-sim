#!/usr/bin/env python3
"""Exact 2D signed-distance clearance guard between a spawned actor circle and a robot outline.

Uses explicit coordinate-convention frame naming:
  - world_t_robot: robot origin (x, y) in the world frame [m]
  - world_yaw_robot: robot heading CCW in the world frame [rad]
  - world_t_actor: actor center (x, y) in the world frame [m]
  - robot_pt_actor: actor center expressed in the robot base_link frame [m]
  - robot_poly_pts: robot outline polygon vertices in the robot base_link frame [m]
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Any, Mapping, Sequence


@dataclass(frozen=True)
class ActorSpawnClearanceResult:
    ok: bool
    surface_clearance_m: float
    margin_clearance_m: float
    center_signed_dist_m: float
    required_margin_m: float
    actor_radius_m: float
    world_t_robot: tuple[float, float]
    world_yaw_robot: float
    world_t_actor: tuple[float, float]
    robot_pt_actor: tuple[float, float]

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "surface_clearance_m": self.surface_clearance_m,
            "margin_clearance_m": self.margin_clearance_m,
            "center_signed_dist_m": self.center_signed_dist_m,
            "required_margin_m": self.required_margin_m,
            "actor_radius_m": self.actor_radius_m,
            "world_t_robot": list(self.world_t_robot),
            "world_yaw_robot": self.world_yaw_robot,
            "world_t_actor": list(self.world_t_actor),
            "robot_pt_actor": list(self.robot_pt_actor),
        }


def _require_finite(name: str, value: float) -> float:
    fval = float(value)
    if not math.isfinite(fval):
        raise ValueError(f"{name} must be finite (got {value!r})")
    return fval


def _parse_robot_pose(robot_pose: Sequence[float] | Mapping[str, float]) -> tuple[tuple[float, float], float]:
    if isinstance(robot_pose, Mapping):
        rx = _require_finite("robot_pose.x", robot_pose["x"])
        ry = _require_finite("robot_pose.y", robot_pose["y"])
        ryaw = _require_finite("robot_pose.yaw", robot_pose["yaw"])
        return (rx, ry), ryaw
    if len(robot_pose) != 3:
        raise ValueError(f"robot_pose must have 3 elements (x, y, yaw), got {len(robot_pose)}")
    rx = _require_finite("robot_pose[0]", robot_pose[0])
    ry = _require_finite("robot_pose[1]", robot_pose[1])
    ryaw = _require_finite("robot_pose[2]", robot_pose[2])
    return (rx, ry), ryaw


def _point_to_segment_distance_m(
    robot_pt_query: tuple[float, float],
    robot_pt_a: tuple[float, float],
    robot_pt_b: tuple[float, float],
) -> float:
    robot_vec_ab_x = robot_pt_b[0] - robot_pt_a[0]
    robot_vec_ab_y = robot_pt_b[1] - robot_pt_a[1]
    seg_len_sq = robot_vec_ab_x * robot_vec_ab_x + robot_vec_ab_y * robot_vec_ab_y
    if seg_len_sq <= 1e-24:
        return math.hypot(robot_pt_query[0] - robot_pt_a[0], robot_pt_query[1] - robot_pt_a[1])
    t = (
        (robot_pt_query[0] - robot_pt_a[0]) * robot_vec_ab_x
        + (robot_pt_query[1] - robot_pt_a[1]) * robot_vec_ab_y
    ) / seg_len_sq
    t_clamped = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    robot_pt_closest_x = robot_pt_a[0] + t_clamped * robot_vec_ab_x
    robot_pt_closest_y = robot_pt_a[1] + t_clamped * robot_vec_ab_y
    return math.hypot(robot_pt_query[0] - robot_pt_closest_x, robot_pt_query[1] - robot_pt_closest_y)


def _point_in_polygon(
    robot_pt_query: tuple[float, float],
    robot_poly_pts: Sequence[tuple[float, float]],
) -> bool:
    qx, qy = robot_pt_query
    inside = False
    n_verts = len(robot_poly_pts)
    prev_x, prev_y = robot_poly_pts[-1]
    for cur_x, cur_y in robot_poly_pts:
        if (cur_y > qy) != (prev_y > qy):
            x_intersect = prev_x + (qy - prev_y) * (cur_x - prev_x) / (cur_y - prev_y)
            if qx < x_intersect:
                inside = not inside
        prev_x, prev_y = cur_x, cur_y
    return inside


def check_actor_spawn_clearance(
    robot_pose: Sequence[float] | Mapping[str, float],
    robot_footprint_xy: Sequence[Sequence[float]],
    actor_xy: Sequence[float],
    actor_radius_m: float = 0.30,
    margin_m: float = 0.20,
) -> ActorSpawnClearanceResult:
    """Compute exact 2D signed clearance from an actor circle to a robot OBB/polygon outline."""
    world_t_robot, world_yaw_robot = _parse_robot_pose(robot_pose)
    if len(actor_xy) != 2:
        raise ValueError(f"actor_xy must have 2 elements (x, y), got {len(actor_xy)}")
    world_t_actor = (
        _require_finite("actor_xy[0]", actor_xy[0]),
        _require_finite("actor_xy[1]", actor_xy[1]),
    )
    radius_m = _require_finite("actor_radius_m", actor_radius_m)
    req_margin_m = _require_finite("margin_m", margin_m)
    if radius_m < 0.0:
        raise ValueError(f"actor_radius_m must be >= 0 (got {radius_m})")
    if req_margin_m < 0.0:
        raise ValueError(f"margin_m must be >= 0 (got {req_margin_m})")

    if len(robot_footprint_xy) < 3:
        raise ValueError(f"robot_footprint_xy must have at least 3 vertices (got {len(robot_footprint_xy)})")
    robot_poly_pts: list[tuple[float, float]] = []
    for idx, pt in enumerate(robot_footprint_xy):
        if len(pt) != 2:
            raise ValueError(f"robot_footprint_xy[{idx}] must have 2 coordinates")
        robot_poly_pts.append(
            (_require_finite(f"robot_footprint_xy[{idx}][0]", pt[0]),
             _require_finite(f"robot_footprint_xy[{idx}][1]", pt[1]))
        )

    # Transform actor position from world frame into robot frame:
    # robot_pt_actor = robot_R_world * (world_t_actor - world_t_robot)
    world_vec_robot_to_actor_x = world_t_actor[0] - world_t_robot[0]
    world_vec_robot_to_actor_y = world_t_actor[1] - world_t_robot[1]
    cos_yaw = math.cos(world_yaw_robot)
    sin_yaw = math.sin(world_yaw_robot)
    robot_pt_actor = (
        cos_yaw * world_vec_robot_to_actor_x + sin_yaw * world_vec_robot_to_actor_y,
        -sin_yaw * world_vec_robot_to_actor_x + cos_yaw * world_vec_robot_to_actor_y,
    )

    min_edge_dist_m = math.inf
    n_verts = len(robot_poly_pts)
    for i in range(n_verts):
        edge_dist_m = _point_to_segment_distance_m(
            robot_pt_actor, robot_poly_pts[i], robot_poly_pts[(i + 1) % n_verts]
        )
        if edge_dist_m < min_edge_dist_m:
            min_edge_dist_m = edge_dist_m

    inside = (min_edge_dist_m <= 1e-12) or _point_in_polygon(robot_pt_actor, robot_poly_pts)
    center_signed_dist_m = -min_edge_dist_m if inside else min_edge_dist_m
    surface_clearance_m = center_signed_dist_m - radius_m
    margin_clearance_m = surface_clearance_m - req_margin_m
    ok = margin_clearance_m >= -1e-12

    return ActorSpawnClearanceResult(
        ok=ok,
        surface_clearance_m=surface_clearance_m,
        margin_clearance_m=margin_clearance_m,
        center_signed_dist_m=center_signed_dist_m,
        required_margin_m=req_margin_m,
        actor_radius_m=radius_m,
        world_t_robot=world_t_robot,
        world_yaw_robot=world_yaw_robot,
        world_t_actor=world_t_actor,
        robot_pt_actor=robot_pt_actor,
    )


def _load_footprint_from_yaml(path: Path) -> list[list[float]]:
    import yaml

    doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    fp = doc.get("robot_footprint")
    if isinstance(fp, dict):
        fp = fp.get("vertices")
    if not isinstance(fp, list) or len(fp) < 3:
        raise ValueError(f"missing valid robot_footprint in {path}")
    return fp


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Refuse actor spawns that overlap a robot footprint polygon plus safety margin."
    )
    p.add_argument("--robot-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"), required=True,
                   help="Robot pose (world_x, world_y, world_yaw_rad)")
    fp_group = p.add_mutually_exclusive_group(required=True)
    fp_group.add_argument("--robot-footprint", help="JSON polygon vertices [[x,y], ...] in robot base_link frame")
    fp_group.add_argument("--robot-box", nargs=4, type=float, metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
                          help="Axis-aligned robot outline bounds in robot base_link frame")
    fp_group.add_argument("--main-yaml", help="YAML profile file declaring robot_footprint")
    p.add_argument("--actor-xy", nargs=2, type=float, metavar=("X", "Y"), required=True,
                   help="Actor spawn center (world_x, world_y)")
    p.add_argument("--actor-radius", type=float, default=0.30, help="Actor collision radius [m] (default: 0.30)")
    p.add_argument("--margin", type=float, default=0.20, help="Required minimum clearance margin [m] (default: 0.20)")
    p.add_argument("--json", action="store_true", help="Print JSON verdict")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        if args.robot_footprint is not None:
            footprint = json.loads(args.robot_footprint)
        elif args.robot_box is not None:
            x_min, x_max, y_min, y_max = args.robot_box
            footprint = [[x_max, y_max], [x_min, y_max], [x_min, y_min], [x_max, y_min]]
        else:
            footprint = _load_footprint_from_yaml(Path(args.main_yaml))

        res = check_actor_spawn_clearance(
            robot_pose=args.robot_pose,
            robot_footprint_xy=footprint,
            actor_xy=args.actor_xy,
            actor_radius_m=args.actor_radius,
            margin_m=args.margin,
        )
    except Exception as exc:
        print(f"[check_actor_spawn_clearance] REFUSED: {exc}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(res.to_dict(), indent=2))
    else:
        status = "PASS" if res.ok else "REFUSED"
        print(
            f"ACTOR_SPAWN_CLEARANCE: {status} surface_clearance_m={res.surface_clearance_m:.4f} "
            f"required_margin_m={res.required_margin_m:.4f} margin_clearance_m={res.margin_clearance_m:.4f}"
        )
    return 0 if res.ok else 1


if __name__ == "__main__":
    sys.exit(main())
