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
import re
import sys
from typing import Any, Mapping, Sequence
import xml.etree.ElementTree as ET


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


_POSE_SPEC_RE = re.compile(r"<!--\s*rig_pose_spec:\s*([^-]+?)\s*-->")


def _load_footprint_from_yaml(path: Path) -> list[list[float]]:
    import yaml

    doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    fp = doc.get("robot_footprint")
    if isinstance(fp, dict):
        fp = fp.get("vertices")
    if not isinstance(fp, list) or len(fp) < 3:
        raise ValueError(f"missing valid robot_footprint in {path}")
    return fp


def load_robot_outline_from_model_yaml(path: Path) -> list[list[float]]:
    """Build a conservative body-frame 2D outline rectangle from models/<robot>/model.yaml."""
    import yaml

    doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    geom = doc.get("geometry") if isinstance(doc, dict) else None
    if not isinstance(geom, dict):
        raise ValueError(f"missing geometry block in {path}")
    length_m = None
    width_m = None
    for lk in ("footprint_length_m", "hull_length_m", "deck_length_m", "chassis_length_m"):
        if lk in geom and geom[lk] is not None:
            length_m = float(geom[lk])
            break
    for wk in ("footprint_width_m", "hull_width_m", "deck_width_m", "chassis_width_m"):
        if wk in geom and geom[wk] is not None:
            width_m = float(geom[wk])
            break
    if length_m is None or width_m is None or length_m <= 0.0 or width_m <= 0.0:
        raise ValueError(f"missing positive length/width in {path}")
    b_x_min = -0.5 * length_m
    b_x_max = 0.5 * length_m
    b_y_half = 0.5 * width_m

    # Enclose protruding 2D LiDAR housings (e.g. front-mounted scanner shrouds).
    sensors = doc.get("sensors") if isinstance(doc, dict) else None
    if isinstance(sensors, dict):
        for s_key in ("lidar_0", "lidar_1"):
            scfg = sensors.get(s_key)
            if isinstance(scfg, dict) and isinstance(scfg.get("mount_xyz_m"), (list, tuple)) and len(scfg["mount_xyz_m"]) >= 2:
                mx = float(scfg["mount_xyz_m"][0])
                my = abs(float(scfg["mount_xyz_m"][1]))
                if math.isfinite(mx) and math.isfinite(my):
                    b_x_max = max(b_x_max, mx + 0.03)
                    b_x_min = min(b_x_min, mx - 0.03)
                    b_y_half = max(b_y_half, my + 0.03)

    return [
        [b_x_max, b_y_half],
        [b_x_min, b_y_half],
        [b_x_min, -b_y_half],
        [b_x_max, -b_y_half],
    ]


def parse_world_spawn_pose(world_sdf: Path) -> tuple[float, float, float]:
    """Read optional <!-- rig_pose_spec: spawn_x=... spawn_y=... spawn_yaw=... --> from world SDF."""
    text = world_sdf.read_text(encoding="utf-8", errors="replace")
    m = _POSE_SPEC_RE.search(text)
    spec: dict[str, float] = {}
    if m:
        for tok in m.group(1).strip().split():
            k, sep, v = tok.partition("=")
            if sep:
                try:
                    fv = float(v)
                    if math.isfinite(fv):
                        spec[k] = fv
                except ValueError:
                    pass
    return (
        float(spec.get("spawn_x", 0.0)),
        float(spec.get("spawn_y", 0.0)),
        float(spec.get("spawn_yaw", 0.0)),
    )


def _parse_pose_xy(pose_text: str | None) -> tuple[float, float]:
    if not pose_text:
        return (0.0, 0.0)
    parts = pose_text.strip().split()
    if len(parts) < 2:
        return (0.0, 0.0)
    return (float(parts[0]), float(parts[1]))


def _model_collision_radius_m(model_el: ET.Element, default_radius_m: float = 0.30) -> float:
    """Compute a conservative 2D horizontal bounding radius from a model's link collisions."""
    max_r = 0.0
    for link in model_el.findall("link"):
        lx, ly = _parse_pose_xy(link.findtext("pose"))
        for col in link.findall("collision"):
            cx, cy = _parse_pose_xy(col.findtext("pose"))
            ox = lx + cx
            oy = ly + cy
            geom = col.find("geometry")
            if geom is None:
                continue
            r_local = 0.0
            cyl = geom.find("cylinder")
            sph = geom.find("sphere")
            box = geom.find("box")
            if cyl is not None:
                rad = cyl.findtext("radius")
                if rad:
                    r_local = abs(float(rad))
            elif sph is not None:
                rad = sph.findtext("radius")
                if rad:
                    r_local = abs(float(rad))
            elif box is not None:
                sz = (box.findtext("size") or "").split()
                if len(sz) >= 2:
                    r_local = 0.5 * math.hypot(abs(float(sz[0])), abs(float(sz[1])))
            if r_local > 0.0:
                max_r = max(max_r, math.hypot(ox, oy) + r_local)
    return max(default_radius_m, max_r)


def extract_world_dynamic_actors(world_sdf: Path) -> list[dict[str, Any]]:
    """Extract initial spawn centers and radii for WalkingPersonPlugin models and <actor> elements."""
    root = ET.fromstring(world_sdf.read_text(encoding="utf-8"))
    world = root.find("world")
    if world is None:
        return []
    actors: list[dict[str, Any]] = []
    for model in world.findall("model"):
        walk_plug = None
        for plug in model.findall("plugin"):
            tag = (plug.attrib.get("filename", "") + " " + plug.attrib.get("name", ""))
            if "WalkingPersonPlugin" in tag:
                walk_plug = plug
                break
        if walk_plug is None:
            continue
        name = model.attrib.get("name", "unnamed_actor")
        radius_m = _model_collision_radius_m(model, default_radius_m=0.30)
        pose_xy = _parse_pose_xy(model.findtext("pose"))
        actors.append({"name": name, "source": "model_pose", "world_t_actor": pose_xy, "radius_m": radius_m})
        wp0 = walk_plug.findtext("waypoint")
        if wp0:
            wp_xy = _parse_pose_xy(wp0)
            if math.hypot(wp_xy[0] - pose_xy[0], wp_xy[1] - pose_xy[1]) > 1e-3:
                actors.append({"name": name, "source": "waypoint_0", "world_t_actor": wp_xy, "radius_m": radius_m})
    for actor in world.findall("actor"):
        name = actor.attrib.get("name", "unnamed_actor")
        added = False
        raw_pose = actor.findtext("pose")
        actor_pose_xy = None
        if raw_pose and raw_pose.strip():
            actor_pose_xy = _parse_pose_xy(raw_pose)
            actors.append({"name": name, "source": "actor_pose", "world_t_actor": actor_pose_xy, "radius_m": 0.30})
            added = True
        waypoints: list[tuple[float, tuple[float, float]]] = []
        for idx, wp in enumerate(actor.findall(".//script/trajectory/waypoint")):
            wp_pose_txt = wp.findtext("pose")
            if not wp_pose_txt or not wp_pose_txt.strip():
                continue
            wp_time_txt = wp.findtext("time")
            try:
                wp_time = float(wp_time_txt.strip()) if wp_time_txt and wp_time_txt.strip() else float(idx)
            except ValueError:
                wp_time = float(idx)
            waypoints.append((wp_time, _parse_pose_xy(wp_pose_txt)))
        if waypoints:
            waypoints.sort(key=lambda item: item[0])
            wp0_xy = waypoints[0][1]
            if actor_pose_xy is None or math.hypot(wp0_xy[0] - actor_pose_xy[0], wp0_xy[1] - actor_pose_xy[1]) > 1e-3:
                actors.append({"name": name, "source": "actor_waypoint_0", "world_t_actor": wp0_xy, "radius_m": 0.30})
                added = True
        if not added:
            actors.append({"name": name, "source": "actor_pose", "world_t_actor": (0.0, 0.0), "radius_m": 0.30})
    return actors


def check_world_actor_spawns(
    world_sdf: Path,
    robot_model_yaml: Path,
    *,
    spawn_x: float | None = None,
    spawn_y: float | None = None,
    spawn_yaw: float | None = None,
    margin_m: float = 0.20,
) -> dict[str, Any]:
    """Check every dynamic actor in world_sdf against the robot's outline at its spawn pose."""
    footprint = load_robot_outline_from_model_yaml(robot_model_yaml)
    def_x, def_y, def_yaw = parse_world_spawn_pose(world_sdf)
    world_pose_robot = (
        def_x if spawn_x is None else float(spawn_x),
        def_y if spawn_y is None else float(spawn_y),
        def_yaw if spawn_yaw is None else float(spawn_yaw),
    )
    actors = extract_world_dynamic_actors(world_sdf)
    results: list[dict[str, Any]] = []
    violations: list[dict[str, Any]] = []
    min_surface_m: float | None = None
    for act in actors:
        res = check_actor_spawn_clearance(
            robot_pose=world_pose_robot,
            robot_footprint_xy=footprint,
            actor_xy=act["world_t_actor"],
            actor_radius_m=act["radius_m"],
            margin_m=margin_m,
        )
        entry = {
            "actor_name": act["name"],
            "source": act["source"],
            **res.to_dict(),
        }
        results.append(entry)
        if min_surface_m is None or res.surface_clearance_m < min_surface_m:
            min_surface_m = res.surface_clearance_m
        if not res.ok:
            violations.append(entry)
    return {
        "ok": len(violations) == 0,
        "world_sdf": str(world_sdf),
        "robot_model_yaml": str(robot_model_yaml),
        "world_pose_robot": list(world_pose_robot),
        "required_margin_m": margin_m,
        "checked_actors": len(results),
        "min_surface_clearance_m": min_surface_m,
        "violations": violations,
        "actors": results,
    }


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Refuse actor spawns that overlap a robot footprint polygon plus safety margin."
    )
    p.add_argument("--world-sdf", help="World SDF path to scan for WalkingPersonPlugin/<actor> spawns")
    p.add_argument("--robot-model-yaml", help="Robot model.yaml path (used with --world-sdf)")
    p.add_argument("--spawn-x", type=float, default=None, help="Override robot world spawn X [m] (with --world-sdf)")
    p.add_argument("--spawn-y", type=float, default=None, help="Override robot world spawn Y [m] (with --world-sdf)")
    p.add_argument("--spawn-yaw", type=float, default=None, help="Override robot world spawn yaw [rad] (with --world-sdf)")
    p.add_argument("--robot-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                   help="Robot pose (world_x, world_y, world_yaw_rad)")
    fp_group = p.add_mutually_exclusive_group(required=False)
    fp_group.add_argument("--robot-footprint", help="JSON polygon vertices [[x,y], ...] in robot base_link frame")
    fp_group.add_argument("--robot-box", nargs=4, type=float, metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
                          help="Axis-aligned robot outline bounds in robot base_link frame")
    fp_group.add_argument("--main-yaml", help="YAML profile file declaring robot_footprint")
    p.add_argument("--actor-xy", nargs=2, type=float, metavar=("X", "Y"),
                   help="Actor spawn center (world_x, world_y)")
    p.add_argument("--actor-radius", type=float, default=0.30, help="Actor collision radius [m] (default: 0.30)")
    p.add_argument("--margin", type=float, default=0.20, help="Required minimum clearance margin [m] (default: 0.20)")
    p.add_argument("--json", action="store_true", help="Print JSON verdict")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    if args.world_sdf:
        if not args.robot_model_yaml:
            print("[check_actor_spawn_clearance] REFUSED: --world-sdf requires --robot-model-yaml", file=sys.stderr)
            return 2
        try:
            verdict = check_world_actor_spawns(
                Path(args.world_sdf),
                Path(args.robot_model_yaml),
                spawn_x=args.spawn_x,
                spawn_y=args.spawn_y,
                spawn_yaw=args.spawn_yaw,
                margin_m=args.margin,
            )
        except Exception as exc:
            print(f"[check_actor_spawn_clearance] REFUSED: {exc}", file=sys.stderr)
            return 2
        if args.json:
            print(json.dumps(verdict, indent=2))
            return 0 if verdict["ok"] else 2
        if verdict["ok"]:
            min_s = verdict["min_surface_clearance_m"]
            min_txt = "none" if min_s is None else f"{min_s:.4f}"
            print(
                f"ACTOR_SPAWN_CLEARANCE: PASS world={verdict['world_sdf']} "
                f"checked={verdict['checked_actors']} min_surface_clearance_m={min_txt}"
            )
        else:
            details = "; ".join(
                f"{v['actor_name']}({v['source']}) at ({v['world_t_actor'][0]:.3f},{v['world_t_actor'][1]:.3f}) "
                f"surface_clearance={v['surface_clearance_m']:.3f}m < margin={v['required_margin_m']:.3f}m"
                for v in verdict["violations"]
            )
            print(f"SIM_FAIL[ACTOR_SPAWN_OVERLAP]: {details}", file=sys.stderr)
            return 2
        return 0

    try:
        if args.robot_pose is None or args.actor_xy is None:
            raise ValueError("either --world-sdf or (--robot-pose and --actor-xy) is required")
        if args.robot_footprint is not None:
            footprint = json.loads(args.robot_footprint)
        elif args.robot_box is not None:
            x_min, x_max, y_min, y_max = args.robot_box
            footprint = [[x_max, y_max], [x_min, y_max], [x_min, y_min], [x_max, y_min]]
        elif args.main_yaml is not None:
            footprint = _load_footprint_from_yaml(Path(args.main_yaml))
        else:
            raise ValueError("one of --robot-footprint, --robot-box, or --main-yaml is required")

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
