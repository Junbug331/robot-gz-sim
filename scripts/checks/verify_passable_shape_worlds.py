#!/usr/bin/env python3
"""Independent physically driven reference-traversal verifier and continuous surface-distance
evaluator for the 9 varied-shape passable Gazebo worlds (worlds/passable_shapes/*).

Drives each robot strictly via physical GZS1 wheel commands (GZ_WHEEL_CMD :26551+100*slot)
using closed-loop feedback from GZ_GROUND_TRUTH (:26595+100*slot) with zero teleportation
and normal robot speed/acceleration limits.

Evaluates and gates:
  1. Arrival at goal and complete-body exit clearance past the narrow throat.
  2. Continuous physical surface distance (exact 2D collision union vs SDF obstacle boxes,
     including conservative intersample translation + rotation + acceleration lower bound) >= 0.050 m.
  3. Zero non-ground obstacle contacts (fail-closed if contacts stream unavailable), paired
     with a separate deliberate-wall-contact positive control verifying both GZ_GROUND_TRUTH
     contacts[] and /gazebo_sim/contacts.
  4. Minimum 1-second sliding-window simulation real-time factor (min_1s_rtf) >= 0.95.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any, Sequence
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[1]
GEN_DIR = SIM_ROOT / "scripts" / "generators"
RUNTIME_DIR = SIM_ROOT / "scripts" / "runtime"
BRIDGE_SCRIPTS = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
DEFAULT_WORLDS_DIR = SIM_ROOT / "worlds" / "passable_shapes"

for _p in (SCRIPT_DIR, GEN_DIR, RUNTIME_DIR, BRIDGE_SCRIPTS):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from generate_passable_shape_worlds import (  # noqa: E402
    RobotBox2D,
    RobotDisk2D,
    RobotGeometrySpec,
    WorldBox2D,
    build_robot_geometry_spec,
)
from gzs1_wire import decode_wheel_state, encode_wheel_cmd  # noqa: E402
from record_contacts import filter_contact_entry, parse_contact_message  # noqa: E402
from zmtp_parity_check import ZmtpClient  # noqa: E402

CMD_DT_S = 0.02
MIN_REQUIRED_CLEARANCE_M = 0.050
MIN_REQUIRED_RTF = 0.95


@dataclass(frozen=True)
class TrajectorySample:
    sim_time_ns: int
    wall_mono_ns: int
    world_x_m: float
    world_y_m: float
    world_yaw_rad: float
    world_vx_mps: float
    world_vy_mps: float
    world_wz_rad_s: float


@dataclass(frozen=True)
class ClearanceSummary:
    min_discrete_surface_dist_m: float
    min_continuous_surface_dist_m: float
    worst_sim_time_s: float
    worst_world_pose: tuple[float, float, float]
    max_intersample_ds_m: float
    max_intersample_dtheta_rad: float
    sample_count: int


def wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[1] if "}" in tag else tag


def _parse_pose_xy_yaw(elem: ET.Element) -> tuple[float, float, float]:
    for child in elem:
        if _local_tag(child.tag) == "pose" and child.text and child.text.strip():
            vals = [float(tok) for tok in child.text.strip().split()]
            if len(vals) >= 6:
                return vals[0], vals[1], vals[5]
    return 0.0, 0.0, 0.0


def _compose_2d(
    a_t_b: tuple[float, float],
    a_yaw_b: float,
    b_t_c: tuple[float, float],
    b_yaw_c: float,
) -> tuple[tuple[float, float], float]:
    c = math.cos(a_yaw_b)
    s = math.sin(a_yaw_b)
    ax = a_t_b[0] + c * b_t_c[0] - s * b_t_c[1]
    ay = a_t_b[1] + s * b_t_c[0] + c * b_t_c[1]
    return (ax, ay), wrap_pi(a_yaw_b + b_yaw_c)


def parse_world_obstacle_boxes(sdf_path: Path) -> list[WorldBox2D]:
    """Parse all static non-ground <collision><geometry><box> obstacles directly from an SDF file."""
    root = ET.parse(sdf_path).getroot()
    world_el = root.find("world")
    if world_el is None:
        raise ValueError(f"missing <world> element in {sdf_path}")

    boxes: list[WorldBox2D] = []
    for model_el in world_el:
        if _local_tag(model_el.tag) != "model":
            continue
        model_name = model_el.attrib.get("name", "")
        if model_name == "ground_plane":
            continue
        mx, my, myaw = _parse_pose_xy_yaw(model_el)
        for link_el in model_el:
            if _local_tag(link_el.tag) != "link":
                continue
            lx, ly, lyaw = _parse_pose_xy_yaw(link_el)
            world_t_link, world_yaw_link = _compose_2d((mx, my), myaw, (lx, ly), lyaw)
            for col_el in link_el:
                if _local_tag(col_el.tag) != "collision":
                    continue
                size_el = col_el.find("./geometry/box/size")
                if size_el is None or not size_el.text:
                    continue
                sx, sy, sz = [float(tok) for tok in size_el.text.strip().split()]
                cx, cy, cyaw = _parse_pose_xy_yaw(col_el)
                world_t_col, world_yaw_col = _compose_2d(world_t_link, world_yaw_link, (cx, cy), cyaw)
                boxes.append(
                    WorldBox2D(
                        name=col_el.attrib.get("name", "box"),
                        world_cx_m=world_t_col[0],
                        world_cy_m=world_t_col[1],
                        size_x_m=sx,
                        size_y_m=sy,
                        world_yaw_rad=world_yaw_col,
                        height_m=sz,
                        model_name=model_name,
                    )
                )
    return boxes


def _obb_corners_world(
    world_cx_m: float,
    world_cy_m: float,
    half_x_m: float,
    half_y_m: float,
    world_yaw_rad: float,
) -> tuple[tuple[float, float], ...]:
    c = math.cos(world_yaw_rad)
    s = math.sin(world_yaw_rad)
    return (
        (world_cx_m + c * half_x_m - s * half_y_m, world_cy_m + s * half_x_m + c * half_y_m),
        (world_cx_m - c * half_x_m - s * half_y_m, world_cy_m - s * half_x_m + c * half_y_m),
        (world_cx_m - c * half_x_m + s * half_y_m, world_cy_m - s * half_x_m - c * half_y_m),
        (world_cx_m + c * half_x_m + s * half_y_m, world_cy_m + s * half_x_m - c * half_y_m),
    )


def _point_to_segment_dist_sq(
    world_pt: tuple[float, float],
    world_seg_a: tuple[float, float],
    world_seg_b: tuple[float, float],
) -> float:
    vx = world_seg_b[0] - world_seg_a[0]
    vy = world_seg_b[1] - world_seg_a[1]
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq <= 1e-24:
        dx = world_pt[0] - world_seg_a[0]
        dy = world_pt[1] - world_seg_a[1]
        return dx * dx + dy * dy
    t = ((world_pt[0] - world_seg_a[0]) * vx + (world_pt[1] - world_seg_a[1]) * vy) / seg_len_sq
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    px = world_seg_a[0] + t * vx
    py = world_seg_a[1] + t * vy
    dx = world_pt[0] - px
    dy = world_pt[1] - py
    return dx * dx + dy * dy


def _convex_polys_overlap(
    world_poly_a: Sequence[tuple[float, float]],
    world_poly_b: Sequence[tuple[float, float]],
) -> bool:
    """Separating Axis Theorem (SAT) overlap test for two 2D convex polygons."""
    for poly in (world_poly_a, world_poly_b):
        n = len(poly)
        for i in range(n):
            p0 = poly[i]
            p1 = poly[(i + 1) % n]
            ax = -(p1[1] - p0[1])
            ay = p1[0] - p0[0]
            if ax * ax + ay * ay <= 1e-24:
                continue
            projs_a = [ax * p[0] + ay * p[1] for p in world_poly_a]
            projs_b = [ax * p[0] + ay * p[1] for p in world_poly_b]
            if max(projs_a) < min(projs_b) - 1e-12 or max(projs_b) < min(projs_a) - 1e-12:
                return False
    return True


def _box_box_distance_m(
    world_corners_a: Sequence[tuple[float, float]],
    world_corners_b: Sequence[tuple[float, float]],
) -> float:
    if _convex_polys_overlap(world_corners_a, world_corners_b):
        return 0.0
    min_d2 = math.inf
    na = len(world_corners_a)
    nb = len(world_corners_b)
    for pt_a in world_corners_a:
        for j in range(nb):
            d2 = _point_to_segment_dist_sq(pt_a, world_corners_b[j], world_corners_b[(j + 1) % nb])
            if d2 < min_d2:
                min_d2 = d2
    for pt_b in world_corners_b:
        for i in range(na):
            d2 = _point_to_segment_dist_sq(pt_b, world_corners_a[i], world_corners_a[(i + 1) % na])
            if d2 < min_d2:
                min_d2 = d2
    return math.sqrt(max(0.0, min_d2))


def _disk_box_distance_m(
    world_t_disk: tuple[float, float],
    disk_radius_m: float,
    world_box: WorldBox2D,
) -> float:
    """Exact Euclidean surface distance between a 2D disk and an oriented 2D world box."""
    dx = world_t_disk[0] - world_box.world_cx_m
    dy = world_t_disk[1] - world_box.world_cy_m
    c = math.cos(-world_box.world_yaw_rad)
    s = math.sin(-world_box.world_yaw_rad)
    box_pt_disk_x = c * dx - s * dy
    box_pt_disk_y = s * dx + c * dy
    hx = 0.5 * world_box.size_x_m
    hy = 0.5 * world_box.size_y_m
    clamped_x = max(-hx, min(hx, box_pt_disk_x))
    clamped_y = max(-hy, min(hy, box_pt_disk_y))
    center_dist = math.hypot(box_pt_disk_x - clamped_x, box_pt_disk_y - clamped_y)
    return max(0.0, center_dist - disk_radius_m)


def compute_pose_surface_distance_m(
    world_t_robot: tuple[float, float],
    world_yaw_robot: float,
    robot_spec: RobotGeometrySpec,
    world_boxes: Sequence[WorldBox2D],
    *,
    world_box_corners_cache: Sequence[tuple[tuple[float, float], ...]] | None = None,
) -> float:
    """Exact minimum 2D physical surface distance from full robot collision union to all world boxes."""
    if world_box_corners_cache is None:
        world_box_corners_cache = [
            _obb_corners_world(b.world_cx_m, b.world_cy_m, 0.5 * b.size_x_m, 0.5 * b.size_y_m, b.world_yaw_rad)
            for b in world_boxes
        ]

    min_dist = math.inf
    for rbox in robot_spec.boxes:
        world_t_rbox, world_yaw_rbox = _compose_2d(
            world_t_robot, world_yaw_robot, (rbox.robot_cx_m, rbox.robot_cy_m), rbox.robot_yaw_rad
        )
        r_corners = _obb_corners_world(
            world_t_rbox[0], world_t_rbox[1], rbox.half_x_m, rbox.half_y_m, world_yaw_rbox
        )
        for b_corners in world_box_corners_cache:
            d = _box_box_distance_m(r_corners, b_corners)
            if d < min_dist:
                min_dist = d
                if min_dist <= 0.0:
                    return 0.0

    for rdisk in robot_spec.disks:
        world_t_disk, _ = _compose_2d(
            world_t_robot, world_yaw_robot, (rdisk.robot_cx_m, rdisk.robot_cy_m), 0.0
        )
        for wbox in world_boxes:
            d = _disk_box_distance_m(world_t_disk, rdisk.radius_m, wbox)
            if d < min_dist:
                min_dist = d
                if min_dist <= 0.0:
                    return 0.0

    return min_dist


def compute_trajectory_surface_clearance(
    samples: Sequence[TrajectorySample],
    robot_spec: RobotGeometrySpec,
    world_boxes: Sequence[WorldBox2D],
) -> ClearanceSummary:
    """Evaluate exact discrete and rigorous continuous intersample surface distance lower bound.

    For consecutive samples k -> k+1, any point on the robot body (radius <= R from pivot)
    moves by total arc length <= L_total = max(ds, v_avg*dt) + R*max(dtheta, w_avg*dt)
    + 0.25*(a_max + R*alpha_max)*dt^2. By the 1-Lipschitz triangle inequality of Euclidean
    distance to any obstacle set, min_{t in [t_k, t_{k+1}]} d(t) >= 0.5*(d_k + d_{k+1} - L_total).
    """
    if not samples:
        raise ValueError("trajectory samples list is empty")

    corners_cache = [
        _obb_corners_world(b.world_cx_m, b.world_cy_m, 0.5 * b.size_x_m, 0.5 * b.size_y_m, b.world_yaw_rad)
        for b in world_boxes
    ]
    R = robot_spec.turn_radius_m
    max_lin_accel = robot_spec.accel_limit_rad_s2 * robot_spec.wheel_radius_m
    max_ang_accel = 2.0 * max_lin_accel / robot_spec.wheel_base_m

    d_samples: list[float] = []
    min_disc = math.inf
    worst_idx = 0
    for idx, s in enumerate(samples):
        d = compute_pose_surface_distance_m(
            (s.world_x_m, s.world_y_m),
            s.world_yaw_rad,
            robot_spec,
            world_boxes,
            world_box_corners_cache=corners_cache,
        )
        d_samples.append(d)
        if d < min_disc:
            min_disc = d
            worst_idx = idx

    min_cont = min_disc
    max_ds = 0.0
    max_dtheta = 0.0
    t0_ns = samples[0].sim_time_ns

    for k in range(len(samples) - 1):
        s0 = samples[k]
        s1 = samples[k + 1]
        dt_s = max(0.0, (s1.sim_time_ns - s0.sim_time_ns) * 1e-9)
        ds = math.hypot(s1.world_x_m - s0.world_x_m, s1.world_y_m - s0.world_y_m)
        dtheta = abs(wrap_pi(s1.world_yaw_rad - s0.world_yaw_rad))
        max_ds = max(max_ds, ds)
        max_dtheta = max(max_dtheta, dtheta)

        v_avg = 0.5 * (math.hypot(s0.world_vx_mps, s0.world_vy_mps) + math.hypot(s1.world_vx_mps, s1.world_vy_mps))
        w_avg = 0.5 * (abs(s0.world_wz_rad_s) + abs(s1.world_wz_rad_s))
        l_total = (
            max(ds, v_avg * dt_s)
            + R * max(dtheta, w_avg * dt_s)
            + 0.25 * (max_lin_accel + R * max_ang_accel) * (dt_s * dt_s)
        )
        d_cont = max(0.0, 0.5 * (d_samples[k] + d_samples[k + 1] - l_total))
        if d_cont < min_cont:
            min_cont = d_cont
            worst_idx = k

    w_s = samples[worst_idx]
    return ClearanceSummary(
        min_discrete_surface_dist_m=min_disc,
        min_continuous_surface_dist_m=min_cont,
        worst_sim_time_s=(w_s.sim_time_ns - t0_ns) * 1e-9,
        worst_world_pose=(w_s.world_x_m, w_s.world_y_m, w_s.world_yaw_rad),
        max_intersample_ds_m=max_ds,
        max_intersample_dtheta_rad=max_dtheta,
        sample_count=len(samples),
    )


def compute_exit_body_clearance_m(
    world_t_robot: tuple[float, float],
    world_yaw_robot: float,
    robot_spec: RobotGeometrySpec,
    meta: dict[str, Any],
) -> float:
    """Return signed distance from the trailing-most body point to throat_end_m along throat_axis."""
    axis = meta["throat_axis"]
    th_end = float(meta["throat_end_m"])
    min_coord = math.inf

    for rbox in robot_spec.boxes:
        world_t_rbox, world_yaw_rbox = _compose_2d(
            world_t_robot, world_yaw_robot, (rbox.robot_cx_m, rbox.robot_cy_m), rbox.robot_yaw_rad
        )
        for wx, wy in _obb_corners_world(
            world_t_rbox[0], world_t_rbox[1], rbox.half_x_m, rbox.half_y_m, world_yaw_rbox
        ):
            coord = wx if axis == "x" else wy
            min_coord = min(min_coord, coord)

    for rdisk in robot_spec.disks:
        world_t_disk, _ = _compose_2d(
            world_t_robot, world_yaw_robot, (rdisk.robot_cx_m, rdisk.robot_cy_m), 0.0
        )
        coord = (world_t_disk[0] if axis == "x" else world_t_disk[1]) - rdisk.radius_m
        min_coord = min(min_coord, coord)

    return min_coord - th_end


def verify_complete_body_exit_clearance(
    world_t_robot: tuple[float, float],
    world_yaw_robot: float,
    robot_spec: RobotGeometrySpec,
    meta: dict[str, Any],
    *,
    min_margin_m: float = 0.0,
) -> bool:
    return compute_exit_body_clearance_m(world_t_robot, world_yaw_robot, robot_spec, meta) >= min_margin_m


def compute_min_1s_rtf(samples: Sequence[TrajectorySample]) -> tuple[float, float]:
    """Compute (min_1s_window_rtf, overall_rtf) from GT (sim_time_ns, wall_mono_ns) pairs."""
    if len(samples) < 2:
        return 0.0, 0.0
    total_wall_ns = samples[-1].wall_mono_ns - samples[0].wall_mono_ns
    total_sim_ns = samples[-1].sim_time_ns - samples[0].sim_time_ns
    if total_wall_ns <= 0 or total_sim_ns <= 0:
        return 0.0, 0.0
    overall_rtf = total_sim_ns / float(total_wall_ns)

    min_1s = math.inf
    j = 0
    n = len(samples)
    for i in range(n):
        target_wall = samples[i].wall_mono_ns + 1_000_000_000
        while j < n and samples[j].wall_mono_ns < target_wall:
            j += 1
        if j >= n:
            break
        dw = samples[j].wall_mono_ns - samples[i].wall_mono_ns
        ds = samples[j].sim_time_ns - samples[i].sim_time_ns
        if dw > 0:
            min_1s = min(min_1s, ds / float(dw))

    if not math.isfinite(min_1s):
        min_1s = overall_rtf
    return min_1s, overall_rtf


def summarize_gt_contacts(gt_frames: Sequence[dict[str, Any]], robot_prefix: str) -> dict[str, Any]:
    """Filter GZ_GROUND_TRUTH contacts[] using record_contacts.py logic; fail closed if unavailable."""
    envelopes_seen = 0
    non_ground_events: list[dict[str, Any]] = []
    unique_pairs: set[tuple[str, str]] = set()
    for frame in gt_frames:
        contacts = frame.get("contacts")
        if not isinstance(contacts, list):
            continue
        envelopes_seen += 1
        sim_ns = int(frame.get("sim_time_ns", 0))
        seq = int(frame.get("contact_seq", 0))
        for entry in contacts:
            keep, _ = filter_contact_entry(entry, robot_prefix=robot_prefix, include_ground=False)
            if not keep:
                continue
            self_name = str(entry["self"]).strip()
            other_name = str(entry["other"]).strip()
            pair = (self_name, other_name) if self_name <= other_name else (other_name, self_name)
            unique_pairs.add(pair)
            non_ground_events.append(
                {
                    "sim_ns": sim_ns,
                    "contact_seq": seq,
                    "self": self_name,
                    "other": other_name,
                    "px": float(entry.get("px", 0.0)),
                    "py": float(entry.get("py", 0.0)),
                    "pz": float(entry.get("pz", 0.0)),
                    "depth_m": float(entry.get("depth_m", 0.0)),
                }
            )
    return {
        "contacts_available": envelopes_seen > 0,
        "envelopes_seen": envelopes_seen,
        "non_ground_contacts": len(non_ground_events),
        "unique_pairs": [list(p) for p in sorted(unique_pairs)],
        "first_event": non_ground_events[0] if non_ground_events else None,
    }


class SimRunner:
    """Manage one isolated run_gazebo_sim.sh process and its exact owned Docker container."""

    def __init__(
        self,
        *,
        image: str,
        gpu: str,
        robot: str,
        world_path: Path,
        slot: int,
        seed: int,
        local_assets: bool,
        extra_cli_flags: Sequence[str] = (),
        extra_launch_args: Sequence[str] = (),
    ) -> None:
        self.image = image
        self.gpu = gpu
        self.robot = robot
        self.world_path = world_path
        self.slot = slot
        self.seed = seed
        self.local_assets = local_assets
        self.extra_cli_flags = list(extra_cli_flags)
        self.extra_launch_args = list(extra_launch_args)
        self.proc: subprocess.Popen[str] | None = None
        self.tmp_dir: tempfile.TemporaryDirectory[str] | None = None
        self.ready_file: Path | None = None
        self.run_meta_file: Path | None = None
        self.container_log_file: Path | None = None
        self.container_name: str | None = None
        self.container_id: str | None = None
        self.cmd: list[str] = []

    def build_repro_command(self) -> str:
        rel_world = (
            str(self.world_path.relative_to(SIM_ROOT))
            if str(self.world_path).startswith(str(SIM_ROOT))
            else str(self.world_path)
        )
        parts = [
            "bash scripts/run_gazebo_sim.sh",
            "--headless",
            f"--gpu {self.gpu}",
            f"--image {self.image}",
            f"--robot {self.robot}",
            f"--world {rel_world}",
            f"--seed {self.seed}",
            f"--slot {self.slot}",
            "--expose-ground-truth",
        ]
        if self.local_assets:
            parts.append("--local-assets")
        parts.extend(self.extra_cli_flags)
        if self.extra_launch_args:
            parts.append("--")
            parts.extend(self.extra_launch_args)
        return " ".join(parts)

    def __enter__(self) -> "SimRunner":
        self.tmp_dir = tempfile.TemporaryDirectory(prefix=f"gz_w4c_s{self.slot}_")
        root = Path(self.tmp_dir.name)
        self.ready_file = root / "ready.txt"
        self.run_meta_file = root / "run_meta.json"
        self.container_log_file = root / "container.log"

        self.cmd = [
            "bash",
            str(RUN_SIM),
            "--headless",
            "--gpu",
            self.gpu,
            "--image",
            self.image,
            "--robot",
            self.robot,
            "--world",
            str(self.world_path),
            "--seed",
            str(self.seed),
            "--slot",
            str(self.slot),
            "--expose-ground-truth",
            "--ready-file",
            str(self.ready_file),
            "--run-meta-file",
            str(self.run_meta_file),
            "--container-log",
            str(self.container_log_file),
        ]
        if self.local_assets:
            self.cmd.append("--local-assets")
        self.cmd.extend(self.extra_cli_flags)
        if self.extra_launch_args:
            self.cmd.append("--")
            self.cmd.extend(self.extra_launch_args)

        self.proc = subprocess.Popen(
            self.cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            if self.ready_file.is_file():
                break
            if self.proc.poll() is not None:
                out = self.proc.stdout.read() if self.proc.stdout else ""
                raise RuntimeError(f"run_gazebo_sim.sh exited rc={self.proc.returncode}:\n{out[-2000:]}")
            time.sleep(0.1)
        else:
            raise TimeoutError(f"timed out waiting for simulator READY file ({self.world_path.name})")

        if self.run_meta_file.is_file():
            meta_txt = self.run_meta_file.read_text(encoding="utf-8", errors="replace")
            try:
                meta_obj = json.loads(meta_txt)
                self.container_id = meta_obj.get("container_id") or None
                self.container_name = meta_obj.get("container_name") or None
            except json.JSONDecodeError:
                for line in meta_txt.splitlines():
                    k, sep, v = line.partition("=")
                    kl = k.strip().lower()
                    if sep and kl == "container_id":
                        self.container_id = v.strip()
                    elif sep and kl in ("container", "container_name"):
                        self.container_name = v.strip()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.proc is not None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)
        for target in (self.container_id, self.container_name):
            if target:
                subprocess.run(["docker", "rm", "-f", target], capture_output=True, check=False)
                break
        if self.tmp_dir is not None:
            self.tmp_dir.cleanup()
        time.sleep(0.4)


def _send_vw(
    cmd_pub: ZmtpClient,
    seq: int,
    robot_spec: RobotGeometrySpec,
    v_mps: float,
    w_rad_s: float,
    enable: bool = True,
) -> int:
    wl = (v_mps - 0.5 * robot_spec.wheel_base_m * w_rad_s) / robot_spec.wheel_radius_m
    wr = (v_mps + 0.5 * robot_spec.wheel_base_m * w_rad_s) / robot_spec.wheel_radius_m
    max_w = 0.99 * robot_spec.max_wheel_speed_rad_s
    peak = max(abs(wl), abs(wr))
    if peak > max_w and peak > 1e-9:
        scale = max_w / peak
        wl *= scale
        wr *= scale
    cmd_pub.send_message(
        encode_wheel_cmd(
            seq,
            enable,
            wl,
            wr,
            watchdog_ms=400,
            accel=robot_spec.ref_accel_rad_s2,
            decel=robot_spec.ref_decel_rad_s2,
        )
    )
    return seq + 1


def _parse_gt_sample(raw: bytes, wall_ns: int) -> tuple[dict[str, Any], TrajectorySample]:
    obj = json.loads(raw.decode("utf-8"))
    sample = TrajectorySample(
        sim_time_ns=int(obj.get("sim_time_ns", 0)),
        wall_mono_ns=wall_ns,
        world_x_m=float(obj.get("x", 0.0)),
        world_y_m=float(obj.get("y", 0.0)),
        world_yaw_rad=float(obj.get("yaw", 0.0)),
        world_vx_mps=float(obj.get("vx", 0.0)),
        world_vy_mps=float(obj.get("vy", 0.0)),
        world_wz_rad_s=float(obj.get("wz", 0.0)),
    )
    return obj, sample


def run_single_world_reference(
    sdf_path: Path,
    meta_path: Path,
    *,
    image: str,
    gpu: str,
    slot: int,
    seed: int,
    local_assets: bool,
    max_drive_s: float = 90.0,
) -> dict[str, Any]:
    """Launch Gazebo for one passable world, drive the reference route physically, and score it."""
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    robot_name = meta["robot"]
    geom_kind = meta["geometry"]
    robot_spec = build_robot_geometry_spec(robot_name)
    world_boxes = parse_world_obstacle_boxes(sdf_path)
    sdf_sha = hashlib.sha256(sdf_path.read_bytes()).hexdigest()

    ws_port = 26550 + 100 * slot
    wc_port = 26551 + 100 * slot
    gt_port = 26595 + 100 * slot

    runner = SimRunner(
        image=image,
        gpu=gpu,
        robot=robot_name,
        world_path=sdf_path,
        slot=slot,
        seed=seed,
        local_assets=local_assets,
        extra_cli_flags=robot_spec.extra_cli_flags,
        extra_launch_args=robot_spec.extra_launch_args,
    )
    repro_cmd = runner.build_repro_command()

    with runner:
        wh_sub = ZmtpClient("127.0.0.1", ws_port, "SUB", timeout_s=20.0)
        cmd_pub = ZmtpClient("127.0.0.1", wc_port, "PUSH", timeout_s=20.0)
        gt_sub = ZmtpClient("127.0.0.1", gt_port, "SUB", timeout_s=20.0)
        try:
            # Wait for live GT and wheel_state streams.
            deadline = time.monotonic() + 30.0
            got_gt = False
            got_wh = False
            while time.monotonic() < deadline and not (got_gt and got_wh):
                if gt_sub.drain_all():
                    got_gt = True
                if wh_sub.drain_all():
                    got_wh = True
                time.sleep(0.05)
            if not (got_gt and got_wh):
                raise RuntimeError("timed out waiting for GZS1 GT and wheel_state streams")

            # Brief settle with zero velocity so spawn transients and arm pose stabilize.
            seq = 1
            for _ in range(30):
                seq = _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.0, True)
                time.sleep(CMD_DT_S)
            gt_sub.drain_all()
            wh_sub.drain_all()

            wps = meta["reference_waypoints"]
            samples: list[TrajectorySample] = []
            gt_frames: list[dict[str, Any]] = []
            last_sample: TrajectorySample | None = None
            last_sim_ns = -1
            last_advance_wall = time.monotonic()

            def ingest_gt() -> TrajectorySample | None:
                nonlocal last_sample, last_sim_ns, last_advance_wall
                now_wall_ns = time.monotonic_ns()
                raws = gt_sub.drain_all()
                n_raw = len(raws)
                for idx_r, raw in enumerate(raws):
                    # Preserve monotonically spaced receipt stamps when multiple frames arrive in one drain.
                    stamp_ns = now_wall_ns - (n_raw - 1 - idx_r) * 1_000_000
                    obj, samp = _parse_gt_sample(raw, stamp_ns)
                    if last_sim_ns > 0 and samp.sim_time_ns < last_sim_ns:
                        raise RuntimeError(
                            f"non-monotonic sim_time_ns ({samp.sim_time_ns} < {last_sim_ns}) detected"
                        )
                    if samp.sim_time_ns > last_sim_ns:
                        last_sim_ns = samp.sim_time_ns
                        last_advance_wall = time.monotonic()
                    gt_frames.append(obj)
                    samples.append(samp)
                    last_sample = samp
                # Drain wheel_state to verify liveness and avoid socket backpressure.
                for wraw in wh_sub.drain_all():
                    decode_wheel_state(wraw)
                return last_sample

            # Wait for first sample.
            wait_end = time.monotonic() + 5.0
            while last_sample is None and time.monotonic() < wait_end:
                ingest_gt()
                time.sleep(0.02)
            if last_sample is None:
                raise RuntimeError("no GT sample received after settle")

            # Build action list from consecutive waypoints: pure turn (ALIGN) or straight segment (DRIVE).
            actions: list[tuple[str, dict[str, Any], dict[str, Any]]] = []
            for idx in range(len(wps) - 1):
                a, b = wps[idx], wps[idx + 1]
                seg_dist = math.hypot(
                    float(b["world_x_m"]) - float(a["world_x_m"]),
                    float(b["world_y_m"]) - float(a["world_y_m"]),
                )
                if seg_dist < 1e-4:
                    actions.append(("ALIGN", a, b))
                else:
                    actions.append(("DRIVE", a, b))

            t_drive_start_wall = time.monotonic()
            t_next = time.monotonic()
            arrived = False
            fail_reason = ""

            for act_kind, wp_a, wp_b in actions:
                ax, ay = float(wp_a["world_x_m"]), float(wp_a["world_y_m"])
                bx, by = float(wp_b["world_x_m"]), float(wp_b["world_y_m"])
                target_yaw = float(wp_b["world_yaw_rad"])
                seg_len = math.hypot(bx - ax, by - ay)
                seg_tx = (bx - ax) / seg_len if seg_len > 1e-6 else math.cos(target_yaw)
                seg_ty = (by - ay) / seg_len if seg_len > 1e-6 else math.sin(target_yaw)
                seg_yaw = math.atan2(seg_ty, seg_tx) if seg_len > 1e-6 else target_yaw

                settle_ticks = 0
                while True:
                    now_wall = time.monotonic()
                    if now_wall - t_drive_start_wall > max_drive_s:
                        fail_reason = f"timeout after {max_drive_s:.1f}s during {act_kind}->{wp_b['label']}"
                        break
                    if now_wall - last_advance_wall > 3.0:
                        fail_reason = "sim_time_ns stalled > 3.0s"
                        break

                    cur = ingest_gt()
                    assert cur is not None

                    if act_kind == "ALIGN":
                        yaw_err = wrap_pi(target_yaw - cur.world_yaw_rad)
                        if abs(yaw_err) < 0.012 and abs(cur.world_wz_rad_s) < 0.04:
                            settle_ticks += 1
                            v_cmd, w_cmd = 0.0, 0.0
                            if settle_ticks >= 6:
                                break
                        else:
                            settle_ticks = 0
                            v_cmd = 0.0
                            w_raw = 2.0 * yaw_err
                            if abs(yaw_err) > 0.012 and abs(w_raw) < 0.08:
                                w_raw = math.copysign(0.08, yaw_err)
                            w_cmd = max(-robot_spec.ref_max_w_rad_s, min(robot_spec.ref_max_w_rad_s, w_raw))
                    else:
                        # DRIVE along straight segment (ax, ay) -> (bx, by) using Stanley cross-track law.
                        dx = cur.world_x_m - ax
                        dy = cur.world_y_m - ay
                        s_along = dx * seg_tx + dy * seg_ty
                        e_lat = -dx * seg_ty + dy * seg_tx  # positive = left of segment
                        s_rem = seg_len - s_along
                        e_yaw = wrap_pi(seg_yaw - cur.world_yaw_rad)

                        if s_rem <= 0.018:
                            v_meas = math.hypot(cur.world_vx_mps, cur.world_vy_mps)
                            if v_meas < 0.025 and abs(cur.world_wz_rad_s) < 0.05:
                                settle_ticks += 1
                                v_cmd, w_cmd = 0.0, 0.0
                                if settle_ticks >= 5:
                                    break
                            else:
                                settle_ticks = 0
                                v_cmd, w_cmd = 0.0, 0.0
                        else:
                            settle_ticks = 0
                            # Smooth braking profile as s_rem -> 0.
                            a_brake = 0.25 if robot_name != "tb3_pi_omx" else 0.18
                            v_prof = min(robot_spec.ref_max_v_mps, math.sqrt(2.0 * a_brake * max(0.0, s_rem)))
                            v_prof = max(0.05, v_prof)
                            # Fade cross-track steering gently in final 6 cm to avoid stop-point twitch.
                            ct_gain = 2.2 * min(1.0, max(0.0, s_rem / 0.06))
                            ct_angle = math.atan2(-ct_gain * e_lat, max(v_prof, 0.18))
                            ct_angle = max(-0.28, min(0.28, ct_angle))
                            heading_err = wrap_pi(e_yaw + ct_angle)
                            w_cmd = max(
                                -robot_spec.ref_max_w_rad_s,
                                min(robot_spec.ref_max_w_rad_s, 2.4 * heading_err),
                            )
                            # Slow down if heading error is significant so lateral error stays tiny.
                            v_cmd = v_prof * max(0.15, math.cos(min(1.2, abs(e_yaw))))

                    seq = _send_vw(cmd_pub, seq, robot_spec, v_cmd, w_cmd, True)
                    t_next += CMD_DT_S
                    sleep_s = t_next - time.monotonic()
                    if sleep_s > 0.0:
                        time.sleep(sleep_s)

                if fail_reason:
                    break
            else:
                arrived = True

            # Final stop hold (0.3 s) so final GT pose is at rest.
            for _ in range(15):
                seq = _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.0, True)
                time.sleep(CMD_DT_S)
                ingest_gt()
            _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.0, False)

        finally:
            cmd_pub.close()
            wh_sub.close()
            gt_sub.close()

    clearance = compute_trajectory_surface_clearance(samples, robot_spec, world_boxes)
    min_1s_rtf, overall_rtf = compute_min_1s_rtf(samples)
    contact_summary = summarize_gt_contacts(gt_frames, robot_name)

    final_s = samples[-1]
    gp = meta["goal_pose"]
    goal_pos_err_m = math.hypot(final_s.world_x_m - float(gp["world_x_m"]), final_s.world_y_m - float(gp["world_y_m"]))
    goal_yaw_err_rad = abs(wrap_pi(final_s.world_yaw_rad - float(gp["world_yaw_rad"])))
    actual_exit_clearance_m = compute_exit_body_clearance_m(
        (final_s.world_x_m, final_s.world_y_m), final_s.world_yaw_rad, robot_spec, meta
    )
    complete_body_exited = actual_exit_clearance_m > 0.0
    sim_duration_s = (samples[-1].sim_time_ns - samples[0].sim_time_ns) * 1e-9

    passed = (
        arrived
        and not fail_reason
        and goal_pos_err_m <= 0.10
        and complete_body_exited
        and clearance.min_continuous_surface_dist_m >= MIN_REQUIRED_CLEARANCE_M
        and contact_summary["contacts_available"]
        and contact_summary["non_ground_contacts"] == 0
        and min_1s_rtf >= MIN_REQUIRED_RTF
    )

    return {
        "world_name": meta["world_name"],
        "robot": robot_name,
        "geometry": geom_kind,
        "sdf_path": str(sdf_path.relative_to(SIM_ROOT)) if str(sdf_path).startswith(str(SIM_ROOT)) else str(sdf_path),
        "sdf_sha256": sdf_sha,
        "robot_width_m": round(robot_spec.width_m, 4),
        "robot_length_m": round(robot_spec.length_m, 4),
        "robot_turn_radius_m": round(robot_spec.turn_radius_m, 4),
        "throat_width_m": meta["throat_width_m"],
        "throat_length_m": meta["throat_length_m"],
        "arrived": arrived,
        "fail_reason": fail_reason,
        "goal_pos_err_m": round(goal_pos_err_m, 4),
        "goal_yaw_err_deg": round(math.degrees(goal_yaw_err_rad), 2),
        "actual_exit_body_clearance_m": round(actual_exit_clearance_m, 4),
        "complete_body_exited": complete_body_exited,
        "min_discrete_surface_dist_m": round(clearance.min_discrete_surface_dist_m, 4),
        "min_continuous_surface_dist_m": round(clearance.min_continuous_surface_dist_m, 4),
        "worst_sim_time_s": round(clearance.worst_sim_time_s, 3),
        "worst_world_pose": [round(v, 4) for v in clearance.worst_world_pose],
        "max_intersample_ds_m": round(clearance.max_intersample_ds_m, 5),
        "max_intersample_dtheta_rad": round(clearance.max_intersample_dtheta_rad, 5),
        "contacts_available": contact_summary["contacts_available"],
        "non_ground_contacts": contact_summary["non_ground_contacts"],
        "contact_pairs": contact_summary["unique_pairs"],
        "min_1s_rtf": round(min_1s_rtf, 4),
        "overall_rtf": round(overall_rtf, 4),
        "sim_time_s": round(sim_duration_s, 2),
        "sample_count": clearance.sample_count,
        "passed": passed,
        "repro_command": repro_cmd,
    }


def run_positive_contact_control(
    sdf_path: Path,
    *,
    image: str,
    gpu: str,
    slot: int,
    seed: int,
    local_assets: bool,
) -> dict[str, Any]:
    """Deliberately drive trolley_cart into a wall and prove both /gazebo_sim/contacts and GT report it."""
    robot_name = "trolley_cart"
    robot_spec = build_robot_geometry_spec(robot_name)
    ws_port = 26550 + 100 * slot
    wc_port = 26551 + 100 * slot
    gt_port = 26595 + 100 * slot

    runner = SimRunner(
        image=image,
        gpu=gpu,
        robot=robot_name,
        world_path=sdf_path,
        slot=slot,
        seed=seed,
        local_assets=local_assets,
    )
    repro_cmd = runner.build_repro_command()

    gt_frames: list[dict[str, Any]] = []
    topic_lines: list[str] = []

    with runner:
        wh_sub = ZmtpClient("127.0.0.1", ws_port, "SUB", timeout_s=20.0)
        cmd_pub = ZmtpClient("127.0.0.1", wc_port, "PUSH", timeout_s=20.0)
        gt_sub = ZmtpClient("127.0.0.1", gt_port, "SUB", timeout_s=20.0)
        topic_proc: subprocess.Popen[str] | None = None
        try:
            deadline = time.monotonic() + 25.0
            while time.monotonic() < deadline:
                if gt_sub.drain_all() and wh_sub.drain_all():
                    break
                time.sleep(0.05)

            cid = runner.container_id or runner.container_name
            if cid:
                topic_proc = subprocess.Popen(
                    [
                        "docker",
                        "exec",
                        cid,
                        "/usr/local/bin/gazebo_sim_entrypoint.sh",
                        "gz",
                        "topic",
                        "-e",
                        "--json-output",
                        "-t",
                        "/gazebo_sim/contacts",
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )

            # Rotate +35 deg toward the north throat shoulder wall, then drive straight into it.
            seq = 1
            hit_gt = False
            t_start = time.monotonic()
            while time.monotonic() - t_start < 15.0:
                raws = gt_sub.drain_all()
                for raw in raws:
                    obj = json.loads(raw.decode("utf-8"))
                    gt_frames.append(obj)
                    if isinstance(obj.get("contacts"), list):
                        for entry in obj["contacts"]:
                            keep, _ = filter_contact_entry(entry, robot_prefix=robot_name, include_ground=False)
                            if keep:
                                hit_gt = True
                wh_sub.drain_all()
                if hit_gt:
                    break
                elapsed = time.monotonic() - t_start
                if elapsed < 1.5:
                    seq = _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.50, True)
                else:
                    seq = _send_vw(cmd_pub, seq, robot_spec, 0.35, 0.0, True)
                time.sleep(CMD_DT_S)

            # Hold briefly after contact so /gazebo_sim/contacts flushes cleanly, then stop.
            for _ in range(15):
                seq = _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.0, True)
                for raw in gt_sub.drain_all():
                    gt_frames.append(json.loads(raw.decode("utf-8")))
                time.sleep(CMD_DT_S)
            _send_vw(cmd_pub, seq, robot_spec, 0.0, 0.0, False)

            if topic_proc is not None:
                topic_proc.terminate()
                try:
                    out_txt, _ = topic_proc.communicate(timeout=3.0)
                except subprocess.TimeoutExpired:
                    topic_proc.kill()
                    out_txt, _ = topic_proc.communicate(timeout=2.0)
                topic_lines = out_txt.splitlines()
        finally:
            if topic_proc is not None and topic_proc.poll() is None:
                topic_proc.kill()
            cmd_pub.close()
            wh_sub.close()
            gt_sub.close()

    gt_summary = summarize_gt_contacts(gt_frames, robot_name)

    topic_events: list[dict[str, Any]] = []
    topic_envelopes = 0
    for line in topic_lines:
        env = parse_contact_message(line)
        if env is None:
            continue
        topic_envelopes += 1
        for entry in env["contacts"]:
            keep, _ = filter_contact_entry(entry, robot_prefix=robot_name, include_ground=False)
            if keep:
                topic_events.append(
                    {
                        "sim_ns": env["sim_ns"],
                        "contact_seq": env["contact_seq"],
                        "self": str(entry["self"]),
                        "other": str(entry["other"]),
                        "depth_m": float(entry.get("depth_m", 0.0)),
                    }
                )

    passed = (
        gt_summary["contacts_available"]
        and gt_summary["non_ground_contacts"] > 0
        and len(topic_events) > 0
    )
    return {
        "control_name": "positive_contact_stream_control",
        "robot": robot_name,
        "sdf_path": str(sdf_path.relative_to(SIM_ROOT)) if str(sdf_path).startswith(str(SIM_ROOT)) else str(sdf_path),
        "gt_contacts_available": gt_summary["contacts_available"],
        "gt_non_ground_contacts": gt_summary["non_ground_contacts"],
        "gt_first_event": gt_summary["first_event"],
        "gz_topic_envelopes": topic_envelopes,
        "gz_topic_non_ground_contacts": len(topic_events),
        "gz_topic_first_event": topic_events[0] if topic_events else None,
        "passed": passed,
        "repro_command": repro_cmd,
    }


def write_results_reports(
    results: Sequence[dict[str, Any]],
    positive_control: dict[str, Any] | None,
    *,
    report_md: Path | None,
    report_json: Path | None,
) -> None:
    payload = {
        "schema_version": 1,
        "min_required_surface_dist_m": MIN_REQUIRED_CLEARANCE_M,
        "min_required_1s_rtf": MIN_REQUIRED_RTF,
        "positive_contact_control": positive_control,
        "routes": list(results),
        "all_passed": all(r["passed"] for r in results) and (positive_control is None or positive_control["passed"]),
    }
    if report_json is not None:
        report_json.parent.mkdir(parents=True, exist_ok=True)
        report_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    if report_md is not None:
        lines: list[str] = [
            "# Passable Varied-Shape Worlds — Independent Reference Traversal Results",
            "",
            "## Summary Table (9 Routes)",
            "",
            "| World | Robot | Geom | W x L (R) [m] | Arrived | Exit Clear [m] | Min Disc [m] | Min Cont [m] | Contacts | Min 1s RTF | Time [s] | Verdict |",
            "|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---|",
        ]
        for r in results:
            verdict = "PASS" if r["passed"] else f"FAIL ({r['fail_reason'] or 'gate'})"
            lines.append(
                f"| `{r['world_name']}` | `{r['robot']}` | `{r['geometry']}` | "
                f"{r['robot_width_m']:.3f}x{r['robot_length_m']:.3f} ({r['robot_turn_radius_m']:.3f}) | "
                f"{'YES' if r['arrived'] else 'NO'} | {r['actual_exit_body_clearance_m']:.3f} | "
                f"{r['min_discrete_surface_dist_m']:.4f} | {r['min_continuous_surface_dist_m']:.4f} | "
                f"{r['non_ground_contacts']} | {r['min_1s_rtf']:.3f} | {r['sim_time_s']:.2f} | **{verdict}** |"
            )

        if positive_control is not None:
            pc = positive_control
            lines.extend(
                [
                    "",
                    "## Positive Contact-Stream Control",
                    "",
                    f"- Verdict: **{'PASS' if pc['passed'] else 'FAIL'}**",
                    f"- World: `{pc['sdf_path']}` (`{pc['robot']}` deliberately driven into throat shoulder wall)",
                    f"- `GZ_GROUND_TRUTH` non-ground contacts: `{pc['gt_non_ground_contacts']}` "
                    f"(first: `{json.dumps(pc['gt_first_event'])}`)",
                    f"- `/gazebo_sim/contacts` non-ground contacts: `{pc['gz_topic_non_ground_contacts']}` "
                    f"(first: `{json.dumps(pc['gz_topic_first_event'])}`)",
                ]
            )

        lines.extend(["", "## Frozen World SHA-256 & Reproducible Commands", ""])
        for r in results:
            lines.append(f"- `{r['sdf_path']}` (sha256 `{r['sdf_sha256']}`):")
            lines.append(f"  `{r['repro_command']}`")

        report_md.parent.mkdir(parents=True, exist_ok=True)
        report_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Verify varied-shape passable Gazebo worlds via physical reference drives.")
    p.add_argument("--worlds-dir", type=Path, default=DEFAULT_WORLDS_DIR, help="Directory holding generated SDFs & metas")
    p.add_argument("--all", action="store_true", help="Run all 9 routes plus positive contact control")
    p.add_argument("--robot", choices=("trolley_cart", "lifter_amr", "tb3_pi_omx"), default=None)
    p.add_argument("--geometry", choices=("straight", "angled_box", "corner_90"), default=None)
    p.add_argument("--positive-contact-control", action="store_true", help="Run deliberate wall-contact control")
    p.add_argument("--image", default="gazebo_sim:local", help="Gazebo simulator Docker image tag")
    p.add_argument("--gpu", default="auto", choices=("auto", "cpu", "nvidia"))
    p.add_argument("--slot", type=int, default=0, help="Simulator port slot (0..9)")
    p.add_argument("--seed", type=int, default=42, help="Deterministic simulator seed")
    p.add_argument("--local-assets", action="store_true", help="Pass --local-assets to run_gazebo_sim.sh")
    p.add_argument("--report-md", type=Path, default=None, help="Optional Markdown summary report path")
    p.add_argument("--report-json", type=Path, default=None, help="Optional JSON results path")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    results: list[dict[str, Any]] = []
    positive_control: dict[str, Any] | None = None

    if args.all:
        pairs = [
            (r, g)
            for r in ("trolley_cart", "lifter_amr", "tb3_pi_omx")
            for g in ("straight", "angled_box", "corner_90")
        ]
        run_pos = True
    else:
        pairs = []
        if args.robot and args.geometry:
            pairs.append((args.robot, args.geometry))
        elif args.robot or args.geometry:
            print("[verify_passable_shape_worlds] REFUSED: pass both --robot and --geometry, or --all", file=sys.stderr)
            return 2
        run_pos = args.positive_contact_control

    if not pairs and not run_pos:
        print("[verify_passable_shape_worlds] REFUSED: specify --all, --robot/--geometry, or --positive-contact-control", file=sys.stderr)
        return 2

    if run_pos:
        pos_sdf = args.worlds_dir / "trolley_cart_straight.sdf"
        print(f"[verify] running positive contact control on {pos_sdf.name} ...", flush=True)
        positive_control = run_positive_contact_control(
            pos_sdf,
            image=args.image,
            gpu=args.gpu,
            slot=args.slot,
            seed=args.seed,
            local_assets=args.local_assets,
        )
        print(
            f"[verify] positive_contact_control: {'PASS' if positive_control['passed'] else 'FAIL'} "
            f"(gt={positive_control['gt_non_ground_contacts']}, topic={positive_control['gz_topic_non_ground_contacts']})",
            flush=True,
        )

    for robot_name, geom_kind in pairs:
        sdf_path = args.worlds_dir / f"{robot_name}_{geom_kind}.sdf"
        meta_path = args.worlds_dir / f"{robot_name}_{geom_kind}_meta.json"
        print(f"[verify] running {robot_name}_{geom_kind} ...", flush=True)
        res = run_single_world_reference(
            sdf_path,
            meta_path,
            image=args.image,
            gpu=args.gpu,
            slot=args.slot,
            seed=args.seed,
            local_assets=args.local_assets,
        )
        results.append(res)
        print(
            f"[verify] {res['world_name']}: {'PASS' if res['passed'] else 'FAIL'} "
            f"min_cont={res['min_continuous_surface_dist_m']:.4f}m "
            f"contacts={res['non_ground_contacts']} min_1s_rtf={res['min_1s_rtf']:.3f} "
            f"time={res['sim_time_s']:.2f}s",
            flush=True,
        )

    write_results_reports(results, positive_control, report_md=args.report_md, report_json=args.report_json)
    all_ok = all(r["passed"] for r in results) and (positive_control is None or positive_control["passed"])
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
