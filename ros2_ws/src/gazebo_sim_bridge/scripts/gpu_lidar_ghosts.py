"""Ghost command parser, async JSONL writer, and ghost tracker for GPU 2D LiDAR.

Matches C++ SweptLidarGhostModel.h so OGRE2 gpu_lidar shares exact ghost behavior with SweptLidarPlugin.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import queue
import threading
from typing import Optional

import numpy as np

from gpu_lidar_types import Pose2D, _K_GHOST_SEED_SALT, _TWO_PI, derive_sub_seed, wrap_pi


@dataclass
class LidarGhostCommand:
    target_sensor_id: int = -1
    mode: str = ""  # beam|world|random_ahead|clear
    range_m: float = 0.5
    bearing_deg: float = 0.0
    world_pt_x_m: float = 0.0
    world_pt_y_m: float = 0.0
    min_range_m: float = 0.25
    max_range_m: float = 4.0
    min_bearing_deg: float = -45.0
    max_bearing_deg: float = 45.0
    clearance_m: float = 0.30
    sweeps: int = 1
    intensity: float = -1.0
    world_anchored: bool = True
    tag: str = ""


def parse_lidar_ghost_command(payload: str) -> tuple[Optional[LidarGhostCommand], str]:
    """Parse key=value ghost command string matching SweptLidarGhostModel::parseLidarGhostCommand."""
    cmd = LidarGhostCommand()
    has_range = has_bearing = has_x = has_y = False
    for tok in payload.strip().split():
        if tok == "clear":
            cmd.mode = "clear"
            continue
        if "=" not in tok:
            return None, f"invalid token '{tok}'"
        key, val = tok.split("=", 1)
        if not key or not val:
            return None, f"invalid token '{tok}'"
        try:
            if key == "sensor_id":
                v = int(val, 10)
                if v < -1 or v > 65535:
                    return None, f"invalid sensor_id={val}"
                cmd.target_sensor_id = v
            elif key == "mode":
                if val not in ("beam", "world", "random_ahead", "clear"):
                    return None, f"unknown mode={val}"
                cmd.mode = val
            elif key == "range":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid range={val}"
                cmd.range_m = v
                has_range = True
            elif key == "bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid bearing_deg={val}"
                cmd.bearing_deg = v
                has_bearing = True
            elif key == "x":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid x={val}"
                cmd.world_pt_x_m = v
                has_x = True
            elif key == "y":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid y={val}"
                cmd.world_pt_y_m = v
                has_y = True
            elif key == "min_r":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid min_r={val}"
                cmd.min_range_m = v
            elif key == "max_r":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid max_r={val}"
                cmd.max_range_m = v
            elif key == "min_bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid min_bearing_deg={val}"
                cmd.min_bearing_deg = v
            elif key == "max_bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid max_bearing_deg={val}"
                cmd.max_bearing_deg = v
            elif key == "clearance_m":
                v = float(val)
                if not math.isfinite(v) or v < 0.0:
                    return None, f"invalid clearance_m={val}"
                cmd.clearance_m = v
            elif key == "sweeps":
                v = int(val, 10)
                if v < 1 or v > 1000:
                    return None, f"invalid sweeps={val}"
                cmd.sweeps = v
            elif key == "intensity":
                v = float(val)
                if not math.isfinite(v) or v < 0.0:
                    return None, f"invalid intensity={val}"
                cmd.intensity = v
            elif key == "world_anchored":
                if val in ("1", "true"):
                    cmd.world_anchored = True
                elif val in ("0", "false"):
                    cmd.world_anchored = False
                else:
                    return None, f"invalid world_anchored={val}"
            elif key == "tag":
                cmd.tag = "".join(c for c in val if c.isalnum() or c in "_-.")
            else:
                return None, f"unknown key '{key}'"
        except ValueError:
            return None, f"invalid {key}={val}"

    if not cmd.mode:
        return None, "missing mode"
    if cmd.mode == "beam" and not (has_range and has_bearing):
        return None, "mode=beam requires range and bearing_deg"
    if cmd.mode == "world" and not (has_x and has_y):
        return None, "mode=world requires x and y"
    if cmd.mode == "random_ahead" and (cmd.max_range_m <= cmd.min_range_m or cmd.max_bearing_deg < cmd.min_bearing_deg):
        return None, "invalid random_ahead bounds"
    return cmd, ""


@dataclass
class _ActiveGhost:
    ghost_id: int
    kind: str
    tag: str
    world_anchored: bool
    world_pt_x_m: float
    world_pt_y_m: float
    beam_idx: int
    range_m: float
    intensity: float
    lifetime_sweeps: int
    sweeps_emitted: int = 0


class AsyncJsonlWriter:
    """Non-blocking background JSONL writer so ghost event logging never stalls scan publishing."""

    def __init__(self, path: str) -> None:
        self._path = path
        self._q: queue.Queue[Optional[list[str]]] = queue.Queue(maxsize=256)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def write_lines(self, lines: list[str]) -> None:
        if not lines:
            return
        try:
            self._q.put_nowait(lines)
        except queue.Full:
            pass

    def close(self) -> None:
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout=1.5)

    def _run(self) -> None:
        fh = None
        try:
            while True:
                batch = self._q.get()
                if batch is None:
                    break
                if fh is None:
                    fh = open(self._path, "a", encoding="utf-8")
                for line in batch:
                    fh.write(line)
                fh.flush()
        except OSError:
            pass
        finally:
            if fh is not None:
                fh.close()


class GpuLidarGhostTracker:
    """Open-space lone ghost & live command injector matching SweptLidarGhostTracker."""

    def __init__(
        self,
        *,
        num_beams: int,
        angle_min_rad: float,
        angle_inc_rad: float,
        sweep_dir: int,
        upside_down: bool,
        min_range_m: float,
        max_range_m: float,
        in_view_mask: np.ndarray,
        seed: int,
    ) -> None:
        self._num_beams = int(num_beams)
        self._angle_min_rad = float(angle_min_rad)
        self._angle_inc_rad = float(angle_inc_rad)
        self._sweep_dir = -1 if sweep_dir < 0 else 1
        self._upside_down = bool(upside_down)
        self._min_range_m = float(min_range_m)
        self._max_range_m = float(max_range_m)
        self._in_view_mask = in_view_mask
        self._seed = derive_sub_seed(seed, _K_GHOST_SEED_SALT)
        self._rng = np.random.default_rng(self._seed)
        self._active: list[_ActiveGhost] = []
        self._next_id = 1

    def reset(self) -> None:
        self._active.clear()
        self._next_id = 1
        self._rng = np.random.default_rng(self._seed)

    def _dev_bearing(self, idx: int) -> float:
        return self._angle_min_rad + float(idx) * float(self._sweep_dir) * self._angle_inc_rad

    def _phys_bearing(self, idx: int) -> float:
        dev = self._dev_bearing(idx)
        return -dev if self._upside_down else dev

    def _find_nearest_beam(self, dev_bearing_rad: float) -> Optional[int]:
        if self._num_beams <= 0 or self._angle_inc_rad <= 0.0:
            return None
        d = float(self._sweep_dir)
        span = float(self._num_beams - 1) * self._angle_inc_rad
        delta = (dev_bearing_rad - self._angle_min_rad) * d
        while delta < -0.5 * self._angle_inc_rad:
            delta += _TWO_PI
        while delta > span + 0.5 * self._angle_inc_rad and delta - _TWO_PI >= -0.5 * self._angle_inc_rad:
            delta -= _TWO_PI
        if delta < -0.5 * self._angle_inc_rad or delta > span + 0.5 * self._angle_inc_rad:
            return None
        idx = int(round(delta / self._angle_inc_rad))
        if idx < 0 or idx >= self._num_beams or not bool(self._in_view_mask[idx]):
            return None
        return idx

    def _world_pt_to_beam(self, world_T_lidar: Pose2D, world_pt_x_m: float, world_pt_y_m: float) -> Optional[tuple[int, float, float]]:
        dx = world_pt_x_m - world_T_lidar.x_m
        dy = world_pt_y_m - world_T_lidar.y_m
        r = math.hypot(dx, dy)
        if not math.isfinite(r) or r < self._min_range_m or r > self._max_range_m:
            return None
        phys = wrap_pi(math.atan2(dy, dx) - world_T_lidar.yaw_rad)
        dev = -phys if self._upside_down else phys
        b_idx = self._find_nearest_beam(dev)
        if b_idx is None:
            return None
        return b_idx, r, self._dev_bearing(b_idx)

    def _lidar_pt_to_world(self, world_T_lidar: Pose2D, phys_bearing_rad: float, range_m: float) -> tuple[float, float]:
        ang = world_T_lidar.yaw_rad + phys_bearing_rad
        return world_T_lidar.x_m + range_m * math.cos(ang), world_T_lidar.y_m + range_m * math.sin(ang)

    def step_scan(
        self,
        *,
        rate_per_scan: float,
        min_range_m: float,
        max_range_m: float,
        min_bearing_deg: float,
        max_bearing_deg: float,
        min_sweeps: int,
        max_sweeps: int,
        open_clearance_m: float,
        default_intensity: float,
        default_world_anchored: bool,
        world_T_lidar: Optional[Pose2D],
        sim_ns: int,
        scan_seq: int,
        sensor_id: int,
        link_name: str,
        pending_cmds: list[LidarGhostCommand],
        ranges_f32: np.ndarray,
        intensities_f32: np.ndarray,
        record_events: bool = False,
    ) -> list[str]:
        if rate_per_scan <= 0.0 and not pending_cmds and not self._active:
            return []

        pose_ref = world_T_lidar if world_T_lidar is not None else Pose2D(0.0, 0.0, 0.0)
        have_world_pose = world_T_lidar is not None

        def _spawn_random(
            kind: str,
            r_min: float,
            r_max: float,
            b_min_deg: float,
            b_max_deg: float,
            clr_m: float,
            sweeps: int,
            intensity: float,
            world_anchored: bool,
            tag: str,
        ) -> None:
            lo_r = max(self._min_range_m, r_min)
            hi_r = min(self._max_range_m, r_max)
            if hi_r <= lo_r:
                return
            cand = [
                i
                for i in range(self._num_beams)
                if bool(self._in_view_mask[i]) and (b_min_deg - 1e-9 <= math.degrees(self._dev_bearing(i)) <= b_max_deg + 1e-9)
            ]
            if not cand:
                return
            for _ in range(32):
                b_idx = cand[int(self._rng.integers(0, len(cand)))]
                cand_r = float(self._rng.uniform(lo_r, hi_r))
                true_r = float(ranges_f32[b_idx])
                if true_r > 0.0 and true_r < cand_r + clr_m:
                    continue
                wx, wy = self._lidar_pt_to_world(pose_ref, self._phys_bearing(b_idx), cand_r)
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind=kind,
                        tag=tag,
                        world_anchored=bool(world_anchored and have_world_pose),
                        world_pt_x_m=wx,
                        world_pt_y_m=wy,
                        beam_idx=b_idx,
                        range_m=cand_r,
                        intensity=intensity,
                        lifetime_sweeps=max(1, int(sweeps)),
                    )
                )
                self._next_id += 1
                return

        for cmd in pending_cmds:
            if cmd.mode == "clear":
                self._active.clear()
                continue
            eff_int = cmd.intensity if cmd.intensity >= 0.0 else default_intensity
            if cmd.mode == "beam":
                b_idx = self._find_nearest_beam(math.radians(cmd.bearing_deg))
                if b_idx is None or not (self._min_range_m <= cmd.range_m <= self._max_range_m):
                    continue
                wx, wy = self._lidar_pt_to_world(pose_ref, self._phys_bearing(b_idx), cmd.range_m)
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind="scheduled_beam",
                        tag=cmd.tag,
                        world_anchored=bool(cmd.world_anchored and have_world_pose),
                        world_pt_x_m=wx,
                        world_pt_y_m=wy,
                        beam_idx=b_idx,
                        range_m=cmd.range_m,
                        intensity=eff_int,
                        lifetime_sweeps=max(1, int(cmd.sweeps)),
                    )
                )
                self._next_id += 1
            elif cmd.mode == "world":
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind="scheduled_world",
                        tag=cmd.tag,
                        world_anchored=True,
                        world_pt_x_m=cmd.world_pt_x_m,
                        world_pt_y_m=cmd.world_pt_y_m,
                        beam_idx=0,
                        range_m=0.0,
                        intensity=eff_int,
                        lifetime_sweeps=max(1, int(cmd.sweeps)),
                    )
                )
                self._next_id += 1
            elif cmd.mode == "random_ahead":
                _spawn_random(
                    "scheduled_random_ahead",
                    cmd.min_range_m,
                    cmd.max_range_m,
                    cmd.min_bearing_deg,
                    cmd.max_bearing_deg,
                    cmd.clearance_m,
                    cmd.sweeps,
                    eff_int,
                    cmd.world_anchored,
                    cmd.tag,
                )

        if rate_per_scan > 0.0:
            n_new = min(20, int(self._rng.poisson(rate_per_scan)))
            lo_sw = max(1, int(min_sweeps))
            hi_sw = max(lo_sw, int(max_sweeps))
            for _ in range(n_new):
                sw = int(self._rng.integers(lo_sw, hi_sw + 1))
                _spawn_random(
                    "lone_ghost",
                    min_range_m,
                    max_range_m,
                    min_bearing_deg,
                    max_bearing_deg,
                    open_clearance_m,
                    sw,
                    default_intensity,
                    default_world_anchored,
                    "stochastic",
                )

        event_lines: list[str] = []
        survivors: list[_ActiveGhost] = []
        for g in self._active:
            visible = False
            emit_beam = g.beam_idx
            emit_r = g.range_m
            emit_dev = 0.0
            if g.world_anchored:
                proj = self._world_pt_to_beam(pose_ref, g.world_pt_x_m, g.world_pt_y_m)
                if proj is not None:
                    emit_beam, emit_r, emit_dev = proj
                    visible = True
            elif (
                0 <= emit_beam < self._num_beams
                and bool(self._in_view_mask[emit_beam])
                and self._min_range_m <= emit_r <= self._max_range_m
            ):
                emit_dev = self._dev_bearing(emit_beam)
                visible = True

            if visible:
                true_r = float(ranges_f32[emit_beam])
                force_out = g.kind == "scheduled_beam"
                if force_out or true_r <= 0.0 or emit_r < true_r:
                    ranges_f32[emit_beam] = np.float32(emit_r)
                    intensities_f32[emit_beam] = np.float32(g.intensity)
                    if record_events:
                        wx, wy = (
                            (g.world_pt_x_m, g.world_pt_y_m)
                            if g.world_anchored
                            else self._lidar_pt_to_world(pose_ref, self._phys_bearing(emit_beam), emit_r)
                        )
                        event_lines.append(
                            json.dumps(
                                {
                                    "sim_ns": int(sim_ns),
                                    "scan_seq": int(scan_seq),
                                    "sensor_id": int(sensor_id),
                                    "link_name": link_name,
                                    "kind": g.kind,
                                    "tag": g.tag,
                                    "ghost_id": g.ghost_id,
                                    "sweep_k": g.sweeps_emitted + 1,
                                    "lifetime_sweeps": g.lifetime_sweeps,
                                    "beam_idx": emit_beam,
                                    "bearing_sensor_rad": round(emit_dev, 6),
                                    "range_m": round(emit_r, 4),
                                    "true_range_m": round(true_r, 4),
                                    "intensity": round(g.intensity, 1),
                                    "world_x_m": round(wx, 4),
                                    "world_y_m": round(wy, 4),
                                    "lidar_world_x_m": round(pose_ref.x_m, 4),
                                    "lidar_world_y_m": round(pose_ref.y_m, 4),
                                    "lidar_world_yaw_rad": round(pose_ref.yaw_rad, 6),
                                },
                                separators=(",", ":"),
                            )
                            + "\n"
                        )
            g.sweeps_emitted += 1
            if g.sweeps_emitted < g.lifetime_sweeps:
                survivors.append(g)
        self._active = survivors
        return event_lines
