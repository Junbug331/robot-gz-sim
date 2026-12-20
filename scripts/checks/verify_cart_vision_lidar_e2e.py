#!/usr/bin/env python3
"""Automated 6-gate E2E verifier for Smart-Cart Vision + LiDAR localization in robot-gz-sim.

Exercises the full ceiling-blob pipeline against Gazebo ground truth (port 26595) and
runtime sensor-switch unplug/replug fault injection using only Python stdlib:
  - Gate 1: Map Management -> POST /api/maps/extract-markers (100% recall, 0 FP, < 5 mm)
  - Gate 2: Map Management -> POST /api/maps/build-blob-db (>= 95% recall, point_db + quad_db)
  - Gate 3: Debug -> Vis2Robot Calib (4-DoF fix-lever + 6-DoF check vs URDF GT)
  - Gate 4: SLAM lidar mode tracking across Zone A <-> Zone C
  - Gate 5: SLAM vision_only mode in featureless Zone B + blind-hold & JCBB re-lock
  - Gate 6: SLAM vision_lidar mode across all 3 zones + live unplug lidar_0 & camera_0
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[1]
GENERATORS_DIR = SIM_ROOT / "scripts" / "generators"
RUNTIME_DIR = SIM_ROOT / "scripts" / "runtime"

for _p in (str(SCRIPT_DIR), str(GENERATORS_DIR), str(RUNTIME_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import generate_world_map as gwm  # noqa: E402
from zmtp_parity_check import ZmtpClient  # noqa: E402


def _discover_robot_launcher() -> Path:
    matches = sorted((SIM_ROOT / "adapters").glob("*/scripts/run_gazebo_robot.sh"))
    if not matches:
        raise RuntimeError("no adapter run_gazebo_robot.sh found under adapters/")
    return matches[0]


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(4))
    return out


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _flat_to_mat4(flat: list[float]) -> list[list[float]]:
    return [flat[0:4], flat[4:8], flat[8:12], flat[12:16]]


def _mat4_to_flat(m: list[list[float]]) -> list[float]:
    return [float(m[r][c]) for r in range(4) for c in range(4)]


def _rot_err_deg(a: list[list[float]], b: list[list[float]]) -> float:
    tr = 0.0
    for i in range(3):
        for k in range(3):
            tr += a[k][i] * b[k][i]
    cos_ang = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    return math.degrees(math.acos(cos_ang))


def _trans_err_m(a: list[list[float]], b: list[list[float]]) -> float:
    return math.sqrt(sum((a[i][3] - b[i][3]) ** 2 for i in range(3)))


def _perturb_b_t_c(
    base_flat: list[float],
    droll_deg: float,
    dpitch_deg: float,
    dyaw_deg: float,
    dtx: float,
    dty: float,
    dtz: float,
) -> list[float]:
    base = _flat_to_mat4(base_flat)
    dr = _rpy_to_rot(math.radians(droll_deg), math.radians(dpitch_deg), math.radians(dyaw_deg))
    delta = [
        [dr[0][0], dr[0][1], dr[0][2], 0.0],
        [dr[1][0], dr[1][1], dr[1][2], 0.0],
        [dr[2][0], dr[2][1], dr[2][2], 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    out = _mat4_mul(base, delta)
    out[0][3] += dtx
    out[1][3] += dty
    out[2][3] += dtz
    return _mat4_to_flat(out)


class GroundTruthReader:
    """Background subscriber to Gazebo ground-truth JSON stream on 127.0.0.1:26595."""

    def __init__(self, host: str = "127.0.0.1", port: int = 26595) -> None:
        self._host = host
        self._port = port
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest: dict[str, float] | None = None
        self._count = 0
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def _loop(self) -> None:
        while not self._stop.is_set():
            client: ZmtpClient | None = None
            try:
                client = ZmtpClient(self._host, self._port, "SUB", timeout_s=1.0)
                while not self._stop.is_set():
                    raw = client.recv_message(0.5)
                    if not raw:
                        continue
                    data = json.loads(raw.decode("utf-8", errors="replace"))
                    x = float(data.get("x", 0.0))
                    y = float(data.get("y", 0.0))
                    yaw = float(data.get("yaw", data.get("theta", 0.0)))
                    with self._lock:
                        self._latest = {"x": x, "y": y, "yaw": yaw, "t": time.monotonic()}
                        self._count += 1
            except Exception:
                time.sleep(0.2)
            finally:
                if client is not None:
                    try:
                        client.close()
                    except Exception:
                        pass

    def wait_ready(self, timeout_s: float = 15.0) -> dict[str, float]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            cur = self.latest()
            if cur is not None:
                return cur
            time.sleep(0.05)
        raise RuntimeError(f"no ground-truth packets on {self._host}:{self._port} within {timeout_s:.1f}s")

    def latest(self) -> dict[str, float] | None:
        with self._lock:
            return dict(self._latest) if self._latest is not None else None


class WebClient:
    """Minimal stdlib JSON HTTP client for the live navigation server."""

    def __init__(self, port: int, host: str = "127.0.0.1") -> None:
        self.base = f"http://{host}:{port}"

    def get(self, path: str, timeout_s: float = 10.0) -> dict[str, Any]:
        req = urllib.request.Request(f"{self.base}{path}", method="GET")
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return json.loads(resp.read().decode("utf-8", errors="replace"))

    def post(self, path: str, payload: dict[str, Any] | None = None, timeout_s: float = 15.0) -> dict[str, Any]:
        body = json.dumps(payload if payload is not None else {}).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base}{path}",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                return json.loads(resp.read().decode("utf-8", errors="replace"))
        except urllib.error.HTTPError as exc:
            err_text = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"HTTP {exc.code} on POST {path}: {err_text}") from exc


def _parse_markers_txt(path: Path) -> list[tuple[int, float, float, float]]:
    out: list[tuple[int, float, float, float]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        parts = s.split()
        if len(parts) >= 4:
            out.append((int(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
    return out


def _sensor_switch(action: str, sensor: str, container: str | None = None) -> None:
    cmd = [sys.executable, "-B", str(RUNTIME_DIR / "sensor_switch.py")]
    if container:
        cmd.extend(["--container", container])
    cmd.extend([action, sensor])
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"sensor_switch {action} {sensor} failed: {proc.stderr or proc.stdout}")


def _wait_slam_state(web: WebClient, wanted: str, timeout_s: float = 20.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        last = web.get("/api/status")
        if str(last.get("state", "")).lower() == wanted.lower():
            return last
        time.sleep(0.15)
    raise RuntimeError(f"SLAM did not reach state='{wanted}' within {timeout_s:.1f}s (last={last.get('state')})")


def _start_slam_at_gt(
    web: WebClient,
    gt: GroundTruthReader,
    map_rel: str,
    fusion_mode: str,
    timeout_s: float = 25.0,
) -> None:
    st = web.get("/api/status")
    if str(st.get("state", "")).lower() != "stopped":
        web.post("/api/slam/stop", {})
        _wait_slam_state(web, "stopped", timeout_s=15.0)
    res_fm = web.post("/api/slam/fusion_mode", {"mode": fusion_mode})
    if not res_fm.get("ok"):
        raise RuntimeError(f"POST /api/slam/fusion_mode({fusion_mode}) failed: {res_fm}")
    pose = gt.wait_ready(5.0)
    res_init = web.post(
        "/api/localization/initialize",
        {
            "map": map_rel,
            "x": pose["x"],
            "y": pose["y"],
            "theta_rad": pose["yaw"],
        },
    )
    if not res_init.get("ok"):
        raise RuntimeError(f"POST /api/localization/initialize failed: {res_init}")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = web.get("/api/status")
        loc = st.get("localization") or {}
        if str(st.get("state", "")).lower() in ("running", "localizing") and int(st.get("frame_count", 0)) >= 3:
            if loc.get("trusted") or str(loc.get("state", "")).lower() in ("localized", "tracking", "ready"):
                return
        time.sleep(0.2)
    raise RuntimeError(f"SLAM ({fusion_mode}) did not lock within {timeout_s:.1f}s: {st.get('localization')}")


def _drive_and_sample(
    web: WebClient,
    gt: GroundTruthReader,
    waypoints: list[tuple[float, float, float]],
    *,
    tol_m: float = 0.25,
    tol_yaw_rad: float = 0.22,
    leg_timeout_s: float = 35.0,
    on_tick: Any = None,
    pose_poll_s: float = 0.01,
    status_poll_s: float = 0.15,
) -> tuple[list[tuple[float, float]], list[dict[str, Any]]]:
    """Drive waypoints via /api/nav/goal (rgr) and return frame-synchronized (pos_err_m, yaw_err_deg) + statuses.

    Samples pose error on each new SLAM frame edge (`frame` strictly advancing) paired immediately with live
    ground truth, eliminating the 0..100 ms sample-and-hold polling skew that biases turning yaw RMSE while
    keeping `/api/status` and `on_tick` at `status_poll_s` cadence.
    """
    web.post("/api/motor/enable", {})
    errors: list[tuple[float, float]] = []
    statuses: list[dict[str, Any]] = []
    init_pose = web.get("/api/pose")
    last_frame_key: tuple[int, int, int] | None = None
    if "frame" in init_pose:
        last_frame_key = (
            int(init_pose.get("session", 0)),
            int(init_pose.get("resets", 0)),
            int(init_pose["frame"]),
        )
    for gx, gy, gyaw in waypoints:
        resp = web.post("/api/nav/goal", {"x": gx, "y": gy, "theta": gyaw, "nav_mode": "rgr"})
        if not resp.get("ok"):
            raise RuntimeError(f"POST /api/nav/goal({gx},{gy},{gyaw}) failed: {resp}")
        deadline = time.monotonic() + leg_timeout_s
        last_status_t = 0.0
        while time.monotonic() < deadline:
            pose = web.get("/api/pose")
            now_gt = gt.latest()
            now_t = time.monotonic()

            take_pose_sample = False
            if now_gt is not None and "x" in pose and "y" in pose:
                if "frame" in pose:
                    frame_key = (
                        int(pose.get("session", 0)),
                        int(pose.get("resets", 0)),
                        int(pose["frame"]),
                    )
                    if last_frame_key is None or frame_key != last_frame_key:
                        last_frame_key = frame_key
                        take_pose_sample = True
                elif now_t - last_status_t >= status_poll_s:
                    take_pose_sample = True

            if take_pose_sample and now_gt is not None:
                px = float(pose["x"])
                py = float(pose["y"])
                pth = float(pose.get("theta", 0.0))
                pos_err = math.hypot(px - now_gt["x"], py - now_gt["y"])
                yaw_err = abs(math.degrees(_wrap_angle(pth - now_gt["yaw"])))
                errors.append((pos_err, yaw_err))

            if now_t - last_status_t >= status_poll_s:
                st = web.get("/api/status")
                statuses.append(st)
                last_status_t = now_t
                if on_tick is not None:
                    on_tick(now_gt, st)

            if now_gt is not None:
                d_goal = math.hypot(now_gt["x"] - gx, now_gt["y"] - gy)
                dyaw = abs(_wrap_angle(now_gt["yaw"] - gyaw))
                if d_goal <= tol_m and dyaw <= tol_yaw_rad:
                    break
            time.sleep(pose_poll_s)
        else:
            cur = gt.latest()
            raise RuntimeError(f"waypoint ({gx:.2f}, {gy:.2f}, {gyaw:.2f}) timed out (gt={cur})")
    return errors, statuses


def _rmse(values: list[float]) -> float:
    if not values:
        return float("inf")
    return math.sqrt(sum(v * v for v in values) / float(len(values)))


def run_gate1_extract_markers(
    web: WebClient,
    world_sdf: Path,
    map_stem: str,
    run_dir: Path,
) -> dict[str, Any]:
    sdf_blobs = gwm.extract_ceiling_blobs_from_world(str(world_sdf))
    markers_path = run_dir / "maps" / map_stem / "blobs" / "markers.txt"
    if markers_path.is_file():
        markers_path.unlink()

    res = web.post("/api/maps/extract-markers", {"src": map_stem, "save": True})
    if not res.get("started") and not res.get("ok"):
        raise RuntimeError(f"POST /api/maps/extract-markers refused: {res}")

    job_id = res.get("id")
    status_path = f"/api/maps/extract-markers-status?id={job_id}" if job_id else "/api/maps/extract-markers-status"
    deadline = time.monotonic() + 60.0
    st: dict[str, Any] = {}
    while time.monotonic() < deadline:
        st = web.get(status_path)
        state = str(st.get("state", "")).lower()
        if state in ("done", "failed", "cancelled", "error"):
            if state != "done":
                raise RuntimeError(f"extract-markers ended in state={state}: {st}")
            break
        if not state and not st.get("running", False) and (st.get("done") or st.get("finished")):
            break
        time.sleep(0.2)
    else:
        raise RuntimeError(f"extract-markers timed out: {st}")

    if not markers_path.is_file():
        raise RuntimeError(f"extract-markers did not write {markers_path}: {st}")
    extracted = _parse_markers_txt(markers_path)
    max_err_m = 0.0
    matched: set[int] = set()
    for _mid, ex, ey, ez in extracted:
        best_i = min(
            range(len(sdf_blobs)),
            key=lambda i: (sdf_blobs[i][0] - ex) ** 2 + (sdf_blobs[i][1] - ey) ** 2 + (sdf_blobs[i][2] - ez) ** 2,
        )
        err = math.sqrt(
            (sdf_blobs[best_i][0] - ex) ** 2
            + (sdf_blobs[best_i][1] - ey) ** 2
            + (sdf_blobs[best_i][2] - ez) ** 2
        )
        max_err_m = max(max_err_m, err)
        matched.add(best_i)

    recall = len(matched) / float(max(1, len(sdf_blobs)))
    fp = len(extracted) - len(matched)
    ok = (len(extracted) == len(sdf_blobs)) and (fp == 0) and (max_err_m < 0.005)
    return {
        "gate": "Gate 1: Extract Markers",
        "pass": ok,
        "expected": len(sdf_blobs),
        "extracted": len(extracted),
        "recall": round(recall, 4),
        "false_positives": fp,
        "max_centroid_err_mm": round(max_err_m * 1000.0, 3),
    }


def run_gate2_build_blob_db(
    web: WebClient,
    world_sdf: Path,
    map_stem: str,
    run_dir: Path,
) -> dict[str, Any]:
    sdf_blobs = gwm.extract_ceiling_blobs_from_world(str(world_sdf))
    res = web.post("/api/maps/build-blob-db", {"src": map_stem, "save": True, "run_self_test": False})
    if not res.get("started") and not res.get("ok"):
        raise RuntimeError(f"POST /api/maps/build-blob-db refused: {res}")

    job_id = res.get("id")
    status_path = f"/api/maps/build-blob-db-status?id={job_id}" if job_id else "/api/maps/build-blob-db-status"
    deadline = time.monotonic() + 120.0
    st: dict[str, Any] = {}
    while time.monotonic() < deadline:
        st = web.get(status_path)
        state = str(st.get("state", "")).lower()
        if state in ("done", "failed", "cancelled", "error"):
            if state != "done":
                raise RuntimeError(f"build-blob-db ended in state={state}: {st}")
            break
        if not state and not st.get("running", False) and (st.get("done") or st.get("finished")):
            break
        time.sleep(0.3)
    else:
        raise RuntimeError(f"build-blob-db timed out: {st}")

    views_dir = run_dir / "maps" / map_stem / "views"
    point_db = views_dir / "point_db.csv"
    quad_db = views_dir / "quad_db.csv"
    point_rows = (
        [ln for ln in point_db.read_text(encoding="utf-8").splitlines() if ln.strip() and not ln.startswith("#")]
        if point_db.is_file()
        else []
    )
    quad_rows = (
        [ln for ln in quad_db.read_text(encoding="utf-8").splitlines() if ln.strip() and not ln.startswith("#")]
        if quad_db.is_file()
        else []
    )
    # Subtract optional CSV header row if non-numeric.
    n_points = sum(1 for ln in point_rows if re.match(r"^\s*[-0-9]", ln))
    n_quads = sum(1 for ln in quad_rows if re.match(r"^\s*[-0-9]", ln))
    recall = n_points / float(max(1, len(sdf_blobs)))
    ok = point_db.is_file() and quad_db.is_file() and recall >= 0.95 and n_quads > 0
    return {
        "gate": "Gate 2: Build Blob DB",
        "pass": ok,
        "expected_blobs": len(sdf_blobs),
        "point_db_rows": n_points,
        "quad_db_rows": n_quads,
        "recall": round(recall, 4),
    }


def run_gate3_vis2robot_calib(
    web: WebClient,
    gt: GroundTruthReader,
    map_rel: str,
    run_dir: Path,
) -> dict[str, Any]:
    calib_path = run_dir / "profile" / "camera0_calibration.json"
    orig_text = calib_path.read_text(encoding="utf-8")
    orig_doc = json.loads(orig_text)
    gt_b_t_c = _flat_to_mat4(orig_doc["mount"]["b_T_c"])

    try:
        # Perturb mount by (+3 deg, -2 deg, +4 deg, +0.05 m tz) for 4-DoF fix-lever test.
        pert_doc = json.loads(orig_text)
        pert_doc["mount"]["b_T_c"] = _perturb_b_t_c(
            orig_doc["mount"]["b_T_c"], 3.0, -2.0, 4.0, 0.0, 0.0, 0.05
        )
        calib_path.write_text(json.dumps(pert_doc, indent=2) + "\n", encoding="utf-8")

        _start_slam_at_gt(web, gt, map_rel, "lidar")
        web.post("/api/calib/vis2robot/clear", {})

        # Round 1: coarse alignment from (+3, -2, +4 deg, +0.05 m tz) using wider shear gates,
        # then Round 2: tight refinement across 4 diverse headings (strong 6-DoF lever observability).
        coarse_poses = [
            (0.0, 0.0, 0.0),
            (1.4, 0.0, 0.55),
        ]
        for px, py, pyaw in coarse_poses:
            _drive_and_sample(web, gt, [(px, py, pyaw)], tol_m=0.22, tol_yaw_rad=0.18, leg_timeout_s=25.0)
            time.sleep(0.6)
            am = web.post(
                "/api/calib/vis2robot/automatch",
                {"camera": 0, "search_px": 250.0, "gate_px": 95.0, "resid_px": 80.0, "ratio": 1.5},
            )
            props = am.get("proposals") or []
            if props:
                picks = [{"marker": p["marker"], "blob": p["blob"], "u": p["u"], "v": p["v"]} for p in props]
                web.post("/api/calib/vis2robot/pair", {"camera": 0, "pairs": picks})
        web.post(
            "/api/calib/vis2robot/solve",
            {"fix_lever": True, "fix_tx": gt_b_t_c[0][3], "fix_ty": gt_b_t_c[1][3], "apply": True, "force": True},
        )
        web.post("/api/calib/vis2robot/clear", {})

        calib_poses = [
            (1.4, 0.0, 0.55),
            (2.0, 0.9, -0.75),
            (0.6, -0.9, 1.45),
            (0.0, 0.0, 0.0),
        ]
        total_pairs = 0
        for px, py, pyaw in calib_poses:
            _drive_and_sample(web, gt, [(px, py, pyaw)], tol_m=0.22, tol_yaw_rad=0.18, leg_timeout_s=25.0)
            time.sleep(0.8)
            am = web.post(
                "/api/calib/vis2robot/automatch",
                {"camera": 0, "search_px": 90.0, "gate_px": 30.0, "resid_px": 15.0},
            )
            props = am.get("proposals") or []
            if props:
                picks = [{"marker": p["marker"], "blob": p["blob"], "u": p["u"], "v": p["v"]} for p in props]
                pr = web.post("/api/calib/vis2robot/pair", {"camera": 0, "pairs": picks})
                total_pairs = len(pr.get("pairs") or [])

        # 4-DoF fix-lever solve & apply
        sol4 = web.post(
            "/api/calib/vis2robot/solve",
            {"fix_lever": True, "fix_tx": gt_b_t_c[0][3], "fix_ty": gt_b_t_c[1][3], "apply": True},
        )
        if not sol4.get("ok"):
            raise RuntimeError(f"Vis2Robot 4-DoF solve failed: {sol4}")
        m4 = _flat_to_mat4(sol4["b_T_c"])
        rot4_deg = _rot_err_deg(m4, gt_b_t_c)
        trans4_m = _trans_err_m(m4, gt_b_t_c)
        rms4 = float((sol4.get("solved") or {}).get("reproj_rms_px", 999.0))
        inl4 = int((sol4.get("ransac") or {}).get("inliers", 0))

        # 6-DoF check after perturbing tx/ty by (+0.03, -0.03)
        pert6 = json.loads(orig_text)
        pert6["mount"]["b_T_c"] = _perturb_b_t_c(
            orig_doc["mount"]["b_T_c"], 2.0, -1.5, 2.0, 0.03, -0.03, 0.03
        )
        calib_path.write_text(json.dumps(pert6, indent=2) + "\n", encoding="utf-8")
        sol6 = web.post("/api/calib/vis2robot/solve", {"fix_lever": False, "apply": False})
        if not sol6.get("ok"):
            raise RuntimeError(f"Vis2Robot 6-DoF solve failed: {sol6}")
        m6 = _flat_to_mat4(sol6["b_T_c"])
        rot6_deg = _rot_err_deg(m6, gt_b_t_c)
        trans6_m = _trans_err_m(m6, gt_b_t_c)
        rms6 = float((sol6.get("solved") or {}).get("reproj_rms_px", 999.0))

        ok4 = inl4 >= 12 and rms4 < 5.0 and rot4_deg < 0.5 and trans4_m < 0.015
        ok6 = rms6 < 5.0 and rot6_deg < 0.5 and trans6_m < 0.015
        return {
            "gate": "Gate 3: Vis2Robot Calib",
            "pass": ok4 and ok6,
            "pairs_collected": total_pairs,
            "fix_lever_4dof": {
                "inliers": inl4,
                "rms_px": round(rms4, 3),
                "rot_err_deg": round(rot4_deg, 4),
                "trans_err_cm": round(trans4_m * 100.0, 3),
                "pass": ok4,
            },
            "free_6dof": {
                "rms_px": round(rms6, 3),
                "rot_err_deg": round(rot6_deg, 4),
                "trans_err_cm": round(trans6_m * 100.0, 3),
                "pass": ok6,
            },
        }
    finally:
        calib_path.write_text(orig_text, encoding="utf-8")


def run_gate4_lidar_only(web: WebClient, gt: GroundTruthReader, map_rel: str) -> dict[str, Any]:
    _start_slam_at_gt(web, gt, map_rel, "lidar")
    errs, _ = _drive_and_sample(
        web,
        gt,
        [(0.0, 0.0, math.pi), (-9.0, 0.0, math.pi), (-9.0, 0.0, 0.0), (0.0, 0.0, 0.0)],
    )
    pos_rmse = _rmse([e[0] for e in errs])
    yaw_rmse = _rmse([e[1] for e in errs])
    ok = pos_rmse < 0.05 and yaw_rmse < 1.0
    return {
        "gate": "Gate 4: SLAM lidar",
        "pass": ok,
        "samples": len(errs),
        "pos_rmse_m": round(pos_rmse, 4),
        "yaw_rmse_deg": round(yaw_rmse, 3),
    }


def run_gate5_vision_only(
    web: WebClient,
    gt: GroundTruthReader,
    map_rel: str,
    sim_container: str | None,
) -> dict[str, Any]:
    _start_slam_at_gt(web, gt, map_rel, "vision_only")
    errs, statuses = _drive_and_sample(
        web,
        gt,
        [(10.0, 0.0, 0.0), (16.0, 0.0, 0.0), (16.0, 0.0, math.pi), (2.0, 0.0, math.pi), (0.0, 0.0, 0.0)],
    )
    pos_rmse = _rmse([e[0] for e in errs])
    yaw_rmse = _rmse([e[1] for e in errs])
    saw_vo = any(bool((s.get("blob_fusion") or {}).get("vision_only")) for s in statuses)

    # Unplug camera_0 for 3.5s -> verify blind/dead-reckon/hold, then replug -> verify JCBB re-lock!
    blind_seen = False
    relock_s = float("inf")
    try:
        _sensor_switch("unplug", "camera_0", container=sim_container)
        t_unplug = time.monotonic()
        while time.monotonic() - t_unplug < 3.5:
            st = web.get("/api/status")
            bf = st.get("blob_fusion") or {}
            loc = st.get("localization") or {}
            if (
                str(bf.get("carried_by", "")).lower() in ("none", "dead_reckon", "dead-reckoning", "dead_reckoning", "")
                or float(bf.get("dead_reckon_frames", 0)) > 0
                or not loc.get("trusted", True)
                or bool(bf.get("no_blob"))
            ):
                blind_seen = True
            time.sleep(0.2)
    finally:
        _sensor_switch("replug", "camera_0", container=sim_container)

    t_replug = time.monotonic()
    while time.monotonic() - t_replug < 10.0:
        st = web.get("/api/status")
        bf = st.get("blob_fusion") or {}
        if int(bf.get("match_count", 0)) >= 3 and "camera" in str(bf.get("carried_by", "")).lower():
            relock_s = time.monotonic() - t_replug
            break
        time.sleep(0.15)

    ok = saw_vo and pos_rmse < 0.08 and yaw_rmse < 1.5 and blind_seen and relock_s <= 5.0
    return {
        "gate": "Gate 5: SLAM vision_only",
        "pass": ok,
        "samples": len(errs),
        "vision_only_active": saw_vo,
        "pos_rmse_m": round(pos_rmse, 4),
        "yaw_rmse_deg": round(yaw_rmse, 3),
        "blind_detected": blind_seen,
        "relock_s": round(relock_s, 3) if math.isfinite(relock_s) else None,
    }


def run_gate6_vision_lidar(
    web: WebClient,
    gt: GroundTruthReader,
    map_rel: str,
    sim_container: str | None,
) -> dict[str, Any]:
    _start_slam_at_gt(web, gt, map_rel, "vision_lidar")
    all_errs: list[tuple[float, float]] = []
    carried_seen: set[str] = set()

    def _rec(_gt: Any, st: dict[str, Any]) -> None:
        c = str((st.get("blob_fusion") or {}).get("carried_by", "")).strip().lower()
        if c:
            carried_seen.add(c)

    # Leg 1: Zone A -> Zone B (normal joint lidar+camera)
    e1, _ = _drive_and_sample(web, gt, [(10.0, 0.0, 0.0)], on_tick=_rec)
    all_errs.extend(e1)

    # Leg 2: Unplug lidar_0 for 5s in Zone B -> Collision safety holds robot while SLAM
    # switches seamlessly to CAMERA_ONLY rescue; replug lidar_0 and continue to (14.5, 0.0).
    cam_rescue_ok = False
    try:
        _sensor_switch("unplug", "lidar_0", container=sim_container)
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 5.0:
            now_gt = gt.latest()
            pose = web.get("/api/pose")
            st = web.get("/api/status")
            _rec(now_gt, st)
            if now_gt is not None and "x" in pose and "y" in pose:
                pos_err = math.hypot(float(pose["x"]) - now_gt["x"], float(pose["y"]) - now_gt["y"])
                yaw_err = abs(math.degrees(_wrap_angle(float(pose.get("theta", 0.0)) - now_gt["yaw"])))
                all_errs.append((pos_err, yaw_err))
            carried = str((st.get("blob_fusion") or {}).get("carried_by", "")).strip().lower()
            if "camera" in carried and carried != "lidar+camera":
                cam_rescue_ok = True
            time.sleep(0.2)
    finally:
        _sensor_switch("replug", "lidar_0", container=sim_container)
        time.sleep(1.5)

    e2, _ = _drive_and_sample(web, gt, [(14.5, 0.0, 0.0)], on_tick=_rec)
    all_errs.extend(e2)

    # Leg 3: Return to Zone A & unplug camera_0 while driving -> LiDAR fallback!
    e3, _ = _drive_and_sample(web, gt, [(14.5, 0.0, math.pi), (2.0, 0.0, math.pi)], on_tick=_rec)
    all_errs.extend(e3)

    lidar_fallback_ok = False
    try:
        _sensor_switch("unplug", "camera_0", container=sim_container)
        e4, s4 = _drive_and_sample(web, gt, [(-3.0, 0.0, math.pi)], on_tick=_rec)
        all_errs.extend(e4)
        lidar_fallback_ok = any(
            str((s.get("blob_fusion") or {}).get("carried_by", "")).lower() == "lidar"
            for s in s4
        )
    finally:
        _sensor_switch("replug", "camera_0", container=sim_container)
        time.sleep(1.0)

    # Leg 4: Drive into dark Zone C (0 blobs) -> return to Zone A (0,0,0)
    e5, _ = _drive_and_sample(
        web,
        gt,
        [(-9.0, 0.0, math.pi), (-9.0, 0.0, 0.0), (0.0, 0.0, 0.0)],
        on_tick=_rec,
    )
    all_errs.extend(e5)

    pos_rmse = _rmse([e[0] for e in all_errs])
    yaw_rmse = _rmse([e[1] for e in all_errs])
    ok = cam_rescue_ok and lidar_fallback_ok and pos_rmse < 0.08 and yaw_rmse < 1.5
    return {
        "gate": "Gate 6: SLAM vision_lidar",
        "pass": ok,
        "samples": len(all_errs),
        "pos_rmse_m": round(pos_rmse, 4),
        "yaw_rmse_deg": round(yaw_rmse, 3),
        "camera_rescue_seen": cam_rescue_ok,
        "lidar_fallback_seen": lidar_fallback_ok,
        "carried_states": sorted(carried_seen),
    }


def _parse_ready_kv(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    for tok in path.read_text(encoding="utf-8").strip().split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def _find_sim_container(log_dir: Path | None = None) -> str | None:
    proc = subprocess.run(["docker", "ps", "--format", "{{.Names}}\t{{.Image}}"], capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        return None
    for line in proc.stdout.splitlines():
        if "\t" not in line:
            continue
        cname, image = line.split("\t", 1)
        if "gazebo_sim" in cname.lower() or "gazebo_sim" in image.lower():
            return cname.strip()
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--world",
        default="vision_lidar/vision_lidar_benchmark.sdf",
        help="Benchmark world SDF (default: vision_lidar/vision_lidar_benchmark.sdf)",
    )
    parser.add_argument("--binary", default=None, help="Path to compiled live web server binary")
    parser.add_argument("--image", default=None, help="Simulator Docker image tag (e.g. gazebo_sim:local)")
    parser.add_argument("--web-image", default=None, help="Optional Docker image for ephemeral web server")
    parser.add_argument("--agent-container", default="auto", help="Execution target passed to run_gazebo_robot.sh")
    parser.add_argument("--gpu", default="nvidia", help="GPU mode passed to run_gazebo_robot.sh (default: nvidia)")
    parser.add_argument("--local-assets", action="store_true", help="Mount local simulator assets read-only")
    parser.add_argument("--log-dir", default=None, help="Persistent log directory for launcher output")
    parser.add_argument("--timeout-s", type=float, default=90.0, help="Startup timeout seconds")
    parser.add_argument(
        "--slot",
        type=int,
        default=int(os.environ.get("BUILDPOOL_SIM_SLOT", os.environ.get("GAZEBO_SIM_SLOT", "0")) or "0"),
        help="Parallel simulation slot 0..9 (default: $BUILDPOOL_SIM_SLOT / $GAZEBO_SIM_SLOT / 0)",
    )
    parser.add_argument("--gates", default="1,2,3,4,5,6", help="Comma-separated gate numbers to run (default: 1,2,3,4,5,6)")
    parser.add_argument("--web-port", type=int, default=0, help="Attach to existing web port (requires --run-dir)")
    parser.add_argument("--run-dir", default=None, help="Existing run_dir when attaching via --web-port")
    parser.add_argument("--json-out", default=None, help="Optional path to write JSON gate report")
    args = parser.parse_args(argv)

    wanted_gates = {int(x.strip()) for x in args.gates.split(",") if x.strip()}
    world_path = Path(args.world)
    if not world_path.is_file():
        world_path = SIM_ROOT / "worlds" / args.world
    if not world_path.is_file():
        print(f"[verify_cart_vision_lidar_e2e] REFUSED: world SDF '{args.world}' not found", file=sys.stderr)
        return 2
    map_stem = world_path.stem
    map_rel = f"maps/{map_stem}/{map_stem}_2d.pcd"

    if not (0 <= args.slot <= 9):
        print(f"[verify_cart_vision_lidar_e2e] REFUSED: --slot must be in 0..9, got {args.slot}", file=sys.stderr)
        return 2
    gt_port = 26595 + args.slot * 100
    launcher_proc: subprocess.Popen[str] | None = None
    tmp_ctx = tempfile.TemporaryDirectory(prefix="cart_vl_e2e_")
    gt = GroundTruthReader(port=gt_port)
    results: list[dict[str, Any]] = []
    ready_kv: dict[str, str] = {}

    try:
        if args.web_port > 0:
            if not args.run_dir:
                raise RuntimeError("--web-port requires --run-dir")
            web_port = args.web_port
            run_dir = Path(args.run_dir)
        else:
            launcher = _discover_robot_launcher()
            ready_file = Path(tmp_ctx.name) / "robot.ready"
            cmd = [
                "bash",
                str(launcher),
                "--robot",
                "smart_cart",
                "--world",
                str(world_path),
                "--headless",
                "--slot",
                str(args.slot),
                "--gpu",
                args.gpu,
                "--enable-blob-tracker",
                "--fusion-mode",
                "lidar",
                "--build-blob-map",
                "--no-seed-markers",
                "--port",
                "auto",
                "--timeout-s",
                str(args.timeout_s),
                "--ready-file",
                str(ready_file),
                "--agent-container",
                args.agent_container,
            ]
            if args.binary:
                cmd.extend(["--binary", args.binary])
            if args.image:
                cmd.extend(["--image", args.image])
            if args.web_image:
                cmd.extend(["--web-image", args.web_image])
            if args.local_assets:
                cmd.append("--local-assets")
            if args.log_dir:
                cmd.extend(["--log-dir", args.log_dir])
            cmd.extend(["--", "--expose-ground-truth"])

            launcher_log = Path(tmp_ctx.name) / "launcher.log"
            log_fh = open(launcher_log, "w", encoding="utf-8")
            launcher_proc = subprocess.Popen(cmd, stdout=log_fh, stderr=subprocess.STDOUT, text=True, start_new_session=True)

            deadline = time.monotonic() + args.timeout_s + 20.0
            while time.monotonic() < deadline:
                if ready_file.is_file():
                    break
                if launcher_proc.poll() is not None:
                    log_fh.flush()
                    tail = launcher_log.read_text(encoding="utf-8", errors="replace")[-3000:]
                    raise RuntimeError(f"launcher exited rc={launcher_proc.returncode}:\n{tail}")
                time.sleep(0.25)
            else:
                log_fh.flush()
                tail = launcher_log.read_text(encoding="utf-8", errors="replace")[-3000:]
                raise RuntimeError(f"launcher did not become READY within {args.timeout_s:.0f}s:\n{tail}")

            ready_kv = _parse_ready_kv(ready_file)
            web_port = int(ready_kv["port"])
            run_dir = Path(ready_kv["run_dir"])

        gt.start()
        gt.wait_ready(15.0)
        web = WebClient(web_port)
        sim_container = ready_kv.get("container") or _find_sim_container()

        gate_runners = [
            (1, lambda: run_gate1_extract_markers(web, world_path, map_stem, run_dir)),
            (2, lambda: run_gate2_build_blob_db(web, world_path, map_stem, run_dir)),
            (3, lambda: run_gate3_vis2robot_calib(web, gt, map_rel, run_dir)),
            (4, lambda: run_gate4_lidar_only(web, gt, map_rel)),
            (5, lambda: run_gate5_vision_only(web, gt, map_rel, sim_container)),
            (6, lambda: run_gate6_vision_lidar(web, gt, map_rel, sim_container)),
        ]
        for gate_num, fn in gate_runners:
            if gate_num not in wanted_gates:
                continue
            res = fn()
            results.append(res)
            print(f"[E2E] {res.get('gate')}: {'PASS' if res.get('pass') else 'FAIL'} {json.dumps(res)}", flush=True)

        all_pass = bool(results) and all(bool(r.get("pass")) for r in results)
        summary = {"ok": all_pass, "world": str(world_path), "gates": results}
        print(json.dumps(summary, indent=2))
        if args.json_out:
            Path(args.json_out).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return 0 if all_pass else 1
    finally:
        gt.stop()
        if launcher_proc is not None and launcher_proc.poll() is None:
            try:
                os.killpg(launcher_proc.pid, signal.SIGTERM)
                launcher_proc.wait(timeout=15.0)
            except Exception:
                try:
                    os.killpg(launcher_proc.pid, signal.SIGKILL)
                except Exception:
                    pass
        tmp_ctx.cleanup()


if __name__ == "__main__":
    sys.exit(main())
