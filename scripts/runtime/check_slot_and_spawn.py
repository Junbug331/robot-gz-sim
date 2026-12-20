#!/usr/bin/env python3
"""Fail-closed slot isolation, spawn-pose, and LiDAR beam/rate checker for Gazebo runs.

Refuses a drive before scoring if:
  1. GAZEBO_SIM_RUNNING / ready.txt reports a different slot than expected (SLOT_MISMATCH).
  2. First ground-truth robot pose (w_x_b, w_y_b) differs from asked (w_x_spawn, w_y_spawn)
     by more than --max-spawn-err-m (default 0.10 m) (SPAWN_POSE).
  3. LiDAR lidar_0 beam count or median scan rate in lidar_headers.jsonl differs from
     models/<robot>/model.yaml (LIDAR_BEAMS / LIDAR_RATE).
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]


def load_expected_lidar_spec(robot: str, sim_root: Path = SIM_ROOT) -> tuple[int, float]:
    """Read (expected_beams, expected_rate_hz) for lidar_0 from models/<robot>/model.yaml."""
    model_yaml = sim_root / "models" / robot / "model.yaml"
    if not model_yaml.is_file():
        raise ValueError(f"model.yaml not found for robot {robot!r}: {model_yaml}")
    in_sensors = False
    in_lidar0 = False
    beams: int | None = None
    rate_hz: float | None = None
    for raw in model_yaml.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if indent == 0:
            in_sensors = stripped == "sensors:"
            in_lidar0 = False
            continue
        if in_sensors and indent == 2:
            in_lidar0 = stripped == "lidar_0:"
            continue
        if in_lidar0 and indent >= 4:
            m_b = re.match(r"^(?:beams|samples)\s*:\s*([0-9]+)\s*$", stripped)
            if m_b:
                beams = int(m_b.group(1))
            m_r = re.match(r"^(?:rate_hz|scan_hz)\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*$", stripped)
            if m_r:
                rate_hz = float(m_r.group(1))
    if beams is None or rate_hz is None:
        raise ValueError(f"sensors.lidar_0 beams/rate_hz missing in {model_yaml}")
    return beams, rate_hz


def parse_ready_slot(ready_file: Path) -> int | None:
    if not ready_file.is_file():
        return None
    txt = ready_file.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"\bslot=([0-9]+)\b", txt)
    return int(m.group(1)) if m else None


def check_run(
    *,
    robot: str,
    expected_slot: int | None = None,
    ready_file: Path | None = None,
    true_poses_file: Path | None = None,
    w_x_spawn: float | None = None,
    w_y_spawn: float | None = None,
    max_spawn_err_m: float = 0.10,
    lidar_headers_file: Path | None = None,
    rate_tol_frac: float = 0.25,
    sim_root: Path = SIM_ROOT,
) -> tuple[list[str], dict]:
    failures: list[str] = []
    details: dict = {"robot": robot}

    if expected_slot is not None and ready_file is not None:
        actual_slot = parse_ready_slot(ready_file)
        details["expected_slot"] = expected_slot
        details["actual_slot"] = actual_slot
        if actual_slot is None:
            failures.append(f"SLOT_MISSING: no slot=<N> token found in {ready_file}")
        elif actual_slot != expected_slot:
            failures.append(f"SLOT_MISMATCH: expected slot={expected_slot}, ready file reports slot={actual_slot}")

    if true_poses_file is not None and w_x_spawn is not None and w_y_spawn is not None:
        if not true_poses_file.is_file():
            failures.append(f"SPAWN_POSE: missing true_poses file {true_poses_file}")
        else:
            first_row = None
            for ln in true_poses_file.read_text(encoding="utf-8", errors="replace").splitlines():
                if ln.strip():
                    first_row = json.loads(ln)
                    break
            if first_row is None:
                failures.append(f"SPAWN_POSE: empty true_poses file {true_poses_file}")
            else:
                w_x_b = float(first_row["x"])
                w_y_b = float(first_row["y"])
                spawn_err_m = math.hypot(w_x_b - w_x_spawn, w_y_b - w_y_spawn)
                details["w_x_b_first"] = w_x_b
                details["w_y_b_first"] = w_y_b
                details["spawn_err_m"] = round(spawn_err_m, 4)
                if spawn_err_m > max_spawn_err_m:
                    failures.append(
                        f"SPAWN_POSE: first pose=({w_x_b:.3f},{w_y_b:.3f}) vs asked=({w_x_spawn:.3f},{w_y_spawn:.3f}) "
                        f"err={spawn_err_m:.3f}m > {max_spawn_err_m:.3f}m"
                    )

    if lidar_headers_file is not None:
        exp_beams, exp_hz = load_expected_lidar_spec(robot, sim_root=sim_root)
        details["expected_beams"] = exp_beams
        details["expected_hz"] = exp_hz
        if not lidar_headers_file.is_file():
            failures.append(f"LIDAR_MISSING: missing {lidar_headers_file}")
        else:
            rows = [
                json.loads(ln)
                for ln in lidar_headers_file.read_text(encoding="utf-8", errors="replace").splitlines()
                if ln.strip()
            ]
            l0_rows = [r for r in rows if int(r.get("port_idx", r.get("sensor_id", 0))) == 0]
            if len(l0_rows) < 5:
                failures.append(f"LIDAR_MISSING: only {len(l0_rows)} lidar_0 headers (< 5)")
            else:
                def _row_beams(r: dict) -> int:
                    if "num_beams" in r:
                        return int(r["num_beams"])
                    if "beams" in r:
                        return int(r["beams"])
                    pb = int(r.get("payload_bytes", 0))
                    return (pb - 48) // 12 if pb >= 48 and (pb - 48) % 12 == 0 else -1

                def _row_t_s(r: dict) -> float:
                    if "sim_t_s" in r:
                        return float(r["sim_t_s"])
                    if "stamp_s" in r:
                        return float(r["stamp_s"])
                    if "stamp_mono_ns" in r:
                        return float(r["stamp_mono_ns"]) * 1e-9
                    return float(r.get("host_mono_s", 0.0))

                seen_beams = sorted({_row_beams(r) for r in l0_rows[:25]})
                details["observed_beams"] = seen_beams
                if seen_beams != [exp_beams]:
                    failures.append(
                        f"LIDAR_BEAMS: observed {seen_beams} != expected [{exp_beams}] for {robot}"
                    )
                dts: list[float] = []
                for prev_r, cur_r in zip(l0_rows, l0_rows[1:]):
                    t_prev = _row_t_s(prev_r)
                    t_cur = _row_t_s(cur_r)
                    if t_cur > t_prev:
                        dts.append(t_cur - t_prev)
                if not dts:
                    failures.append("LIDAR_RATE: no positive inter-scan dt samples in lidar_0 headers")
                else:
                    dts.sort()
                    med_hz = 1.0 / dts[len(dts) // 2]
                    details["observed_hz"] = round(med_hz, 3)
                    lo_hz = exp_hz * (1.0 - rate_tol_frac)
                    hi_hz = exp_hz * (1.0 + rate_tol_frac)
                    if not (lo_hz <= med_hz <= hi_hz):
                        failures.append(
                            f"LIDAR_RATE: observed {med_hz:.2f} Hz outside [{lo_hz:.2f}, {hi_hz:.2f}] Hz for {robot}"
                        )
    return failures, details


def main() -> int:
    ap = argparse.ArgumentParser(description="Fail-closed slot, spawn-pose, and LiDAR spec checker.")
    ap.add_argument("--robot", required=True, help="Robot model directory name under models/ (e.g. trolley_cart)")
    ap.add_argument("--expected-slot", type=int, default=None)
    ap.add_argument("--ready-file", type=Path, default=None)
    ap.add_argument("--true-poses", type=Path, default=None)
    ap.add_argument("--spawn-x", type=float, default=None)
    ap.add_argument("--spawn-y", type=float, default=None)
    ap.add_argument("--max-spawn-err-m", type=float, default=0.10)
    ap.add_argument("--lidar-headers", type=Path, default=None)
    ap.add_argument("--rate-tol-frac", type=float, default=0.25)
    args = ap.parse_args()

    try:
        failures, details = check_run(
            robot=args.robot,
            expected_slot=args.expected_slot,
            ready_file=args.ready_file,
            true_poses_file=args.true_poses,
            w_x_spawn=args.spawn_x,
            w_y_spawn=args.spawn_y,
            max_spawn_err_m=args.max_spawn_err_m,
            lidar_headers_file=args.lidar_headers,
            rate_tol_frac=args.rate_tol_frac,
        )
    except Exception as exc:
        print(f"SLOT_SPAWN_CHECK: FAIL[ERROR]: {exc}", file=sys.stderr)
        return 2

    if failures:
        for msg in failures:
            print(f"SLOT_SPAWN_CHECK: FAIL[{msg}]", file=sys.stderr)
        return 2

    print("SLOT_SPAWN_CHECK: PASS " + json.dumps(details, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
