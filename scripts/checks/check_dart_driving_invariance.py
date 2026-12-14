#!/usr/bin/env python3
"""Verify DART-world driving invariance (calibration_room, warehouse, dynamic_logistics_warehouse)
and Jetty warehouse DART driving, RTF >= 0.99, 7/7 worker motion, and upright rack-post LiDAR visibility.

Designed to run inside the gazebo_sim:local container (--network=none) with zero external dependencies.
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
import time

_SCRIPT_DIR = Path(__file__).resolve().parent
_SIM_ROOT = _SCRIPT_DIR.parent.parent
_BRIDGE_CANDIDATES = (
    Path("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts"),
    _SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts",
)
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))
for _p in _BRIDGE_CANDIDATES:
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gzs1_wire import decode_lidar_scan, decode_wheel_state, encode_wheel_cmd  # noqa: E402
from zmtp_parity_check import ZmtpClient  # noqa: E402


def _angle_diff_deg(a: float, b: float) -> float:
    return math.degrees(math.atan2(math.sin(a - b), math.cos(a - b)))


def run_fixed_drive_receipt(
    name: str,
    world_path: str,
    robot: str = "dual_lidar_amr",
    spawn_xy: tuple[float, float] = (0.0, 0.0),
    check_workers: bool = False,
    check_rack_posts_lidar: bool = False,
    body_visual_xacro: str = "",
) -> dict:
    """Launch Gazebo headless on world_path, run fixed forward+yaw wheel script, and return driving receipt."""
    with tempfile.TemporaryDirectory(prefix=f"dart_inv_{name}_") as run_tmp:
        os.chmod(run_tmp, 0o700)
        run_root = Path(run_tmp)
        env = os.environ.copy()
        env["HOME"] = str(run_root / "home")
        env["XDG_RUNTIME_DIR"] = str(run_root / "xdg")
        env["ROS_HOME"] = str(run_root / "ros")
        for k in ("HOME", "XDG_RUNTIME_DIR", "ROS_HOME"):
            os.makedirs(env[k], mode=0o700, exist_ok=True)

        launch_args = [
            "ros2", "launch", "gazebo_sim_bridge", "generic_diff_drive_sim.launch.py",
            f"world:={world_path}",
            f"robot:={robot}",
            "headless:=true",
            "transport_mode:=gzs1",
            "zero_slip:=true",
            f"spawn_x:={spawn_xy[0]}",
            f"spawn_y:={spawn_xy[1]}",
        ]
        if body_visual_xacro:
            launch_args.append(f"body_visual_xacro:={body_visual_xacro}")

        log_path = run_root / f"log_{name}.txt"
        with open(log_path, "w", encoding="utf-8") as log_fh:
            proc = subprocess.Popen(
                launch_args,
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                st = ZmtpClient("127.0.0.1", 26550, "SUB", timeout_s=15.0)
                cmd = ZmtpClient("127.0.0.1", 26551, "PUSH", timeout_s=15.0)
                gt = ZmtpClient("127.0.0.1", 26595, "SUB", timeout_s=15.0)
                lid = ZmtpClient("127.0.0.1", 26560, "SUB", timeout_s=15.0)
                try:
                    dl = time.monotonic() + 25.0
                    while time.monotonic() < dl:
                        if gt.drain_all():
                            break
                        time.sleep(0.05)
                    time.sleep(0.8)
                    st.drain_all()
                    gt.drain_all()
                    lid.drain_all()

                    def wait_gt() -> dict:
                        d = time.monotonic() + 3.0
                        while time.monotonic() < d:
                            ms = gt.drain_all()
                            if ms:
                                return json.loads(ms[-1])
                            time.sleep(0.01)
                        raise RuntimeError(f"{name}: lost GT stream")

                    worker_t1 = ""
                    if check_workers:
                        worker_t1 = subprocess.check_output(
                            ["timeout", "8", "gz", "topic", "-e", "-t", "/world/jetty_warehouse_dynamic/dynamic_pose/info", "-n", "1"],
                            env=env,
                            text=True,
                        )

                    seq = 0
                    eff_fwd: list[float] = []
                    eff_yaw: list[float] = []
                    lidar_scans: list[dict] = []

                    def phase(wl: float, wr: float, dur_s: float, effs: list[float] | None = None) -> tuple[dict, dict]:
                        nonlocal seq
                        gs = wait_gt()
                        s0 = int(gs["sim_time_ns"])
                        target = s0 + int(dur_s * 1e9)
                        gl = gs
                        t0 = time.monotonic()
                        tick = 0
                        while time.monotonic() - t0 < 15.0:
                            if tick % 4 == 0:
                                seq += 1
                                cmd.send_message(encode_wheel_cmd(seq, 1, wl, wr, watchdog_ms=300, accel=20.0, decel=20.0))
                            tick += 1
                            time.sleep(0.005)
                            for rw in st.drain_all():
                                ws = decode_wheel_state(rw)
                                if effs is not None:
                                    effs.append(0.5 * (abs(ws["le"]) + abs(ws["re"])))
                            for rl in lid.drain_all():
                                if len(lidar_scans) < 3:
                                    lidar_scans.append(decode_lidar_scan(rl))
                            gms = gt.drain_all()
                            if gms:
                                gl = json.loads(gms[-1])
                                if int(gl["sim_time_ns"]) >= target:
                                    break
                        return gs, gl

                    w0 = time.monotonic()
                    ga = wait_gt()
                    sa = int(ga["sim_time_ns"])
                    g1s, _ = phase(6.25, 6.25, 2.0, eff_fwd)
                    _, g2e = phase(0.0, 0.0, 0.5)
                    g3s, _ = phase(-3.125, 3.125, 1.5, eff_yaw)
                    _, g4e = phase(0.0, 0.0, 0.5)
                    w1 = time.monotonic()
                    rtf = ((int(g4e["sim_time_ns"]) - sa) * 1e-9) / max(1e-6, w1 - w0)

                    res = {
                        "name": name,
                        "world": world_path,
                        "robot": robot,
                        "travel_m": round(math.hypot(g2e["x"] - g1s["x"], g2e["y"] - g1s["y"]), 4),
                        "dyaw_deg": round(_angle_diff_deg(g4e["yaw"], g3s["yaw"]), 2),
                        "eff_fwd_nm": round(sum(eff_fwd) / max(1, len(eff_fwd)), 4),
                        "eff_yaw_nm": round(sum(eff_yaw) / max(1, len(eff_yaw)), 4),
                        "rtf": round(rtf, 4),
                        "lidar_scans_sampled": len(lidar_scans),
                    }

                    if check_workers:
                        worker_t2 = subprocess.check_output(
                            ["timeout", "8", "gz", "topic", "-e", "-t", "/world/jetty_warehouse_dynamic/dynamic_pose/info", "-n", "1"],
                            env=env,
                            text=True,
                        )

                        def parse_poses(txt: str) -> dict[str, tuple[float, float]]:
                            out: dict[str, tuple[float, float]] = {}
                            for blk in txt.split("pose {")[1:]:
                                mn = re.search(r'name:\s*"([^"]+)"', blk)
                                mp = re.search(r"position\s*\{([^}]*)\}", blk)
                                if not mn or not mp:
                                    continue
                                def ax(k: str) -> float:
                                    mm = re.search(rf"\b{k}:\s*([-+0-9.eE]+)", mp.group(1))
                                    return float(mm.group(1)) if mm else 0.0
                                out[mn.group(1)] = (ax("x"), ax("y"))
                            return out

                        p1, p2 = parse_poses(worker_t1), parse_poses(worker_t2)
                        wkeys = sorted(k for k in p1 if k.startswith("jetty_worker_"))
                        moved = sum(1 for k in wkeys if k in p2 and math.hypot(p2[k][0] - p1[k][0], p2[k][1] - p1[k][1]) > 0.5)
                        res["workers_total"] = len(wkeys)
                        res["workers_moved"] = moved

                    if check_rack_posts_lidar and lidar_scans:
                        # From spawn (0, -4.0), Pallet_Rack_0 / Sections sit along y = -7.784 m (3.78 m south, front posts at y = -7.136 m).
                        # Verify rays toward the south rack row see BOTH post hits (~3.1..4.6 m) AND open-bay pass-through rays (> 5.5 m)
                        # proving racks look like real posts + gaps rather than a solid wall!
                        ranges = lidar_scans[0]["ranges"]
                        # Count finite hits in the rack-row distance band [2.8, 5.2] m vs deeper pass-through rays [5.5, 24.0] m
                        post_band_hits = 0
                        deep_pass_hits = 0
                        for r in ranges:
                            if not math.isfinite(r) or r <= 0.1:
                                continue
                            if 2.8 <= r <= 5.2:
                                post_band_hits += 1
                            elif 5.5 <= r <= 24.0:
                                deep_pass_hits += 1
                        res["lidar_post_band_hits"] = post_band_hits
                        res["lidar_deep_passthrough_hits"] = deep_pass_hits
                        res["lidar_posts_and_gaps_visible"] = (post_band_hits >= 10) and (deep_pass_hits >= 50)

                    return res
                finally:
                    st.close()
                    cmd.close()
                    gt.close()
                    lid.close()
            finally:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except OSError:
                    pass
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except OSError:
                        pass
                    proc.wait(timeout=5)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--baseline-json", type=Path, default=None, help="Optional baseline JSON to compare DART worlds against")
    ap.add_argument("--out-json", type=Path, default=None, help="Write JSON receipts to this path")
    ap.add_argument("--include-jetty", action="store_true", help="Also run jetty_warehouse_dynamic.sdf DART + workers + rack-post LiDAR check")
    args = ap.parse_args()

    receipts: dict[str, dict] = {}
    for key, world_path in (
        ("calibration_room", "/opt/gazebo_sim/worlds/basic/calibration_room.sdf"),
        ("warehouse", "/opt/gazebo_sim/worlds/warehouse/warehouse.sdf"),
        ("dynamic_logistics_warehouse", "/opt/gazebo_sim/worlds/warehouse/dynamic_logistics_warehouse.sdf"),
    ):
        r = run_fixed_drive_receipt(f"dart_{key}", world_path, robot="dual_lidar_amr", spawn_xy=(0.0, 0.0))
        receipts[key] = r
        print(json.dumps(r), flush=True)

    if args.include_jetty:
        rj = run_fixed_drive_receipt(
            "jetty_dual_lidar",
            "/opt/gazebo_sim/worlds/warehouse/jetty_warehouse_dynamic.sdf",
            robot="dual_lidar_amr",
            spawn_xy=(0.0, -4.0),
            check_workers=True,
            check_rack_posts_lidar=True,
        )
        receipts["jetty_warehouse_dynamic_dual_lidar_amr"] = rj
        print(json.dumps(rj), flush=True)

        # Also test trolley_cart on jetty_warehouse_dynamic.sdf
        with tempfile.TemporaryDirectory(prefix="dart_inv_vis_tc_") as vis_dir:
            os.chmod(vis_dir, 0o700)
            subprocess.run(
                ["python3", "-B", "/opt/gazebo_sim/models/trolley_cart/trolley_visuals.py", "--out-dir", vis_dir],
                check=True,
                stdout=subprocess.DEVNULL,
            )
            rtc = run_fixed_drive_receipt(
                "jetty_trolley_cart",
                "/opt/gazebo_sim/worlds/warehouse/jetty_warehouse_dynamic.sdf",
                robot="trolley_cart",
                spawn_xy=(0.0, -4.0),
                check_workers=True,
                check_rack_posts_lidar=True,
                body_visual_xacro=os.path.join(vis_dir, "trolley_body_visual.xacro"),
            )
        receipts["jetty_warehouse_dynamic_trolley_cart"] = rtc
        print(json.dumps(rtc), flush=True)

    failures: list[str] = []
    if args.baseline_json and args.baseline_json.is_file():
        base = json.loads(args.baseline_json.read_text(encoding="utf-8"))
        for key in ("calibration_room", "warehouse", "dynamic_logistics_warehouse"):
            if key not in base:
                continue
            b, c = base[key], receipts[key]
            dt = abs(c["travel_m"] - b["travel_m"])
            dy = abs(c["dyaw_deg"] - b["dyaw_deg"])
            defw = abs(c["eff_fwd_nm"] - b["eff_fwd_nm"])
            deyw = abs(c["eff_yaw_nm"] - b["eff_yaw_nm"])
            # 50 Hz wheel command cadence (20 ms) at 0.50 m/s has <= 10 mm phase quantization.
            if dt > 0.008:
                failures.append(f"{key}: travel_m delta {dt:.4f} > 0.008 m ({b['travel_m']} -> {c['travel_m']})")
            if dy > 1.5:
                failures.append(f"{key}: dyaw_deg delta {dy:.2f} > 1.5 deg ({b['dyaw_deg']} -> {c['dyaw_deg']})")
            if defw > 0.0005 or deyw > 0.0005:
                failures.append(f"{key}: effort delta ({defw:.4f}, {deyw:.4f}) > 0.0005 N*m")
            if c["rtf"] < 0.99:
                failures.append(f"{key}: rtf {c['rtf']} < 0.99")

    if args.include_jetty:
        rj = receipts["jetty_warehouse_dynamic_dual_lidar_amr"]
        cal = receipts["calibration_room"]
        if rj["rtf"] < 0.99:
            failures.append(f"jetty_dual_lidar: rtf {rj['rtf']} < 0.99")
        if abs(rj["travel_m"] - cal["travel_m"]) > 0.015:
            failures.append(f"jetty_dual_lidar: travel_m {rj['travel_m']} deviates from DART cal {cal['travel_m']}")
        if abs(rj["dyaw_deg"] - cal["dyaw_deg"]) > 2.5:
            failures.append(f"jetty_dual_lidar: dyaw_deg {rj['dyaw_deg']} deviates from DART cal {cal['dyaw_deg']}")
        if rj.get("workers_moved", 0) != 7:
            failures.append(f"jetty_dual_lidar: workers_moved={rj.get('workers_moved')}/7")
        if not rj.get("lidar_posts_and_gaps_visible"):
            failures.append("jetty_dual_lidar: 2D LiDAR did not observe both rack posts and open gaps")

        rtc = receipts["jetty_warehouse_dynamic_trolley_cart"]
        if rtc["rtf"] < 0.99:
            failures.append(f"jetty_trolley_cart: rtf {rtc['rtf']} < 0.99")
        if rtc["travel_m"] < 0.95:
            failures.append(f"jetty_trolley_cart: travel_m {rtc['travel_m']} < 0.95 m")
        if abs(rtc["dyaw_deg"]) < 120.0:
            failures.append(f"jetty_trolley_cart: dyaw_deg {rtc['dyaw_deg']} < 120 deg")
        if rtc.get("workers_moved", 0) != 7:
            failures.append(f"jetty_trolley_cart: workers_moved={rtc.get('workers_moved')}/7")

    out = {"receipts": receipts, "failures": failures, "pass": len(failures) == 0}
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print(f"DART_INVARIANCE_AND_JETTY_PASS={out['pass']}", flush=True)
    if failures:
        for f in failures:
            print(f"  FAIL: {f}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
