#!/usr/bin/env python3
"""Live E2E verifier for Smart-Cart worker tracking, following, and optional ceiling-blob coexistence.

Launches run_gazebo_robot.sh with --robot smart_cart --world worker_follow.sdf --enable-worker-track
(and optional --with-blob-tracker / --engage-follow) and verifies:
  1. Worker tracker reaches model_state == "ready", n_tracks >= 1, lock_state == "LOCKED", and serves
     a valid annotated JPEG on GET /api/worker_track/frame.jpg.
  2. (Optional --with-blob-tracker) camera_0 ceiling-blob localization coexists with camera_4 worker
     tracking with blob_fusion.match_count >= 3.
  3. (Optional --engage-follow) person_track + local_follow engages and tracks worker distance.
  4. Zero non-ground contacts via Gazebo ground-truth /gazebo_sim/contacts telemetry.
  5. Real-time factor (RTF) >= 0.95 (configurable via --min-rtf) from sim_speed.log.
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
from typing import Any
import urllib.error
import urllib.request

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[2]
SIM_CHECKS_DIR = SIM_ROOT / "scripts" / "checks"

if str(SIM_CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_CHECKS_DIR))

from zmtp_parity_check import ZmtpClient  # noqa: E402

_RTF_LINE_RE = re.compile(r"simulator speed\s+([0-9]+(?:\.[0-9]+)?)\s+of real time")


def parse_ready_kv(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    for tok in path.read_text(encoding="utf-8").strip().split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def parse_rtf_samples(log_text: str) -> list[float]:
    live_samples: list[float] = []
    all_samples: list[float] = []
    for line in log_text.splitlines():
        match = _RTF_LINE_RE.search(line)
        if not match:
            continue
        try:
            val = float(match.group(1))
        except ValueError:
            continue
        if not math.isfinite(val):
            continue
        all_samples.append(val)
        if "STARTUP" not in line:
            live_samples.append(val)
    return live_samples if live_samples else all_samples


def evaluate_worker_track_status(status: dict[str, Any]) -> dict[str, Any]:
    tracker = status.get("tracker") if isinstance(status, dict) else None
    if not isinstance(tracker, dict):
        tracker = {}
    model_state = str(tracker.get("model_state", "")).strip()
    lock_state = str(tracker.get("lock_state", "")).strip()
    n_tracks = int(tracker.get("n_tracks", 0) or 0)
    thread_running = bool(tracker.get("thread_running", False))
    source_ok = bool(tracker.get("source_ok", False))
    raw_range = tracker.get("range_m")
    range_m = float(raw_range) if isinstance(raw_range, (int, float)) and math.isfinite(float(raw_range)) else None
    ready_and_locked = (
        thread_running
        and source_ok
        and model_state.lower() == "ready"
        and n_tracks >= 1
        and lock_state.upper() == "LOCKED"
    )
    return {
        "ready_and_locked": ready_and_locked,
        "thread_running": thread_running,
        "source_ok": source_ok,
        "model_state": model_state,
        "lock_state": lock_state,
        "n_tracks": n_tracks,
        "target_id": tracker.get("target_id"),
        "range_m": range_m,
        "fps": tracker.get("fps"),
        "infer_ms": tracker.get("infer_ms"),
        "absent_reason": str(tracker.get("absent_reason", "")),
        "note": str(tracker.get("note", "")),
    }


class GroundTruthContactReader:
    """Background subscriber to Gazebo ground-truth + /gazebo_sim/contacts stream."""

    def __init__(self, host: str = "127.0.0.1", port: int = 26595) -> None:
        self._host = host
        self._port = port
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest: dict[str, Any] | None = None
        self._max_contacts = 0
        self._contact_events: list[dict[str, Any]] = []
        self._packet_count = 0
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
                    contact_count = int(data.get("contact_count", 0) or 0)
                    contacts = data.get("contacts") or []
                    with self._lock:
                        self._latest = {
                            "x": x,
                            "y": y,
                            "yaw": yaw,
                            "contact_count": contact_count,
                            "t": time.monotonic(),
                        }
                        self._packet_count += 1
                        if contact_count > self._max_contacts:
                            self._max_contacts = contact_count
                        if contact_count > 0 and len(self._contact_events) < 20:
                            self._contact_events.append({
                                "count": contact_count,
                                "contacts": contacts[:5],
                            })
            except Exception:
                time.sleep(0.2)
            finally:
                if client is not None:
                    try:
                        client.close()
                    except Exception:
                        pass

    def wait_ready(self, timeout_s: float = 20.0) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            cur = self.latest()
            if cur is not None:
                return cur
            time.sleep(0.05)
        raise RuntimeError(f"no ground-truth packets on {self._host}:{self._port} within {timeout_s:.1f}s")

    def latest(self) -> dict[str, Any] | None:
        with self._lock:
            return dict(self._latest) if self._latest is not None else None

    def contact_summary(self) -> dict[str, Any]:
        with self._lock:
            return {
                "packets": self._packet_count,
                "max_contact_count": self._max_contacts,
                "zero_non_ground_contacts": self._packet_count > 0 and self._max_contacts == 0,
                "sample_events": list(self._contact_events[:5]),
            }


class WebClient:
    """Minimal stdlib HTTP client for agent_drive_web_live JSON and JPEG routes."""

    def __init__(self, port: int, host: str = "127.0.0.1") -> None:
        self.base = f"http://{host}:{port}"

    def get_json(self, path: str, timeout_s: float = 10.0) -> dict[str, Any]:
        req = urllib.request.Request(f"{self.base}{path}", method="GET")
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return json.loads(resp.read().decode("utf-8", errors="replace"))

    def get_bytes(self, path: str, timeout_s: float = 10.0) -> tuple[int, bytes]:
        req = urllib.request.Request(f"{self.base}{path}", method="GET")
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return int(resp.status), resp.read()

    def post_json(self, path: str, payload: dict[str, Any] | None = None, timeout_s: float = 15.0) -> dict[str, Any]:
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


def wait_for_worker_track_lock(web: WebClient, timeout_s: float) -> dict[str, Any]:
    # Switch Tracking Mode ON so agent_drive loads the staged ONNX detector and starts tracking.
    try:
        web.post_json("/api/worker_track/control", {"mode": "track"})
    except RuntimeError:
        pass
    deadline = time.monotonic() + timeout_s
    last_eval: dict[str, Any] = {}
    while time.monotonic() < deadline:
        st = web.get_json("/api/worker_track/status")
        last_eval = evaluate_worker_track_status(st)
        if last_eval["ready_and_locked"]:
            break
        if last_eval["model_state"].lower() == "failed":
            raise RuntimeError(f"worker_track model failed to load: {last_eval}")
        time.sleep(0.25)

    jpeg_ok = False
    jpeg_bytes = 0
    if last_eval.get("ready_and_locked"):
        jpeg_deadline = time.monotonic() + 8.0
        while time.monotonic() < jpeg_deadline:
            code, data = web.get_bytes("/api/worker_track/frame.jpg")
            if code == 200 and len(data) > 100 and data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9":
                jpeg_ok = True
                jpeg_bytes = len(data)
                break
            time.sleep(0.2)

    return {
        "gate": "Gate 1: Worker Track Ready & Locked",
        "pass": bool(last_eval.get("ready_and_locked")) and jpeg_ok,
        "jpeg_ok": jpeg_ok,
        "jpeg_bytes": jpeg_bytes,
        **last_eval,
    }


def verify_blob_tracker_coexistence(
    web: WebClient,
    gt: GroundTruthContactReader,
    map_rel: str,
    timeout_s: float = 25.0,
) -> dict[str, Any]:
    pose = gt.wait_ready(10.0)
    web.post_json("/api/slam/fusion_mode", {"mode": "vision_lidar"})
    res_init = web.post_json(
        "/api/localization/initialize",
        {"map": map_rel, "x": pose["x"], "y": pose["y"], "theta_rad": pose["yaw"]},
    )
    if not res_init.get("ok"):
        return {
            "gate": "Gate 2: Ceiling-Blob + Worker-Track Coexistence",
            "pass": False,
            "error": f"localization initialize failed: {res_init}",
        }

    deadline = time.monotonic() + timeout_s
    max_matches = 0
    wt_still_ready = False
    carried_by = ""
    while time.monotonic() < deadline:
        st = web.get_json("/api/status")
        bf = st.get("blob_fusion") or {}
        matches = int(bf.get("match_count", 0) or 0)
        if matches > max_matches:
            max_matches = matches
        carried_by = str(bf.get("carried_by", ""))
        wt_eval = evaluate_worker_track_status(web.get_json("/api/worker_track/status"))
        wt_still_ready = wt_eval["model_state"].lower() == "ready" and wt_eval["n_tracks"] >= 1
        if max_matches >= 3 and wt_still_ready:
            break
        time.sleep(0.25)

    return {
        "gate": "Gate 2: Ceiling-Blob + Worker-Track Coexistence",
        "pass": max_matches >= 3 and wt_still_ready,
        "max_blob_matches": max_matches,
        "carried_by": carried_by,
        "worker_track_still_ready": wt_still_ready,
    }


def verify_follow_engagement(
    web: WebClient,
    gt: GroundTruthContactReader,
    duration_s: float,
) -> dict[str, Any]:
    start_gt = gt.wait_ready(5.0)
    web.post_json("/api/motor/enable", {})

    person_track_enabled = False
    try:
        pt_resp = web.post_json("/api/tools/person_track/enable", {"enabled": True})
        person_track_enabled = bool(pt_resp.get("ok") or pt_resp.get("enabled"))
    except RuntimeError as exc:
        person_track_enabled = False
        pt_err = str(exc)
    else:
        pt_err = ""

    engage_mode = "none"
    engage_error = ""
    try:
        web.post_json("/api/tools/local_follow/enable", {"enabled": True})
    except RuntimeError:
        pass
    try:
        lf_resp = web.post_json("/api/tools/local_follow/cmd/engage", {})
        if lf_resp.get("ok") or lf_resp.get("engaged"):
            engage_mode = "local_follow"
    except RuntimeError as exc:
        engage_error = str(exc)

    if engage_mode == "none":
        try:
            tog = web.post_json("/api/worker_track/toggle", {"source": "workflow_window"})
            if tog.get("ok"):
                engage_mode = "worker_track_toggle"
        except RuntimeError as exc:
            engage_error = f"{engage_error}; toggle: {exc}".strip("; ")

    ranges: list[float] = []
    locked_ticks = 0
    total_ticks = 0
    max_disp_m = 0.0
    deadline = time.monotonic() + max(2.0, duration_s)
    try:
        while time.monotonic() < deadline:
            st = web.get_json("/api/worker_track/status")
            ev = evaluate_worker_track_status(st)
            total_ticks += 1
            if ev["lock_state"].upper() == "LOCKED":
                locked_ticks += 1
            if ev["range_m"] is not None and ev["range_m"] > 0.0:
                ranges.append(ev["range_m"])
            cur_gt = gt.latest()
            if cur_gt is not None:
                disp = math.hypot(cur_gt["x"] - start_gt["x"], cur_gt["y"] - start_gt["y"])
                if disp > max_disp_m:
                    max_disp_m = disp
            time.sleep(0.25)
    finally:
        if engage_mode == "local_follow":
            try:
                web.post_json("/api/tools/local_follow/cmd/release", {"reason": "e2e_verifier_done"})
            except Exception:
                pass
        elif engage_mode == "worker_track_toggle":
            try:
                web.post_json("/api/worker_track/toggle", {"source": "workflow_window"})
            except Exception:
                pass

    min_range = min(ranges) if ranges else None
    max_range = max(ranges) if ranges else None
    mean_range = (sum(ranges) / len(ranges)) if ranges else None
    passed = (
        engage_mode != "none"
        and locked_ticks >= 1
        and len(ranges) >= 1
        and (min_range is not None and 0.4 <= min_range <= 8.0)
    )
    return {
        "gate": "Gate 3: Follow Engagement & Distance Tracking",
        "pass": passed,
        "engage_mode": engage_mode,
        "engage_error": engage_error,
        "person_track_enabled": person_track_enabled,
        "person_track_error": pt_err,
        "total_ticks": total_ticks,
        "locked_ticks": locked_ticks,
        "range_samples": len(ranges),
        "min_range_m": round(min_range, 3) if min_range is not None else None,
        "mean_range_m": round(mean_range, 3) if mean_range is not None else None,
        "max_range_m": round(max_range, 3) if max_range is not None else None,
        "cart_displacement_m": round(max_disp_m, 3),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--world",
        default="human_interaction/worker_follow.sdf",
        help="Worker-following world SDF (default: human_interaction/worker_follow.sdf)",
    )
    parser.add_argument(
        "--worker-track-model",
        default=None,
        help="Path to host ONNX detector model (required unless attaching via --web-port)",
    )
    parser.add_argument(
        "--worker-track-camera",
        type=int,
        default=4,
        help="Camera device_id for worker tracking (default: 4)",
    )
    parser.add_argument(
        "--with-blob-tracker",
        action="store_true",
        help="Also enable camera_0 ceiling-blob localization (vision_lidar) to verify dual-camera coexistence",
    )
    parser.add_argument(
        "--engage-follow",
        action="store_true",
        help="Engage person_track + local_follow and verify distance tracking",
    )
    parser.add_argument(
        "--follow-duration-s",
        type=float,
        default=15.0,
        help="Duration seconds to observe following when --engage-follow is set (default: 15.0)",
    )
    parser.add_argument(
        "--min-rtf",
        type=float,
        default=0.95,
        help="Minimum required mean Gazebo real-time factor from sim_speed.log (default: 0.95)",
    )
    parser.add_argument("--slot", type=int, default=0, help="Parallel simulation slot 0..9 (default: 0)")
    parser.add_argument("--binary", default=None, help="Path to BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live binary")
    parser.add_argument("--image", default=None, help="Simulator Docker image tag (e.g. ghcr.io/junbug331/gazebo_sim:latest)")
    parser.add_argument("--web-image", default=None, help="Optional Docker image for ephemeral web server")
    parser.add_argument("--agent-container", default="auto", help="Execution target passed to run_gazebo_robot.sh")
    parser.add_argument("--gpu", default="nvidia", help="GPU mode passed to run_gazebo_robot.sh (default: nvidia)")
    parser.add_argument("--local-assets", action="store_true", help="Mount local simulator assets read-only")
    parser.add_argument("--log-dir", default=None, help="Persistent log directory for launcher output")
    parser.add_argument("--timeout-s", type=float, default=90.0, help="Startup & lock timeout seconds (default: 90)")
    parser.add_argument("--web-port", type=int, default=0, help="Attach to existing web_live port (skips launch)")
    parser.add_argument("--run-dir", default=None, help="Existing run_dir when attaching via --web-port")
    parser.add_argument("--json-out", default=None, help="Optional path to write JSON summary report")
    args = parser.parse_args(argv)

    if not (0 <= args.slot <= 9):
        print(f"[verify_cart_worker_track_e2e] REFUSED: --slot must be in 0..9 (got {args.slot})", file=sys.stderr)
        return 2

    world_path = Path(args.world)
    if not world_path.is_file():
        world_path = SIM_ROOT / "worlds" / args.world
    if not world_path.is_file():
        print(f"[verify_cart_worker_track_e2e] REFUSED: world SDF '{args.world}' not found", file=sys.stderr)
        return 2

    if args.web_port <= 0:
        if not args.worker_track_model or not Path(args.worker_track_model).is_file():
            print(
                "[verify_cart_worker_track_e2e] REFUSED: --worker-track-model <existing .onnx path> is required",
                file=sys.stderr,
            )
            return 2

    map_stem = world_path.stem
    map_rel = f"maps/{map_stem}/{map_stem}_2d.pcd" if args.with_blob_tracker else f"maps/{map_stem}.pcd"

    launcher_proc: subprocess.Popen[str] | None = None
    log_fh = None
    tmp_ctx = tempfile.TemporaryDirectory(prefix="cart_wt_e2e_")
    gt = GroundTruthContactReader(port=26595 + args.slot * 100)
    gates: list[dict[str, Any]] = []
    effective_log_dir: Path | None = Path(args.log_dir) if args.log_dir else None

    try:
        if args.web_port > 0:
            web_port = args.web_port
        else:
            launcher = SCRIPT_DIR / "run_gazebo_robot.sh"
            ready_file = Path(tmp_ctx.name) / "robot.ready"
            cmd = [
                "bash",
                str(launcher),
                "--robot",
                "smart_cart",
                "--world",
                str(world_path),
                "--headless",
                "--gpu",
                args.gpu,
                "--enable-worker-track",
                "--worker-track-model",
                str(Path(args.worker_track_model).resolve()),
                "--worker-track-camera",
                str(args.worker_track_camera),
                "--slot",
                str(args.slot),
                "--port",
                "auto",
                "--timeout-s",
                str(args.timeout_s),
                "--ready-file",
                str(ready_file),
                "--agent-container",
                args.agent_container,
            ]
            if args.with_blob_tracker:
                cmd.extend(["--enable-blob-tracker", "--fusion-mode", "vision_lidar"])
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
            launcher_proc = subprocess.Popen(
                cmd,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )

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

            kv = parse_ready_kv(ready_file)
            web_port = int(kv["port"])
            if "log_dir" in kv:
                effective_log_dir = Path(kv["log_dir"])

        gt.start()
        gt.wait_ready(20.0)
        web = WebClient(web_port)

        g1 = wait_for_worker_track_lock(web, timeout_s=min(45.0, args.timeout_s))
        gates.append(g1)
        print(f"[E2E] {g1['gate']}: {'PASS' if g1['pass'] else 'FAIL'} {json.dumps(g1)}", flush=True)

        if args.with_blob_tracker:
            g2 = verify_blob_tracker_coexistence(web, gt, map_rel)
            gates.append(g2)
            print(f"[E2E] {g2['gate']}: {'PASS' if g2['pass'] else 'FAIL'} {json.dumps(g2)}", flush=True)

        if args.engage_follow:
            g3 = verify_follow_engagement(web, gt, args.follow_duration_s)
            gates.append(g3)
            print(f"[E2E] {g3['gate']}: {'PASS' if g3['pass'] else 'FAIL'} {json.dumps(g3)}", flush=True)

        contact_info = gt.contact_summary()
        g_contacts = {
            "gate": "Gate Contacts: Zero Non-Ground Contacts",
            "pass": bool(contact_info["zero_non_ground_contacts"]),
            **contact_info,
        }
        gates.append(g_contacts)
        print(f"[E2E] {g_contacts['gate']}: {'PASS' if g_contacts['pass'] else 'FAIL'} {json.dumps(g_contacts)}", flush=True)

        rtf_samples: list[float] = []
        if effective_log_dir is not None and (effective_log_dir / "sim_speed.log").is_file():
            rtf_samples = parse_rtf_samples((effective_log_dir / "sim_speed.log").read_text(encoding="utf-8", errors="replace"))
        mean_rtf = (sum(rtf_samples) / len(rtf_samples)) if rtf_samples else None
        min_observed_rtf = min(rtf_samples) if rtf_samples else None
        g_rtf = {
            "gate": f"Gate RTF: >= {args.min_rtf:.2f}",
            "pass": (mean_rtf is not None and mean_rtf >= args.min_rtf) if effective_log_dir is not None else True,
            "samples": len(rtf_samples),
            "mean_rtf": round(mean_rtf, 4) if mean_rtf is not None else None,
            "min_rtf": round(min_observed_rtf, 4) if min_observed_rtf is not None else None,
            "threshold": args.min_rtf,
        }
        gates.append(g_rtf)
        print(f"[E2E] {g_rtf['gate']}: {'PASS' if g_rtf['pass'] else 'FAIL'} {json.dumps(g_rtf)}", flush=True)

        all_pass = bool(gates) and all(bool(g.get("pass")) for g in gates)
        summary = {
            "ok": all_pass,
            "world": str(world_path),
            "with_blob_tracker": bool(args.with_blob_tracker),
            "engage_follow": bool(args.engage_follow),
            "gates": gates,
        }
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
        if log_fh is not None:
            log_fh.close()
        tmp_ctx.cleanup()


if __name__ == "__main__":
    sys.exit(main())
