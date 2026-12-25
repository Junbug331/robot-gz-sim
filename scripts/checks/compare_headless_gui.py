#!/usr/bin/env python3
"""Compare --headless vs --gui-virtual parity metrics using explicit derived tolerances.

Runs scripts/run_gazebo_sim.sh back-to-back in --headless
and --gui-virtual modes against the same world and scripted drive+turn+scan sequence
(zmtp_parity_check.py), then verifies both runs pass and agree within stated tolerances.

Passes a per-run --run-meta-file and reclaims this run's container (strictly by container ID
or gazebo_sim_run_id label, never by bare name) and per-run socket/xauth/work directories on
every exit path including timeout, exception, and Ctrl-C.

Exit codes:
  0   = PASS (both modes pass parity and deltas are within tolerance, with zero leftovers)
  1   = FAIL (either mode failed, headless-vs-GUI delta exceeded tolerance, or any leftover artifact remained)
  2   = CANNOT RUN (launcher/parsing failure or timeout, with zero leftovers)
  3   = VOID (either mode fell below --min-rtf, with zero leftovers)
  130 = interrupted by SIGINT (only when guarded launcher stop and artifact reclaim leave zero leftovers)
"""

import argparse
import os
import re
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RUNTIME_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "runtime"))
for _p in (SCRIPT_DIR, RUNTIME_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from process_guard import stop_process  # noqa: E402
from process_guard import stop_stray  # noqa: E402
from zmtp_parity_check import DEFAULT_MIN_RTF, DEFAULT_WARN_RTF  # noqa: E402

LAUNCHER_PATH = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "run_gazebo_sim.sh"))
HEX_ID_RE = re.compile(r"^[0-9a-f]{12,64}$")

# Explicit headless-vs-GUI parity tolerances:
# Travel: 0.05 m (~3.3% of 1.50 m run, absorbing DART contact jitter across independent seeds).
MAX_DELTA_TRAVEL_M = 0.05
# Spin yaw: 2.0 deg (~2.3% of 88 deg spin across independent caster scrub runs).
MAX_DELTA_DYAW_DEG = 2.0
# Static wall median error: 0.005 m (0.625 * 0.008 m lidar_noise_std_m, B-L4).
MAX_DELTA_WALL_MED_M = 0.005
# Sweep offset span: exact match (0 us; deterministic slices_per_rev=20, B-L4).
MAX_DELTA_OFFSET_US = 0
# Mean IMU az diff: 5 * sqrt(2 * (0.02^2/450 + 0.001^2*4.5)) = 5 * 0.00328 = 0.0164 -> 0.017 m/s^2 (B-I4).
MAX_DELTA_IMU_AZ_MPS2 = 0.017

METRIC_RE = re.compile(r"([a-zA-Z0-9_]+)=([^\s]+)")


class LeftoverArtifactsError(RuntimeError):
    """Raised on an abort/exception teardown path when artifacts remain unreclaimed."""


def parse_parity_metrics(output: str) -> dict[str, float] | None:
    for line in output.splitlines():
        if not line.startswith("PARITY_METRICS "):
            continue
        parsed: dict[str, float] = {}
        for key, val in METRIC_RE.findall(line[len("PARITY_METRICS ") :]):
            if key in ("mode", "host_load"):
                continue
            try:
                parsed[key] = float(val)
            except ValueError:
                continue
        return parsed
    return None


def _pid_cmdline_matches(pid: int, needles: tuple[str, ...]) -> bool:
    if pid <= 0:
        return False
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as fh:
            raw = fh.read()
    except OSError:
        return False
    if not raw:
        return False
    text = raw.replace(b"\x00", b" ").decode("utf-8", errors="replace")
    return all(needle in text for needle in needles)


def _stop_pid_guarded(proc: subprocess.Popen[str], needles: tuple[str, ...]) -> None:
    if proc.poll() is not None:
        return
    pid = proc.pid
    if not _pid_cmdline_matches(pid, needles):
        print(
            f"[compare_headless_gui] REFUSED: pid={pid} cmdline does not match expected needles; not signaling",
            file=sys.stderr,
            flush=True,
        )
        return
    ended = stop_process(proc, name="run_gazebo_sim.sh", expect_status=143, stop_signal=signal.SIGTERM)
    if ended.failure:
        print(f"[compare_headless_gui] teardown note: {ended.failure}", file=sys.stderr, flush=True)


def _read_run_meta(run_meta_path: str) -> dict[str, str]:
    meta: dict[str, str] = {}
    if not os.path.isfile(run_meta_path):
        return meta
    try:
        with open(run_meta_path, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if "=" in line:
                    k, v = line.rstrip("\r\n").split("=", 1)
                    meta[k.strip()] = v.strip()
    except OSError:
        return meta
    return meta


def _list_own_container_ids(container_id: str, run_id: str) -> tuple[list[str], bool]:
    """Return (matching_container_ids, query_ok). Fails closed (query_ok=False) on docker query failure."""
    if container_id and HEX_ID_RE.match(container_id):
        filt = f"id={container_id}"
    elif run_id:
        filt = f"label=gazebo_sim_run_id={run_id}"
    else:
        return [], True
    try:
        proc = subprocess.run(
            ["docker", "ps", "-a", "-q", "--no-trunc", "--filter", filt],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f"[compare_headless_gui] FAIL: docker ps query failed: {exc}", file=sys.stderr, flush=True)
        return [], False
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or "").strip()
        print(
            f"[compare_headless_gui] FAIL: docker ps exited rc={proc.returncode}: {err}",
            file=sys.stderr,
            flush=True,
        )
        return [], False
    return [line.strip() for line in proc.stdout.splitlines() if HEX_ID_RE.match(line.strip())], True


def _stop_relay_pid_if_matching(pid_str: str, uds_dir: str) -> bool:
    """Stop one recorded relay PID via process_guard.stop_stray only if cmdline matches tcp_uds_relay.py + uds_dir.
    Returns True if no matching process remains alive, False if still running after stop attempts.
    """
    if not pid_str or not pid_str.isdigit() or not uds_dir:
        return True
    pid = int(pid_str)
    needles = ("tcp_uds_relay.py", uds_dir)
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as fh:
            raw = fh.read()
    except OSError:
        return True
    args = raw.decode(errors="replace").split("\0")[:-1]
    if not args:
        return True
    joined = " ".join(args)
    if not all(needle in joined for needle in needles):
        return True
    failure = stop_stray(pid, args, name="tcp_uds_relay.py", wait_s=2.0)
    if failure:
        print(f"[compare_headless_gui] relay stop note: {failure}", file=sys.stderr, flush=True)
    return (failure is None) and (not _pid_cmdline_matches(pid, needles))


def reclaim_run_artifacts(
    run_meta_path: str,
    fallback_run_id: str = "",
    settle_on_abort: bool = False,
) -> int:
    """Remove this run's container (by ID/label), relay processes, and ephemeral UDS/xauth directories.

    Returns 0 ONLY when container query succeeded with zero leftover containers, relays, and directories.
    """
    meta = _read_run_meta(run_meta_path)
    container_id = meta.get("container_id", "")
    run_id = meta.get("run_id", "") or fallback_run_id

    cids, _ = _list_own_container_ids(container_id, run_id)
    for cid in cids:
        try:
            subprocess.run(["docker", "rm", "-f", cid], capture_output=True, text=True, timeout=15.0, check=False)
        except (OSError, subprocess.TimeoutExpired):
            pass

    if settle_on_abort and (container_id or run_id):
        # Catch an in-flight `docker run -d` that registered right as the launcher exited.
        time.sleep(0.5)
        late_cids, _ = _list_own_container_ids(container_id, run_id)
        for cid in late_cids:
            try:
                subprocess.run(
                    ["docker", "rm", "-f", cid], capture_output=True, text=True, timeout=15.0, check=False
                )
            except (OSError, subprocess.TimeoutExpired):
                pass

    uds_dir = meta.get("uds_dir", "")
    leftover_relays = 0
    for key in ("host_relay_pid", "x11_relay_pid"):
        if not _stop_relay_pid_if_matching(meta.get(key, ""), uds_dir):
            leftover_relays += 1

    xauth_file = meta.get("xauth_file", "")
    if (
        xauth_file
        and os.path.isfile(xauth_file)
        and os.path.basename(xauth_file).startswith("xauth.")
        and os.path.basename(os.path.dirname(xauth_file)).startswith("gazebo_sim_xauth.")
    ):
        try:
            os.unlink(xauth_file)
        except OSError:
            pass

    dirs_to_remove: list[str] = []
    xauth_dir = meta.get("xauth_dir", "")
    if xauth_dir and os.path.isdir(xauth_dir) and os.path.basename(xauth_dir).startswith("gazebo_sim_xauth."):
        dirs_to_remove.append(xauth_dir)
    if uds_dir and os.path.isdir(uds_dir) and os.path.basename(uds_dir).startswith("gazebo_sim_uds."):
        dirs_to_remove.append(uds_dir)
    for dir_path in dirs_to_remove:
        shutil.rmtree(dir_path, ignore_errors=True)
    leftover_dirs = sum(1 for d in dirs_to_remove if os.path.exists(d))

    remaining, query_ok = _list_own_container_ids(container_id, run_id)
    if not query_ok:
        return max(1, len(remaining) + leftover_relays + leftover_dirs + 1)
    if remaining or leftover_relays or leftover_dirs:
        print(
            f"[compare_headless_gui] FAIL: leftover artifacts after reclaim: "
            f"containers={remaining} relays={leftover_relays} dirs={leftover_dirs}",
            file=sys.stderr,
            flush=True,
        )
    return len(remaining) + leftover_relays + leftover_dirs


def _run_mode(
    launcher_path: str,
    mode_flag: str,
    gpu: str,
    world: str,
    image: str,
    min_rtf: float,
    timeout_s: float,
    screenshot_out: str = "",
    run_timeout_s: float | None = None,
    realism: str = "nominal",
) -> tuple[int, dict[str, float] | None, str]:
    tmp_parent = os.environ.get("TMPDIR") or tempfile.gettempdir()
    work_dir = tempfile.mkdtemp(prefix="gazebo_compare_", dir=tmp_parent)
    os.chmod(work_dir, 0o700)
    run_meta = os.path.join(work_dir, "run.meta")
    run_id = f"cmp_{os.getpid()}_{secrets.token_hex(6)}"
    abs_launcher = os.path.abspath(launcher_path)
    resolved_world = os.path.abspath(world) if os.path.isfile(world) else world
    resolved_screenshot = os.path.abspath(screenshot_out) if screenshot_out else ""
    cmd = [
        abs_launcher,
        mode_flag,
        "--gpu",
        gpu,
        "--realism",
        realism,
        "--world",
        resolved_world,
        "--image",
        image,
        "--expose-ground-truth",
        "--check-mode",
        "parity",
        "--min-rtf",
        f"{min_rtf:.2f}",
        "--timeout-s",
        f"{timeout_s:.1f}",
        "--run-meta-file",
        run_meta,
        "--run-id",
        run_id,
    ]
    if resolved_screenshot:
        cmd.extend(["--screenshot-out", resolved_screenshot])

    needles = (os.path.basename(abs_launcher), run_meta)
    wall_limit = run_timeout_s if run_timeout_s is not None else max(90.0, timeout_s * 3.0)
    proc: subprocess.Popen[str] | None = None
    rc = 2
    metrics: dict[str, float] | None = None
    combined = ""
    reclaimed = False
    aborted = False
    try:
        # Run with cwd=work_dir so any stop_process hang_<pid>.txt lands inside ephemeral work_dir.
        proc = subprocess.Popen(cmd, cwd=work_dir, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            stdout_txt, stderr_txt = proc.communicate(timeout=wall_limit)
            rc = proc.returncode
        except subprocess.TimeoutExpired as exc:
            aborted = True
            _stop_pid_guarded(proc, needles)
            out_tail, err_tail = "", ""
            try:
                out_tail, err_tail = proc.communicate(timeout=2.0)
            except (subprocess.TimeoutExpired, ValueError):
                pass
            partial_out = exc.stdout if isinstance(exc.stdout, str) else ""
            partial_err = exc.stderr if isinstance(exc.stderr, str) else ""
            combined = partial_out + out_tail + "\n" + partial_err + err_tail
            print(
                f"[compare_headless_gui] CANNOT RUN: {mode_flag} timed out after {wall_limit:.1f}s; reclaimed run",
                file=sys.stderr,
                flush=True,
            )
            rc = 2
        except KeyboardInterrupt:
            aborted = True
            _stop_pid_guarded(proc, needles)
            raise
        except Exception:
            aborted = True
            _stop_pid_guarded(proc, needles)
            raise
        else:
            combined = (stdout_txt or "") + ("\n" + stderr_txt if stderr_txt else "")
            for line in combined.splitlines():
                if line.startswith(("PARITY_METRICS ", "VERDICT ", "GUI_SCREENSHOT:", "WORLD_PRIMITIVES:")):
                    print(line, flush=True)
            metrics = parse_parity_metrics(combined)
        reclaimed = True
        leftovers = reclaim_run_artifacts(run_meta, fallback_run_id=run_id, settle_on_abort=aborted)
        if leftovers > 0:
            rc = 1
        return rc, metrics, combined
    finally:
        if proc is not None and proc.poll() is None:
            aborted = True
            _stop_pid_guarded(proc, needles)
        if proc is not None:
            for stream in (proc.stdout, proc.stderr):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass
        finally_leftovers = 0
        if not reclaimed:
            finally_leftovers = reclaim_run_artifacts(run_meta, fallback_run_id=run_id, settle_on_abort=aborted)
        shutil.rmtree(work_dir, ignore_errors=True)
        if finally_leftovers > 0:
            raise LeftoverArtifactsError(
                f"{mode_flag} left {finally_leftovers} unreclaimed artifact(s) on abort teardown"
            )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless-gpu", default="cpu", choices=("cpu", "nvidia", "auto"))
    parser.add_argument("--world", default="calibration_room.sdf")
    parser.add_argument(
        "--image",
        default=os.environ.get("GAZEBO_SIM_IMAGE", "gazebo_sim:local"),
        help="Simulator Docker image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)",
    )
    parser.add_argument("--min-rtf", type=float, default=DEFAULT_MIN_RTF,
                        help=f"minimum accepted RTF (floor {DEFAULT_MIN_RTF}, pacing proof {DEFAULT_WARN_RTF})")
    parser.add_argument("--timeout-s", type=float, default=30.0)
    parser.add_argument("--run-timeout-s", type=float, default=None, help="Optional per-mode wall-clock timeout.")
    parser.add_argument("--launcher", default=LAUNCHER_PATH, help="Path to run_gazebo_sim.sh.")
    parser.add_argument("--realism", default="nominal", help="Explicit realism preset (default: nominal)")
    parser.add_argument("--screenshot-out", default="", help="Optional PNG path saved from --gui-virtual run.")
    args = parser.parse_args(argv)

    print("Generic diff-drive rig result — claims nothing about any physical robot.", flush=True)
    try:
        rc_h, m_h, out_h = _run_mode(
            args.launcher,
            "--headless",
            args.headless_gpu,
            args.world,
            args.image,
            args.min_rtf,
            args.timeout_s,
            run_timeout_s=args.run_timeout_s,
            realism=args.realism,
        )
        if rc_h == 3:
            print("HEADLESS_VS_GUI_PARITY: VOID reason=headless_below_min_rtf", flush=True)
            return 3
        if rc_h != 0 or m_h is None:
            print(f"HEADLESS_VS_GUI_PARITY: FAIL reason=headless_rc_{rc_h}", file=sys.stderr, flush=True)
            if m_h is None and out_h:
                print(out_h[-1500:], file=sys.stderr, flush=True)
            return 2 if (rc_h == 2 or (rc_h == 0 and m_h is None)) else 1

        rc_g, m_g, out_g = _run_mode(
            args.launcher,
            "--gui-virtual",
            "cpu",
            args.world,
            args.image,
            args.min_rtf,
            args.timeout_s,
            args.screenshot_out,
            run_timeout_s=args.run_timeout_s,
            realism=args.realism,
        )
        if rc_g == 3:
            print("HEADLESS_VS_GUI_PARITY: VOID reason=gui_virtual_below_min_rtf", flush=True)
            return 3
        if rc_g != 0 or m_g is None:
            print(f"HEADLESS_VS_GUI_PARITY: FAIL reason=gui_virtual_rc_{rc_g}", file=sys.stderr, flush=True)
            if m_g is None and out_g:
                print(out_g[-1500:], file=sys.stderr, flush=True)
            return 2 if (rc_g == 2 or (rc_g == 0 and m_g is None)) else 1
    except LeftoverArtifactsError as exc:
        print(f"HEADLESS_VS_GUI_PARITY: FAIL reason=leftover_artifacts detail={exc}", file=sys.stderr, flush=True)
        return 1
    except KeyboardInterrupt:
        print("HEADLESS_VS_GUI_PARITY: INTERRUPTED", file=sys.stderr, flush=True)
        return 130

    d_travel = abs(m_h["travel_m"] - m_g["travel_m"])
    d_dyaw = abs(m_h["dyaw_deg"] - m_g["dyaw_deg"])
    d_wall = abs(m_h["static_wall_med_m"] - m_g["static_wall_med_m"])
    d_offset = abs(int(m_h["offset_span_us"]) - int(m_g["offset_span_us"]))
    d_imu_az = abs(m_h["imu_az"] - m_g["imu_az"])

    failures: list[str] = []
    if d_travel > MAX_DELTA_TRAVEL_M:
        failures.append(f"|d_travel|={d_travel:.4f}>{MAX_DELTA_TRAVEL_M}")
    if d_dyaw > MAX_DELTA_DYAW_DEG:
        failures.append(f"|d_dyaw|={d_dyaw:.2f}>{MAX_DELTA_DYAW_DEG}")
    if d_wall > MAX_DELTA_WALL_MED_M:
        failures.append(f"|d_wall_med|={d_wall:.4f}>{MAX_DELTA_WALL_MED_M}")
    if d_offset > MAX_DELTA_OFFSET_US:
        failures.append(f"|d_offset|={d_offset}>{MAX_DELTA_OFFSET_US}")
    if d_imu_az > MAX_DELTA_IMU_AZ_MPS2:
        failures.append(f"|d_imu_az|={d_imu_az:.3f}>{MAX_DELTA_IMU_AZ_MPS2}")

    ok = not failures
    verdict = "PASS" if ok else "FAIL"
    suffix = f" failures=[{'; '.join(failures)}]" if failures else ""
    print(
        f"HEADLESS_VS_GUI_PARITY: {verdict} "
        f"d_travel_m={d_travel:.4f} (<= {MAX_DELTA_TRAVEL_M}) "
        f"d_dyaw_deg={d_dyaw:.2f} (<= {MAX_DELTA_DYAW_DEG}) "
        f"d_wall_med_m={d_wall:.4f} (<= {MAX_DELTA_WALL_MED_M}) "
        f"d_offset_us={d_offset} (<= {MAX_DELTA_OFFSET_US}) "
        f"d_imu_az={d_imu_az:.3f} (<= {MAX_DELTA_IMU_AZ_MPS2}) "
        f"rtf_headless={m_h['rtf']:.4f} rtf_gui_virtual={m_g['rtf']:.4f}{suffix}",
        flush=True,
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
