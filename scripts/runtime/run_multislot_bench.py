#!/usr/bin/env python3
"""Multi-slot parallel Gazebo simulation benchmark runner with strict isolation.

Partitions disjoint CPU core slices (--cpuset-cpus) while leaving host headroom,
allocates disjoint port blocks (Gazebo/bridge/LiDAR/IMU/motor/depth/camera/web/
FMS/Zenoh), assigns unique ROS_DOMAIN_ID and ZENOH_CONFIG paths alongside
--network=none isolation, tracks ONLY its own created container IDs for cleanup,
and computes per-slot passive 1-second rolling RTF metrics (min_1s_rtf,
med_1s_rtf, rtf_valid >= 0.95).

Supports --dry-run to emit the complete slot plan, CPU pinning, port map, and
exact commands as JSON and/or Markdown without invoking Docker.
"""

from __future__ import annotations

import argparse
import atexit
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import re
import shlex
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Callable, Optional, Sequence

MAX_SLOTS = 10  # run_gazebo_sim.sh accepts --slot 0..9
PORT_STRIDE = 100
AUX_PORT_STRIDE = 10
DEFAULT_RTF_THRESHOLD = 0.95
DEFAULT_MIN_SIM_S = 2.0
DEFAULT_WEB_PORT_BASE = 19096
DEFAULT_FMS_PORT_BASE = 5611
DEFAULT_ZENOH_PORT_BASE = 7447
DEFAULT_GAZEBO_PORT_BASE = 11345
DEFAULT_ROS_DOMAIN_BASE = 77
DEFAULT_SEED_BASE = 70100

CONTAINER_ID_RE = re.compile(r"^[0-9a-f]{12,64}$")

# Base container-side GZS1 relay ports (matching scripts/lib/preflight.sh).
GZS1_BASE_PORTS: dict[str, int] = {
    "bridge_sim_clock": 26549,
    "motor_wheel_state": 26550,
    "motor_wheel_cmd": 26551,
    "lidar_0": 26560,
    "lidar_1": 26561,
    "imu": 26570,
    "depth_0": 26575,
    "depth_1": 26576,
    "arm_state": 26582,
    "arm_cmd": 26583,
    "gripper_state": 26584,
    "gripper_cmd": 26585,
    "camera_0": 26586,
    "camera_1": 26587,
    "camera_control": 26590,
    "clock_sync": 26594,
    "ground_truth": 26595,
}


class BenchError(ValueError):
    """Raised when benchmark configuration or safety invariants fail."""


RunnerFn = Callable[[list[str]], subprocess.CompletedProcess[str]]


def _default_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


def _default_sim_dir() -> Path:
    return Path(__file__).resolve().parents[2]


def parse_cpuset(spec: str) -> set[int]:
    """Expand a Linux cpuset specification (e.g. '2-5' or '2,4-6') to a set of core IDs."""
    cleaned = spec.strip()
    if not cleaned or cleaned.lower() == "none":
        return set()
    cores: set[int] = set()
    for part in cleaned.split(","):
        tok = part.strip()
        if not tok:
            raise BenchError(f"invalid empty token in cpuset '{spec}'")
        if "-" in tok:
            lo_s, hi_s = tok.split("-", 1)
            lo, hi = int(lo_s), int(hi_s)
            if lo < 0 or hi < lo:
                raise BenchError(f"invalid cpuset range '{tok}' in '{spec}'")
            cores.update(range(lo, hi + 1))
        else:
            val = int(tok)
            if val < 0:
                raise BenchError(f"negative CPU index '{tok}' in '{spec}'")
            cores.add(val)
    return cores


def format_cpu_range(lo: int, hi: int) -> str:
    if lo < 0 or hi < lo:
        raise BenchError(f"invalid CPU range {lo}..{hi}")
    return f"{lo}" if lo == hi else f"{lo}-{hi}"


def partition_cpus(
    n_slots: int,
    total_cpus: int,
    headroom_cpus: Optional[int] = None,
    cpus_per_slot: Optional[int] = None,
) -> tuple[str, list[str]]:
    """Reserve host headroom cores and return disjoint --cpuset-cpus slices per slot."""
    if n_slots < 1 or n_slots > MAX_SLOTS:
        raise BenchError(f"slots must be in 1..{MAX_SLOTS} (got {n_slots})")
    if total_cpus < 1:
        raise BenchError(f"total_cpus must be >= 1 (got {total_cpus})")

    if headroom_cpus is None:
        headroom = 2 if total_cpus >= n_slots + 2 else (1 if total_cpus >= n_slots + 1 else 0)
    else:
        headroom = headroom_cpus
    if headroom < 0:
        raise BenchError(f"headroom_cpus must be >= 0 (got {headroom})")

    available = total_cpus - headroom
    if available < n_slots:
        raise BenchError(
            f"not enough CPUs for {n_slots} slots after reserving {headroom} headroom cores "
            f"(total_cpus={total_cpus}, available={available})"
        )

    per_slot = available // n_slots if cpus_per_slot is None else cpus_per_slot
    if per_slot < 1:
        raise BenchError(f"cpus_per_slot must be >= 1 (got {per_slot})")
    if headroom + n_slots * per_slot > total_cpus:
        raise BenchError(
            f"requested {n_slots} slots * {per_slot} CPUs + {headroom} headroom "
            f"exceeds total_cpus={total_cpus}"
        )

    host_headroom_spec = format_cpu_range(0, headroom - 1) if headroom > 0 else "none"
    slices: list[str] = []
    for slot in range(n_slots):
        lo = headroom + slot * per_slot
        hi = lo + per_slot - 1
        slices.append(format_cpu_range(lo, hi))
    return host_headroom_spec, slices


def allocate_slot_ports(
    slot: int,
    *,
    web_port_base: int = DEFAULT_WEB_PORT_BASE,
    fms_port_base: int = DEFAULT_FMS_PORT_BASE,
    zenoh_port_base: int = DEFAULT_ZENOH_PORT_BASE,
    gazebo_port_base: int = DEFAULT_GAZEBO_PORT_BASE,
) -> dict[str, int]:
    """Allocate a complete disjoint port block for one simulation slot."""
    if slot < 0 or slot >= MAX_SLOTS:
        raise BenchError(f"slot index must be in 0..{MAX_SLOTS - 1} (got {slot})")
    shift = slot * PORT_STRIDE
    ports: dict[str, int] = {name: base + shift for name, base in GZS1_BASE_PORTS.items()}
    ports["web"] = web_port_base + shift
    ports["fms"] = fms_port_base + shift
    ports["zenoh_router"] = zenoh_port_base + slot * AUX_PORT_STRIDE
    ports["gazebo_transport"] = gazebo_port_base + slot * AUX_PORT_STRIDE
    for pname, port in ports.items():
        if port < 1024 or port > 65535:
            raise BenchError(f"allocated port {pname}={port} for slot {slot} outside 1024..65535")
    return ports


def render_slot_zenoh_config(zenoh_router_port: int) -> str:
    """Render an isolated loopback-only Zenoh session config JSON5 for a slot."""
    payload = {
        "mode": "client",
        "connect": {"endpoints": [f"tcp/127.0.0.1:{zenoh_router_port}"]},
        "scouting": {
            "multicast": {"enabled": False},
            "gossip": {"enabled": False},
        },
    }
    return json.dumps(payload, indent=2) + "\n"


@dataclass(frozen=True)
class SlotPlan:
    slot: int
    run_id: str
    cpuset_cpus: str
    ros_domain_id: int
    zenoh_config: str
    network_mode: str
    seed: int
    ports: dict[str, int]
    active_host_relay_ports: list[int]
    ready_file: str
    log_file: str
    docker_isolation_args: list[str]
    env: dict[str, str]
    command: list[str]


@dataclass(frozen=True)
class BenchPlan:
    sim_dir: str
    image: str
    world: str
    robot: str
    gpu: str
    n_slots: int
    total_cpus: int
    headroom_cpus: int
    host_headroom_cpuset: str
    duration_s: float
    min_sim_s: float
    rtf_threshold: float
    startup_timeout_s: float
    run_dir: str
    slots: list[SlotPlan]


def build_bench_plan(
    *,
    n_slots: int,
    sim_dir: Path,
    image: str,
    world: str,
    robot: str,
    gpu: str = "nvidia",
    realism: str = "standard",
    total_cpus: Optional[int] = None,
    headroom_cpus: Optional[int] = None,
    cpus_per_slot: Optional[int] = None,
    duration_s: float = 20.0,
    min_sim_s: float = DEFAULT_MIN_SIM_S,
    rtf_threshold: float = DEFAULT_RTF_THRESHOLD,
    startup_timeout_s: float = 60.0,
    seed_base: int = DEFAULT_SEED_BASE,
    ros_domain_base: int = DEFAULT_ROS_DOMAIN_BASE,
    web_port_base: int = DEFAULT_WEB_PORT_BASE,
    fms_port_base: int = DEFAULT_FMS_PORT_BASE,
    zenoh_port_base: int = DEFAULT_ZENOH_PORT_BASE,
    gazebo_port_base: int = DEFAULT_GAZEBO_PORT_BASE,
    can_lift_deck: bool = True,
    enable_depth: bool = False,
    enable_gpu_depth: bool = False,
    enable_sim_clock: bool = True,
    enable_arm: bool = False,
    enable_gripper: bool = False,
    enable_cameras: bool = False,
    expose_ground_truth: bool = False,
    run_dir: Optional[str] = None,
) -> BenchPlan:
    """Build and validate a complete, deterministic multi-slot execution plan."""
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise BenchError(f"duration_s must be finite and > 0 (got {duration_s})")
    if not math.isfinite(min_sim_s) or min_sim_s < 0.0:
        raise BenchError(f"min_sim_s must be finite and >= 0 (got {min_sim_s})")
    if not math.isfinite(rtf_threshold) or rtf_threshold <= 0.0 or rtf_threshold > 2.0:
        raise BenchError(f"rtf_threshold must be in (0, 2.0] (got {rtf_threshold})")
    if not math.isfinite(startup_timeout_s) or startup_timeout_s <= 0.0:
        raise BenchError(f"startup_timeout_s must be finite and > 0 (got {startup_timeout_s})")
    if not image.strip():
        raise BenchError("image cannot be empty")
    if not world.strip():
        raise BenchError("world cannot be empty")
    if not robot.strip():
        raise BenchError("robot cannot be empty")

    resolved_total_cpus = total_cpus if total_cpus is not None else (os.cpu_count() or 16)
    host_headroom_cpuset, cpu_slices = partition_cpus(
        n_slots=n_slots,
        total_cpus=resolved_total_cpus,
        headroom_cpus=headroom_cpus,
        cpus_per_slot=cpus_per_slot,
    )
    resolved_headroom = len(parse_cpuset(host_headroom_cpuset))
    effective_run_dir = run_dir or f"/tmp/multislot_bench_{n_slots}slots"

    slot_plans: list[SlotPlan] = []
    for slot in range(n_slots):
        ros_domain_id = ros_domain_base + slot
        if ros_domain_id < 0 or ros_domain_id > 101:
            raise BenchError(f"ros_domain_id {ros_domain_id} for slot {slot} outside 0..101")
        ports = allocate_slot_ports(
            slot,
            web_port_base=web_port_base,
            fms_port_base=fms_port_base,
            zenoh_port_base=zenoh_port_base,
            gazebo_port_base=gazebo_port_base,
        )
        active_keys = ["motor_wheel_state", "motor_wheel_cmd", "lidar_0", "lidar_1", "imu"]
        if enable_depth or enable_gpu_depth:
            active_keys.extend(["depth_0", "depth_1"])
        if enable_sim_clock:
            active_keys.extend(["bridge_sim_clock", "clock_sync"])
        if enable_arm:
            active_keys.extend(["arm_state", "arm_cmd"])
        if enable_gripper:
            active_keys.extend(["gripper_state", "gripper_cmd"])
        if enable_cameras:
            active_keys.extend(["camera_0", "camera_1", "camera_control"])
        if expose_ground_truth:
            active_keys.append("ground_truth")
        if can_lift_deck:
            active_keys.append("web")
        active_relay_ports = sorted(ports[k] for k in active_keys)

        slot_dir = os.path.join(effective_run_dir, f"slot_{slot}")
        ready_file = os.path.join(slot_dir, "slot.ready")
        log_file = os.path.join(slot_dir, "slot.log")
        zenoh_config = os.path.join(slot_dir, "zenoh_session.json5")
        run_id = f"msbench_s{slot}_{seed_base + slot}"

        cmd: list[str] = [
            "bash",
            str(sim_dir / "scripts" / "run_gazebo_sim.sh"),
            "--headless",
            "--transport",
            "gzs1",
            "--gpu",
            gpu,
            "--realism",
            realism,
            "--robot",
            robot,
            "--world",
            world,
            "--seed",
            str(seed_base + slot),
            "--slot",
            str(slot),
            "--cpuset-cpus",
            cpu_slices[slot],
            "--run-id",
            run_id,
            "--image",
            image,
            "--timeout-s",
            f"{startup_timeout_s:g}",
            "--ready-file",
            ready_file,
        ]
        if can_lift_deck:
            cmd.extend(["--can-lift-deck", "--web-relay-port", str(ports["web"])])
        if enable_depth or enable_gpu_depth:
            cmd.append("--enable-depth")
        if enable_gpu_depth:
            cmd.append("--enable-gpu-depth")
        if enable_sim_clock:
            cmd.append("--enable-sim-clock")
        if enable_arm:
            cmd.append("--enable-arm")
        if enable_gripper:
            cmd.append("--enable-gripper")
        if enable_cameras:
            cmd.append("--enable-cameras")
        if expose_ground_truth:
            cmd.append("--expose-ground-truth")

        slot_env = {
            "ROS_DOMAIN_ID": str(ros_domain_id),
            "ZENOH_CONFIG": zenoh_config,
            "ZENOH_SESSION_CONFIG_URI": zenoh_config,
            "GAZEBO_SIM_FMS_PORT": str(ports["fms"]),
        }
        docker_iso = ["--network=none", "--cpuset-cpus", cpu_slices[slot]]
        slot_plans.append(
            SlotPlan(
                slot=slot,
                run_id=run_id,
                cpuset_cpus=cpu_slices[slot],
                ros_domain_id=ros_domain_id,
                zenoh_config=zenoh_config,
                network_mode="none",
                seed=seed_base + slot,
                ports=ports,
                active_host_relay_ports=active_relay_ports,
                ready_file=ready_file,
                log_file=log_file,
                docker_isolation_args=docker_iso,
                env=slot_env,
                command=cmd,
            )
        )

    plan = BenchPlan(
        sim_dir=str(sim_dir),
        image=image,
        world=world,
        robot=robot,
        gpu=gpu,
        n_slots=n_slots,
        total_cpus=resolved_total_cpus,
        headroom_cpus=resolved_headroom,
        host_headroom_cpuset=host_headroom_cpuset,
        duration_s=duration_s,
        min_sim_s=min_sim_s,
        rtf_threshold=rtf_threshold,
        startup_timeout_s=startup_timeout_s,
        run_dir=effective_run_dir,
        slots=slot_plans,
    )
    validate_bench_plan(plan)
    return plan


def validate_bench_plan(plan: BenchPlan) -> None:
    """Assert CPU, port, ROS_DOMAIN_ID, ZENOH_CONFIG, and network isolation invariants."""
    seen_cpus: set[int] = set(parse_cpuset(plan.host_headroom_cpuset))
    seen_ports: dict[int, str] = {}
    seen_domains: set[int] = set()
    seen_zenoh: set[str] = set()

    for sp in plan.slots:
        if sp.network_mode != "none":
            raise BenchError(f"slot {sp.slot} must enforce network_mode='none'")
        cores = parse_cpuset(sp.cpuset_cpus)
        if not cores:
            raise BenchError(f"slot {sp.slot} has empty cpuset")
        if any(c >= plan.total_cpus for c in cores):
            raise BenchError(f"slot {sp.slot} cpuset {sp.cpuset_cpus} exceeds total_cpus={plan.total_cpus}")
        overlap = seen_cpus & cores
        if overlap:
            raise BenchError(f"slot {sp.slot} CPU overlap on cores {sorted(overlap)}")
        seen_cpus.update(cores)

        if sp.ros_domain_id in seen_domains:
            raise BenchError(f"duplicate ROS_DOMAIN_ID {sp.ros_domain_id}")
        seen_domains.add(sp.ros_domain_id)

        if sp.zenoh_config in seen_zenoh:
            raise BenchError(f"duplicate ZENOH_CONFIG '{sp.zenoh_config}'")
        seen_zenoh.add(sp.zenoh_config)

        for role, port in sp.ports.items():
            label = f"slot_{sp.slot}.{role}"
            if port in seen_ports:
                raise BenchError(f"port collision on {port}: {seen_ports[port]} vs {label}")
            seen_ports[port] = label


class OwnedContainerTracker:
    """Strict cleanup tracker that ONLY ever stops/removes container IDs it created.

    NEVER runs wildcard docker commands, NEVER queries docker ps, and NEVER
    touches any unrelated container.
    """

    def __init__(self, docker_runner: RunnerFn = _default_runner) -> None:
        self._docker_runner = docker_runner
        self._lock = threading.RLock()
        self._owned_containers: list[str] = []
        self._owned_procs: list[Any] = []
        self._cleanup_dirs: list[Path] = []
        self._handlers_installed = False
        self._prev_sigint: Any = None
        self._prev_sigterm: Any = None

    @property
    def owned_containers(self) -> list[str]:
        with self._lock:
            return list(self._owned_containers)

    def register_container(self, cid: str) -> str:
        """Record an exact Docker hex container ID created by this runner."""
        cleaned = cid.strip()
        if not CONTAINER_ID_RE.match(cleaned):
            raise BenchError(
                f"refusing to register non-container-ID '{cid}' "
                "(only exact 12..64 lowercase hex Docker container IDs are permitted)"
            )
        with self._lock:
            if cleaned not in self._owned_containers:
                self._owned_containers.append(cleaned)
        return cleaned

    def register_process(self, proc: Any) -> None:
        with self._lock:
            self._owned_procs.append(proc)

    def register_temp_dir(self, path: Path) -> None:
        with self._lock:
            self._cleanup_dirs.append(path)

    def cleanup_owned(self) -> list[str]:
        """Stop owned child processes and run `docker rm -f <exact_cid>` for owned IDs ONLY."""
        with self._lock:
            procs = list(self._owned_procs)
            self._owned_procs.clear()
            cids = list(self._owned_containers)
            self._owned_containers.clear()
            dirs = list(self._cleanup_dirs)
            self._cleanup_dirs.clear()

        for proc in procs:
            try:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGTERM)
            except Exception:
                pass
        for proc in procs:
            try:
                if proc.poll() is None:
                    proc.wait(timeout=15)
            except Exception:
                try:
                    proc.kill()
                    proc.wait(timeout=5)
                except Exception:
                    pass

        removed: list[str] = []
        for cid in cids:
            if not CONTAINER_ID_RE.match(cid):
                continue
            self._docker_runner(["docker", "rm", "-f", cid])
            removed.append(cid)

        for d in dirs:
            _remove_dir_tree(d)
        return removed

    def install_handlers(self) -> None:
        if self._handlers_installed:
            return
        atexit.register(self.cleanup_owned)
        if threading.current_thread() is threading.main_thread():
            self._prev_sigint = signal.getsignal(signal.SIGINT)
            self._prev_sigterm = signal.getsignal(signal.SIGTERM)
            signal.signal(signal.SIGINT, self._on_signal)
            signal.signal(signal.SIGTERM, self._on_signal)
        self._handlers_installed = True

    def uninstall_handlers(self) -> None:
        if not self._handlers_installed:
            return
        atexit.unregister(self.cleanup_owned)
        if threading.current_thread() is threading.main_thread():
            if self._prev_sigint is not None:
                signal.signal(signal.SIGINT, self._prev_sigint)
            if self._prev_sigterm is not None:
                signal.signal(signal.SIGTERM, self._prev_sigterm)
        self._handlers_installed = False

    def _on_signal(self, signum: int, _frame: Any) -> None:
        self.cleanup_owned()
        raise SystemExit(128 + signum)


def _remove_dir_tree(root: Path) -> None:
    if not root.exists():
        return
    for entry in sorted(root.rglob("*"), reverse=True):
        try:
            if entry.is_dir():
                entry.rmdir()
            else:
                entry.unlink()
        except Exception:
            pass
    try:
        root.rmdir()
    except Exception:
        pass


def compute_rtf_metrics(
    samples: Sequence[tuple[float, float]],
    *,
    min_sim_s: float = DEFAULT_MIN_SIM_S,
    rtf_threshold: float = DEFAULT_RTF_THRESHOLD,
) -> dict[str, Any]:
    """Compute passive 1-second rolling RTF metrics (min_1s_rtf, med_1s_rtf, rtf_valid)."""
    active = [
        (float(w), float(s))
        for (w, s) in samples
        if math.isfinite(w) and math.isfinite(s) and s >= min_sim_s
    ]
    if len(active) < 2:
        return {
            "samples": len(active),
            "windows": 0,
            "min_1s_rtf": None,
            "med_1s_rtf": None,
            "overall_rtf": None,
            "dips_below_threshold": 0,
            "rtf_threshold": rtf_threshold,
            "rtf_valid": False,
        }

    window_rtfs: list[float] = []
    dips = 0
    j = 0
    for i in range(len(active)):
        while j < i and (active[i][0] - active[j][0]) >= 1.0:
            wall_dt = active[i][0] - active[j][0]
            sim_dt = active[i][1] - active[j][1]
            if wall_dt <= 1.25 and sim_dt >= 0.0:
                rtf = sim_dt / wall_dt
                window_rtfs.append(rtf)
                if rtf < rtf_threshold:
                    dips += 1
            j += 1

    total_wall = active[-1][0] - active[0][0]
    total_sim = active[-1][1] - active[0][1]
    overall_rtf = round(total_sim / total_wall, 4) if total_wall > 1e-6 and total_sim >= 0.0 else None

    min_rtf = round(min(window_rtfs), 4) if window_rtfs else None
    med_rtf = round(statistics.median(window_rtfs), 4) if window_rtfs else None
    rtf_valid = bool(min_rtf is not None and min_rtf >= rtf_threshold)
    return {
        "samples": len(active),
        "windows": len(window_rtfs),
        "min_1s_rtf": min_rtf,
        "med_1s_rtf": med_rtf,
        "overall_rtf": overall_rtf,
        "dips_below_threshold": dips,
        "rtf_threshold": rtf_threshold,
        "rtf_valid": rtf_valid,
    }


def parse_ready_file(path: Path) -> dict[str, str]:
    txt = path.read_text(encoding="utf-8").strip()
    parsed: dict[str, str] = {}
    for tok in txt.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            parsed[k] = v
    return parsed


def _default_clock_monitor(cid: str, samples: list[tuple[float, float]], stop_ev: threading.Event) -> None:
    cmd = [
        "docker",
        "exec",
        cid,
        "/usr/local/bin/gazebo_sim_entrypoint.sh",
        "bash",
        "-c",
        "stdbuf -oL gz topic -e -t /clock",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    sec: Optional[int] = None
    nsec = 0
    in_sim = False
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            if stop_ev.is_set():
                break
            s = line.strip()
            if s.startswith("sim {"):
                in_sim = True
                sec = 0
                nsec = 0
            elif in_sim and s.startswith("sec:"):
                sec = int(s.split(":", 1)[1].strip())
            elif in_sim and s.startswith("nsec:"):
                nsec = int(s.split(":", 1)[1].strip())
            elif in_sim and s == "}":
                in_sim = False
                if sec is not None:
                    samples.append((time.monotonic(), float(sec) + float(nsec) * 1e-9))
    finally:
        try:
            proc.terminate()
            proc.wait(timeout=2)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass


def run_benchmark(
    plan: BenchPlan,
    *,
    dry_run: bool = False,
    docker_runner: RunnerFn = _default_runner,
    popen_factory: Callable[..., Any] = subprocess.Popen,
    clock_monitor_fn: Callable[[str, list[tuple[float, float]], threading.Event], None] = _default_clock_monitor,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Execute the planned multi-slot benchmark (or return plan without Docker in --dry-run)."""
    validate_bench_plan(plan)
    if dry_run:
        return {
            "dry_run": True,
            "plan": asdict(plan),
            "all_slots_rtf_valid": None,
            "slots": {f"slot_{sp.slot}": asdict(sp) for sp in plan.slots},
        }

    run_root = Path(tempfile.mkdtemp(prefix=f"multislot_bench_{plan.n_slots}_"))
    tracker = OwnedContainerTracker(docker_runner=docker_runner)
    tracker.register_temp_dir(run_root)
    tracker.install_handlers()

    launched: list[tuple[SlotPlan, Any, Path, Path]] = []
    slot_cids: dict[int, str] = {}
    ready_meta: dict[int, dict[str, str]] = {}
    monitors: list[tuple[SlotPlan, list[tuple[float, float]], threading.Event, threading.Thread]] = []

    try:
        for sp in plan.slots:
            slot_dir = run_root / f"slot_{sp.slot}"
            slot_dir.mkdir(parents=True, exist_ok=True)
            ready_f = slot_dir / "slot.ready"
            log_f = slot_dir / "slot.log"
            zenoh_f = slot_dir / "zenoh_session.json5"
            zenoh_f.write_text(render_slot_zenoh_config(sp.ports["zenoh_router"]), encoding="utf-8")

            cmd = [str(ready_f) if tok == sp.ready_file else tok for tok in sp.command]
            env = dict(os.environ)
            env.update(sp.env)
            env["ZENOH_CONFIG"] = str(zenoh_f)
            env["ZENOH_SESSION_CONFIG_URI"] = str(zenoh_f)

            fh = log_f.open("w", encoding="utf-8")
            try:
                proc = popen_factory(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env)
            finally:
                fh.close()
            tracker.register_process(proc)
            launched.append((sp, proc, ready_f, log_f))

        deadline = time.monotonic() + plan.startup_timeout_s + 15.0
        for sp, proc, ready_f, log_f in launched:
            while time.monotonic() < deadline:
                if ready_f.is_file():
                    meta = parse_ready_file(ready_f)
                    cid = tracker.register_container(meta.get("container_id", ""))
                    ready_meta[sp.slot] = meta
                    slot_cids[sp.slot] = cid
                    break
                if proc.poll() is not None:
                    tail = log_f.read_text(encoding="utf-8", errors="replace")[-1200:] if log_f.is_file() else ""
                    raise RuntimeError(f"slot {sp.slot} exited early (rc={proc.returncode}): {tail}")
                sleep_fn(0.2)
            if sp.slot not in slot_cids:
                raise TimeoutError(f"slot {sp.slot} did not become READY before timeout")

        for sp in plan.slots:
            samples: list[tuple[float, float]] = []
            stop_ev = threading.Event()
            th = threading.Thread(
                target=clock_monitor_fn,
                args=(slot_cids[sp.slot], samples, stop_ev),
                daemon=True,
            )
            th.start()
            monitors.append((sp, samples, stop_ev, th))

        sleep_fn(plan.duration_s)

        gpu_snap = ""
        try:
            gproc = docker_runner(
                ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader"]
            )
            if gproc.returncode == 0:
                gpu_snap = gproc.stdout.strip()
        except Exception:
            gpu_snap = ""
        load_avg = os.getloadavg() if hasattr(os, "getloadavg") else (0.0, 0.0, 0.0)

        slot_results: dict[str, Any] = {}
        for sp, samples, stop_ev, th in monitors:
            stop_ev.set()
            th.join(timeout=3.0)
            metrics = compute_rtf_metrics(
                samples, min_sim_s=plan.min_sim_s, rtf_threshold=plan.rtf_threshold
            )
            metrics["slot"] = sp.slot
            metrics["cpuset_cpus"] = sp.cpuset_cpus
            metrics["ros_domain_id"] = sp.ros_domain_id
            metrics["network_mode"] = sp.network_mode
            metrics["container_id"] = slot_cids[sp.slot][:12]
            metrics["ports"] = sp.ports
            metrics["host_ports"] = ready_meta[sp.slot].get("host_ports", "")
            slot_results[f"slot_{sp.slot}"] = metrics

        mins = [v["min_1s_rtf"] for v in slot_results.values() if v["min_1s_rtf"] is not None]
        meds = [v["med_1s_rtf"] for v in slot_results.values() if v["med_1s_rtf"] is not None]
        all_valid = bool(slot_results) and all(v["rtf_valid"] for v in slot_results.values())
        return {
            "dry_run": False,
            "plan": asdict(plan),
            "gpu_snapshot": gpu_snap,
            "load_avg_1m": round(load_avg[0], 2),
            "min_1s_rtf_across_all_slots": min(mins) if mins else None,
            "med_1s_rtf_across_all_slots": round(statistics.median(meds), 4) if meds else None,
            "all_slots_rtf_valid": all_valid,
            "slots": slot_results,
        }
    finally:
        tracker.cleanup_owned()
        tracker.uninstall_handlers()


def render_markdown_report(result: dict[str, Any]) -> str:
    """Render a clean Markdown summary table for either dry-run or live benchmark results."""
    plan = result["plan"]
    lines: list[str] = [
        f"# Multi-Slot Gazebo Simulation Benchmark ({'DRY RUN' if result.get('dry_run') else 'LIVE'})",
        "",
        f"- **Slots:** `{plan['n_slots']}` | **Robot:** `{plan['robot']}` | **World:** `{plan['world']}` | **Image:** `{plan['image']}`",
        f"- **CPUs:** `{plan['total_cpus']}` total, `{plan['headroom_cpus']}` host headroom (`{plan['host_headroom_cpuset']}`)",
        f"- **Duration:** `{plan['duration_s']}s` | **RTF Threshold:** `>= {plan['rtf_threshold']:.2f}` | **Network Isolation:** `--network=none`",
    ]
    if not result.get("dry_run"):
        lines.append(
            f"- **Aggregate:** `min_1s_rtf={result.get('min_1s_rtf_across_all_slots')}` | "
            f"`med_1s_rtf={result.get('med_1s_rtf_across_all_slots')}` | "
            f"`all_slots_rtf_valid={result.get('all_slots_rtf_valid')}`"
        )
        if result.get("gpu_snapshot"):
            lines.append(f"- **GPU Snapshot:** `{result['gpu_snapshot']}`")
    lines.append("")

    if result.get("dry_run"):
        lines.append("| Slot | CPUs | ROS Domain | Network | Bridge/Motor | LiDAR/IMU | Web | FMS | Zenoh | GZ |")
        lines.append("|---:|---|---:|---|---|---|---|---|---|---|")
        for sp in plan["slots"]:
            p = sp["ports"]
            lines.append(
                f"| {sp['slot']} | `{sp['cpuset_cpus']}` | {sp['ros_domain_id']} | `{sp['network_mode']}` "
                f"| {p['motor_wheel_state']}-{p['motor_wheel_cmd']} | {p['lidar_0']}/{p['imu']} "
                f"| {p['web']} | {p['fms']} | {p['zenoh_router']} | {p['gazebo_transport']} |"
            )
        lines.append("")
        lines.append("## Planned Commands")
        for sp in plan["slots"]:
            cmd_str = " ".join(shlex.quote(tok) for tok in sp["command"])
            lines.append(f"- **slot_{sp['slot']}** (`ZENOH_CONFIG={sp['zenoh_config']}`): `{cmd_str}`")
    else:
        lines.append("| Slot | CPUs | ROS Domain | Container | min_1s_rtf | med_1s_rtf | overall_rtf | rtf_valid |")
        lines.append("|---:|---|---:|---|---:|---:|---:|---|")
        for key in sorted(result["slots"].keys()):
            st = result["slots"][key]
            lines.append(
                f"| {st['slot']} | `{st['cpuset_cpus']}` | {st['ros_domain_id']} | `{st['container_id']}` "
                f"| {st['min_1s_rtf']} | {st['med_1s_rtf']} | {st['overall_rtf']} | `{st['rtf_valid']}` |"
            )
    return "\n".join(lines) + "\n"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="run_multislot_bench.py",
        description=(
            "Run N parallel isolated Gazebo simulation slots with disjoint CPU cores, "
            "disjoint port blocks, strict owned-container cleanup, and passive RTF reporting."
        ),
    )
    parser.add_argument("--slots", type=int, default=4, help=f"Number of parallel slots (1..{MAX_SLOTS}).")
    parser.add_argument("--sim-dir", default=str(_default_sim_dir()), help="Path to robot-gz-sim repository.")
    parser.add_argument("--image", default="gazebo_sim:local", help="Simulator Docker image tag.")
    parser.add_argument("--world", default="rolltainer/rolltainer_real_measured_1350x490.sdf", help="World SDF.")
    parser.add_argument("--robot", default="lifter_amr", help="Built-in robot model stem.")
    parser.add_argument("--gpu", choices=("auto", "nvidia", "cpu"), default="nvidia", help="GPU selection.")
    parser.add_argument("--total-cpus", type=int, default=None, help="Override detected host CPU thread count.")
    parser.add_argument("--headroom-cpus", type=int, default=None, help="CPU cores reserved for host OS.")
    parser.add_argument("--cpus-per-slot", type=int, default=None, help="Explicit CPU core count per slot.")
    parser.add_argument("--realism", default="standard", help="Explicit realism preset per slot (default: standard).")
    parser.add_argument("--duration-s", type=float, default=20.0, help="Measurement window duration in seconds.")
    parser.add_argument("--min-sim-s", type=float, default=DEFAULT_MIN_SIM_S, help="Warmup sim seconds to skip.")
    parser.add_argument("--rtf-threshold", type=float, default=DEFAULT_RTF_THRESHOLD, help="Min 1 s RTF pass threshold.")
    parser.add_argument("--startup-timeout-s", type=float, default=60.0, help="Per-slot startup timeout in seconds.")
    parser.add_argument("--seed-base", type=int, default=DEFAULT_SEED_BASE, help="Base deterministic RNG seed.")
    parser.add_argument("--ros-domain-base", type=int, default=DEFAULT_ROS_DOMAIN_BASE, help="Base ROS_DOMAIN_ID.")
    parser.add_argument("--web-port-base", type=int, default=DEFAULT_WEB_PORT_BASE, help="Base web relay port.")
    parser.add_argument("--fms-port-base", type=int, default=DEFAULT_FMS_PORT_BASE, help="Base FMS port.")
    parser.add_argument("--zenoh-port-base", type=int, default=DEFAULT_ZENOH_PORT_BASE, help="Base Zenoh router port.")
    parser.add_argument("--gazebo-port-base", type=int, default=DEFAULT_GAZEBO_PORT_BASE, help="Base Gazebo transport port.")
    parser.add_argument("--can-lift-deck", action="store_true", help="Enable CAN lift deck + web relay per slot.")
    parser.add_argument("--enable-depth", action="store_true", help="Enable depth camera relay per slot.")
    parser.add_argument("--enable-gpu-depth", action="store_true", help="Enable GPU stereo depth per slot.")
    parser.add_argument("--no-sim-clock", action="store_true", help="Disable --enable-sim-clock relay.")
    parser.add_argument("--enable-arm", action="store_true", help="Enable arm relay ports.")
    parser.add_argument("--enable-gripper", action="store_true", help="Enable gripper relay ports.")
    parser.add_argument("--enable-cameras", action="store_true", help="Enable RGB/fisheye camera relay ports.")
    parser.add_argument("--expose-ground-truth", action="store_true", help="Expose ground truth relay port.")
    parser.add_argument("--dry-run", action="store_true", help="Emit complete slot plan without invoking Docker.")
    parser.add_argument("--json", action="store_true", help="Print JSON report to stdout instead of Markdown.")
    parser.add_argument("--out-json", default=None, help="Optional path to write JSON report.")
    parser.add_argument("--out-md", default=None, help="Optional path to write Markdown report.")
    return parser


def main(
    argv: Optional[Sequence[str]] = None,
    *,
    docker_runner: RunnerFn = _default_runner,
    popen_factory: Callable[..., Any] = subprocess.Popen,
    clock_monitor_fn: Callable[[str, list[tuple[float, float]], threading.Event], None] = _default_clock_monitor,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> int:
    parser = build_parser()
    args = parser.parse_args(list(sys.argv[1:] if argv is None else argv))
    try:
        plan = build_bench_plan(
            n_slots=args.slots,
            sim_dir=Path(args.sim_dir),
            image=args.image,
            world=args.world,
            robot=args.robot,
            gpu=args.gpu,
            realism=args.realism,
            total_cpus=args.total_cpus,
            headroom_cpus=args.headroom_cpus,
            cpus_per_slot=args.cpus_per_slot,
            duration_s=args.duration_s,
            min_sim_s=args.min_sim_s,
            rtf_threshold=args.rtf_threshold,
            startup_timeout_s=args.startup_timeout_s,
            seed_base=args.seed_base,
            ros_domain_base=args.ros_domain_base,
            web_port_base=args.web_port_base,
            fms_port_base=args.fms_port_base,
            zenoh_port_base=args.zenoh_port_base,
            gazebo_port_base=args.gazebo_port_base,
            can_lift_deck=args.can_lift_deck,
            enable_depth=args.enable_depth,
            enable_gpu_depth=args.enable_gpu_depth,
            enable_sim_clock=not args.no_sim_clock,
            enable_arm=args.enable_arm,
            enable_gripper=args.enable_gripper,
            enable_cameras=args.enable_cameras,
            expose_ground_truth=args.expose_ground_truth,
        )
        result = run_benchmark(
            plan,
            dry_run=args.dry_run,
            docker_runner=docker_runner,
            popen_factory=popen_factory,
            clock_monitor_fn=clock_monitor_fn,
            sleep_fn=sleep_fn,
        )
        md_text = render_markdown_report(result)
        json_text = json.dumps(result, indent=2) + "\n"
        if args.out_json:
            Path(args.out_json).write_text(json_text, encoding="utf-8")
        if args.out_md:
            Path(args.out_md).write_text(md_text, encoding="utf-8")
        if args.json:
            print(json_text, end="")
        else:
            print(md_text, end="")
        if not args.dry_run and not result.get("all_slots_rtf_valid"):
            return 3
        return 0
    except (BenchError, RuntimeError, TimeoutError) as exc:
        print(f"[run_multislot_bench] ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
