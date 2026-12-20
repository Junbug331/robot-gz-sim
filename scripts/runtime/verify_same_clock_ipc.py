#!/usr/bin/env python3
"""Fail-closed same-kernel and same-time-namespace provenance verifier for native ipc:// LiDAR.

Proves that a simulator container and its local receiver (host process or receiver container)
share the exact same Linux kernel boot_id and CLOCK_MONOTONIC time namespace, and that every
qualified LiDAR endpoint is a direct private AF_UNIX socket (rejecting TCP, loopback TCP,
proxies, symlinks, non-socket files, or world-writable directories).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
from typing import Any

_TIME_NS_RE = re.compile(r"^time:\[(\d+)\]$")
_BOOT_ID_RE = re.compile(r"^[0-9a-fA-F-]{16,64}$")
_CONTAINER_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")


@dataclass(frozen=True)
class ClockIdentity:
    label: str
    boot_id: str
    time_ns: str
    monotonic_offset: tuple[int, int] | None


def parse_timens_monotonic_offset(text: str) -> tuple[int, int] | None:
    """Return (sec, nsec) offset for CLOCK_MONOTONIC from /proc/self/timens_offsets, or None."""
    for raw_line in text.splitlines():
        parts = raw_line.strip().split()
        if len(parts) >= 3 and parts[0] == "monotonic":
            try:
                return (int(parts[1]), int(parts[2]))
            except ValueError:
                return None
    return None


def read_local_clock_identity(label: str = "host") -> ClockIdentity:
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(encoding="utf-8").strip()
    time_ns = os.readlink("/proc/self/ns/time").strip()
    timens_path = Path("/proc/self/timens_offsets")
    mono_off: tuple[int, int] | None = None
    if timens_path.is_file():
        try:
            mono_off = parse_timens_monotonic_offset(timens_path.read_text(encoding="utf-8"))
        except OSError:
            mono_off = None
    return ClockIdentity(label=label, boot_id=boot_id, time_ns=time_ns, monotonic_offset=mono_off)


def read_container_clock_identity(container: str, *, label: str, timeout_s: float = 5.0) -> ClockIdentity:
    if not _CONTAINER_RE.match(container):
        raise ValueError(f"invalid container identifier {container!r}")
    probe_sh = (
        'printf "BOOT_ID=%s\\n" "$(cat /proc/sys/kernel/random/boot_id 2>/dev/null || true)"; '
        'printf "TIME_NS=%s\\n" "$(readlink /proc/self/ns/time 2>/dev/null || true)"; '
        'if [ -r /proc/self/timens_offsets ]; then '
        '  awk \'$1=="monotonic"{printf "MONO_OFF=%s %s\\n",$2,$3}\' /proc/self/timens_offsets; '
        'else printf "MONO_OFF=UNREADABLE\\n"; fi'
    )
    proc = subprocess.run(
        ["docker", "exec", container, "sh", "-c", probe_sh],
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout).strip()
        raise RuntimeError(f"docker exec {container} failed (rc={proc.returncode}): {err}")
    kv: dict[str, str] = {}
    for line in proc.stdout.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            kv[k.strip()] = v.strip()
    boot_id = kv.get("BOOT_ID", "")
    time_ns = kv.get("TIME_NS", "")
    mono_raw = kv.get("MONO_OFF", "")
    mono_off: tuple[int, int] | None = None
    if mono_raw and mono_raw != "UNREADABLE":
        parts = mono_raw.split()
        if len(parts) == 2:
            try:
                mono_off = (int(parts[0]), int(parts[1]))
            except ValueError:
                mono_off = None
    return ClockIdentity(label=label, boot_id=boot_id, time_ns=time_ns, monotonic_offset=mono_off)


def validate_native_ipc_endpoint(endpoint: str) -> tuple[bool, str, dict[str, Any]]:
    """Validate that endpoint is a direct private AF_UNIX ipc:// socket (never TCP or proxy)."""
    meta: dict[str, Any] = {"endpoint": endpoint}
    if not isinstance(endpoint, str) or not endpoint.startswith("ipc://"):
        return False, f"endpoint {endpoint!r} is not a native ipc:// endpoint (TCP/loopback/proxy refused)", meta
    raw_path = endpoint[len("ipc://") :]
    if not raw_path or not raw_path.startswith("/") or raw_path.endswith("/"):
        return False, f"ipc endpoint {endpoint!r} must use an absolute socket file path", meta
    if len(raw_path) >= 104:
        return False, f"ipc socket path {raw_path!r} exceeds AF_UNIX sun_path safety limit", meta
    if any(ord(ch) <= 0x20 or ord(ch) == 0x7F for ch in raw_path):
        return False, f"ipc socket path {raw_path!r} contains whitespace or control characters", meta
    if ".." in Path(raw_path).parts:
        return False, f"ipc socket path {raw_path!r} must not contain '..' segments", meta

    sock_path = Path(raw_path)
    parent_path = sock_path.parent
    try:
        parent_st = os.lstat(parent_path)
    except OSError as exc:
        return False, f"parent directory {parent_path} unreadable: {exc}", meta
    if stat.S_ISLNK(parent_st.st_mode) or not stat.S_ISDIR(parent_st.st_mode):
        return False, f"parent path {parent_path} must be a real directory (not symlink)", meta
    if (parent_st.st_mode & 0o002) != 0:
        return False, f"parent directory {parent_path} is world-writable (mode={oct(parent_st.st_mode & 0o777)})", meta

    try:
        sock_st = os.lstat(sock_path)
    except OSError as exc:
        return False, f"ipc socket {sock_path} not present: {exc}", meta
    if stat.S_ISLNK(sock_st.st_mode):
        return False, f"ipc socket {sock_path} must not be a symlink", meta
    if not stat.S_ISSOCK(sock_st.st_mode):
        return False, f"ipc path {sock_path} is not an AF_UNIX socket", meta

    meta.update(
        {
            "path": str(sock_path),
            "inode": int(sock_st.st_ino),
            "dev": int(sock_st.st_dev),
            "mode_octal": oct(sock_st.st_mode & 0o777),
            "parent_mode_octal": oct(parent_st.st_mode & 0o777),
        }
    )
    return True, "", meta


def verify_same_clock_and_ipc(
    sim_id: ClockIdentity,
    peer_id: ClockIdentity,
    ipc_endpoints: list[str],
    *,
    require_same_time_ns_inode: bool = False,
) -> tuple[bool, dict[str, Any], list[str]]:
    errors: list[str] = []
    if not _BOOT_ID_RE.match(sim_id.boot_id):
        errors.append(f"{sim_id.label} missing/invalid kernel boot_id: {sim_id.boot_id!r}")
    if not _BOOT_ID_RE.match(peer_id.boot_id):
        errors.append(f"{peer_id.label} missing/invalid kernel boot_id: {peer_id.boot_id!r}")
    if sim_id.boot_id and peer_id.boot_id and sim_id.boot_id != peer_id.boot_id:
        errors.append(f"kernel boot_id mismatch: {sim_id.label}={sim_id.boot_id} != {peer_id.label}={peer_id.boot_id}")

    if not _TIME_NS_RE.match(sim_id.time_ns):
        errors.append(f"{sim_id.label} missing/invalid /proc/self/ns/time: {sim_id.time_ns!r}")
    if not _TIME_NS_RE.match(peer_id.time_ns):
        errors.append(f"{peer_id.label} missing/invalid /proc/self/ns/time: {peer_id.time_ns!r}")

    clock_proof = ""
    if _TIME_NS_RE.match(sim_id.time_ns) and _TIME_NS_RE.match(peer_id.time_ns):
        if sim_id.time_ns == peer_id.time_ns:
            clock_proof = "same_time_ns"
            if sim_id.monotonic_offset is not None and sim_id.monotonic_offset != (0, 0):
                errors.append(f"{sim_id.label} non-zero timens monotonic offset: {sim_id.monotonic_offset!r}")
            if peer_id.monotonic_offset is not None and peer_id.monotonic_offset != (0, 0):
                errors.append(f"{peer_id.label} non-zero timens monotonic offset: {peer_id.monotonic_offset!r}")
        elif require_same_time_ns_inode:
            errors.append(f"time namespace mismatch: {sim_id.label}={sim_id.time_ns} != {peer_id.label}={peer_id.time_ns}")
        else:
            # Docker 29+ / runc creates a per-container CLONE_NEWTIME namespace whose immutable
            # /proc/self/timens_offsets is 'monotonic 0 0'. On the same kernel (boot_id match),
            # explicitly proven 'monotonic 0 0' on both sides proves identical CLOCK_MONOTONIC.
            if sim_id.monotonic_offset == (0, 0) and peer_id.monotonic_offset == (0, 0):
                clock_proof = "zero_timens_offsets"
            else:
                errors.append(
                    f"time namespace mismatch without proven zero monotonic offset: "
                    f"{sim_id.label}={sim_id.time_ns}(off={sim_id.monotonic_offset}) != "
                    f"{peer_id.label}={peer_id.time_ns}(off={peer_id.monotonic_offset})"
                )

    endpoint_reports: list[dict[str, Any]] = []
    if not ipc_endpoints:
        errors.append("at least one native ipc:// LiDAR endpoint is required")
    for ep in ipc_endpoints:
        ok, why, meta = validate_native_ipc_endpoint(ep)
        meta["valid"] = ok
        if not ok:
            meta["error"] = why
            errors.append(why)
        endpoint_reports.append(meta)

    passed = len(errors) == 0
    report: dict[str, Any] = {
        "schema_version": 1,
        "qualified": passed,
        "clock_proof": clock_proof if passed else "",
        "boot_id": sim_id.boot_id if passed else "",
        "time_ns": sim_id.time_ns if (passed and sim_id.time_ns == peer_id.time_ns) else "",
        "sim_time_ns": sim_id.time_ns if passed else "",
        "receiver_time_ns": peer_id.time_ns if passed else "",
        "simulator": {
            "label": sim_id.label,
            "boot_id": sim_id.boot_id,
            "time_ns": sim_id.time_ns,
            "monotonic_offset": list(sim_id.monotonic_offset) if sim_id.monotonic_offset is not None else None,
        },
        "receiver": {
            "label": peer_id.label,
            "boot_id": peer_id.boot_id,
            "time_ns": peer_id.time_ns,
            "monotonic_offset": list(peer_id.monotonic_offset) if peer_id.monotonic_offset is not None else None,
        },
        "endpoints": endpoint_reports,
        "errors": errors,
    }
    return passed, report, errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify same Linux kernel boot_id, /proc/self/ns/time, and native AF_UNIX ipc:// LiDAR sockets."
    )
    parser.add_argument("--sim-container", required=True, help="Simulator Docker container name or ID.")
    parser.add_argument(
        "--receiver-container",
        default="",
        help="Optional receiver Docker container name or ID (default: verify simulator against current host).",
    )
    parser.add_argument(
        "--ipc-endpoint",
        action="append",
        default=[],
        help="Native ipc:// LiDAR endpoint path to validate (repeatable; at least one required).",
    )
    parser.add_argument("--proof-out", default="", help="Optional path to write JSON provenance proof atomically.")
    parser.add_argument(
        "--require-same-time-ns-inode",
        action="store_true",
        help="Require identical /proc/self/ns/time inodes even when both timens_offsets prove monotonic 0 0.",
    )
    parser.add_argument("--timeout-s", type=float, default=5.0, help="Timeout per docker exec probe (default: 5.0).")
    args = parser.parse_args(argv)

    try:
        sim_id = read_container_clock_identity(args.sim_container, label=f"sim:{args.sim_container}", timeout_s=args.timeout_s)
        if args.receiver_container:
            peer_id = read_container_clock_identity(
                args.receiver_container, label=f"receiver:{args.receiver_container}", timeout_s=args.timeout_s
            )
        else:
            peer_id = read_local_clock_identity(label="host")
    except Exception as exc:
        print(f"SIM_FAIL[CLOCK_PROVENANCE]: {exc}", file=sys.stderr)
        return 1

    passed, report, errors = verify_same_clock_and_ipc(
        sim_id,
        peer_id,
        list(args.ipc_endpoint),
        require_same_time_ns_inode=bool(args.require_same_time_ns_inode),
    )
    if args.proof_out:
        out_path = Path(args.proof_out)
        tmp_path = out_path.with_name(f"{out_path.name}.tmp.{os.getpid()}")
        tmp_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp_path, out_path)

    if not passed:
        print(f"SIM_FAIL[CLOCK_PROVENANCE]: {'; '.join(errors)}", file=sys.stderr)
        return 1

    print(
        f"CLOCK_PROVENANCE: PASS proof={report['clock_proof']} boot_id={report['boot_id']} "
        f"sim_time_ns={report['sim_time_ns']} receiver_time_ns={report['receiver_time_ns']} "
        f"endpoints={len(report['endpoints'])}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
