#!/usr/bin/env python3
"""PID-scoped Linux /proc/net socket audit helper for verify_gpu_host.sh.

Filters /proc/net/{tcp,tcp6,udp,udp6} rows to sockets owned by the simulator launcher
and relay process trees so unrelated processes on shared build servers never cause
false failures, while still failing closed on any simulator wildcard TCP, unexpected
TCP port, UDP socket, missing expected loopback port, or post-stop leaked port.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Iterable


def collect_descendant_pids(root_pids: Iterable[int], proc_root: str = "/proc") -> set[int]:
    """Return `root_pids` plus all live descendant PIDs by walking /proc/<pid>/stat."""
    roots = {int(p) for p in root_pids if int(p) > 0}
    if not roots:
        return set()
    children_by_ppid: dict[int, list[int]] = {}
    try:
        entries = os.listdir(proc_root)
    except OSError:
        return roots
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            stat_txt = Path(proc_root, entry, "stat").read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        rparen = stat_txt.rfind(")")
        if rparen < 0:
            continue
        tail = stat_txt[rparen + 2 :].split()
        if len(tail) < 2:
            continue
        try:
            ppid = int(tail[1])
        except ValueError:
            continue
        children_by_ppid.setdefault(ppid, []).append(pid)

    seen = set(roots)
    queue = list(roots)
    while queue:
        cur = queue.pop()
        for child in children_by_ppid.get(cur, ()):
            if child not in seen:
                seen.add(child)
                queue.append(child)
    return seen


def collect_socket_inodes(pids: Iterable[int], proc_root: str = "/proc") -> set[str]:
    """Return kernel socket inode strings owned by any file descriptor of `pids`."""
    inodes: set[str] = set()
    for pid in pids:
        fd_dir = Path(proc_root, str(pid), "fd")
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in fds:
            try:
                target = os.readlink(fd_dir / fd)
            except OSError:
                continue
            if target.startswith("socket:[") and target.endswith("]"):
                inodes.add(target[8:-1])
    return inodes


def _parse_proc_net_table(
    path: str,
    proto: str,
    is_v6: bool,
    filter_inodes: set[str] | None,
) -> list[list]:
    rows: list[list] = []
    try:
        lines = Path(path).read_text(encoding="utf-8", errors="replace").splitlines()[1:]
    except OSError:
        return rows
    for line in lines:
        fields = line.split()
        if len(fields) < 10:
            continue
        state = fields[3]
        if proto.startswith("tcp") and state != "0A":
            continue
        inode = fields[9]
        if filter_inodes is not None and inode not in filter_inodes:
            continue
        addr_hex, port_hex = fields[1].split(":", 1)
        port = int(port_hex, 16)
        if not is_v6:
            octets = [str(int(addr_hex[i : i + 2], 16)) for i in (6, 4, 2, 0)]
            addr = ".".join(octets)
        else:
            addr = addr_hex
        rows.append([proto, addr, port, state])
    rows.sort()
    return rows


def snapshot_sockets(root_pids: Iterable[int] | None = None, proc_root: str = "/proc") -> dict[str, list[list]]:
    """Snapshot listening TCP/TCP6 and all UDP/UDP6 sockets (optionally scoped to `root_pids`)."""
    filter_inodes: set[str] | None = None
    if root_pids is not None:
        pids = collect_descendant_pids(root_pids, proc_root=proc_root)
        filter_inodes = collect_socket_inodes(pids, proc_root=proc_root)
    return {
        "tcp": _parse_proc_net_table(f"{proc_root}/net/tcp", "tcp", False, filter_inodes),
        "tcp6": _parse_proc_net_table(f"{proc_root}/net/tcp6", "tcp6", True, filter_inodes),
        "udp": _parse_proc_net_table(f"{proc_root}/net/udp", "udp", False, filter_inodes),
        "udp6": _parse_proc_net_table(f"{proc_root}/net/udp6", "udp6", True, filter_inodes),
    }


def _parse_int_csv(csv_str: str) -> list[int]:
    out: list[int] = []
    for tok in csv_str.split(","):
        tok = tok.strip()
        if tok:
            out.append(int(tok))
    return out


def audit_during(snap: dict[str, list[list]], allowed_ports: set[int]) -> tuple[bool, dict]:
    """Audit PID-scoped simulator sockets during run."""
    all_tcp = [tuple(r) for r in snap.get("tcp", [])] + [tuple(r) for r in snap.get("tcp6", [])]
    all_udp = [tuple(r) for r in snap.get("udp", [])] + [tuple(r) for r in snap.get("udp6", [])]
    wildcard_tcp = []
    unexpected_tcp = []
    for t in all_tcp:
        _, addr, port, _ = t
        if addr in ("0.0.0.0", "00000000000000000000000000000000"):
            wildcard_tcp.append(t)
        elif addr != "127.0.0.1" or port not in allowed_ports:
            unexpected_tcp.append(t)
    ports_found = sorted({t[2] for t in all_tcp if t[1] == "127.0.0.1"})
    missing_ports = sorted(allowed_ports - set(ports_found))
    ok = (not wildcard_tcp) and (not unexpected_tcp) and (not all_udp) and (not missing_ports)
    return ok, {
        "new_tcp": len(all_tcp),
        "loopback_ports": ports_found,
        "missing_ports": missing_ports,
        "wildcard_tcp": wildcard_tcp,
        "unexpected_tcp": unexpected_tcp,
        "new_udp": all_udp,
    }


def audit_after(
    before_global: dict[str, list[list]],
    after_global: dict[str, list[list]],
    after_pid: dict[str, list[list]],
    monitored_ports: set[int],
) -> tuple[bool, dict]:
    """Audit post-stop cleanup: zero sockets on simulator PIDs and zero newly leaked monitored ports."""
    pid_tcp = [tuple(r) for r in after_pid.get("tcp", [])] + [tuple(r) for r in after_pid.get("tcp6", [])]
    pid_udp = [tuple(r) for r in after_pid.get("udp", [])] + [tuple(r) for r in after_pid.get("udp6", [])]

    leaked_tcp = []
    for tbl in ("tcp", "tcp6"):
        bset = {tuple(r) for r in before_global.get(tbl, [])}
        for r in after_global.get(tbl, []):
            t = tuple(r)
            if t not in bset and t[2] in monitored_ports:
                leaked_tcp.append(t)

    combined_tcp = sorted(set(pid_tcp) | set(leaked_tcp))
    wildcard_tcp = [t for t in combined_tcp if t[1] in ("0.0.0.0", "00000000000000000000000000000000")]
    unexpected_tcp = [t for t in combined_tcp if t not in wildcard_tcp]
    ok = (not wildcard_tcp) and (not unexpected_tcp) and (not pid_udp)
    return ok, {
        "new_tcp": len(combined_tcp),
        "loopback_ports": sorted({t[2] for t in combined_tcp if t[1] == "127.0.0.1"}),
        "wildcard_tcp": wildcard_tcp,
        "unexpected_tcp": unexpected_tcp,
        "new_udp": pid_udp,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="PID-scoped /proc/net socket audit helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_snap = sub.add_parser("snapshot")
    p_snap.add_argument("--out", required=True)
    p_snap.add_argument("--pids", default="", help="Optional comma-separated root PIDs for PID-tree scoping")

    p_dur = sub.add_parser("audit-during")
    p_dur.add_argument("--pids", required=True)
    p_dur.add_argument("--allowed-ports", required=True)
    p_dur.add_argument("--label", default="during")

    p_aft = sub.add_parser("audit-after")
    p_aft.add_argument("--before-global", required=True)
    p_aft.add_argument("--pids", default="")
    p_aft.add_argument("--monitored-ports", required=True)
    p_aft.add_argument("--label", default="after")

    args = parser.parse_args(argv)
    if args.cmd == "snapshot":
        root_pids = _parse_int_csv(args.pids) if args.pids.strip() else None
        snap = snapshot_sockets(root_pids=root_pids)
        Path(args.out).write_text(json.dumps(snap), encoding="utf-8")
        return 0

    if args.cmd == "audit-during":
        root_pids = _parse_int_csv(args.pids)
        allowed = set(_parse_int_csv(args.allowed_ports))
        snap = snapshot_sockets(root_pids=root_pids)
        ok, res = audit_during(snap, allowed)
        print(
            f"SOCKET_DIFF[{args.label}]: new_tcp={res['new_tcp']} loopback_ports={res['loopback_ports']} "
            f"wildcard_tcp={len(res['wildcard_tcp'])} unexpected_tcp={len(res['unexpected_tcp'])} "
            f"new_udp={len(res['new_udp'])}",
            flush=True,
        )
        if not ok:
            print(
                f"SOCKET_DIFF_DETAIL[{args.label}]: missing={res['missing_ports']} "
                f"wildcard={res['wildcard_tcp']} unexpected={res['unexpected_tcp']} udp={res['new_udp']}",
                file=sys.stderr,
            )
            return 1
        return 0

    if args.cmd == "audit-after":
        before_global = json.loads(Path(args.before_global).read_text(encoding="utf-8"))
        after_global = snapshot_sockets(root_pids=None)
        root_pids = _parse_int_csv(args.pids) if args.pids.strip() else []
        after_pid = snapshot_sockets(root_pids=root_pids) if root_pids else {"tcp": [], "tcp6": [], "udp": [], "udp6": []}
        monitored = set(_parse_int_csv(args.monitored_ports))
        ok, res = audit_after(before_global, after_global, after_pid, monitored)
        print(
            f"SOCKET_DIFF[{args.label}]: new_tcp={res['new_tcp']} loopback_ports={res['loopback_ports']} "
            f"wildcard_tcp={len(res['wildcard_tcp'])} unexpected_tcp={len(res['unexpected_tcp'])} "
            f"new_udp={len(res['new_udp'])}",
            flush=True,
        )
        if not ok:
            print(
                f"SOCKET_DIFF_DETAIL[{args.label}]: wildcard={res['wildcard_tcp']} "
                f"unexpected={res['unexpected_tcp']} udp={res['new_udp']}",
                file=sys.stderr,
            )
            return 1
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
