#!/usr/bin/env python3
"""Check that target loopback TCP ports are free; refuse naming holder PID and command on conflict."""

import argparse
import os
import socket
import sys


def _parse_proc_tcp_listeners(path: str, is_v6: bool) -> dict[int, list[tuple[str, str]]]:
    """Return port -> [(inode, uid)] for TCP LISTEN sockets (state 0A) in /proc/net/tcp*."""
    listeners: dict[int, list[tuple[str, str]]] = {}
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            lines = fh.readlines()[1:]
    except OSError:
        return listeners
    for line in lines:
        fields = line.split()
        if len(fields) < 10 or fields[3] != "0A":
            continue
        addr_hex, port_hex = fields[1].split(":", 1)
        if not is_v6 and addr_hex not in ("00000000", "0100007F"):
            continue
        if is_v6 and addr_hex not in (
            "00000000000000000000000000000000",
            "00000000000000000000000001000000",
            "0000000000000000FFFF00000100007F",
        ):
            continue
        port = int(port_hex, 16)
        listeners.setdefault(port, []).append((fields[9], fields[7]))
    return listeners


def _read_proc_cmdline(pid: int) -> str:
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as fh:
            raw = fh.read()
        parts = [p.decode("utf-8", errors="replace") for p in raw.split(b"\x00") if p]
        if parts:
            return " ".join(parts)
    except OSError:
        pass
    try:
        with open(f"/proc/{pid}/comm", encoding="utf-8", errors="replace") as fh:
            return fh.read().strip() or "unknown"
    except OSError:
        return "unknown"


def _map_inodes_to_pids(target_inodes: set[str]) -> dict[str, tuple[int, str]]:
    """Resolve socket inodes to (pid, cmdline) for accessible /proc/<pid> entries."""
    found: dict[str, tuple[int, str]] = {}
    if not target_inodes:
        return found
    try:
        entries = os.listdir("/proc")
    except OSError:
        return found
    for entry in entries:
        if not entry.isdigit():
            continue
        fd_dir = f"/proc/{entry}/fd"
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd_name in fds:
            try:
                target = os.readlink(f"{fd_dir}/{fd_name}")
            except OSError:
                continue
            if not target.startswith("socket:[") or not target.endswith("]"):
                continue
            inode = target[8:-1]
            if inode in target_inodes and inode not in found:
                cmd = _read_proc_cmdline(int(entry))
                found[inode] = (int(entry), cmd)
    return found


def find_port_holders(ports: list[int], bind_host: str = "127.0.0.1") -> list[tuple[int, str]]:
    """Check each TCP port on bind_host; return [(port, holder_description)] for any bound port."""
    tcp4 = _parse_proc_tcp_listeners("/proc/net/tcp", is_v6=False)
    tcp6 = _parse_proc_tcp_listeners("/proc/net/tcp6", is_v6=True)
    needed_inodes: set[str] = set()
    for port in ports:
        for inode, _ in tcp4.get(port, []) + tcp6.get(port, []):
            needed_inodes.add(inode)
    inode_owners = _map_inodes_to_pids(needed_inodes)

    fam = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
    clean_host = bind_host.strip("[]")
    conflicts: list[tuple[int, str]] = []
    for port in ports:
        if bind_host in ("127.0.0.1", "::1", "[::1]"):
            entries = tcp4.get(port, []) + tcp6.get(port, [])
            if entries:
                descs = []
                for inode, uid in entries:
                    if inode in inode_owners:
                        pid, cmd = inode_owners[inode]
                        descs.append(f"pid={pid} cmd={cmd}")
                    else:
                        descs.append(f"pid=unreadable(uid={uid}) inode={inode}")
                conflicts.append((port, "; ".join(descs)))
                continue
        probe = socket.socket(fam, socket.SOCK_STREAM)
        try:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind((clean_host, port))
        except OSError as exc:
            conflicts.append((port, f"bind_failed={exc}"))
        finally:
            probe.close()
    return conflicts


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ports",
        required=True,
        help="Comma-separated TCP ports to verify free.",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Bind address to probe (default: 127.0.0.1).",
    )
    args = parser.parse_args(argv)
    try:
        ports = [int(p.strip()) for p in args.ports.split(",") if p.strip()]
    except ValueError as exc:
        print(f"[check_loopback_ports] REFUSED: invalid port list '{args.ports}': {exc}", file=sys.stderr)
        return 2
    if not ports or any(p < 1 or p > 65535 for p in ports):
        print(f"[check_loopback_ports] REFUSED: port list out of range '{args.ports}'", file=sys.stderr)
        return 2

    conflicts = find_port_holders(ports, bind_host=args.host)
    if conflicts:
        for port, desc in conflicts:
            print(
                f"[check_loopback_ports] REFUSED: {args.host}:{port} already bound ({desc})",
                file=sys.stderr,
                flush=True,
            )
        return 1
    print(f"[check_loopback_ports] PORTS_FREE: {args.host} {','.join(str(p) for p in ports)}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
