#!/usr/bin/env python3
"""Loopback-only TCP <-> Unix-domain socket byte relay for --network=none simulator isolation.

Single job: forward raw TCP byte streams between explicit loopback literals
(127.0.0.1, ::1, [::1]) and Unix-domain sockets (AF_UNIX), with a parent-PID
watchdog so relays self-terminate even if the launcher receives SIGKILL.
"""

import argparse
import asyncio
import ctypes
import ipaddress
import os
import signal
import socket
import sys

ALLOWED_LOOPBACK_HOSTS = frozenset({"127.0.0.1", "::1", "[::1]"})
RFC1918_NETWORKS = (
    ipaddress.IPv4Network("10.0.0.0/8"),
    ipaddress.IPv4Network("172.16.0.0/12"),
    ipaddress.IPv4Network("192.168.0.0/16"),
)
CHUNK_BYTES = 65536
PR_SET_PDEATHSIG = 1


def validate_bind_host(host: str, *, allow_lan_bind: bool = False) -> str:
    """Accept explicit loopback literals by default; opt-in --allow-lan-bind also accepts explicit RFC1918 IPv4."""
    if host in ALLOWED_LOOPBACK_HOSTS:
        return "::1" if host == "[::1]" else host
    if not allow_lan_bind:
        raise ValueError(
            f"non-loopback bind host '{host}' is forbidden (allowed: 127.0.0.1, ::1, [::1])"
        )
    if host in ("0.0.0.0", "::", "[::]", "*", "localhost"):
        raise ValueError(f"wildcard or hostname bind host '{host}' is forbidden")
    try:
        addr = ipaddress.ip_address(host)
    except ValueError as exc:
        raise ValueError(f"hostname or invalid bind host '{host}' is forbidden") from exc
    if not isinstance(addr, ipaddress.IPv4Address):
        raise ValueError(f"non-loopback IPv6 bind host '{host}' is forbidden")
    if addr.is_unspecified or addr.is_multicast or addr.is_link_local:
        raise ValueError(f"unspecified/multicast/link-local bind host '{host}' is forbidden")
    if any(addr in net for net in RFC1918_NETWORKS):
        return str(addr)
    raise ValueError(
        f"public or non-RFC1918 bind host '{host}' is forbidden (allowed: loopback or RFC1918 IPv4)"
    )


def validate_loopback_host(host: str) -> str:
    """Accept only explicit loopback IP literals; refuse wildcard, LAN, and hostnames."""
    return validate_bind_host(host, allow_lan_bind=False)


def parse_host_port(endpoint: str, *, allow_lan_bind: bool = False) -> tuple[str, int]:
    """Parse HOST:PORT or [::1]:PORT and enforce loopback (or opt-in RFC1918 IPv4) allowlist."""
    if endpoint.startswith("["):
        close_idx = endpoint.find("]")
        if close_idx < 0 or close_idx + 1 >= len(endpoint) or endpoint[close_idx + 1] != ":":
            raise ValueError(f"invalid IPv6 host:port '{endpoint}'")
        raw_host = endpoint[: close_idx + 1]
        port_text = endpoint[close_idx + 2 :]
    else:
        if ":" not in endpoint:
            raise ValueError(f"missing ':port' in '{endpoint}'")
        raw_host, port_text = endpoint.rsplit(":", 1)
    host = validate_bind_host(raw_host, allow_lan_bind=allow_lan_bind)
    try:
        port = int(port_text)
    except ValueError as exc:
        raise ValueError(f"invalid port '{port_text}' in '{endpoint}'") from exc
    if port < 0 or port > 65535:
        raise ValueError(f"port {port} out of range 0..65535 in '{endpoint}'")
    return host, port


def parse_mapping(mode: str, spec: str, *, allow_lan_bind: bool = False) -> tuple[str, int, str]:
    """Parse --map into (host, port, uds_path) according to relay direction."""
    if "=" not in spec:
        raise ValueError(f"mapping '{spec}' must contain '='")
    lhs, rhs = spec.split("=", 1)
    if not lhs or not rhs:
        raise ValueError(f"mapping '{spec}' has an empty endpoint")
    if mode == "tcp-to-uds":
        host, port = parse_host_port(lhs, allow_lan_bind=allow_lan_bind)
        return host, port, rhs
    if mode == "uds-to-tcp":
        # Container-side uds-to-tcp always targets container loopback only.
        host, port = parse_host_port(rhs, allow_lan_bind=False)
        return host, port, lhs
    raise ValueError(f"unsupported relay mode '{mode}'")


def is_pid_alive(pid: int) -> bool:
    """Read /proc/<pid>/status without calling os.kill (safe across UIDs and teardown law)."""
    if pid <= 0:
        return False
    status_path = f"/proc/{pid}/status"
    try:
        with open(status_path, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if line.startswith("State:"):
                    parts = line.split()
                    if len(parts) >= 2 and parts[1].startswith("Z"):
                        return False
                    return True
    except OSError:
        return False
    return False


def install_parent_death_signal(expected_ppid: int) -> bool:
    """Request kernel SIGTERM on parent exit via prctl(PR_SET_PDEATHSIG) on Linux."""
    if expected_ppid <= 0 or not sys.platform.startswith("linux"):
        return False
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        rc = libc.prctl(PR_SET_PDEATHSIG, signal.SIGTERM, 0, 0, 0)
    except (OSError, AttributeError):
        return False
    if rc != 0:
        return False
    return os.getppid() == expected_ppid


def _enable_tcp_nodelay(writer: asyncio.StreamWriter) -> None:
    sock = writer.get_extra_info("socket")
    if sock is None:
        return
    if sock.family in (socket.AF_INET, socket.AF_INET6):
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass


async def _pipe_half(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
    try:
        while True:
            data = await reader.read(CHUNK_BYTES)
            if not data:
                break
            writer.write(data)
            await writer.drain()
    except (ConnectionError, OSError, asyncio.CancelledError):
        pass
    finally:
        try:
            if writer.can_write_eof():
                writer.write_eof()
        except (ConnectionError, OSError):
            pass


async def _bridge_streams(
    c_reader: asyncio.StreamReader,
    c_writer: asyncio.StreamWriter,
    u_reader: asyncio.StreamReader,
    u_writer: asyncio.StreamWriter,
) -> None:
    _enable_tcp_nodelay(c_writer)
    _enable_tcp_nodelay(u_writer)
    t1 = asyncio.create_task(_pipe_half(c_reader, u_writer))
    t2 = asyncio.create_task(_pipe_half(u_reader, c_writer))
    try:
        await asyncio.gather(t1, t2)
    finally:
        for task in (t1, t2):
            if not task.done():
                task.cancel()
        for writer in (c_writer, u_writer):
            try:
                writer.close()
                await writer.wait_closed()
            except (ConnectionError, OSError):
                pass


async def start_relay_servers(
    mode: str,
    mappings: list[tuple[str, int, str]],
) -> tuple[list[asyncio.AbstractServer], list[str], set[asyncio.Task]]:
    """Bind all configured relay listeners and return (servers, created_uds_paths, active_tasks)."""
    servers: list[asyncio.AbstractServer] = []
    created_uds: list[str] = []
    active_tasks: set[asyncio.Task] = set()

    def track_connection(coro) -> None:
        task = asyncio.create_task(coro)
        active_tasks.add(task)
        task.add_done_callback(active_tasks.discard)

    for host, port, uds_path in mappings:
        if mode == "tcp-to-uds":

            async def handle_tcp(
                reader: asyncio.StreamReader,
                writer: asyncio.StreamWriter,
                target_uds: str = uds_path,
            ) -> None:
                try:
                    u_reader, u_writer = await asyncio.open_unix_connection(target_uds)
                except OSError:
                    writer.close()
                    await writer.wait_closed()
                    return
                await _bridge_streams(reader, writer, u_reader, u_writer)

            srv = await asyncio.start_server(
                lambda r, w, p=uds_path: track_connection(handle_tcp(r, w, p)),
                host=host,
                port=port,
                reuse_address=True,
            )
            servers.append(srv)
        else:
            if os.path.exists(uds_path):
                os.unlink(uds_path)

            async def handle_uds(
                reader: asyncio.StreamReader,
                writer: asyncio.StreamWriter,
                target_host: str = host,
                target_port: int = port,
            ) -> None:
                try:
                    u_reader, u_writer = await asyncio.open_connection(target_host, target_port)
                except OSError:
                    writer.close()
                    await writer.wait_closed()
                    return
                await _bridge_streams(reader, writer, u_reader, u_writer)

            srv = await asyncio.start_unix_server(
                lambda r, w, h=host, p=port: track_connection(handle_uds(r, w, h, p)),
                path=uds_path,
            )
            os.chmod(uds_path, 0o600)
            created_uds.append(uds_path)
            servers.append(srv)

    return servers, created_uds, active_tasks


async def close_relay_servers(
    servers: list[asyncio.AbstractServer],
    created_uds: list[str],
    active_tasks: set[asyncio.Task],
) -> None:
    """Stop all listeners, cancel active connection tasks, and unlink owned UDS files."""
    for srv in servers:
        srv.close()
    for srv in servers:
        await srv.wait_closed()
    for task in list(active_tasks):
        task.cancel()
    if active_tasks:
        await asyncio.gather(*active_tasks, return_exceptions=True)
    for uds_path in created_uds:
        try:
            os.unlink(uds_path)
        except OSError:
            pass


async def watch_parent_pid(
    parent_pid: int,
    stop_event: asyncio.Event,
    poll_interval_s: float = 0.25,
    alive_fn=is_pid_alive,
) -> None:
    """Trigger stop_event as soon as parent_pid disappears or becomes a zombie."""
    while not stop_event.is_set():
        if not alive_fn(parent_pid):
            stop_event.set()
            return
        try:
            await asyncio.wait_for(stop_event.wait(), timeout=poll_interval_s)
        except asyncio.TimeoutError:
            continue


def _write_ready_file(path: str) -> None:
    tmp_path = f"{path}.tmp.{os.getpid()}"
    with open(tmp_path, "w", encoding="utf-8") as fh:
        fh.write("READY\n")
    os.replace(tmp_path, path)


async def run_relay_main(args: argparse.Namespace) -> int:
    mappings = [parse_mapping(args.mode, spec, allow_lan_bind=args.allow_lan_bind) for spec in args.map]
    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except NotImplementedError:
            pass

    if args.parent_pid > 0:
        if os.getppid() == args.parent_pid:
            if not install_parent_death_signal(args.parent_pid):
                if not is_pid_alive(args.parent_pid):
                    return 0
        elif not is_pid_alive(args.parent_pid):
            return 0

    servers, created_uds, active_tasks = await start_relay_servers(args.mode, mappings)
    watchdog_task = None
    if args.parent_pid > 0:
        watchdog_task = asyncio.create_task(watch_parent_pid(args.parent_pid, stop_event))

    try:
        if args.ready_file:
            _write_ready_file(args.ready_file)
        await stop_event.wait()
    finally:
        if watchdog_task is not None:
            watchdog_task.cancel()
            await asyncio.gather(watchdog_task, return_exceptions=True)
        await close_relay_servers(servers, created_uds, active_tasks)
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("tcp-to-uds", "uds-to-tcp"), required=True)
    parser.add_argument(
        "--map",
        action="append",
        required=True,
        help="Endpoint mapping: HOST:PORT=UDS_PATH (tcp-to-uds) or UDS_PATH=HOST:PORT (uds-to-tcp).",
    )
    parser.add_argument("--parent-pid", type=int, default=0, help="Self-exit when this parent PID dies.")
    parser.add_argument("--ready-file", default="", help="Write READY atomically once all sockets bind.")
    parser.add_argument(
        "--allow-lan-bind",
        action="store_true",
        help="Fleet mode only: allow tcp-to-uds binding to an explicit RFC1918 IPv4 literal (never 0.0.0.0/::/public/hostname).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    try:
        for spec in args.map:
            parse_mapping(args.mode, spec, allow_lan_bind=args.allow_lan_bind)
    except ValueError as exc:
        print(f"[tcp_uds_relay] REFUSED: {exc}", file=sys.stderr, flush=True)
        return 2

    try:
        return asyncio.run(run_relay_main(args))
    except OSError as exc:
        print(f"[tcp_uds_relay] FATAL: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
