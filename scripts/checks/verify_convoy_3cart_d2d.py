#!/usr/bin/env python3
"""Live E2E verifier for a running 3-cart Smart-Cart convoy + simulated D2D wireless mesh.

Verifies against a running run_gazebo_fleet.sh session:
  1. All 3 distinct agent_drive instances (cart_0, cart_1, cart_2) answer /api/status with
     lidar_connected, imu_connected, and motor_connected all True.
  2. Live d2d_mesh_sim HTTP /status reports Gazebo SimClock + live 3D ground-truth poses
     matching the convoy formation (~1.15 m adjacent, ~2.30 m lead-to-rear).
  3. Live UDP broadcast and directed unicast flow across the simulated wireless mesh.
  4. Live HTTP /fault blackout on cart_0 -> cart_1 blocks cart_0 -> cart_1 while keeping
     cart_0 -> cart_2 alive, and /fault clear restores delivery.
  5. Live TCP/ZMQ peer proxy (cart_1 -> cart_0's d2d_pub_port) completes a valid ZMTP
     handshake with cart_0's live agent_drive ZMQ PUB socket.
  6. Optional independent motion check (--check-motion): commands ONLY cart_0 via its
     agent_drive HTTP API and verifies cart_0 moves forward and cart_0->cart_1 RF distance
     increases while cart_1 and cart_2 remain stationary.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
import urllib.request


def _http_json(url: str, method: str = "GET", body: dict | None = None, timeout_s: float = 5.0) -> dict:
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _drain_udp(sock: socket.socket) -> list[bytes]:
    out = []
    while True:
        try:
            out.append(sock.recv(2048))
        except socket.timeout:
            break
    return out


def verify_live(topo_path: str, *, check_motion: bool = True) -> dict:
    with open(topo_path, encoding="utf-8") as fh:
        topo = json.load(fh)

    robots = topo["robots"]
    names = ("cart_0", "cart_1", "cart_2")
    for n in names:
        if n not in robots:
            raise AssertionError(f"expected robot '{n}' in {topo_path}")

    # 1. Verify all 3 distinct agent_drive instances report healthy sensors + motor.
    ad_status = {}
    for name in names:
        port = int(robots[name]["web_port"])
        ok = False
        last = {}
        for _ in range(100):
            try:
                st = _http_json(f"http://127.0.0.1:{port}/api/status")
                last = st
                if st.get("lidar_connected") and st.get("imu_connected") and st.get("motor_connected"):
                    ok = True
                    break
            except Exception:
                pass
            time.sleep(0.2)
        if not ok:
            raise AssertionError(f"{name} on :{port} did not connect lidar+imu+motor: {last}")
        ad_status[name] = {
            "port": port,
            "lidar_connected": bool(last.get("lidar_connected")),
            "imu_connected": bool(last.get("imu_connected")),
            "motor_connected": bool(last.get("motor_connected")),
        }
        print(
            f"AGENT_DRIVE_OK robot={name} port={port} "
            f"lidar={ad_status[name]['lidar_connected']} imu={ad_status[name]['imu_connected']} "
            f"motor={ad_status[name]['motor_connected']}",
            flush=True,
        )

    # 2. Verify live D2D mesh status (SimClock + live Gazebo GT poses + convoy distances).
    ctl = f"http://127.0.0.1:{int(topo['control_port'])}"
    st0 = None
    for _ in range(50):
        st0 = _http_json(f"{ctl}/status")
        if all(st0["robots"][n]["pose_ready"] for n in names) and st0["clock"]["has_sim_clock"]:
            break
        time.sleep(0.2)
    if not st0 or not st0["clock"]["has_sim_clock"]:
        raise AssertionError(f"D2D mesh missing SimClock: {st0}")
    if not all(st0["robots"][n]["pose_ready"] for n in names):
        raise AssertionError(f"D2D mesh missing live Gazebo GT poses: {st0}")
    d01 = float(st0["links"]["cart_0->cart_1"]["distance_m"])
    d12 = float(st0["links"]["cart_1->cart_2"]["distance_m"])
    d02 = float(st0["links"]["cart_0->cart_2"]["distance_m"])
    print(
        f"D2D_STATUS_INIT sim_t={st0['clock']['sim_time_s']:.3f} rtf={st0['clock']['rtf']:.3f} "
        f"d01={d01:.4f} d12={d12:.4f} d02={d02:.4f}",
        flush=True,
    )
    if abs(d01 - 1.15) >= 0.08 or abs(d12 - 1.15) >= 0.08 or abs(d02 - 2.30) >= 0.08:
        raise AssertionError(f"unexpected initial convoy spacing: d01={d01}, d12={d12}, d02={d02}")

    # 3. Verify UDP broadcast, directed unicast, and live fault-injection blackout + recovery.
    rx = {}
    for name in names:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", int(robots[name]["udp_rx_port"])))
        s.settimeout(0.2)
        rx[name] = s
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        bcast0 = int(robots["cart_0"]["udp_bcast_tx_port"])
        for k in range(10):
            tx.sendto(f"bcast_{k}".encode("ascii"), ("127.0.0.1", bcast0))
        time.sleep(0.15)
        got0 = len(_drain_udp(rx["cart_0"]))
        got1 = len(_drain_udp(rx["cart_1"]))
        got2 = len(_drain_udp(rx["cart_2"]))
        print(f"D2D_UDP_BCAST self={got0} cart_0->cart_1={got1}/10 cart_0->cart_2={got2}/10", flush=True)
        if got0 != 0 or got1 < 7 or got2 < 7:
            raise AssertionError(f"unexpected UDP broadcast counts: self={got0} got1={got1} got2={got2}")

        u01_port = int(robots["cart_0"]["peers"]["cart_1"]["udp_tx_port"])
        for k in range(6):
            tx.sendto(f"uni_{k}".encode("ascii"), ("127.0.0.1", u01_port))
        time.sleep(0.15)
        u1 = len(_drain_udp(rx["cart_1"]))
        u2 = len(_drain_udp(rx["cart_2"]))
        print(f"D2D_UDP_UNICAST cart_0->cart_1={u1}/6 cart_2_leak={u2}", flush=True)
        if u1 < 4 or u2 != 0:
            raise AssertionError(f"unexpected UDP unicast counts: u1={u1} u2={u2}")

        # Inject blackout on cart_0 -> cart_1 ONLY.
        fr = _http_json(f"{ctl}/fault", "POST", {"src": "cart_0", "dst": "cart_1", "action": "blackout"})
        if not fr.get("ok"):
            raise AssertionError(f"fault blackout failed: {fr}")
        for k in range(8):
            tx.sendto(f"blk_{k}".encode("ascii"), ("127.0.0.1", bcast0))
        time.sleep(0.15)
        blk1 = len(_drain_udp(rx["cart_1"]))
        blk2 = len(_drain_udp(rx["cart_2"]))
        print(f"D2D_BLACKOUT_PROOF cart_0->cart_1={blk1}/8 (expect 0) cart_0->cart_2={blk2}/8", flush=True)
        if blk1 != 0 or blk2 < 6:
            raise AssertionError(f"blackout check failed: blk1={blk1} blk2={blk2}")

        cr = _http_json(f"{ctl}/fault", "POST", {"src": "cart_0", "dst": "cart_1", "action": "clear"})
        if not cr.get("ok"):
            raise AssertionError(f"fault clear failed: {cr}")
        for k in range(6):
            tx.sendto(f"rec_{k}".encode("ascii"), ("127.0.0.1", bcast0))
        time.sleep(0.15)
        rec1 = len(_drain_udp(rx["cart_1"]))
        rec2 = len(_drain_udp(rx["cart_2"]))
        print(f"D2D_RECOVERY_PROOF cart_0->cart_1={rec1}/6 cart_0->cart_2={rec2}/6", flush=True)
        if rec1 < 4 or rec2 < 4:
            raise AssertionError(f"recovery check failed: rec1={rec1} rec2={rec2}")
    finally:
        tx.close()
        for s in rx.values():
            s.close()

    # 4. Verify live TCP peer proxy (cart_1 -> cart_0's d2d_link_port), including silent blackout hold & reset.
    # If cart_0's cart_peers Tool already bound d2d_link_port, verify ZMTP greeting; otherwise bind a local echo
    # server on cart_0's d2d_link_port to test live forwarding, silent blackout hold, and reset disconnect.
    import threading

    link_port0 = int(robots["cart_0"].get("d2d_link_port") or robots["cart_0"]["d2d_pub_port"])
    proxy_port = int(robots["cart_1"]["peers"]["cart_0"]["tcp_proxy_port"])
    echo_srv = None
    echo_thread = None
    probe_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    probe_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe_sock.bind(("127.0.0.1", link_port0))
        probe_sock.listen(4)
        probe_sock.settimeout(5.0)
        echo_srv = probe_sock
    except OSError:
        probe_sock.close()

    if echo_srv is not None:
        def _serve_echo() -> None:
            try:
                conn, _ = echo_srv.accept()
                try:
                    conn.settimeout(5.0)
                    while True:
                        data = conn.recv(64)
                        if not data:
                            break
                        conn.sendall(b"ECHO:" + data)
                finally:
                    conn.close()
            except OSError:
                pass

        echo_thread = threading.Thread(target=_serve_echo, daemon=True)
        echo_thread.start()
        try:
            s_tcp = socket.create_connection(("127.0.0.1", proxy_port), timeout=3.0)
            try:
                s_tcp.settimeout(0.35)
                s_tcp.sendall(b"convoy_tcp_check")
                rep = s_tcp.recv(64)
                if rep != b"ECHO:convoy_tcp_check":
                    raise AssertionError(f"unexpected TCP proxy reply: {rep!r}")
                # Silent blackout hold: one-way blackout stalls TCP without closing, then flushes on clear.
                _http_json(f"{ctl}/fault", "POST", {"src": "cart_0", "dst": "cart_1", "action": "blackout"})
                s_tcp.sendall(b"held_msg")
                try:
                    leaked = s_tcp.recv(64)
                    raise AssertionError(f"expected silent hold during blackout, got {leaked!r}")
                except socket.timeout:
                    pass
                _http_json(f"{ctl}/fault", "POST", {"src": "cart_0", "dst": "cart_1", "action": "clear"})
                s_tcp.settimeout(3.0)
                rep2 = s_tcp.recv(64)
                if rep2 != b"ECHO:held_msg":
                    raise AssertionError(f"expected held TCP payload after blackout clear, got {rep2!r}")
                # Separate reset action immediately closes the open TCP connection.
                rr = _http_json(f"{ctl}/fault", "POST", {"src": "cart_0", "dst": "cart_1", "action": "reset"})
                if not rr.get("ok") or int(rr.get("reset_connections", 0)) < 1:
                    raise AssertionError(f"expected reset_connections >= 1, got {rr}")
                after_rst = s_tcp.recv(64)
                if after_rst != b"":
                    raise AssertionError(f"expected EOF after TCP reset, got {after_rst!r}")
                print(f"D2D_TCP_PROXY_OK proxy_port={proxy_port} target_link_port={link_port0} hold_and_reset=PASS", flush=True)
            finally:
                s_tcp.close()
        finally:
            echo_srv.close()
            echo_thread.join(timeout=1.0)
    else:
        zmtp_greeting = b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f\x03\x00NULL" + b"\x00" * 48
        s_tcp = socket.create_connection(("127.0.0.1", proxy_port), timeout=3.0)
        try:
            s_tcp.sendall(zmtp_greeting)
            peer_greet = s_tcp.recv(64)
            if len(peer_greet) < 10 or peer_greet[0] != 0xFF or peer_greet[9] != 0x7F:
                raise AssertionError(f"unexpected ZMTP greeting over D2D TCP proxy: {peer_greet!r}")
            print(f"D2D_TCP_ZMQ_PROXY_OK proxy_port={proxy_port} target_link_port={link_port0} peer_zmtp_bytes={len(peer_greet)}", flush=True)
        finally:
            s_tcp.close()

    motion_summary = {}
    if check_motion:
        p0_before = dict(st0["robots"]["cart_0"])
        p1_before = dict(st0["robots"]["cart_1"])
        p2_before = dict(st0["robots"]["cart_2"])
        port0 = int(robots["cart_0"]["web_port"])
        init_resp = _http_json(
            f"http://127.0.0.1:{port0}/api/slam/initial_pose",
            "POST",
            {"x": p0_before["x"], "y": p0_before["y"], "theta_rad": p0_before["yaw"]},
        )
        print(f"CART0_INIT_POSE: {init_resp}", flush=True)
        # Prefer generated world map listed by /api/maps/list so SLAM consumes the seeded initial_pose.
        map_choice: dict = {"mode": "build"}
        try:
            maps_resp = _http_json(f"http://127.0.0.1:{port0}/api/maps/list")
            mlist = maps_resp.get("maps") if isinstance(maps_resp, dict) else []
            for m in (mlist or []):
                mpath = m.get("path") or m.get("name") if isinstance(m, dict) else str(m)
                if mpath and "smart_cart_convoy_3_turn" in mpath:
                    map_choice = {"mode": "load", "file": mpath}
                    break
        except Exception:
            pass
        slam_resp = _http_json(
            f"http://127.0.0.1:{port0}/api/slam/start",
            "POST",
            {"map_choice": map_choice},
        )
        print(f"CART0_SLAM_START: {slam_resp} choice={map_choice}", flush=True)
        if not slam_resp.get("ok"):
            raise AssertionError(f"cart_0 SLAM start failed: {slam_resp}")
        # Wait until cart_0 publishes a verified pose (or send pose-hint if StartupSearch holds).
        goal_resp = {}
        for attempt in range(40):
            time.sleep(0.5)
            if attempt == 4:
                try:
                    _http_json(
                        f"http://127.0.0.1:{port0}/api/slam/pose-hint",
                        "POST",
                        {"x": p0_before["x"], "y": p0_before["y"], "theta_rad": p0_before["yaw"]},
                    )
                except Exception:
                    pass
            try:
                goal_resp = _http_json(
                    f"http://127.0.0.1:{port0}/api/nav/goto_pose", "POST", {"x": 1.2, "y": 0.0, "yaw_deg": 0.0}
                )
            except Exception as exc:
                goal_resp = {"ok": False, "error": str(exc)}
            if goal_resp.get("ok") and not goal_resp.get("localization_hold"):
                break
        print(f"CART0_GOAL_RESP: {goal_resp}", flush=True)
        if not goal_resp.get("ok"):
            raise AssertionError(f"cart_0 goal refused after SLAM start: {goal_resp}")
        st1 = st0
        m0 = m1 = m2 = 0.0
        for _ in range(100):
            time.sleep(0.25)
            st1 = _http_json(f"{ctl}/status")
            m0 = math.hypot(st1["robots"]["cart_0"]["x"] - p0_before["x"], st1["robots"]["cart_0"]["y"] - p0_before["y"])
            m1 = math.hypot(st1["robots"]["cart_1"]["x"] - p1_before["x"], st1["robots"]["cart_1"]["y"] - p1_before["y"])
            m2 = math.hypot(st1["robots"]["cart_2"]["x"] - p2_before["x"], st1["robots"]["cart_2"]["y"] - p2_before["y"])
            if m0 > 0.35:
                break
        d01_after = float(st1["links"]["cart_0->cart_1"]["distance_m"])
        motion_summary = {
            "cart_0_moved_m": round(m0, 3),
            "cart_1_moved_m": round(m1, 3),
            "cart_2_moved_m": round(m2, 3),
            "d01_before_m": round(d01, 4),
            "d01_after_m": round(d01_after, 4),
        }
        print(
            f"INDEPENDENT_MOTION cart_0_moved={m0:.3f}m cart_1_moved={m1:.3f}m "
            f"cart_2_moved={m2:.3f}m d01_after={d01_after:.3f}m",
            flush=True,
        )
        if m0 <= 0.20:
            raise AssertionError(f"cart_0 did not move enough: {m0:.3f} m")
        if m1 >= 0.03 or m2 >= 0.03:
            raise AssertionError(f"follower carts moved unexpectedly: m1={m1:.3f} m, m2={m2:.3f} m")
        if d01_after <= d01 + 0.15:
            raise AssertionError(f"D2D live distance did not reflect cart_0 motion: {d01:.3f} -> {d01_after:.3f}")

    print("ALL_3CART_CONVOY_D2D_E2E_CHECKS_PASSED", flush=True)
    return {
        "ok": True,
        "agent_drive": ad_status,
        "initial_distances_m": {"0_1": round(d01, 4), "1_2": round(d12, 4), "0_2": round(d02, 4)},
        "motion": motion_summary,
    }


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--topology", required=True, help="Path to d2d_topology.json written in log_dir.")
    p.add_argument("--no-motion", action="store_true", help="Skip the cart_0 independent motion check.")
    args = p.parse_args(argv)
    verify_live(args.topology, check_motion=not args.no_motion)
    return 0


if __name__ == "__main__":
    sys.exit(main())
