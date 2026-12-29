#!/usr/bin/env python3
"""Unit and loopback integration tests for the 3-cart convoy world and D2D wireless mesh simulator."""

from __future__ import annotations

import asyncio
import json
import math
import os
import socket
import subprocess
import sys
import tempfile
import unittest
import urllib.request
import xml.etree.ElementTree as ET

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(TESTS_DIR, "..", ".."))
for _p in (os.path.join(SIM_DIR, "scripts", "checks"), os.path.join(SIM_DIR, "scripts", "runtime")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_fleet_config as cfc  # noqa: E402
import d2d_mesh_sim as dms  # noqa: E402


def _find_free_port_block(span: int = 160) -> int:
    """Find a free contiguous base port in [12000..22000] for isolated test runs."""
    for base in range(13000, 22000, 200):
        ok = True
        for off in (0, 1, 2, 3, 4, 5, 6, 100, 101, 102, 106, 107, 108):
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                s.bind(("127.0.0.1", base + off))
            except OSError:
                ok = False
                break
            finally:
                s.close()
        if ok:
            return base
    raise RuntimeError("no free test port block found")


class TestConvoyFleetConfigAndWorld(unittest.TestCase):
    def test_convoy_fleets_validate_and_allocate_disjoint_d2d_ports(self) -> None:
        for fname in ("smart_cart_convoy_3_d2d.fleet.yaml", "smart_cart_convoy_3_d2d_vision.fleet.yaml"):
            path = os.path.join(SIM_DIR, "fleets", fname)
            resolved = cfc.load_fleet_file(path, sim_dir=SIM_DIR)
            self.assertEqual(len(resolved["robots"]), 3)
            self.assertTrue(resolved["d2d"]["enabled"])
            self.assertEqual(resolved["d2d"]["mode"], "impaired")
            mesh = resolved["d2d"]["mesh"]
            self.assertIsInstance(mesh, dict)
            self.assertEqual(mesh["control_port"], 19000)
            self.assertEqual(set(mesh["robots"].keys()), {"cart_0", "cart_1", "cart_2"})
            # All 3 carts expose ground truth for live inter-robot RF range calculation.
            for r in resolved["robots"]:
                self.assertTrue(r["expose_ground_truth"])
            # All D2D ports are disjoint from GZS1, web, and ZMQ ports.
            d2d_ports = set(mesh["daemon_bind_ports"]) | {
                rm["udp_rx_port"] for rm in mesh["robots"].values()
            }
            self.assertEqual(len(d2d_ports), 1 + 3 * 2 + 6 * 2)  # ctl + 3*(rx+bcast) + 6*(udp+tcp) = 19
            other_ports = set(resolved["all_active_ports"]) | {
                p
                for r in resolved["robots"]
                for p in (r["web_port"], r["d2d_pub_port"], r["d2d_sub_port"])
            }
            self.assertTrue(d2d_ports.isdisjoint(other_ports))

        vision_res = cfc.load_fleet_file(
            os.path.join(SIM_DIR, "fleets", "smart_cart_convoy_3_d2d_vision.fleet.yaml"), sim_dir=SIM_DIR
        )
        by_name = {r["name"]: r for r in vision_res["robots"]}
        self.assertTrue(by_name["cart_0"]["enable_cameras"])
        self.assertTrue(by_name["cart_0"]["disable_camera_0"])
        self.assertFalse(by_name["cart_1"]["enable_cameras"])
        self.assertFalse(by_name["cart_2"]["enable_cameras"])

    def test_d2d_port_collision_and_fade_validation_refused(self) -> None:
        raw = {
            "fleet_schema_version": 1,
            "world": "human_interaction/smart_cart_convoy_3_turn.sdf",
            "d2d": {"enabled": True, "mode": "impaired", "port_base": 9090},
            "robots": [
                {"name": "cart_0", "model": "trolley_cart", "spawn": {"x": 0.0, "y": 0.0}},
                {"name": "cart_1", "model": "trolley_cart", "spawn": {"x": -1.15, "y": 0.0}},
            ],
        }
        with self.assertRaises(ValueError):
            cfc.validate_and_resolve_fleet(raw, sim_dir=SIM_DIR)

        raw_bad_fade = {
            "fleet_schema_version": 1,
            "world": "human_interaction/smart_cart_convoy_3_turn.sdf",
            "d2d": {"enabled": True, "mode": "impaired", "max_range_m": 10.0, "range_fade_start_m": 12.0},
            "robots": [
                {"name": "cart_0", "model": "trolley_cart", "spawn": {"x": 0.0, "y": 0.0}},
                {"name": "cart_1", "model": "trolley_cart", "spawn": {"x": -1.15, "y": 0.0}},
            ],
        }
        with self.assertRaises(ValueError):
            cfc.validate_and_resolve_fleet(raw_bad_fade, sim_dir=SIM_DIR)

    def test_convoy_world_sdf_and_route_geometry(self) -> None:
        sdf_path = os.path.join(SIM_DIR, "worlds", "human_interaction", "smart_cart_convoy_3_turn.sdf")
        route_path = os.path.join(SIM_DIR, "worlds", "human_interaction", "smart_cart_convoy_3_turn_route.json")
        self.assertTrue(os.path.isfile(sdf_path))
        self.assertTrue(os.path.isfile(route_path))
        root = ET.parse(sdf_path).getroot()
        world = root.find("world")
        self.assertIsNotNone(world)
        self.assertEqual(world.attrib.get("name"), "smart_cart_convoy_3_turn")
        model_names = {m.attrib.get("name") for m in world.findall("model")}
        self.assertIn("walking_worker", model_names)
        self.assertIn("inner_corner_rack", model_names)
        self.assertIn("convoy_warehouse_walls", model_names)

        with open(route_path, encoding="utf-8") as fh:
            route = json.load(fh)
        self.assertEqual(len(route["convoy_spawns"]), 3)
        # Verify worker starts well clear of cart_0 nose (0.43 m) and arc clears inner_corner_rack.
        w0 = route["worker"]["waypoints"][0]
        self.assertGreater(w0["x"] - 0.43, 0.80)
        rcx, rcy = route["inner_corner_rack"]["center_xy"]
        rsx, rsy = route["inner_corner_rack"]["size_xy"]
        for wp in route["worker"]["waypoints"]:
            dx = max(0.0, abs(wp["x"] - rcx) - rsx / 2.0)
            dy = max(0.0, abs(wp["y"] - rcy) - rsy / 2.0)
            self.assertGreater(math.hypot(dx, dy), 0.70, f"waypoint {wp} too close to inner_corner_rack")

    def test_convoy_gate_worlds_g1_g2_g3_g4_g6_geometry_clearances_and_triggers(self) -> None:
        gate_stems = (
            "smart_cart_convoy_g1_straight25",
            "smart_cart_convoy_g2_corner90",
            "smart_cart_convoy_g3_three_stops",
            "smart_cart_convoy_g4_cutin",
            "smart_cart_convoy_g6_three_turns60",
        )
        for stem in gate_stems:
            sdf_path = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{stem}.sdf")
            route_path = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{stem}_route.json")
            self.assertTrue(os.path.isfile(sdf_path), f"missing {sdf_path}")
            self.assertTrue(os.path.isfile(route_path), f"missing {route_path}")
            root = ET.parse(sdf_path).getroot()
            world = root.find("world")
            self.assertIsNotNone(world)
            self.assertEqual(world.attrib.get("name"), stem)
            model_names = {m.attrib.get("name") for m in world.findall("model")}
            self.assertIn("walking_worker", model_names)
            self.assertIn("convoy_warehouse_walls", model_names)
            with open(route_path, encoding="utf-8") as fh:
                meta = json.load(fh)
            self.assertEqual(len(meta["convoy_spawns"]), 3)
            self.assertAlmostEqual(meta["worker"]["straight_speed_mps"], 1.20, places=2)
            # Every worker waypoint clears every recorded static obstacle by >= 0.70 m.
            for wp in meta["worker"]["waypoints"]:
                for obs in meta.get("obstacles", []):
                    cx, cy = obs["center_xy"]
                    sx, sy = obs["size_xy"]
                    dx = max(0.0, abs(wp["x"] - cx) - sx / 2.0)
                    dy = max(0.0, abs(wp["y"] - cy) - sy / 2.0)
                    self.assertGreater(
                        math.hypot(dx, dy),
                        0.70,
                        f"{stem}: worker waypoint {wp} too close to {obs['name']}",
                    )
            if stem == "smart_cart_convoy_g4_cutin":
                self.assertIn("crossing_person", model_names)
                with open(sdf_path, encoding="utf-8") as fh:
                    sdf_text = fh.read()
                self.assertIn("<trigger_robot_model>cart_0</trigger_robot_model>", sdf_text)
                self.assertIn("<trigger_line_xy>11.50 2.50 11.50 -2.50</trigger_line_xy>", sdf_text)
                self.assertIn("<trigger_line_crossing>true</trigger_line_crossing>", sdf_text)
                self.assertIn("<trigger_line_side>positive</trigger_line_side>", sdf_text)
                # Verify G4 crossing_person enters lane (y=-0.23) strictly behind cart_0 rear and ahead of cart_1 nose.
                cp = meta["crossing_person"]
                t_enter = 0.94  # 1.12 m at 1.40 m/s with 2.5 m/s^2 accel
                cart0_rear_at_enter = cp["trigger_line_x_m"] - 0.375 + 1.20 * t_enter
                cart1_nose_at_enter = (cp["trigger_line_x_m"] - 0.375 - 1.30) + 1.20 * t_enter
                self.assertGreater(cart0_rear_at_enter - cp["cross_x_m"], 0.35)
                self.assertGreater(cp["cross_x_m"] - cart1_nose_at_enter, 0.70)
            if stem == "smart_cart_convoy_g6_three_turns60":
                self.assertGreaterEqual(meta["worker"]["path_length_m"], 58.0)
                self.assertEqual(meta["worker"]["turns"], ["left_90", "right_90", "left_90"])

    def test_dry_run_fleet_fast_forward_and_d2d_wiring(self) -> None:
        fleet_yaml = os.path.join(SIM_DIR, "fleets", "smart_cart_convoy_3_d2d.fleet.yaml")
        proc = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "scripts", "run_gazebo_sim.sh"),
                "--headless",
                "--gpu",
                "cpu",
                "--fleet",
                fleet_yaml,
                "--clock-mode",
                "fast_forward",
                "--sim-speed",
                "2",
                "--wait-for-unpause",
                "--dry-run",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("clock_mode=fast_forward", proc.stdout)
        self.assertIn("sim_speed=2", proc.stdout)
        self.assertIn("wait_for_unpause:=true", proc.stdout)

        proc_fleet = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "adapters", "agent_drive", "scripts", "run_gazebo_fleet.sh"),
                "--fleet",
                fleet_yaml,
                "--sim-only",
                "--gpu",
                "cpu",
                "--clock-mode",
                "fast_forward",
                "--sim-speed",
                "2",
                "--dry-run",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.assertEqual(proc_fleet.returncode, 0, proc_fleet.stderr)
        self.assertIn("DRY_RUN_FLEET: PASS", proc_fleet.stdout)
        self.assertIn("d2d_enabled=1", proc_fleet.stdout)
        self.assertIn("d2d_mode=impaired", proc_fleet.stdout)
        self.assertIn("d2d_ctl_port=19000", proc_fleet.stdout)
        self.assertIn("clock_mode=fast_forward", proc_fleet.stdout)


class TestD2DMeshRuntime(unittest.TestCase):
    def test_sim_time_tracker_fast_forward_and_pause(self) -> None:
        clk = dms.SimTimeTracker(None)
        clk.observe(1_000_000_000, paused=False, wall_s=10.0)
        clk.observe(1_400_000_000, paused=False, wall_s=10.1)  # 4x fast_forward
        self.assertGreater(clk.rtf, 1.5)
        for k in range(2, 12):
            clk.observe(1_000_000_000 + k * 400_000_000, paused=False, wall_s=10.0 + k * 0.1)
        self.assertAlmostEqual(clk.rtf, 4.0, delta=0.25)
        self.assertAlmostEqual(clk.sim_delay_to_wall_s(0.040), 0.010, delta=0.002)
        clk.observe(5_400_000_000, paused=True, wall_s=11.5)
        self.assertTrue(clk.paused)
        self.assertAlmostEqual(clk.now_s(), 5.4, delta=1e-6)

    def test_mesh_udp_broadcast_unicast_tcp_range_and_fault_api(self) -> None:
        async def _scenario() -> None:
            port_base = _find_free_port_block()
            pub_base = port_base + 140
            raw = {
                "fleet_schema_version": 1,
                "world": "human_interaction/smart_cart_convoy_3_turn.sdf",
                "fleet_seed": 77,
                "d2d": {
                    "enabled": True,
                    "mode": "impaired",
                    "port_base": port_base,
                    "latency_ms": 2.0,
                    "jitter_ms": 0.0,
                    "loss_prob": 0.0,
                    "burst_prob": 0.0,
                    "max_range_m": 10.0,
                    "range_fade_start_m": 0.0,
                },
                "robots": [
                    {"name": "cart_0", "role": "lead", "model": "trolley_cart", "web_port": port_base + 150,
                     "d2d_pub_port": pub_base, "d2d_sub_port": pub_base + 1, "spawn": {"x": 0.0, "y": 0.0}},
                    {"name": "cart_1", "role": "follower", "model": "trolley_cart", "web_port": port_base + 151,
                     "d2d_pub_port": pub_base + 2, "d2d_sub_port": pub_base + 3, "spawn": {"x": -1.15, "y": 0.0}},
                    {"name": "cart_2", "role": "follower", "model": "trolley_cart", "web_port": port_base + 152,
                     "d2d_pub_port": pub_base + 4, "d2d_sub_port": pub_base + 5, "spawn": {"x": -2.30, "y": 0.0}},
                ],
            }
            resolved = cfc.validate_and_resolve_fleet(raw, sim_dir=SIM_DIR)
            plan = dms.build_mesh_plan_from_resolved_fleet(resolved)
            # No live Gazebo in unit test: inject poses directly into daemon.gt.
            plan["gt_endpoints"] = {}
            plan["sim_clock_endpoint"] = None

            with tempfile.TemporaryDirectory() as td:
                topo_paths = {n: os.path.join(td, n, "d2d_topology.json") for n in ("cart_0", "cart_1", "cart_2")}
                dms.write_robot_topology_files(plan, topo_paths, os.path.join(td, "summary.json"))
                with open(topo_paths["cart_1"], encoding="utf-8") as fh:
                    t1 = json.load(fh)
                self.assertEqual(t1["robot_id"], "cart_1")
                self.assertIn("cart_0", t1["peers"])
                self.assertIn("cart_2", t1["peers"])
                self.assertNotIn("cart_1", t1["peers"])

                ready_path = os.path.join(td, "mesh.ready")
                daemon = dms.D2DMeshDaemon(plan, ready_file=ready_path)
                await daemon.start()
                self.assertTrue(os.path.isfile(ready_path))
                try:
                    daemon.gt.set_pose("cart_0", 0.0, 0.0, 0.02, 0.0)
                    daemon.gt.set_pose("cart_1", -1.15, 0.0, 0.02, 0.0)
                    daemon.gt.set_pose("cart_2", -2.30, 0.0, 0.02, 0.0)

                    # Bind UDP receivers for all 3 carts.
                    rx_socks = {}
                    for name in ("cart_0", "cart_1", "cart_2"):
                        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                        s.bind(("127.0.0.1", plan["robots"][name]["udp_rx_port"]))
                        s.setblocking(False)
                        rx_socks[name] = s

                    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    try:
                        # 1. Broadcast from cart_0 reaches cart_1 and cart_2 (not cart_0).
                        tx.sendto(b"convoy_bcast_1", ("127.0.0.1", plan["robots"]["cart_0"]["udp_bcast_tx_port"]))
                        await asyncio.sleep(0.06)
                        self.assertEqual(rx_socks["cart_1"].recv(64), b"convoy_bcast_1")
                        self.assertEqual(rx_socks["cart_2"].recv(64), b"convoy_bcast_1")
                        with self.assertRaises(BlockingIOError):
                            rx_socks["cart_0"].recv(64)

                        # 2. Unicast cart_0 -> cart_1 reaches ONLY cart_1.
                        u_port = plan["robots"]["cart_0"]["peers"]["cart_1"]["udp_tx_port"]
                        tx.sendto(b"unicast_0_to_1", ("127.0.0.1", u_port))
                        await asyncio.sleep(0.06)
                        self.assertEqual(rx_socks["cart_1"].recv(64), b"unicast_0_to_1")
                        with self.assertRaises(BlockingIOError):
                            rx_socks["cart_2"].recv(64)

                        # 3. Range cutoff: move cart_2 to x=-14.0 (> 10 m max_range_m); broadcast reaches cart_1 only!
                        daemon.gt.set_pose("cart_2", -14.0, 0.0, 0.02, 0.0)
                        tx.sendto(b"range_check", ("127.0.0.1", plan["robots"]["cart_0"]["udp_bcast_tx_port"]))
                        await asyncio.sleep(0.06)
                        self.assertEqual(rx_socks["cart_1"].recv(64), b"range_check")
                        with self.assertRaises(BlockingIOError):
                            rx_socks["cart_2"].recv(64)

                        # 4. Restore cart_2 in range, inject HTTP fault blackout on cart_0 -> cart_1.
                        daemon.gt.set_pose("cart_2", -2.30, 0.0, 0.02, 0.0)
                        ctl = f"http://127.0.0.1:{plan['control_port']}"

                        def _http(method: str, path: str, body: dict | None = None) -> dict:
                            data = None if body is None else json.dumps(body).encode("utf-8")
                            req = urllib.request.Request(
                                ctl + path, data=data, method=method, headers={"Content-Type": "application/json"}
                            )
                            with urllib.request.urlopen(req, timeout=2.0) as resp:
                                return json.loads(resp.read().decode("utf-8"))

                        f_resp = await asyncio.to_thread(
                            _http, "POST", "/fault", {"src": "cart_0", "dst": "cart_1", "action": "blackout"}
                        )
                        self.assertTrue(f_resp["ok"])
                        tx.sendto(b"after_blackout", ("127.0.0.1", plan["robots"]["cart_0"]["udp_bcast_tx_port"]))
                        await asyncio.sleep(0.06)
                        self.assertEqual(rx_socks["cart_2"].recv(64), b"after_blackout")
                        with self.assertRaises(BlockingIOError):
                            rx_socks["cart_1"].recv(64)

                        # Clear fault -> cart_1 receives again.
                        c_resp = await asyncio.to_thread(
                            _http, "POST", "/fault", {"src": "cart_0", "dst": "cart_1", "action": "clear"}
                        )
                        self.assertTrue(c_resp["ok"])
                        tx.sendto(b"recovered", ("127.0.0.1", plan["robots"]["cart_0"]["udp_bcast_tx_port"]))
                        await asyncio.sleep(0.06)
                        self.assertEqual(rx_socks["cart_1"].recv(64), b"recovered")
                        self.assertEqual(rx_socks["cart_2"].recv(64), b"recovered")

                        # 5. TCP/ZMQ peer proxy from cart_1 -> cart_0's d2d_pub_port delivers intact bytes.
                        async def _echo_pub(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                            data = await reader.readexactly(16)
                            writer.write(b"PUB:" + data)
                            await writer.drain()
                            writer.close()
                            await writer.wait_closed()

                        pub_srv = await asyncio.start_server(_echo_pub, "127.0.0.1", pub_base, reuse_address=True)
                        try:
                            proxy_port = plan["robots"]["cart_1"]["peers"]["cart_0"]["tcp_proxy_port"]
                            r, w = await asyncio.open_connection("127.0.0.1", proxy_port)
                            w.write(b"0123456789abcdef")
                            await w.drain()
                            reply = await asyncio.wait_for(r.readexactly(20), timeout=2.0)
                            self.assertEqual(reply, b"PUB:0123456789abcdef")
                            w.close()
                            await w.wait_closed()
                        finally:
                            pub_srv.close()
                            await pub_srv.wait_closed()

                        # 6. Telemetry /status reports accurate distances and drop counters.
                        st = await asyncio.to_thread(_http, "GET", "/status")
                        self.assertTrue(st["ok"])
                        self.assertAlmostEqual(st["links"]["cart_0->cart_1"]["distance_m"], 1.15, delta=1e-3)
                        self.assertAlmostEqual(st["links"]["cart_0->cart_2"]["distance_m"], 2.30, delta=1e-3)
                        self.assertGreaterEqual(st["links"]["cart_0->cart_1"]["dropped_fault"], 1)
                        self.assertGreaterEqual(st["links"]["cart_0->cart_2"]["dropped_range"], 1)
                    finally:
                        tx.close()
                        for s in rx_socks.values():
                            s.close()
                finally:
                    await daemon.close()
                self.assertFalse(os.path.exists(ready_path))

        asyncio.run(_scenario())


if __name__ == "__main__":
    unittest.main()
