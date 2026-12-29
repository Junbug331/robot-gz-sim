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
            # All D2D ports are disjoint from GZS1, web, ZMQ, and cart_peers link ports.
            d2d_ports = set(mesh["daemon_bind_ports"]) | {
                rm["udp_rx_port"] for rm in mesh["robots"].values()
            }
            self.assertEqual(len(d2d_ports), 1 + 3 * 2 + 6 * 2)  # ctl + 3*(rx+bcast) + 6*(udp+tcp) = 19
            other_ports = set(resolved["all_active_ports"]) | {
                p
                for r in resolved["robots"]
                for p in (r["web_port"], r["d2d_pub_port"], r["d2d_sub_port"], r["d2d_link_port"])
            }
            self.assertTrue(d2d_ports.isdisjoint(other_ports))
            self.assertEqual([r["d2d_link_port"] for r in resolved["robots"]], [5570, 5571, 5572])
            self.assertEqual([r["cart_peers_name"] for r in resolved["robots"]], ["cart-0", "cart-1", "cart-2"])
            self.assertEqual(resolved["d2d"]["time_base"], "wall")
            self.assertTrue(resolved["d2d"]["stage_cart_peers"])

        vision_res = cfc.load_fleet_file(
            os.path.join(SIM_DIR, "fleets", "smart_cart_convoy_3_d2d_vision.fleet.yaml"), sim_dir=SIM_DIR
        )
        by_name = {r["name"]: r for r in vision_res["robots"]}
        self.assertTrue(by_name["cart_0"]["enable_cameras"])
        self.assertTrue(by_name["cart_0"]["disable_camera_0"])
        self.assertFalse(by_name["cart_1"]["enable_cameras"])
        self.assertFalse(by_name["cart_2"]["enable_cameras"])

    def test_gz_gate_exact_yaml_opt_in_cart_peers_and_n10_disjoint_link_ports(self) -> None:
        # Exact fleet schema used by D2D gz_gate.py (d2d: {mode: passthrough}, web_port 19091..19093).
        gz_gate_raw = {
            "fleet_schema_version": 1,
            "world": "basic/calibration_room.sdf",
            "fleet_seed": 20261229,
            "transport_mode": "gzs1",
            "d2d": {"mode": "passthrough"},
            "robots": [
                {"name": "smart_cart", "role": "lead", "model": "trolley_cart", "port_base": 28550, "web_port": 19091, "spawn": {"x": 0.0, "y": -1.8}},
                {"name": "smart_cart2", "role": "peer", "model": "trolley_cart", "port_base": 28650, "web_port": 19092, "spawn": {"x": 0.0, "y": 0.0}},
                {"name": "smart_cart3", "role": "peer", "model": "trolley_cart", "port_base": 28750, "web_port": 19093, "spawn": {"x": 0.0, "y": 1.8}},
            ],
        }
        res = cfc.validate_and_resolve_fleet(gz_gate_raw, sim_dir=SIM_DIR)
        self.assertFalse(res["d2d"]["stage_cart_peers"])  # Must stay False by default so gz_gate refusal test passes.
        self.assertEqual(res["d2d"]["time_base"], "wall")
        self.assertEqual([r["d2d_link_port"] for r in res["robots"]], [5570, 5571, 5572])
        self.assertEqual([r["cart_peers_name"] for r in res["robots"]], ["smart-cart", "smart-cart2", "smart-cart3"])

        plan = dms.build_mesh_plan_from_resolved_fleet(res)
        cp_map = dms.build_cart_peers_config_map(plan)
        self.assertEqual(cp_map["smart_cart"]["robots"], "")
        self.assertEqual(cp_map["smart_cart"]["port"], 5570)
        p2_to_1 = plan["robots"]["smart_cart2"]["peers"]["smart_cart"]["tcp_proxy_port"]
        self.assertEqual(cp_map["smart_cart2"]["robots"], f"smart-cart 127.0.0.1:{p2_to_1}")
        p3_to_1 = plan["robots"]["smart_cart3"]["peers"]["smart_cart"]["tcp_proxy_port"]
        p3_to_2 = plan["robots"]["smart_cart3"]["peers"]["smart_cart2"]["tcp_proxy_port"]
        self.assertEqual(
            cp_map["smart_cart3"]["robots"],
            f"smart-cart 127.0.0.1:{p3_to_1}, smart-cart2 127.0.0.1:{p3_to_2}",
        )
        for doc in cp_map.values():
            self.assertNotIn("team_code", doc)
            self.assertNotIn("_", doc["name"])

        # Explicit cart_peers_name containing an underscore must be refused.
        bad_cp = dict(gz_gate_raw)
        bad_cp["robots"] = [dict(r) for r in gz_gate_raw["robots"]]
        bad_cp["robots"][0]["cart_peers_name"] = "smart_cart_bad"
        with self.assertRaises(ValueError):
            cfc.validate_and_resolve_fleet(bad_cp, sim_dir=SIM_DIR)

        # N=10 fleet must allocate strictly disjoint default d2d_link_port without colliding with d2d_pub/sub.
        n10_raw = {
            "fleet_schema_version": 1,
            "world": "basic/calibration_room.sdf",
            "d2d": {"enabled": True, "mode": "passthrough"},
            "robots": [
                {"name": f"cart_{i}", "model": "trolley_cart", "spawn": {"x": float(i * 2), "y": 0.0}}
                for i in range(10)
            ],
        }
        n10_res = cfc.validate_and_resolve_fleet(n10_raw, sim_dir=SIM_DIR)
        n10_ports = [
            p
            for r in n10_res["robots"]
            for p in (r["web_port"], r["d2d_pub_port"], r["d2d_sub_port"], r["d2d_link_port"])
        ]
        self.assertEqual(len(n10_ports), len(set(n10_ports)))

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
            "smart_cart_convoy_g4_cutin_closed12",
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
                self.assertIn("<trigger_robot_model>cart_1</trigger_robot_model>", sdf_text)
                self.assertIn("<trigger_line_xy>0.17 2.50 0.17 -2.50</trigger_line_xy>", sdf_text)
                self.assertIn("<trigger_line_crossing>true</trigger_line_crossing>", sdf_text)
                self.assertIn("<trigger_line_side>positive</trigger_line_side>", sdf_text)
                # Verify open 5.345 m gap behind cart_0 and west wall clear of cart_2 (-7.30).
                spawns_by_name = {s["name"]: s for s in meta["convoy_spawns"]}
                self.assertAlmostEqual(spawns_by_name["cart_0"]["x"], 0.00, places=2)
                self.assertAlmostEqual(spawns_by_name["cart_1"]["x"], -6.15, places=2)
                self.assertAlmostEqual(spawns_by_name["cart_2"]["x"], -7.30, places=2)
                min_wall_x = min(v[0] for v in meta["outer_wall_verts_ccw"])
                self.assertLessEqual(min_wall_x, -9.50)
                # Verify cart_1 trigger nose is 3.60 m before cross_x=4.20, leaving >=2.0 m at 2.0 m/s
                # when person's body enters strip (0.757 s).
                cp = meta["crossing_person"]
                self.assertAlmostEqual(cp["cross_x_m"] - (cp["trigger_line_x_m"] + 0.43), 3.60, places=2)
                t_enter = 0.757  # 0.62 m (y=-1.00 -> -0.38) at 1.20 m/s, 2.5 m/s^2 accel
                cart1_margin_at_2p0 = (cp["cross_x_m"] - (cp["trigger_line_x_m"] + 0.43)) - 2.00 * t_enter
                self.assertGreaterEqual(cart1_margin_at_2p0, 2.00)
                dt_trig_1p8 = (cp["trigger_line_x_m"] - spawns_by_name["cart_1"]["x"]) / 1.80
                cart0_rear_at_enter = 1.20 * (dt_trig_1p8 + t_enter) - 0.375
                self.assertGreaterEqual(cart0_rear_at_enter - cp["cross_x_m"], 0.50)
                # Crossing person stays >= 1.5 m clear of every static rack.
                for wp in cp["waypoints"]:
                    for obs in meta.get("obstacles", []):
                        cx, cy = obs["center_xy"]
                        sx, sy = obs["size_xy"]
                        dx = max(0.0, abs(wp["x"] - cx) - sx / 2.0)
                        dy = max(0.0, abs(wp["y"] - cy) - sy / 2.0)
                        self.assertGreater(math.hypot(dx, dy), 1.50)
            if stem == "smart_cart_convoy_g4_cutin_closed12":
                self.assertIn("crossing_person", model_names)
                with open(sdf_path, encoding="utf-8") as fh:
                    sdf_text = fh.read()
                self.assertIn("<trigger_robot_model>cart_0</trigger_robot_model>", sdf_text)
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
                     "d2d_pub_port": pub_base, "d2d_sub_port": pub_base + 1, "d2d_link_port": pub_base + 6,
                     "spawn": {"x": 0.0, "y": 0.0}},
                    {"name": "cart_1", "role": "follower", "model": "trolley_cart", "web_port": port_base + 151,
                     "d2d_pub_port": pub_base + 2, "d2d_sub_port": pub_base + 3, "d2d_link_port": pub_base + 7,
                     "spawn": {"x": -1.15, "y": 0.0}},
                    {"name": "cart_2", "role": "follower", "model": "trolley_cart", "web_port": port_base + 152,
                     "d2d_pub_port": pub_base + 4, "d2d_sub_port": pub_base + 5, "d2d_link_port": pub_base + 8,
                     "spawn": {"x": -2.30, "y": 0.0}},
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

                        # 5. TCP peer proxy from cart_1 -> cart_0's dedicated d2d_link_port delivers intact bytes.
                        async def _echo_link(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                            data = await reader.readexactly(16)
                            writer.write(b"LINK:" + data)
                            await writer.drain()
                            writer.close()
                            await writer.wait_closed()

                        link_srv = await asyncio.start_server(_echo_link, "127.0.0.1", pub_base + 6, reuse_address=True)
                        try:
                            proxy_port = plan["robots"]["cart_1"]["peers"]["cart_0"]["tcp_proxy_port"]
                            r, w = await asyncio.open_connection("127.0.0.1", proxy_port)
                            w.write(b"0123456789abcdef")
                            await w.drain()
                            reply = await asyncio.wait_for(r.readexactly(21), timeout=2.0)
                            self.assertEqual(reply, b"LINK:0123456789abcdef")
                            w.close()
                            await w.wait_closed()
                        finally:
                            link_srv.close()
                            await link_srv.wait_closed()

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

    def test_tcp_silent_blackout_bidirectional_hold_new_connect_self_close_and_reset(self) -> None:
        async def _scenario() -> None:
            port_base = _find_free_port_block()
            link_base = port_base + 140
            raw = {
                "fleet_schema_version": 1,
                "world": "human_interaction/smart_cart_convoy_3_turn.sdf",
                "fleet_seed": 88,
                "d2d": {
                    "enabled": True,
                    "mode": "impaired",
                    "time_base": "wall",
                    "port_base": port_base,
                    "latency_ms": 0.0,
                    "jitter_ms": 0.0,
                    "loss_prob": 0.0,
                    "burst_prob": 0.0,
                    "max_range_m": 10.0,
                },
                "robots": [
                    {"name": "cart_0", "model": "trolley_cart", "web_port": port_base + 160,
                     "d2d_pub_port": link_base + 10, "d2d_sub_port": link_base + 11, "d2d_link_port": link_base,
                     "spawn": {"x": 0.0, "y": 0.0}},
                    {"name": "cart_1", "model": "trolley_cart", "web_port": port_base + 161,
                     "d2d_pub_port": link_base + 12, "d2d_sub_port": link_base + 13, "d2d_link_port": link_base + 1,
                     "spawn": {"x": -1.15, "y": 0.0}},
                ],
            }
            resolved = cfc.validate_and_resolve_fleet(raw, sim_dir=SIM_DIR)
            plan = dms.build_mesh_plan_from_resolved_fleet(resolved)
            plan["gt_endpoints"] = {}
            plan["sim_clock_endpoint"] = None

            server_received: list[bytes] = []
            server_conn_count = 0

            async def _echo_server(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                nonlocal server_conn_count
                server_conn_count += 1
                try:
                    while True:
                        data = await reader.read(1024)
                        if not data:
                            break
                        server_received.append(data)
                        writer.write(data)
                        await writer.drain()
                except (ConnectionError, OSError):
                    pass
                finally:
                    writer.close()
                    try:
                        await writer.wait_closed()
                    except OSError:
                        pass

            srv = await asyncio.start_server(_echo_server, "127.0.0.1", link_base, reuse_address=True)
            daemon = dms.D2DMeshDaemon(plan)
            await daemon.start()
            w_handles: list[asyncio.StreamWriter] = []
            try:
                daemon.gt.set_pose("cart_0", 0.0, 0.0)
                daemon.gt.set_pose("cart_1", -1.15, 0.0)
                proxy_port = plan["robots"]["cart_1"]["peers"]["cart_0"]["tcp_proxy_port"]

                # 1. Open connection works normally.
                r1, w1 = await asyncio.open_connection("127.0.0.1", proxy_port)
                w_handles.append(w1)
                w1.write(b"MSG0")
                await w1.drain()
                self.assertEqual(await asyncio.wait_for(r1.readexactly(4), timeout=1.0), b"MSG0")

                # 2. One-way blackout (cart_0 -> cart_1 ONLY) must stall BOTH directions silently without closing.
                code, _ = daemon.apply_fault_request({"src": "cart_0", "dst": "cart_1", "action": "blackout"})
                self.assertEqual(code, 200)
                w1.write(b"HELD1_")
                await w1.drain()
                await asyncio.sleep(0.03)
                w1.write(b"HELD2")
                await w1.drain()
                # Verify silent hold: no reply and NO EOF during blackout!
                with self.assertRaises(asyncio.TimeoutError):
                    await asyncio.wait_for(r1.read(64), timeout=0.15)
                self.assertEqual(server_received, [b"MSG0"])  # Forward direction also stalled by reverse one-way fault!

                # Clear blackout -> held bytes arrive in exact FIFO order ONCE on the same open socket.
                daemon.apply_fault_request({"src": "cart_0", "dst": "cart_1", "action": "clear"})
                rep_held = await asyncio.wait_for(r1.readexactly(len(b"HELD1_HELD2")), timeout=1.5)
                self.assertEqual(rep_held, b"HELD1_HELD2")
                self.assertEqual(b"".join(server_received[1:]), b"HELD1_HELD2")

                # 3. Out-of-range silent hold (> 10 m) -> holds silently without closing, flushes on return in range.
                daemon.gt.set_pose("cart_0", 25.0, 0.0)
                w1.write(b"RANGE_MSG")
                await w1.drain()
                with self.assertRaises(asyncio.TimeoutError):
                    await asyncio.wait_for(r1.read(64), timeout=0.15)
                daemon.gt.set_pose("cart_0", 0.0, 0.0)
                rep = await asyncio.wait_for(r1.readexactly(len(b"RANGE_MSG")), timeout=1.0)
                self.assertEqual(rep, b"RANGE_MSG")

                # 4. Separate action="reset" closes active TCP connection immediately.
                code_rst, resp_rst = daemon.apply_fault_request({"src": "cart_0", "dst": "cart_1", "action": "reset"})
                self.assertEqual(code_rst, 200)
                self.assertGreaterEqual(resp_rst["reset_connections"], 1)
                eof_bytes = await asyncio.wait_for(r1.read(64), timeout=1.0)
                self.assertEqual(eof_bytes, b"")
                w1.close()
                await w1.wait_closed()

                # 5. New connect during blackout:
                #    - Client A connects, writes bytes, and closes itself during blackout -> held bytes DROPPED!
                #    - Client B connects, writes bytes, stays open -> flushed once when blackout clears!
                conns_before = server_conn_count
                daemon.apply_fault_request({"src": "cart_1", "dst": "cart_0", "action": "blackout"})
                r_a, w_a = await asyncio.open_connection("127.0.0.1", proxy_port)
                w_handles.append(w_a)
                w_a.write(b"STALE_DROPPED")
                await w_a.drain()
                await asyncio.sleep(0.05)
                w_a.close()
                await w_a.wait_closed()
                await asyncio.sleep(0.05)
                self.assertEqual(server_conn_count, conns_before)  # Never dialed upstream during blackout.

                r_b, w_b = await asyncio.open_connection("127.0.0.1", proxy_port)
                w_handles.append(w_b)
                w_b.write(b"LIVE_HELD")
                await w_b.drain()
                await asyncio.sleep(0.08)
                self.assertEqual(server_conn_count, conns_before)  # Still held silently.

                daemon.apply_fault_request({"src": "cart_1", "dst": "cart_0", "action": "clear"})
                rep_b = await asyncio.wait_for(r_b.readexactly(len(b"LIVE_HELD")), timeout=1.0)
                self.assertEqual(rep_b, b"LIVE_HELD")
                self.assertNotIn(b"STALE_DROPPED", b"".join(server_received))
                self.assertGreater(daemon.channels[("cart_1", "cart_0")].tcp_dropped_on_close_bytes, 0)
                w_b.close()
                await w_b.wait_closed()
            finally:
                for wh in w_handles:
                    if not wh.is_closing():
                        wh.close()
                        try:
                            await wh.wait_closed()
                        except OSError:
                            pass
                await daemon.close()
                srv.close()
                await srv.wait_closed()

        asyncio.run(_scenario())

    def test_tcp_pipelined_delay_no_clumping_and_exponential_rto_backoff(self) -> None:
        # 1. Verify pipelined timestamped TCP delay queue (5 chunks spaced 20 ms apart with 120 ms one-way delay
        #    must finish in ~200 ms, NOT 5*120 = 600 ms!).
        async def _pipeline_check() -> None:
            port_base = _find_free_port_block()
            link_port = port_base + 140
            raw = {
                "fleet_schema_version": 1,
                "world": "human_interaction/smart_cart_convoy_3_turn.sdf",
                "fleet_seed": 99,
                "d2d": {
                    "enabled": True,
                    "mode": "impaired",
                    "time_base": "wall",
                    "port_base": port_base,
                    "latency_ms": 120.0,
                    "jitter_ms": 0.0,
                    "loss_prob": 0.0,
                    "burst_prob": 0.0,
                },
                "robots": [
                    {"name": "cart_0", "model": "trolley_cart", "web_port": port_base + 160,
                     "d2d_pub_port": link_port + 10, "d2d_sub_port": link_port + 11, "d2d_link_port": link_port,
                     "spawn": {"x": 0.0, "y": 0.0}},
                    {"name": "cart_1", "model": "trolley_cart", "web_port": port_base + 161,
                     "d2d_pub_port": link_port + 12, "d2d_sub_port": link_port + 13, "d2d_link_port": link_port + 1,
                     "spawn": {"x": -1.15, "y": 0.0}},
                ],
            }
            resolved = cfc.validate_and_resolve_fleet(raw, sim_dir=SIM_DIR)
            plan = dms.build_mesh_plan_from_resolved_fleet(resolved)
            plan["gt_endpoints"] = {}
            plan["sim_clock_endpoint"] = None

            loop = asyncio.get_running_loop()
            arrivals: list[tuple[float, bytes]] = []
            got_all = asyncio.Event()

            async def _sink(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                total = 0
                try:
                    while total < 40:
                        data = await reader.read(64)
                        if not data:
                            break
                        arrivals.append((loop.time(), data))
                        total += len(data)
                    got_all.set()
                finally:
                    writer.close()
                    try:
                        await writer.wait_closed()
                    except OSError:
                        pass

            srv = await asyncio.start_server(_sink, "127.0.0.1", link_port, reuse_address=True)
            daemon = dms.D2DMeshDaemon(plan)
            await daemon.start()
            try:
                proxy_port = plan["robots"]["cart_1"]["peers"]["cart_0"]["tcp_proxy_port"]
                _, w = await asyncio.open_connection("127.0.0.1", proxy_port)
                t0 = loop.time()
                for k in range(5):
                    w.write(f"CHUNK_{k:02d}".encode("ascii"))
                    await w.drain()
                    if k < 4:
                        await asyncio.sleep(0.020)
                await asyncio.wait_for(got_all.wait(), timeout=1.5)
                t_first = arrivals[0][0] - t0
                t_last = arrivals[-1][0] - t0
                # First chunk arrives after ~120 ms; 5th chunk (sent at +80 ms) arrives after ~200 ms, NOT 600 ms.
                self.assertGreaterEqual(t_first, 0.100)
                self.assertLess(t_last, 0.360)
                self.assertEqual(b"".join(d for _, d in arrivals), b"CHUNK_00CHUNK_01CHUNK_02CHUNK_03CHUNK_04")
                w.close()
                await w.wait_closed()
            finally:
                await daemon.close()
                srv.close()
                await srv.wait_closed()

        asyncio.run(_pipeline_check())

        # 2. Verify RFC 6298 exponential TCP RTO backoff on 5% (200 ms RTT) and 10% (1.2 s RTT) loss profiles.
        ch_200 = dms.MeshLinkChannel(
            "cart_1", "cart_0", mode="impaired", latency_ms=100.0, jitter_ms=0.0,
            loss_prob=0.05, tcp_rto_base_ms=200.0, tcp_rto_max_ms=4000.0, seed=12345,
        )
        delays_clean = []
        delays_retrans_1 = []
        delays_retrans_2 = []
        for k in range(1000):
            d, rtx = ch_200.sample_tcp_delivery(float(k), 2.0, 64)
            if rtx == 0:
                delays_clean.append(d)
            elif rtx == 1:
                delays_retrans_1.append(d)
            elif rtx == 2:
                delays_retrans_2.append(d)
        self.assertGreater(len(delays_clean), 850)
        self.assertGreater(len(delays_retrans_1), 20)
        self.assertAlmostEqual(delays_clean[0], 0.100, places=6)
        # 1st retransmit adds RTO = max(0.200, 2*0.100) = 0.200 s -> total 0.300 s.
        self.assertAlmostEqual(delays_retrans_1[0], 0.300, places=6)
        if delays_retrans_2:
            # 2nd retransmit doubles RTO (+0.400 s) -> total 0.100 + 0.200 + 0.400 = 0.700 s.
            self.assertAlmostEqual(delays_retrans_2[0], 0.700, places=6)

        ch_1200 = dms.MeshLinkChannel(
            "cart_1", "cart_0", mode="impaired", latency_ms=600.0, jitter_ms=0.0,
            loss_prob=0.10, tcp_rto_base_ms=200.0, tcp_rto_max_ms=4000.0, seed=54321,
        )
        rtx1_1200 = [d for k in range(400) for d, rtx in (ch_1200.sample_tcp_delivery(float(k), 2.0, 64),) if rtx == 1]
        self.assertGreater(len(rtx1_1200), 10)
        # At 600 ms one-way (1.2 s RTT), 1st retransmit adds max(0.200, 1.200) = 1.200 s -> 1.800 s total.
        self.assertAlmostEqual(rtx1_1200[0], 1.800, places=6)

    def test_min_1s_rtf_tracking_and_wall_vs_sim_time_base(self) -> None:
        clk = dms.SimTimeTracker(None)
        sim_ns = 0
        wall_s = 100.0
        clk.observe(sim_ns, paused=False, wall_s=wall_s)
        # 1.2 s at 1.0x
        for _ in range(12):
            wall_s += 0.1
            sim_ns += 100_000_000
            clk.observe(sim_ns, paused=False, wall_s=wall_s)
        # 1.2 s dip at 0.70x
        for _ in range(12):
            wall_s += 0.1
            sim_ns += 70_000_000
            clk.observe(sim_ns, paused=False, wall_s=wall_s)
        # 1.2 s recovery at 1.0x
        for _ in range(12):
            wall_s += 0.1
            sim_ns += 100_000_000
            clk.observe(sim_ns, paused=False, wall_s=wall_s)
        self.assertGreaterEqual(clk.rtf_1s_samples, 3)
        self.assertIsNotNone(clk.min_1s_rtf)
        self.assertAlmostEqual(clk.min_1s_rtf, 0.70, delta=0.05)
        self.assertIsNotNone(clk.mean_rtf())
        self.assertAlmostEqual(clk.mean_rtf(), 0.90, delta=0.05)

        # Wall time_base keeps delay invariant to clock.rtf; sim time_base scales by 1/rtf.
        dummy_plan = {
            "mode": "impaired", "time_base": "wall", "control_port": 19999,
            "robots": {
                "cart_0": {"peers": {"cart_1": {"udp_tx_port": 1, "tcp_proxy_port": 2}}, "udp_rx_port": 3, "udp_bcast_tx_port": 4, "d2d_pub_port": 5, "d2d_link_port": 6},
                "cart_1": {"peers": {"cart_0": {"udp_tx_port": 7, "tcp_proxy_port": 8}}, "udp_rx_port": 9, "udp_bcast_tx_port": 10, "d2d_pub_port": 11, "d2d_link_port": 12},
            },
        }
        d_wall = dms.D2DMeshDaemon(dummy_plan, time_base_override="wall")
        d_wall.clock.has_clock = True
        d_wall.clock.rtf = 4.0
        self.assertAlmostEqual(d_wall.delay_to_wall_s(0.200), 0.200, places=6)

        d_sim = dms.D2DMeshDaemon(dummy_plan, time_base_override="sim")
        d_sim.clock.has_clock = True
        d_sim.clock.rtf = 4.0
        self.assertAlmostEqual(d_sim.delay_to_wall_s(0.200), 0.050, places=6)

    def test_convoy_g7a_and_g7b_turnback_scenes_geometry_and_clearances(self) -> None:
        sys.path.insert(0, os.path.join(SIM_DIR, "scripts", "generators"))
        import generate_convoy_world as gcw

        # G7a: exact 3.00 m clear aisle, worker walks 12 m, turns left, returns at y=+0.70 m to x=-6.70 m.
        sdf_a, meta_a = gcw.generate_g7a_turnback_wide()
        self.assertEqual(meta_a["gate"], "G7a")
        self.assertAlmostEqual(meta_a["aisle_clear_between_racks_m"], 3.00, places=4)
        self.assertEqual([s["x"] for s in meta_a["convoy_spawns"]], [0.0, -1.15, -2.30])
        wps_a = meta_a["worker"]["waypoints"]
        self.assertEqual(len(wps_a), 4)
        self.assertAlmostEqual(wps_a[1]["x"] - wps_a[0]["x"], 12.0, places=4)
        self.assertGreater(wps_a[1]["hold_s"], 0.0)
        self.assertAlmostEqual(wps_a[2]["y"], 0.70, places=4)
        self.assertAlmostEqual(wps_a[3]["x"], -6.70, places=4)
        self.assertAlmostEqual(wps_a[3]["y"], 0.70, places=4)
        self.assertIn("<turn_180_duration_s>1.80</turn_180_duration_s>", sdf_a)
        clr_a = meta_a["worker_return_clearances_m"]
        self.assertGreater(clr_a["leg_to_centered_cart_wheel_m"], 0.25)
        self.assertGreater(clr_a["arm_to_north_rack_post_col_m"], 0.50)

        # G7b default (1.50 m clear): absorbs +-5 cm cart_0 drift and clears rack posts cleanly.
        sdf_b, meta_b = gcw.generate_g7b_turnback_narrow()
        self.assertEqual(meta_b["gate"], "G7b")
        self.assertAlmostEqual(meta_b["aisle_clear_between_racks_m"], 1.50, places=4)
        self.assertEqual([s["x"] for s in meta_b["convoy_spawns"]], [0.0, -1.15, -2.30])
        clr_b = meta_b["worker_return_clearances_m"]
        self.assertGreaterEqual(clr_b["leg_to_centered_cart_wheel_m"], 0.050)
        self.assertGreaterEqual(clr_b["arm_to_north_rack_visual_m"], 0.020)
        self.assertGreaterEqual(clr_b["arm_to_north_rack_post_col_m"], 0.025)
        self.assertIn("<turn_180_duration_s>1.80</turn_180_duration_s>", sdf_b)
        # Verify no rack or pillar encroaches inside +-0.75 m clear strip.
        for ob in meta_b["obstacles"]:
            cy = ob["center_xy"][1]
            hy = ob["size_xy"][1] * 0.5
            inner_y = abs(cy) - hy
            self.assertGreaterEqual(inner_y, 0.750 - 1e-6, f"{ob['name']} encroaches aisle: {inner_y}")

        # G7b at strict 1.40 m override still has positive 3D clearance (~10.5 mm leg-to-cart, 15 mm arm-to-post).
        _, meta_b140 = gcw.generate_g7b_turnback_narrow(aisle_clear_m=1.40)
        self.assertGreater(meta_b140["worker_return_clearances_m"]["leg_to_centered_cart_wheel_m"], 0.009)
        self.assertGreater(meta_b140["worker_return_clearances_m"]["arm_to_north_rack_post_col_m"], 0.014)

    def test_convoy_nonrepeating_halls_under_70pct_and_repeating_halls_preserved(self) -> None:
        """At z=0.135 m, shifting walls/racks along the aisle by any |ds|>1 m keeps <=70% overlap within 8 m ahead."""
        import numpy as np

        def _parse_pose(txt: str | None) -> tuple[float, float, float, float, float, float]:
            vals = [float(x) for x in (txt or "0 0 0 0 0 0").split()]
            vals += [0.0] * (6 - len(vals))
            return tuple(vals[:6])

        def _compose_2d(p1: tuple[float, ...], p2: tuple[float, ...]) -> tuple[float, ...]:
            c, s = math.cos(p1[5]), math.sin(p1[5])
            return (p1[0] + c * p2[0] - s * p2[1], p1[1] + s * p2[0] + c * p2[1], p1[2] + p2[2], 0.0, 0.0, p1[5] + p2[5])

        def _extract_segs(sdf_path: str, z_slice: float = 0.135) -> np.ndarray:
            root = ET.parse(sdf_path).getroot()
            world = root.find("world")
            segs: list[tuple[float, float, float, float]] = []
            for model in world.findall("model"):
                if model.attrib.get("name", "") in (
                    "ground_plane",
                    "warehouse_ceiling",
                    "warehouse_ceiling_blobs",
                    "walking_worker",
                    "crossing_person",
                ):
                    continue
                st = model.find("static")
                if st is None or (st.text or "").strip().lower() != "true":
                    continue
                mp = _parse_pose(model.findtext("pose"))
                for link in model.findall("link"):
                    lp = _compose_2d(mp, _parse_pose(link.findtext("pose")))
                    for col in link.findall("collision"):
                        cp = _compose_2d(lp, _parse_pose(col.findtext("pose")))
                        box = col.find("geometry/box")
                        if box is None:
                            continue
                        sx, sy, sz = [float(v) for v in (box.findtext("size") or "").split()]
                        if not (cp[2] - 0.5 * sz <= z_slice <= cp[2] + 0.5 * sz):
                            continue
                        c, s = math.cos(cp[5]), math.sin(cp[5])
                        hx, hy = 0.5 * sx, 0.5 * sy
                        pts = [(cp[0] + c * dx - s * dy, cp[1] + s * dx + c * dy) for dx, dy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
                        for i in range(4):
                            segs.append((pts[i][0], pts[i][1], pts[(i + 1) % 4][0], pts[(i + 1) % 4][1]))
            return np.array(segs, dtype=np.float64)

        def _max_overlap(sdf_path: str, legs: list[tuple[str, tuple[float, float], tuple[float, float]]], tol: float = 0.10) -> float:
            segs = _extract_segs(sdf_path, 0.135)
            x1s = segs[:, 0][None, :]
            y1s = segs[:, 1][None, :]
            sx = (segs[:, 2] - segs[:, 0])[None, :]
            sy = (segs[:, 3] - segs[:, 1])[None, :]
            l2 = np.maximum(sx * sx + sy * sy, 1e-12)
            worst = 0.0
            for _, (x0, y0), (x1, y1) in legs:
                length = math.hypot(x1 - x0, y1 - y0)
                tx, ty = (x1 - x0) / length, (y1 - y0) / length
                ang0 = math.atan2(ty, tx)
                angles = ang0 + np.linspace(-math.pi / 2.0, math.pi / 2.0, 180, endpoint=True)
                dx = np.cos(angles)[:, None]
                dy = np.sin(angles)[:, None]
                denom = dx * sy - dy * sx
                shifts = np.concatenate([np.arange(-length, -1.04, 0.25), np.arange(1.05, length + 0.01, 0.25)])
                for s_pos in np.arange(0.0, max(0.1, length - 4.0), 1.25):
                    ox, oy = x0 + s_pos * tx, y0 + s_pos * ty
                    rx, ry = x1s - ox, y1s - oy
                    with np.errstate(divide="ignore", invalid="ignore"):
                        t = (rx * sy - ry * sx) / denom
                        u = (rx * dy - ry * dx) / denom
                    valid = (np.abs(denom) > 1e-12) & (t > 1e-4) & (u >= -1e-6) & (u <= 1.0 + 1e-6)
                    tmin = np.min(np.where(valid, t, np.inf), axis=1)
                    ok = np.isfinite(tmin)
                    hx = ox + tmin[ok] * np.cos(angles[ok])
                    hy = oy + tmin[ok] * np.sin(angles[ok])
                    along = (hx - ox) * tx + (hy - oy) * ty
                    keep = (along >= 0.0) & (along <= 8.0) & (np.hypot(hx - ox, hy - oy) <= 11.5)
                    pts_x, pts_y = hx[keep], hy[keep]
                    if len(pts_x) < 20:
                        continue
                    for ds in shifts:
                        px = (pts_x + ds * tx)[:, None]
                        py = (pts_y + ds * ty)[:, None]
                        uu = np.clip(((px - x1s) * sx + (py - y1s) * sy) / l2, 0.0, 1.0)
                        d2 = np.min((px - (x1s + uu * sx)) ** 2 + (py - (y1s + uu * sy)) ** 2, axis=1)
                        worst = max(worst, float(np.mean(d2 <= tol * tol)))
            return worst

        def _is_simple_ccw_polygon(verts: list[list[float]]) -> bool:
            n = len(verts)
            if n < 4:
                return False
            area2 = sum(verts[i][0] * verts[(i + 1) % n][1] - verts[(i + 1) % n][0] * verts[i][1] for i in range(n))
            if area2 <= 0.0:
                return False

            def _orient(a: list[float], b: list[float], c: list[float]) -> float:
                return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

            for i in range(n):
                a, b = verts[i], verts[(i + 1) % n]
                for j in range(i + 2, n):
                    if i == 0 and j == n - 1:
                        continue
                    c, d = verts[j], verts[(j + 1) % n]
                    o1, o2 = _orient(a, b, c), _orient(a, b, d)
                    o3, o4 = _orient(c, d, a), _orient(c, d, b)
                    if (o1 * o2 < -1e-9) and (o3 * o4 < -1e-9):
                        return False
            return True

        scenes = [
            ("smart_cart_convoy_g1_straight25", [("main", (-2.3, 0.0), (26.55, 0.0))]),
            ("smart_cart_convoy_g2_corner90", [("leg1", (-2.3, 0.0), (10.0, 0.0)), ("leg2", (12.0, 2.0), (12.0, 15.0))]),
            ("smart_cart_convoy_g3_three_stops", [("main", (-2.3, 0.0), (29.55, 0.0))]),
            ("smart_cart_convoy_g4_cutin", [("main", (-7.3, 0.0), (27.55, 0.0))]),
            ("smart_cart_convoy_g4_cutin_closed12", [("main", (-2.3, 0.0), (27.55, 0.0))]),
            (
                "smart_cart_convoy_g6_three_turns60",
                [
                    ("leg1", (-2.3, 0.0), (16.55, 0.0)),
                    ("leg2", (18.55, 2.0), (18.55, 14.0)),
                    ("leg3", (20.55, 16.0), (32.55, 16.0)),
                    ("leg4", (34.55, 18.0), (34.55, 30.0)),
                ],
            ),
            ("smart_cart_convoy_g7a_turnback_wide", [("out", (-2.3, 0.0), (13.55, 0.0)), ("ret", (13.55, 0.0), (-6.70, 0.0))]),
            ("smart_cart_convoy_g7b_turnback_narrow", [("out", (-2.3, 0.0), (13.55, 0.0)), ("ret", (13.55, 0.0), (-6.70, 0.0))]),
        ]
        for stem, legs in scenes:
            sdf_path = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{stem}.sdf")
            route_path = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{stem}_route.json")
            with open(route_path, encoding="utf-8") as fh:
                meta = json.load(fh)
            self.assertEqual(meta.get("hall_layout"), "nonrepeating", stem)
            self.assertTrue(_is_simple_ccw_polygon(meta["outer_wall_verts_ccw"]), f"{stem} non-simple outer polygon")
            worst = _max_overlap(sdf_path, legs, tol=0.10)
            self.assertLessEqual(worst, 0.70, f"{stem} max longitudinal overlap {worst:.3f} > 0.70")

        # Preserved repeating halls for SLAM.
        repeating_stems = (
            "smart_cart_convoy_g1_straight25_repeating",
            "smart_cart_convoy_g2_corner90_repeating",
            "smart_cart_convoy_g3_three_stops_repeating",
            "smart_cart_convoy_g4_cutin_repeating",
            "smart_cart_convoy_g6_three_turns60_repeating",
            "smart_cart_convoy_g7a_turnback_wide_repeating",
            "smart_cart_convoy_g7b_turnback_narrow_repeating",
        )
        for rstem in repeating_stems:
            rsdf = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{rstem}.sdf")
            rroute = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{rstem}_route.json")
            self.assertTrue(os.path.isfile(rsdf), f"missing preserved repeating hall {rsdf}")
            self.assertTrue(os.path.isfile(rroute), f"missing preserved repeating route {rroute}")
            with open(rroute, encoding="utf-8") as fh:
                rmeta = json.load(fh)
            self.assertEqual(rmeta.get("hall_layout"), "repeating_8m", rstem)
        g1_rep_sdf = os.path.join(SIM_DIR, "worlds", "human_interaction", "smart_cart_convoy_g1_straight25_repeating.sdf")
        self.assertGreater(_max_overlap(g1_rep_sdf, [("main", (-2.3, 0.0), (26.55, 0.0))], tol=0.08), 0.90)


if __name__ == "__main__":
    unittest.main()
