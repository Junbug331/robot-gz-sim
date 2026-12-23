#!/usr/bin/env python3
"""Offline unit & contract tests for multi-robot fleet mode, LAN bind refusals, clock relay, and D2D impairment."""

from __future__ import annotations

import copy
import os
import struct
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
CHECKS_DIR = os.path.join(SIM_DIR, "scripts", "checks")
RUNTIME_DIR = os.path.join(SIM_DIR, "scripts", "runtime")
for d in (CHECKS_DIR, RUNTIME_DIR):
    if d not in sys.path:
        sys.path.insert(0, d)

from check_fleet_config import load_fleet_file, validate_and_resolve_fleet, validate_bind_host  # noqa: E402
from d2d_link_impair import LinkImpairmentModel  # noqa: E402
import fleet_allocator  # noqa: E402
import fleet_ctl  # noqa: E402
from fleet_seed import SENSOR_TAGS, derive_robot_seed, derive_sensor_seeds  # noqa: E402
from gzs1_edge_relay import (  # noqa: E402
    GZS1_MAGIC,
    GZS1_TYPE_LIDAR_SCAN,
    GZS1_TYPE_WHEEL_CMD,
    GZS1_VERSION,
    ClockOffsetEstimator,
    SimClockFreshnessGate,
    parse_gzs1_header,
    translate_gzs1_frame,
)
from tcp_uds_relay import parse_mapping  # noqa: E402


class FleetSuiteTests(unittest.TestCase):
    def test_example_fleets_validate_with_disjoint_ports_and_phase_rules(self) -> None:
        examples = (
            ("fleets/trolley_cart_convoy_2.fleet.yaml", 2),
            ("fleets/trolley_cart_convoy_3.fleet.yaml", 3),
            ("fleets/mixed_warehouse_fleet.fleet.yaml", 3),
        )
        for rel, expected_n in examples:
            resolved = load_fleet_file(os.path.join(SIM_DIR, rel), sim_dir=SIM_DIR)
            self.assertEqual(len(resolved["robots"]), expected_n, rel)
            # Robot 0 always has phase offset 0 and port_base 26550 (matching single-robot defaults).
            self.assertEqual(resolved["robots"][0]["port_base"], 26550)
            self.assertEqual(resolved["robots"][0]["lidar_phase_offset_ns"], 0)
            # Robot i > 0 has stride 100 and staggered non-zero phase offset.
            seen_ports: set[int] = set()
            seen_seeds: set[int] = set()
            for idx, r in enumerate(resolved["robots"]):
                self.assertEqual(r["port_base"], 26550 + idx * 100)
                if idx > 0:
                    self.assertGreater(r["lidar_phase_offset_ns"], 0)
                for p in r["active_ports"]:
                    self.assertNotIn(p, seen_ports)
                    seen_ports.add(p)
                for tag in SENSOR_TAGS:
                    s = r["sensor_seeds"][tag]
                    self.assertGreater(s, 0)
                    self.assertNotIn(s, seen_seeds)
                    seen_seeds.add(s)

    def test_bind_host_refusals_and_rfc1918_allowlist(self) -> None:
        # Loopback always allowed.
        for ok_lb in ("127.0.0.1", "::1", "[::1]"):
            validate_bind_host(ok_lb, allow_rfc1918_lan=False)
            validate_bind_host(ok_lb, allow_rfc1918_lan=True)

        # Forbidden in ALL modes (wildcard, hostname, public IPv4/IPv6, link-local, malformed).
        forbidden = (
            "0.0.0.0",
            "::",
            "[::]",
            "*",
            "localhost",
            "k6-2",
            "example.com",
            "8.8.8.8",
            "1.1.1.1",
            "169.254.1.10",
            "2001:db8::1",
            "fe80::1",
        )
        for bad in forbidden:
            with self.assertRaises(ValueError, msg=f"expected refusal for {bad}"):
                validate_bind_host(bad, allow_rfc1918_lan=True)
            with self.assertRaises(ValueError, msg=f"expected tcp_uds_relay refusal for {bad}"):
                parse_mapping("tcp-to-uds", f"{bad}:26550=/tmp/x.sock", allow_lan_bind=True)

        # RFC1918 allowed ONLY with allow_lan_bind=True on tcp-to-uds; refused without flag and on uds-to-tcp.
        for lan_ip in ("10.0.0.5", "172.16.1.2", "192.168.1.50"):
            self.assertEqual(validate_bind_host(lan_ip, allow_rfc1918_lan=True), lan_ip)
            with self.assertRaises(ValueError):
                validate_bind_host(lan_ip, allow_rfc1918_lan=False)
            h, p, u = parse_mapping("tcp-to-uds", f"{lan_ip}:26550=/tmp/x.sock", allow_lan_bind=True)
            self.assertEqual((h, p, u), (lan_ip, 26550, "/tmp/x.sock"))
            with self.assertRaises(ValueError):
                parse_mapping("tcp-to-uds", f"{lan_ip}:26550=/tmp/x.sock", allow_lan_bind=False)
            with self.assertRaises(ValueError):
                parse_mapping("uds-to-tcp", f"/tmp/x.sock={lan_ip}:26550", allow_lan_bind=True)

        # Single-robot mode MUST refuse --fleet-bind-ip.
        proc = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "scripts", "run_gazebo_sim.sh"),
                "--headless",
                "--dry-run",
                "--fleet-bind-ip",
                "192.168.1.50",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.assertEqual(proc.returncode, 2)
        self.assertIn("REFUSED", proc.stderr)

    def test_fleet_config_collision_and_separation_refusals(self) -> None:
        with open(os.path.join(SIM_DIR, "fleets", "trolley_cart_convoy_2.fleet.yaml"), encoding="utf-8") as fh:
            base_raw = yaml.safe_load(fh)
        # Overlapping port blocks refused even when optional ports are off.
        bad_ports = copy.deepcopy(base_raw)
        bad_ports["robots"][0]["port_base"] = 26550
        bad_ports["robots"][1]["port_base"] = 26580
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(bad_ports, sim_dir=SIM_DIR)

        # Spawn poses closer than min_spawn_separation_m refused.
        bad_spawn = copy.deepcopy(base_raw)
        bad_spawn["robots"][1]["spawn"]["x"] = 1.7  # 0.3 m from x=2.0
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(bad_spawn, sim_dir=SIM_DIR)

        # Duplicate robot name refused.
        bad_name = copy.deepcopy(base_raw)
        bad_name["robots"][1]["name"] = "cart_0"
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(bad_name, sim_dir=SIM_DIR)

        # Reserved robot name refused.
        bad_res = copy.deepcopy(base_raw)
        bad_res["robots"][1]["name"] = "world"
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(bad_res, sim_dir=SIM_DIR)

        # Single robot refused in fleet mode by default.
        single_raw = copy.deepcopy(base_raw)
        single_raw["robots"] = single_raw["robots"][:1]
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(single_raw, sim_dir=SIM_DIR)

    def test_independent_deterministic_seeds(self) -> None:
        s0 = derive_robot_seed(20261211, "cart_0")
        s1 = derive_robot_seed(20261211, "cart_1")
        self.assertNotEqual(s0, s1)
        self.assertEqual(s0, derive_robot_seed(20261211, "cart_0"))
        d0 = derive_sensor_seeds(s0)
        d1 = derive_sensor_seeds(s1)
        self.assertEqual(len(set(d0.values()) | set(d1.values())), 2 * len(SENSOR_TAGS))

    def test_edge_relay_clock_translation_and_100ms_stale_clock_gate(self) -> None:
        # Simulate +3600 s host boot-epoch delta with one 20 ms RTT spike rejected by min-RTT window.
        true_delta_ns = 3_600_000_000_000
        est = ClockOffsetEstimator(window_size=8, max_slew_ppm=500.0)
        t_client = 10_000_000_000
        # Good 0.4 ms RTT sample.
        off, rtt = est.observe(t_client, t_client + true_delta_ns + 200_000, t_client + true_delta_ns + 220_000, t_client + 420_000)
        self.assertTrue(est.locked)
        self.assertEqual(rtt, 400_000)
        self.assertLess(abs(off - true_delta_ns), 50_000)
        # Asymmetric 20 ms spike should NOT pull min-RTT estimate off true_delta_ns.
        t_client += 1_000_000_000
        off2, _ = est.observe(t_client, t_client + true_delta_ns + 19_000_000, t_client + true_delta_ns + 19_020_000, t_client + 20_020_000)
        self.assertLess(abs(off2 - true_delta_ns), 50_000)

        # Frame translation: LiDAR scan preserves exact scan_end - scan_start duration and
        # ALWAYS clears GZS1_HEADER_FLAG_ACQ_TIME_VALID (0x0001), even when delta_mono_ns == 0.
        sim_end = 5_000_000_000_000
        sim_start = sim_end - 95_000_000
        payload = struct.pack("<qqffffiIII", sim_start, sim_end, -3.14, 0.01, 0.05, 25.0, 1, 0, 0, 0)
        hdr = struct.pack("<IHHHHIqII", GZS1_MAGIC, GZS1_VERSION, GZS1_TYPE_LIDAR_SCAN, 0, 0x0003, 7, sim_end, len(payload), 0)
        translated = translate_gzs1_frame(hdr + payload, true_delta_ns, "sim_to_client")
        thdr = parse_gzs1_header(translated)
        self.assertIsNotNone(thdr)
        self.assertEqual(thdr[3], sim_end - true_delta_ns)
        self.assertEqual(thdr[5], 0x0002)  # bit 0 cleared, unrelated bit 1 preserved
        c_start, c_end = struct.unpack_from("<qq", translated, 32)
        self.assertEqual(c_end - c_start, 95_000_000)
        self.assertEqual(c_end, sim_end - true_delta_ns)

        # Zero-offset cross-host forwarding must STILL clear bit 0 before early return.
        translated_zero = translate_gzs1_frame(hdr + payload, 0, "sim_to_client")
        thdr_zero = parse_gzs1_header(translated_zero)
        self.assertIsNotNone(thdr_zero)
        self.assertEqual(thdr_zero[3], sim_end)
        self.assertEqual(thdr_zero[5], 0x0002)

        # Command translation client -> sim adds delta_mono_ns back.
        cmd_payload = b"\x01\x00\x00\x00" + struct.pack("<Idddd", 300, 1.0, 1.0, 10.0, 10.0)
        cmd_hdr = struct.pack("<IHHHHIqII", GZS1_MAGIC, GZS1_VERSION, GZS1_TYPE_WHEEL_CMD, 0, 0, 1, 100_000_000_000, len(cmd_payload), 0)
        tcmd = translate_gzs1_frame(cmd_hdr + cmd_payload, true_delta_ns, "client_to_sim")
        self.assertEqual(parse_gzs1_header(tcmd)[3], 100_000_000_000 + true_delta_ns)

        # 100 ms SimClock freshness gate tests.
        gate = SimClockFreshnessGate(stale_timeout_ms=100.0, require_sim_clock=True)
        ok, why = gate.check(1_000_000_000)
        self.assertFalse(ok)
        self.assertIn("no SimClock", why)
        gate.observe(sim_time_ns=500_000_000, paused=False, now_wall_ns=1_000_000_000)
        ok, _ = gate.check(1_050_000_000)
        self.assertTrue(ok)
        # Silent for 120 ms -> refused.
        ok, why = gate.check(1_120_000_000)
        self.assertFalse(ok)
        self.assertIn("silent", why)
        # Paused -> refused.
        gate.observe(sim_time_ns=510_000_000, paused=True, now_wall_ns=1_130_000_000)
        ok, why = gate.check(1_140_000_000)
        self.assertFalse(ok)
        self.assertIn("paused", why)
        # Unpaused but sim_time_ns frozen > 100 ms -> refused.
        gate.observe(sim_time_ns=520_000_000, paused=False, now_wall_ns=2_000_000_000)
        gate.observe(sim_time_ns=520_000_000, paused=False, now_wall_ns=2_150_000_000)
        ok, why = gate.check(2_160_000_000)
        self.assertFalse(ok)
        self.assertIn("stalled", why)

    def test_d2d_impairment_model_loss_burst_and_range_cutoff(self) -> None:
        m = LinkImpairmentModel(
            latency_ms=15.0, jitter_ms=3.0, loss_prob=0.10, burst_prob=0.02, burst_duration_ms=200.0, max_range_m=10.0, seed=42
        )
        # Beyond max_range_m always drops.
        deliver, _, why = m.decide(1.0, distance_m=12.5)
        self.assertFalse(deliver)
        self.assertEqual(why, "range_exceeded")
        # Within range, stochastic drops + latency occur deterministically.
        delays = []
        for k in range(500):
            d, delay_s, _ = m.decide(2.0 + k * 0.02, distance_m=4.0)
            if d:
                delays.append(delay_s)
        self.assertGreater(len(delays), 300)
        self.assertGreater(m.dropped_loss + m.dropped_burst, 20)
        avg_ms = (sum(delays) / len(delays)) * 1000.0
        self.assertGreater(avg_ms, 10.0)
        self.assertLess(avg_ms, 20.0)

    def test_dry_run_preserves_network_none_and_single_robot_isolation(self) -> None:
        # Fleet dry-run keeps --network=none inside docker run.
        proc = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "scripts", "run_gazebo_sim.sh"),
                "--headless",
                "--gpu",
                "cpu",
                "--fleet",
                os.path.join(SIM_DIR, "fleets", "trolley_cart_convoy_2.fleet.yaml"),
                "--dry-run",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("--network=none", proc.stdout)
        self.assertIn("GAZEBO_SIM_FLEET_JSON=/run/gazebo_sim_fleet.json", proc.stdout)
        self.assertIn("127.0.0.1:26650=", proc.stdout)
        self.assertNotIn("--allow-lan-bind", proc.stdout)

        # Fleet dry-run with --fleet-bind-ip still keeps --network=none and enables --allow-lan-bind on host relay only.
        proc_lan = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "scripts", "run_gazebo_sim.sh"),
                "--headless",
                "--gpu",
                "cpu",
                "--fleet",
                os.path.join(SIM_DIR, "fleets", "trolley_cart_convoy_2.fleet.yaml"),
                "--fleet-bind-ip",
                "192.168.1.50",
                "--dry-run",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        # Note: live port probe on 192.168.1.50 fails if that IP is not assigned on this machine;
        # when testing dry-run bind validation without a real NIC, check_fleet_config already validated it.
        if proc_lan.returncode == 0:
            self.assertIn("--network=none", proc_lan.stdout)
            self.assertIn("--allow-lan-bind", proc_lan.stdout)

        # Single-robot dry-run has zero fleet env vars and zero --allow-lan-bind.
        proc_single = subprocess.run(
            [
                "bash",
                os.path.join(SIM_DIR, "scripts", "run_gazebo_sim.sh"),
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--dry-run",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.assertEqual(proc_single.returncode, 0, proc_single.stderr)
        self.assertIn("--network=none", proc_single.stdout)
        self.assertNotIn("GAZEBO_SIM_FLEET_JSON", proc_single.stdout)
        self.assertNotIn("--allow-lan-bind", proc_single.stdout)

    def test_fleet_ctl_body_visual_xacro_is_data_driven(self) -> None:
        with open(os.path.join(RUNTIME_DIR, "fleet_ctl.py"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertNotIn("trolley_cart", src)
        self.assertNotIn("trolley_visuals", src)

        models_root = os.path.join(SIM_DIR, "models")
        self.assertEqual(
            fleet_ctl.resolve_body_visual_spec(models_root, "trolley_cart"),
            ("trolley_visuals.py", "trolley_body_visual.xacro"),
        )
        self.assertIsNone(fleet_ctl.resolve_body_visual_spec(models_root, "lifter_amr"))
        self.assertIsNone(fleet_ctl.resolve_body_visual_spec(models_root, "arm_amr"))

        with tempfile.TemporaryDirectory(prefix="fleet_vis_test_") as td:
            custom_dir = os.path.join(td, "custom_rig")
            os.makedirs(custom_dir)
            with open(os.path.join(custom_dir, "launch_defaults.yaml"), "w", encoding="utf-8") as fh:
                yaml.safe_dump(
                    {
                        "requires_body_visual_xacro": True,
                        "body_visual_generator": "gen_custom.py",
                        "body_visual_output": "custom_body.xacro",
                    },
                    fh,
                )
            with open(os.path.join(custom_dir, "gen_custom.py"), "w", encoding="utf-8") as fh:
                fh.write(
                    "import argparse, os\n"
                    "p = argparse.ArgumentParser(); p.add_argument('--out-dir', required=True); a = p.parse_args()\n"
                    "open(os.path.join(a.out_dir, 'custom_body.xacro'), 'w').write('<robot/>')\n"
                )
            out_dir = os.path.join(td, "out")
            os.makedirs(out_dir)
            generated = fleet_ctl.prepare_body_visual_xacro(td, "custom_rig", out_dir)
            self.assertEqual(generated, os.path.join(out_dir, "custom_body.xacro"))
            self.assertTrue(os.path.isfile(generated))

            # Path traversal in launch_defaults.yaml must fail closed.
            bad_dir = os.path.join(td, "bad_rig")
            os.makedirs(bad_dir)
            with open(os.path.join(bad_dir, "launch_defaults.yaml"), "w", encoding="utf-8") as fh:
                yaml.safe_dump(
                    {
                        "requires_body_visual_xacro": True,
                        "body_visual_generator": "../escape.py",
                        "body_visual_output": "body.xacro",
                    },
                    fh,
                )
            with self.assertRaises(ValueError):
                fleet_ctl.resolve_body_visual_spec(td, "bad_rig")

            # Spawn script must reference launch_defaults.yaml generically (zero model hardcodes).
            resolved = load_fleet_file(os.path.join(SIM_DIR, "fleets", "trolley_cart_convoy_2.fleet.yaml"), sim_dir=SIM_DIR)
            script = fleet_ctl._build_spawn_script("warehouse", resolved["robots"][0], (0.0, 0.0, 0.02, 0.0))
            self.assertIn("requires_body_visual_xacro", script)
            self.assertIn("body_visual_generator", script)
            self.assertNotIn("trolley_visuals", script)

    def test_multi_cart_fleet_camera_port_and_topic_isolation(self) -> None:
        with open(os.path.join(SIM_DIR, "fleets", "trolley_cart_convoy_2.fleet.yaml"), encoding="utf-8") as fh:
            raw = yaml.safe_load(fh)
        cam_fleet = copy.deepcopy(raw)
        cam_fleet["robots"][0]["enable_cameras"] = True
        cam_fleet["robots"][1]["enable_cameras"] = True
        cam_fleet["robots"][1]["fusion_mode"] = "vision_lidar"

        resolved = validate_and_resolve_fleet(cam_fleet, sim_dir=SIM_DIR)
        r0, r1 = resolved["robots"]
        self.assertTrue(r0["enable_cameras"])
        self.assertTrue(r1["enable_cameras"])
        self.assertEqual((r0["camera_width"], r0["camera_height"]), (1920, 1080))
        self.assertEqual((r1["camera_width"], r1["camera_height"]), (1920, 1080))
        # Canonical GZS1 camera ports: +36 (cam0), +37 (cam1), +40 (control), strictly disjoint across robots.
        self.assertEqual(r0["ports"]["camera_0"], 26586)
        self.assertEqual(r0["ports"]["camera_1"], 26587)
        self.assertEqual(r0["ports"]["camera_control"], 26590)
        self.assertEqual(r1["ports"]["camera_0"], 26686)
        self.assertEqual(r1["ports"]["camera_1"], 26687)
        self.assertEqual(r1["ports"]["camera_control"], 26690)
        for p in (26586, 26587, 26590):
            self.assertIn(p, r0["active_ports"])
        for p in (26686, 26687, 26690):
            self.assertIn(p, r1["active_ports"])
        self.assertEqual(set(r0["active_ports"]) & set(r1["active_ports"]), set())

        # Model without camera sensors must fail closed when enable_cameras=True.
        bad_cam = copy.deepcopy(raw)
        bad_cam["robots"][0]["model"] = "lifter_amr"
        bad_cam["robots"][0]["enable_cameras"] = True
        with self.assertRaises(ValueError):
            validate_and_resolve_fleet(bad_cam, sim_dir=SIM_DIR)

        # Verify fleet_ns_props.xacro and trolley_cart.urdf.xacro namespace all camera topics cleanly.
        with open(os.path.join(SIM_DIR, "models", "common", "fleet_ns_props.xacro"), encoding="utf-8") as fh:
            ns_props = fh.read()
        for prop in (
            "fleet_camera0_image_topic",
            "fleet_camera0_info_topic",
            "fleet_camera0_raw_topic",
            "fleet_camera4_image_topic",
            "fleet_camera4_info_topic",
            "fleet_camera4_raw_topic",
        ):
            self.assertIn(prop, ns_props)
        with open(os.path.join(SIM_DIR, "models", "trolley_cart", "trolley_cart.urdf.xacro"), encoding="utf-8") as fh:
            trolley = fh.read()
        self.assertIn('image_topic="${fleet_camera0_image_topic}"', trolley)
        self.assertIn('raw_topic="${fleet_camera0_raw_topic}"', trolley)
        self.assertIn('image_topic="${fleet_camera4_image_topic}"', trolley)
        self.assertIn('raw_topic="${fleet_camera4_raw_topic}"', trolley)

    def test_fleet_allocator_homogeneous_and_heterogeneous_zero_collision(self) -> None:
        # 1) Homogeneous fleet spec: trolley_cart x3
        homo_reqs = fleet_allocator.parse_fleet_spec_expression("trolley_cart x3")
        self.assertEqual(len(homo_reqs), 3)
        with tempfile.TemporaryDirectory(prefix="alloc_homo_") as td:
            manifest, fleet_yaml = fleet_allocator.allocate_fleet(
                homo_reqs, sim_dir=SIM_DIR, output_dir=td, gpu_mode="nvidia", lidar_backend="gpu_lidar"
            )
            self.assertEqual(manifest["robot_count"], 3)
            self.assertEqual(manifest["gpu_mode"], "nvidia")
            self.assertEqual(manifest["lidar_backend"], "gpu_lidar")
            self.assertEqual([r["name"] for r in manifest["robots"]], ["robot_0", "robot_1", "robot_2"])
            self.assertEqual([r["web_port"] for r in manifest["robots"]], [8080, 8081, 8082])
            self.assertEqual([r["fms_tcp_port"] for r in manifest["robots"]], [5611, 5612, 5613])
            self.assertEqual([r["vcan_iface"] for r in manifest["robots"]], ["vcan10", "vcan11", "vcan12"])
            # Every single allocated port across all robots must be globally distinct.
            all_ports = manifest["all_allocated_ports"]
            self.assertEqual(len(all_ports), len(set(all_ports)))
            # GPU LiDAR raw topics & composer ports must be unique per robot.
            raw_topics = [r["topics"]["lidar_0_raw"] for r in manifest["robots"]]
            self.assertEqual(raw_topics, ["/robot_0/lidar_0/gpu_raw", "/robot_1/lidar_0/gpu_raw", "/robot_2/lidar_0/gpu_raw"])
            composer_ports = [r["gzs1_ports"]["gpu_lidar_0_composer"] for r in manifest["robots"]]
            self.assertEqual(composer_ports, [26562, 26662, 26762])
            # Schema-v1 fleet YAML validates through check_fleet_config.
            resolved = validate_and_resolve_fleet(fleet_yaml, sim_dir=SIM_DIR)
            self.assertEqual(len(resolved["robots"]), 3)

        # 2) Heterogeneous mixed fleet: lifter_amr + trolley_cart + tb3_pi_omx
        mix_reqs = fleet_allocator.parse_fleet_spec_expression(
            "lifter_amr@0,0,0 + trolley_cart@3.5,0,0 + tb3_pi_omx@0,3.5,0"
        )
        with tempfile.TemporaryDirectory(prefix="alloc_mix_") as td:
            manifest, _ = fleet_allocator.allocate_fleet(
                mix_reqs, sim_dir=SIM_DIR, output_dir=td, naming="model", gpu_mode="auto", lidar_backend="gpu_lidar"
            )
            self.assertEqual([r["model"] for r in manifest["robots"]], ["lifter_amr", "trolley_cart", "tb3_pi_omx"])
            self.assertEqual([r["name"] for r in manifest["robots"]], ["lifter_amr", "trolley_cart", "tb3_pi_omx"])
            self.assertEqual(manifest["robots"][1]["spawn"]["x"], 3.5)
            self.assertEqual(manifest["robots"][2]["spawn"]["y"], 3.5)
            # Isolated directories per robot
            cfg_dirs = {r["dirs"]["config_dir"] for r in manifest["robots"]}
            rt_dirs = {r["dirs"]["runtime_dir"] for r in manifest["robots"]}
            self.assertEqual(len(cfg_dirs), 3)
            self.assertEqual(len(rt_dirs), 3)

    def test_fleet_allocator_refusals_and_live_port_probe(self) -> None:
        import socket

        # Spawn overlap refused
        close_reqs = fleet_allocator.parse_fleet_spec_expression("lifter_amr@0,0,0 + trolley_cart@0.2,0,0")
        with self.assertRaises(ValueError):
            fleet_allocator.allocate_fleet(close_reqs, sim_dir=SIM_DIR)

        # Duplicate explicit names refused
        dup_reqs = fleet_allocator.parse_fleet_spec_expression("bot=lifter_amr@0,0,0 + bot=trolley_cart@3.5,0,0")
        with self.assertRaises(ValueError):
            fleet_allocator.allocate_fleet(dup_reqs, sim_dir=SIM_DIR)

        # Live TCP busy port probe refuses cleanly before launch
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.bind(("127.0.0.1", 0))
            srv.listen(1)
            busy_port = srv.getsockname()[1]
            reqs = fleet_allocator.parse_fleet_spec_expression("lifter_amr@0,0,0 + trolley_cart@3.5,0,0")
            with self.assertRaisesRegex(ValueError, str(busy_port)):
                fleet_allocator.allocate_fleet(
                    reqs, sim_dir=SIM_DIR, web_port_base=busy_port, check_ports=True
                )

    def test_fleet_allocator_cli_and_fleet_ctl_manifest_support(self) -> None:
        with tempfile.TemporaryDirectory(prefix="alloc_cli_") as td:
            manifest_path = os.path.join(td, "fleet_manifest.json")
            yaml_path = os.path.join(td, "fleet.yaml")
            proc = subprocess.run(
                [
                    sys.executable, "-B", os.path.join(RUNTIME_DIR, "fleet_allocator.py"),
                    "--spec", "lifter_amr@0,0,0 + trolley_cart@3.5,0,0",
                    "--gpu", "nvidia", "--lidar-backend", "gpu_lidar",
                    "--manifest-out", manifest_path, "--fleet-yaml-out", yaml_path,
                ],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue(os.path.isfile(manifest_path))
            self.assertTrue(os.path.isfile(yaml_path))
            # fleet_ctl accepts --manifest and fails closed cleanly for unknown robot name.
            ctl = subprocess.run(
                [sys.executable, "-B", os.path.join(RUNTIME_DIR, "fleet_ctl.py"), "--manifest", manifest_path, "despawn", "missing_bot"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False,
            )
            self.assertEqual(ctl.returncode, 2)
            self.assertIn("REFUSED: unknown robot 'missing_bot'", ctl.stderr)

    def test_fleet_sim_launch_frame_prefix_depth_gpu_lidar_gripper_and_gyro_bias(self) -> None:
        import importlib.util
        import json
        import types

        class _FakeNode:
            def __init__(self, **kwargs):
                self.package = kwargs.get("package")
                self.executable = kwargs.get("executable")
                self.name = kwargs.get("name")
                self.parameters = kwargs.get("parameters", [])
                self.arguments = kwargs.get("arguments", [])
                self.remappings = kwargs.get("remappings", [])

        class _FakeGroup:
            def __init__(self, actions):
                self.actions = actions

        class _FakeAction:
            def __init__(self, *args, **kwargs):
                self.args = args
                self.kwargs = kwargs

        class _FakeLC:
            def __init__(self, name: str):
                self.name = name

            def perform(self, context: dict[str, str]) -> str:
                return str(context.get(self.name, ""))

        stub_names = (
            "ament_index_python",
            "ament_index_python.packages",
            "launch",
            "launch.actions",
            "launch.event_handlers",
            "launch.events",
            "launch.substitutions",
            "launch_ros",
            "launch_ros.actions",
            "launch_ros.parameter_descriptions",
        )
        saved = {name: sys.modules.get(name) for name in stub_names}
        bridge_dir = os.path.join(SIM_DIR, "ros2_ws", "src", "gazebo_sim_bridge")
        try:
            for name in stub_names:
                mod = types.ModuleType(name)
                if name == "launch_ros.actions":
                    mod.Node = _FakeNode  # type: ignore[attr-defined]
                    mod.PushRosNamespace = _FakeAction  # type: ignore[attr-defined]
                elif name == "launch.actions":
                    mod.GroupAction = _FakeGroup  # type: ignore[attr-defined]
                    mod.ExecuteProcess = _FakeAction  # type: ignore[attr-defined]
                    mod.__getattr__ = lambda _attr: _FakeAction  # type: ignore[method-assign]
                elif name == "launch.substitutions":
                    mod.LaunchConfiguration = _FakeLC  # type: ignore[attr-defined]
                    mod.Command = _FakeAction  # type: ignore[attr-defined]
                elif name == "ament_index_python.packages":
                    mod.get_package_share_directory = lambda _pkg: bridge_dir  # type: ignore[attr-defined]
                else:
                    mod.__getattr__ = lambda _attr: _FakeAction  # type: ignore[method-assign]
                sys.modules[name] = mod

            fleet_launch = os.path.join(bridge_dir, "launch", "fleet_sim.launch.py")
            spec = importlib.util.spec_from_file_location("fleet_sim_launch_w2b_test", fleet_launch)
            assert spec and spec.loader
            fmod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(fmod)
            fmod.MODELS_ROOT = os.path.join(SIM_DIR, "models")

            with tempfile.TemporaryDirectory(prefix="fleet_w2b_") as td:
                world = os.path.join(td, "w.sdf")
                with open(world, "w", encoding="utf-8") as fh:
                    fh.write('<sdf version="1.9"><world name="w"></world></sdf>\n')
                raw_fleet = {
                    "fleet_schema_version": 1,
                    "world": "basic/calibration_room.sdf",
                    "fleet_seed": 77,
                    "transport_mode": "both",
                    "robots": [
                        {
                            "name": "lifter_a",
                            "model": "lifter_amr",
                            "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
                            "enable_depth": True,
                        },
                        {
                            "name": "tb3_b",
                            "model": "tb3_pi_omx",
                            "spawn": {"x": 3.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
                            "enable_arm": True,
                        },
                    ],
                }
                resolved = validate_and_resolve_fleet(raw_fleet, sim_dir=SIM_DIR)
                resolved["robots"][1]["enable_gripper"] = True
                resolved["lidar_backend"] = "gpu_lidar"
                fjson = os.path.join(td, "fleet.json")
                with open(fjson, "w", encoding="utf-8") as fh:
                    json.dump(resolved, fh)

                actions = fmod._build_fleet_actions(
                    {"fleet_json": fjson, "world": world, "headless": "true", "lidar_backend": "gpu_lidar", "gpu_lidar_sub_sweeps": "10"}
                )
                groups = [a for a in actions if isinstance(a, _FakeGroup)]
                self.assertEqual(len(groups), 2)

                # World patched with gz-sim-sensors-system for gpu_lidar.
                gz_proc = [a for a in actions if isinstance(a, _FakeAction) and isinstance(a.kwargs.get("cmd"), list) and "gz" in a.kwargs["cmd"]][0]
                patched_w = gz_proc.kwargs["cmd"][-1]
                with open(patched_w, encoding="utf-8") as fh:
                    self.assertIn("gz-sim-sensors-system", fh.read())

                # Robot 0 (lifter_a): frame_prefix, depth bridges, gpu_lidar composer with prefixed frame_id.
                g0_nodes = [n for n in groups[0].actions if isinstance(n, _FakeNode)]
                imu0 = [n for n in g0_nodes if n.executable == "imu_noise_delay_node"][0]
                self.assertEqual(imu0.parameters[0]["frame_prefix"], "lifter_a/")
                br0 = [n for n in g0_nodes if n.name == "sensor_bridge"][0]
                self.assertIn("/lifter_a/depth_0/image@sensor_msgs/msg/Image[gz.msgs.Image", br0.arguments)
                self.assertIn("/lifter_a/depth_1/image@sensor_msgs/msg/Image[gz.msgs.Image", br0.arguments)
                self.assertIn("/lifter_a/lidar_0/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan", br0.arguments)
                comp0 = [a for a in groups[0].actions if isinstance(a, _FakeAction) and isinstance(a.kwargs.get("cmd"), list) and any("gpu_lidar_swept_composer.py" in str(x) for x in a.kwargs["cmd"])]
                self.assertGreaterEqual(len(comp0), 1)
                self.assertEqual(comp0[0].kwargs["cmd"][comp0[0].kwargs["cmd"].index("--frame-id") + 1], "lifter_a/lidar_0_link")
                link0 = [n for n in g0_nodes if n.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertFalse(link0.parameters[0]["enable_lidar_0"])

                # Robot 1 (tb3_b): imu_gyro_bias_rad_s, enable_gripper, 4-DOF arm params.
                g1_nodes = [n for n in groups[1].actions if isinstance(n, _FakeNode)]
                imu1 = [n for n in g1_nodes if n.executable == "imu_noise_delay_node"][0]
                self.assertEqual(imu1.parameters[0]["frame_prefix"], "tb3_b/")
                self.assertAlmostEqual(imu1.parameters[0]["gyro_bias_rad_s"][1], -0.00612, places=5)
                rsp1 = [n for n in g1_nodes if n.executable == "robot_state_publisher"][0]
                xacro1 = rsp1.parameters[0]["robot_description"].args[0].args[0]
                self.assertIn("enable_gripper:=true", xacro1)
                self.assertIn("lidar_backend:=gpu_lidar", xacro1)
                link1 = [n for n in g1_nodes if n.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertTrue(link1.parameters[0]["enable_gripper"])
                std1 = [n for n in g1_nodes if n.executable == "ros2_standard_adapter_node"][0]
                self.assertTrue(std1.parameters[0]["enable_gripper"])
                self.assertEqual(std1.parameters[0]["arm_joint_names"], ["joint1", "joint2", "joint3", "joint4"])

                # Verify gzs1 fleet omits fleet_clock_bridge, per-robot sensor_bridge, and standalone imu_noise_delay_node.
                resolved_gzs1 = dict(resolved, transport_mode="gzs1", lidar_backend="swept")
                fjson_gzs1 = os.path.join(td, "fleet_gzs1.json")
                with open(fjson_gzs1, "w", encoding="utf-8") as fh:
                    json.dump(resolved_gzs1, fh)
                actions_gzs1 = fmod._build_fleet_actions(
                    {"fleet_json": fjson_gzs1, "world": world, "headless": "true", "lidar_backend": "swept", "gpu_lidar_sub_sweeps": "10"}
                )
                self.assertEqual([n for n in actions_gzs1 if isinstance(n, _FakeNode) and n.executable == "parameter_bridge"], [])
                g0_gzs1 = [n for n in [a for a in actions_gzs1 if isinstance(a, _FakeGroup)][0].actions if isinstance(n, _FakeNode)]
                self.assertEqual([n for n in g0_gzs1 if n.executable == "parameter_bridge"], [])
                self.assertEqual([n for n in g0_gzs1 if n.executable == "imu_noise_delay_node"], [])
                link0_gzs1 = [n for n in g0_gzs1 if n.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertTrue(link0_gzs1.parameters[0]["embed_imu"])
                self.assertEqual(link0_gzs1.parameters[0]["raw_gz_topic"], "/lifter_a/imu/raw")
                rsp0_gzs1 = [n for n in g0_gzs1 if n.executable == "robot_state_publisher"][0]
                self.assertFalse(rsp0_gzs1.parameters[0]["use_sim_time"])

            # container_launch.sh forwards lidar_backend in fleet launch branch too.
            with open(os.path.join(SIM_DIR, "docker", "container_launch.sh"), encoding="utf-8") as fh:
                claunch = fh.read()
            fleet_blk = claunch.split('if [ -n "$FLEET_JSON" ]; then')[-1].split("\nelse\n")[0]
            self.assertIn("lidar_backend:=", fleet_blk)
        finally:
            for name, orig in saved.items():
                if orig is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = orig

    def test_fleet_ctl_respawn_flags_and_container_world_resolution(self) -> None:
        from unittest import mock

        robot = {
            "name": "bot_0",
            "model": "tb3_pi_omx",
            "spawn": {"x": 1.0, "y": 2.0, "z": 0.02, "yaw": 0.5},
            "sensor_seeds": {
                "wheel": 11, "lidar_0": 12, "lidar_1": 13, "depth_0": 14, "depth_1": 15,
                "arm": 16, "camera_0": 17, "camera_1": 18,
            },
            "enable_lidar_1": False,
            "enable_arm": True,
            "enable_gripper": True,
            "enable_depth": True,
            "enable_cameras": True,
            "camera_width": 1280,
            "camera_height": 720,
            "camera_fps": 15,
            "slices_per_rev": 20,
            "lidar_phase_offset_ns": 0,
            "lidar_backend": "gpu_lidar",
        }
        script = fleet_ctl._build_spawn_script("warehouse", robot, (1.0, 2.0, 0.02, 0.5))
        for tok in (
            "enable_cameras:=true",
            "camera_0_noise_seed:=17",
            "camera_1_noise_seed:=18",
            "camera_width:=1280",
            "camera_height:=720",
            "camera_fps:=15",
            "enable_depth:=true",
            "enable_gripper:=true",
            "lidar_backend:=gpu_lidar",
        ):
            self.assertIn(tok, script)

        # Container-side world resolution queries container instead of silently falling back to calibration_room.
        with mock.patch.object(fleet_ctl, "_run_cmd", return_value="/world/jetty_demo/set_pose\n/world/jetty_demo/create\n"):
            wname = fleet_ctl._resolve_world_name("", "/opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf", container="fake_cid")
            self.assertEqual(wname, "jetty_demo")

        # When neither host file nor container resolves world name, fail closed instead of silently returning calibration_room.
        with self.assertRaises(RuntimeError):
            fleet_ctl._resolve_world_name("", "/nonexistent/world.sdf", container="")


if __name__ == "__main__":
    unittest.main()
