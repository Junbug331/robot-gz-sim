#!/usr/bin/env python3
"""Unit tests for scripts/runtime/run_multislot_bench.py.

Verifies CPU pinning disjointness + host headroom, port block disjointness across
1..8 slots, unique ROS_DOMAIN_ID / ZENOH_CONFIG / --network=none isolation,
passive 1-second rolling RTF metrics, dry-run planning without Docker, and
STRICT owned-container-only cleanup that NEVER touches unrelated containers.
"""

from __future__ import annotations

import io
import json
import signal
import subprocess
import sys
import tempfile
import threading
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from typing import Any

SIM_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM_ROOT / "scripts" / "runtime"))

import run_multislot_bench as msb  # noqa: E402


def _cp(stdout: str = "", stderr: str = "", rc: int = 0) -> subprocess.CompletedProcess[str]:
    return subprocess.CompletedProcess(args=[], returncode=rc, stdout=stdout, stderr=stderr)


class _FakeProc:
    def __init__(self, *, exit_rc: int | None = None) -> None:
        self._rc = exit_rc
        self.signals: list[int] = []
        self.killed = False

    def poll(self) -> int | None:
        return self._rc

    @property
    def returncode(self) -> int | None:
        return self._rc

    def send_signal(self, sig: int) -> None:
        self.signals.append(sig)
        self._rc = 143 if sig == signal.SIGTERM else 130

    def wait(self, timeout: float | None = None) -> int:
        if self._rc is None:
            self._rc = 0
        return self._rc

    def kill(self) -> None:
        self.killed = True
        self._rc = -9


class MultiSlotBenchTests(unittest.TestCase):
    def test_cpu_pinning_disjointness_and_headroom_1_to_8_slots(self) -> None:
        for total_cpus in (16, 32):
            for n_slots in range(1, 9):
                headroom_spec, slices = msb.partition_cpus(n_slots=n_slots, total_cpus=total_cpus)
                headroom_cores = msb.parse_cpuset(headroom_spec)
                self.assertEqual(len(headroom_cores), 2, f"expected 2 headroom cores on {total_cpus}T/{n_slots} slots")
                self.assertEqual(len(slices), n_slots)

                used: set[int] = set(headroom_cores)
                for sl in slices:
                    cores = msb.parse_cpuset(sl)
                    self.assertGreaterEqual(len(cores), 1)
                    self.assertTrue(cores.isdisjoint(used), f"CPU overlap on {total_cpus}T/{n_slots} slots: {sl}")
                    self.assertTrue(all(0 <= c < total_cpus for c in cores))
                    used.update(cores)

        # Fail closed when insufficient CPUs remain after headroom reservation
        with self.assertRaises(msb.BenchError):
            msb.partition_cpus(n_slots=8, total_cpus=8, headroom_cpus=2)
        with self.assertRaises(msb.BenchError):
            msb.partition_cpus(n_slots=0, total_cpus=32)
        with self.assertRaises(msb.BenchError):
            msb.partition_cpus(n_slots=11, total_cpus=32)

    def test_port_block_and_isolation_disjointness_1_to_8_slots(self) -> None:
        for n_slots in range(1, 9):
            plan = msb.build_bench_plan(
                n_slots=n_slots,
                sim_dir=SIM_ROOT,
                image="ghcr.io/junbug331/gazebo_sim:test",
                world="rolltainer/rolltainer_real_measured_1350x490.sdf",
                robot="lifter_amr",
                total_cpus=32,
                can_lift_deck=True,
                enable_depth=True,
                enable_cameras=True,
                enable_arm=True,
                enable_gripper=True,
                expose_ground_truth=True,
            )
            all_ports: list[int] = []
            all_domains: list[int] = []
            all_zenoh_cfgs: list[str] = []
            for sp in plan.slots:
                self.assertEqual(sp.network_mode, "none")
                self.assertIn("--network=none", sp.docker_isolation_args)
                self.assertIn("--cpuset-cpus", sp.docker_isolation_args)
                self.assertIn("--slot", sp.command)
                self.assertIn(str(sp.slot), sp.command)
                # Required named port categories exist
                for req_key in (
                    "gazebo_transport", "bridge_sim_clock", "motor_wheel_state", "motor_wheel_cmd",
                    "lidar_0", "imu", "depth_0", "camera_0", "web", "fms", "zenoh_router",
                ):
                    self.assertIn(req_key, sp.ports)
                all_ports.extend(sp.ports.values())
                all_domains.append(sp.ros_domain_id)
                all_zenoh_cfgs.append(sp.zenoh_config)

                zcfg = json.loads(msb.render_slot_zenoh_config(sp.ports["zenoh_router"]))
                self.assertFalse(zcfg["scouting"]["multicast"]["enabled"])
                self.assertIn(f"tcp/127.0.0.1:{sp.ports['zenoh_router']}", zcfg["connect"]["endpoints"])

            # Strictly disjoint across all slots and port roles
            self.assertEqual(len(all_ports), len(set(all_ports)), f"port collision for {n_slots} slots")
            self.assertEqual(len(all_domains), len(set(all_domains)))
            self.assertEqual(len(all_zenoh_cfgs), len(set(all_zenoh_cfgs)))

        # Fail closed when caller supplies colliding base ports
        with self.assertRaises(msb.BenchError):
            msb.build_bench_plan(
                n_slots=2,
                sim_dir=SIM_ROOT,
                image="ghcr.io/junbug331/gazebo_sim:test",
                world="rolltainer/rolltainer_real_measured_1350x490.sdf",
                robot="lifter_amr",
                total_cpus=16,
                web_port_base=26550,
            )

    def test_rtf_calculation_valid_dip_and_edge_cases(self) -> None:
        # Clean 100 Hz steady 1.0x RTF over 10 s (warmup 2 s skipped)
        steady = [(i * 0.01, i * 0.01) for i in range(1001)]
        st = msb.compute_rtf_metrics(steady, min_sim_s=2.0, rtf_threshold=0.95)
        self.assertGreater(st["windows"], 500)
        self.assertAlmostEqual(st["min_1s_rtf"], 1.0, places=3)
        self.assertAlmostEqual(st["med_1s_rtf"], 1.0, places=3)
        self.assertAlmostEqual(st["overall_rtf"], 1.0, places=3)
        self.assertEqual(st["dips_below_threshold"], 0)
        self.assertTrue(st["rtf_valid"])

        # Transient dip to 0.70x for 1.5 s in the middle -> min < 0.95, med ~ 1.0, rtf_valid=False
        dipped: list[tuple[float, float]] = []
        sim_t = 0.0
        for i in range(1001):
            wall_t = i * 0.01
            rate = 0.70 if 4.0 <= wall_t < 5.5 else 1.0
            if i > 0:
                sim_t += 0.01 * rate
            dipped.append((wall_t, sim_t))
        st_dip = msb.compute_rtf_metrics(dipped, min_sim_s=2.0, rtf_threshold=0.95)
        self.assertIsNotNone(st_dip["min_1s_rtf"])
        self.assertLess(st_dip["min_1s_rtf"], 0.75)
        self.assertGreaterEqual(st_dip["med_1s_rtf"], 0.95)
        self.assertGreater(st_dip["dips_below_threshold"], 0)
        self.assertFalse(st_dip["rtf_valid"])

        # Empty / sparse / non-finite samples fail closed (rtf_valid=False)
        for bad_samples in ([], [(0.0, 0.5), (1.0, 1.5)], [(0.0, float("nan")), (2.0, 3.0)]):
            res = msb.compute_rtf_metrics(bad_samples, min_sim_s=2.0, rtf_threshold=0.95)
            self.assertIsNone(res["min_1s_rtf"])
            self.assertIsNone(res["med_1s_rtf"])
            self.assertFalse(res["rtf_valid"])

    def test_dry_run_cli_outputs_json_and_markdown_without_docker(self) -> None:
        def forbid_docker(_cmd: list[str]) -> subprocess.CompletedProcess[str]:
            raise AssertionError("Docker must NEVER be invoked in --dry-run")

        def forbid_popen(*_a: Any, **_kw: Any) -> Any:
            raise AssertionError("subprocess.Popen must NEVER be invoked in --dry-run")

        with tempfile.TemporaryDirectory() as tmp:
            out_json = Path(tmp) / "plan.json"
            out_md = Path(tmp) / "plan.md"
            stdout_buf = io.StringIO()
            with redirect_stdout(stdout_buf):
                rc = msb.main(
                    [
                        "--slots", "4",
                        "--total-cpus", "32",
                        "--can-lift-deck",
                        "--enable-depth",
                        "--dry-run",
                        "--json",
                        "--out-json", str(out_json),
                        "--out-md", str(out_md),
                    ],
                    docker_runner=forbid_docker,
                    popen_factory=forbid_popen,
                )
            self.assertEqual(rc, 0)
            data = json.loads(stdout_buf.getvalue())
            self.assertTrue(data["dry_run"])
            self.assertEqual(data["plan"]["n_slots"], 4)
            self.assertEqual(data["plan"]["host_headroom_cpuset"], "0-1")
            self.assertEqual(len(data["slots"]), 4)
            self.assertTrue(out_json.is_file())
            self.assertTrue(out_md.is_file())
            md = out_md.read_text(encoding="utf-8")
            self.assertIn("DRY RUN", md)
            self.assertIn("--network=none", md)
            self.assertIn("slot_0", md)
            self.assertIn("slot_3", md)

    def test_cleanup_removes_only_owned_container_ids_never_unrelated_or_wildcards(self) -> None:
        # Pre-existing unrelated containers on the host that MUST NEVER be touched
        unrelated_names = ("robot_stack_prod", "nav_stack_main", "client_dev_container")
        unrelated_cid = "deadbeef0000111122223333444455556666777788889999aaaabbbbccccdddd"

        owned_cid_0 = "1111111111112222222222223333333333334444444444445555555555556666"
        owned_cid_1 = "aaaaaaaabbbbbbbbccccccccdddddddd11111111222222223333333344444444"

        docker_calls: list[list[str]] = []

        def fake_docker(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            docker_calls.append(cmd)
            return _cp()

        tracker = msb.OwnedContainerTracker(docker_runner=fake_docker)

        # Tracker MUST refuse container names, empty strings, and wildcards
        for forbidden in ("", "   ", "*", "gazebo_*", "--all", *unrelated_names):
            with self.assertRaises(msb.BenchError, msg=f"must refuse registering {forbidden!r}"):
                tracker.register_container(forbidden)

        tracker.register_container(owned_cid_0)
        tracker.register_container(owned_cid_1)
        self.assertEqual(tracker.owned_containers, [owned_cid_0, owned_cid_1])

        removed = tracker.cleanup_owned()
        self.assertEqual(removed, [owned_cid_0, owned_cid_1])
        self.assertEqual(
            docker_calls,
            [
                ["docker", "rm", "-f", owned_cid_0],
                ["docker", "rm", "-f", owned_cid_1],
            ],
        )

        # Verify ZERO wildcard commands, ZERO docker ps, and ZERO mentions of unrelated containers
        for call in docker_calls:
            joined = " ".join(call)
            self.assertNotIn("ps", call)
            self.assertNotIn("*", joined)
            self.assertNotIn(unrelated_cid, joined)
            for uname in unrelated_names:
                self.assertNotIn(uname, joined)

        # Idempotent second cleanup executes zero additional docker commands
        self.assertEqual(tracker.cleanup_owned(), [])
        self.assertEqual(len(docker_calls), 2)

        # Signal handler also cleans ONLY owned IDs and exits 128 + signum
        tracker.register_container(owned_cid_0)
        with self.assertRaises(SystemExit) as ctx:
            tracker._on_signal(signal.SIGTERM, None)
        self.assertEqual(ctx.exception.code, 143)
        self.assertEqual(docker_calls[-1], ["docker", "rm", "-f", owned_cid_0])

    def test_simulated_live_benchmark_and_partial_failure_cleanup_isolation(self) -> None:
        owned_cids = {
            0: "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
            1: "fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210",
        }
        unrelated_cid = "9999999999998888888888887777777777776666666666665555555555554444"
        docker_calls: list[list[str]] = []

        def fake_docker(cmd: list[str]) -> subprocess.CompletedProcess[str]:
            docker_calls.append(cmd)
            if cmd[0] == "nvidia-smi":
                return _cp("35 %, 2048 MiB, 12282 MiB\n")
            return _cp()

        def fake_popen(cmd: list[str], **_kwargs: Any) -> _FakeProc:
            slot_idx = int(cmd[cmd.index("--slot") + 1])
            ready_path = Path(cmd[cmd.index("--ready-file") + 1])
            ready_path.write_text(
                f"READY slot={slot_idx} container_id={owned_cids[slot_idx]} host_ports=26550\n",
                encoding="utf-8",
            )
            return _FakeProc()

        def fake_clock(cid: str, samples: list[tuple[float, float]], stop_ev: threading.Event) -> None:
            for i in range(600):
                samples.append((i * 0.01, i * 0.01))
            stop_ev.wait(timeout=0.05)

        plan = msb.build_bench_plan(
            n_slots=2,
            sim_dir=SIM_ROOT,
            image="ghcr.io/junbug331/gazebo_sim:test",
            world="rolltainer/rolltainer_real_measured_1350x490.sdf",
            robot="lifter_amr",
            total_cpus=16,
            duration_s=1.0,
        )
        result = msb.run_benchmark(
            plan,
            dry_run=False,
            docker_runner=fake_docker,
            popen_factory=fake_popen,
            clock_monitor_fn=fake_clock,
            sleep_fn=lambda _s: None,
        )
        self.assertTrue(result["all_slots_rtf_valid"])
        self.assertAlmostEqual(result["min_1s_rtf_across_all_slots"], 1.0, places=3)
        self.assertAlmostEqual(result["med_1s_rtf_across_all_slots"], 1.0, places=3)

        rm_calls = [c for c in docker_calls if c[:3] == ["docker", "rm", "-f"]]
        self.assertEqual(
            rm_calls,
            [
                ["docker", "rm", "-f", owned_cids[0]],
                ["docker", "rm", "-f", owned_cids[1]],
            ],
        )
        self.assertFalse(any(unrelated_cid in " ".join(c) for c in docker_calls))

        # Partial startup failure: slot 0 succeeds, slot 1 exits early -> ONLY slot 0's container is removed
        docker_calls.clear()

        def failing_popen(cmd: list[str], **_kwargs: Any) -> _FakeProc:
            slot_idx = int(cmd[cmd.index("--slot") + 1])
            if slot_idx == 0:
                ready_path = Path(cmd[cmd.index("--ready-file") + 1])
                ready_path.write_text(f"READY slot=0 container_id={owned_cids[0]}\n", encoding="utf-8")
                return _FakeProc()
            return _FakeProc(exit_rc=2)

        with self.assertRaises(RuntimeError):
            msb.run_benchmark(
                plan,
                dry_run=False,
                docker_runner=fake_docker,
                popen_factory=failing_popen,
                clock_monitor_fn=fake_clock,
                sleep_fn=lambda _s: None,
            )
        self.assertEqual(docker_calls, [["docker", "rm", "-f", owned_cids[0]]])
        self.assertFalse(any(unrelated_cid in " ".join(c) for c in docker_calls))

    def test_markdown_live_report_rendering(self) -> None:
        plan = msb.build_bench_plan(
            n_slots=2,
            sim_dir=SIM_ROOT,
            image="ghcr.io/junbug331/gazebo_sim:test",
            world="rolltainer/rolltainer_real_measured_1350x490.sdf",
            robot="lifter_amr",
            total_cpus=16,
        )
        fake_res = {
            "dry_run": False,
            "plan": msb.asdict(plan),
            "gpu_snapshot": "40 %, 3000 MiB, 12282 MiB",
            "load_avg_1m": 4.2,
            "min_1s_rtf_across_all_slots": 0.985,
            "med_1s_rtf_across_all_slots": 0.999,
            "all_slots_rtf_valid": True,
            "slots": {
                "slot_0": {
                    "slot": 0, "cpuset_cpus": "2-8", "ros_domain_id": 77, "container_id": "abcdef012345",
                    "min_1s_rtf": 0.985, "med_1s_rtf": 0.999, "overall_rtf": 0.998, "rtf_valid": True,
                },
                "slot_1": {
                    "slot": 1, "cpuset_cpus": "9-15", "ros_domain_id": 78, "container_id": "fedcba987654",
                    "min_1s_rtf": 0.991, "med_1s_rtf": 1.0, "overall_rtf": 0.999, "rtf_valid": True,
                },
            },
        }
        md = msb.render_markdown_report(fake_res)
        self.assertIn("LIVE", md)
        self.assertIn("min_1s_rtf", md)
        self.assertIn("med_1s_rtf", md)
        self.assertIn("0.985", md)
        self.assertIn("all_slots_rtf_valid=True", md)


if __name__ == "__main__":
    unittest.main()
