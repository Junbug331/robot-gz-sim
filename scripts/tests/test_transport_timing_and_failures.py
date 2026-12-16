#!/usr/bin/env python3
"""Unit & contract tests for Zenoh default RMW, RNG seed derivation, health-gated vcan setup,
G5 SIM_FAIL[<class>] failure attribution, and absence of artificial 175 s session caps.
"""
from __future__ import annotations

import ast
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_SIM_SH = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
ORGO_VCAN_SH = SIM_ROOT / "scripts" / "runtime" / "orgo_deck_launch.sh"
CONTAINER_LAUNCH_SH = SIM_ROOT / "docker" / "container_launch.sh"
GENERIC_LAUNCH_PY = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "generic_diff_drive_sim.launch.py"


def _write_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _load_seed_helpers() -> dict:
    """Extract pure-Python SplitMix64 seed helpers from generic_diff_drive_sim.launch.py without rclpy."""
    src = GENERIC_LAUNCH_PY.read_text(encoding="utf-8")
    tree = ast.parse(src, filename=str(GENERIC_LAUNCH_PY))
    wanted_assigns = {"_UINT64_MASK", "_SENSOR_SEED_STREAMS"}
    wanted_funcs = {"_splitmix64_next", "_derive_sensor_seed", "_resolve_sim_seed"}
    kept = []
    for node in tree.body:
        if isinstance(node, ast.Assign):
            names = {t.id for t in node.targets if isinstance(t, ast.Name)}
            if names & wanted_assigns:
                kept.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in wanted_funcs:
            kept.append(node)
    ns: dict = {"os": os}
    exec(compile(ast.Module(body=kept, type_ignores=[]), str(GENERIC_LAUNCH_PY), "exec"), ns)
    return ns


class TransportTimingAndFailureTests(unittest.TestCase):
    def test_launch_seed_derivation_matches_cpp_golden_and_draws_distinct_entropy(self) -> None:
        ns = _load_seed_helpers()
        derive = ns["_derive_sensor_seed"]
        resolve = ns["_resolve_sim_seed"]

        # Exact cross-language SplitMix64 parity with RngSeedPolicy.h.
        self.assertEqual(derive(42, 1), 0x094A8555)
        self.assertEqual(derive(42, 8), 0x9F53740C)

        master1, src1, seeds1 = resolve("0")
        master2, src2, seeds2 = resolve("random")
        self.assertEqual(src1, "entropy")
        self.assertEqual(src2, "entropy")
        self.assertGreater(master1, 0)
        self.assertGreater(master2, 0)
        self.assertNotEqual(master1, master2)
        self.assertEqual(len(set(seeds1.values())), len(seeds1))
        self.assertTrue(all(1 <= v <= 0xFFFFFFFF for v in seeds1.values()))
        self.assertNotEqual(seeds1["imu_model"], seeds2["imu_model"])

        m_exp, src_exp, seeds_exp = resolve("42")
        self.assertEqual((m_exp, src_exp), (42, "explicit"))
        self.assertEqual(seeds_exp["wheel"], 0x094A8555)
        self.assertEqual(seeds_exp["d455_front"], 0x9F53740C)
        self.assertIn("camera_0", seeds_exp)
        self.assertIn("camera_1", seeds_exp)
        self.assertNotEqual(seeds_exp["camera_0"], seeds_exp["camera_1"])

        for bad in ("-1", "abc", "4294967296", "3.14"):
            with self.assertRaises(RuntimeError) as ctx:
                resolve(bad)
            self.assertIn("SIM_FAIL[SEED_INVALID]:", str(ctx.exception))

    def test_run_gazebo_sim_cli_rmw_seed_and_named_failures(self) -> None:
        base = [
            "bash", str(RUN_SIM_SH),
            "--headless", "--gpu", "cpu", "--dry-run",
            "--robot", "generic_diff_drive",
            "--world", "calibration_room.sdf",
        ]

        # Defaults: auto RMW + seed 0 (entropy), both forwarded into container env.
        clean_env = {k: v for k, v in os.environ.items() if k not in ("GAZEBO_SIM_RMW", "GAZEBO_SIM_SEED")}
        res_def = subprocess.run(base, env=clean_env, capture_output=True, text=True, timeout=15)
        self.assertEqual(res_def.returncode, 0, res_def.stderr)
        self.assertIn("rmw=auto seed=0", res_def.stdout)
        self.assertIn("GAZEBO_SIM_RMW=auto", res_def.stdout)
        self.assertIn("GAZEBO_SIM_SEED=0", res_def.stdout)

        # Explicit --rmw zenoh / fastrtps and --seed <uint32|random>.
        for rmw in ("zenoh", "fastrtps"):
            res = subprocess.run([*base, "--rmw", rmw, "--seed", "123456"], env=clean_env,
                                 capture_output=True, text=True, timeout=15)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn(f"rmw={rmw} seed=123456", res.stdout)
            self.assertIn(f"GAZEBO_SIM_RMW={rmw}", res.stdout)
            self.assertIn("GAZEBO_SIM_SEED=123456", res.stdout)

        res_rand = subprocess.run([*base, "--seed", "random"], env=clean_env,
                                  capture_output=True, text=True, timeout=15)
        self.assertEqual(res_rand.returncode, 0, res_rand.stderr)
        self.assertIn("GAZEBO_SIM_SEED=0", res_rand.stdout)

        # Invalid --rmw emits SIM_FAIL[RMW_ROUTER].
        bad_rmw = subprocess.run([*base, "--rmw", "cyclonedds"], env=clean_env,
                                 capture_output=True, text=True, timeout=15)
        self.assertEqual(bad_rmw.returncode, 2)
        self.assertIn("SIM_FAIL[RMW_ROUTER]:", bad_rmw.stderr)

        # Invalid --seed emits SIM_FAIL[SEED_INVALID].
        for bad_val in ("-5", "notanumber", "4294967296"):
            bad_seed = subprocess.run([*base, "--seed", bad_val], env=clean_env,
                                      capture_output=True, text=True, timeout=15)
            self.assertEqual(bad_seed.returncode, 2, bad_val)
            self.assertIn("SIM_FAIL[SEED_INVALID]:", bad_seed.stderr, bad_val)

        # Missing world emits SIM_FAIL[WORLD_MISSING].
        missing_w = subprocess.run(
            ["bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu", "--dry-run", "--world", "does_not_exist.sdf"],
            env=clean_env, capture_output=True, text=True, timeout=15,
        )
        self.assertEqual(missing_w.returncode, 2)
        self.assertIn("SIM_FAIL[WORLD_MISSING]:", missing_w.stderr)

    def test_health_gated_vcan_ignores_capadd_spelling_and_attributes_failures(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vcan_test_") as tmp_s:
            tmp = Path(tmp_s)
            bin_dir = tmp / "bin"
            bin_dir.mkdir()
            state_file = tmp / "mock_state"

            # Mock docker that returns CapAdd=["CAP_NET_ADMIN"] (never inspected by setup_orgo_vcan)
            # and simulates health-gated container/netlink behaviors based on MOCK_CASE.
            _write_exec(
                bin_dir / "docker",
                """#!/usr/bin/env bash
cmd="$1"; shift
case "$cmd" in
  inspect)
    fmt=""
    if [ "$1" = "-f" ]; then fmt="$2"; shift 2; fi
    case "$fmt" in
      *'State.Running'*)
        if [ "${MOCK_CASE:-ok}" = "dead_before" ]; then echo "false"; exit 0; fi
        if [ "${MOCK_CASE:-ok}" = "dead_after" ] && [ -f "$MOCK_STATE" ]; then echo "false"; exit 0; fi
        echo "true"
        ;;
      *'State.Status'*)
        if [ "${MOCK_CASE:-ok}" = "dead_before" ]; then echo "exited"; else echo "running"; fi
        ;;
      *'HostConfig.NetworkMode'*)
        if [ "${MOCK_CASE:-ok}" = "bad_net" ]; then echo "bridge"; else echo "none"; fi
        ;;
      *)
        echo '["CAP_NET_ADMIN"]'
        ;;
    esac
    ;;
  exec)
    touch "$MOCK_STATE"
    case "${MOCK_CASE:-ok}" in
      no_vcan)
        echo "SIM_FAIL[VCAN_SETUP]: vcan kernel module is unavailable on host" >&2
        exit 1
        ;;
      bad_readback)
        echo "SIM_FAIL[VCAN_SETUP]: can2 netlink health readback failed (got: )" >&2
        exit 1
        ;;
      ok|dead_after)
        exit 0
        ;;
    esac
    ;;
esac
""",
            )
            base_env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}", MOCK_STATE=str(state_file))

            def run_vcan(case_name: str) -> subprocess.CompletedProcess:
                if state_file.exists():
                    state_file.unlink()
                env = dict(base_env, MOCK_CASE=case_name)
                return subprocess.run(
                    ["bash", "-c", f'source "{ORGO_VCAN_SH}" && setup_orgo_vcan deadbeef1234'],
                    env=env, capture_output=True, text=True, timeout=10,
                )

            ok = run_vcan("ok")
            self.assertEqual(ok.returncode, 0, ok.stderr)

            for bad_case in ("dead_before", "bad_net", "no_vcan", "bad_readback", "dead_after"):
                res = run_vcan(bad_case)
                self.assertNotEqual(res.returncode, 0, bad_case)
                self.assertIn("SIM_FAIL[VCAN_SETUP]:", res.stderr, f"case={bad_case} stderr={res.stderr}")

            # Verify neither orgo_deck_launch.sh nor run_gazebo_sim.sh inspects CapAdd strings.
            self.assertNotIn("CapAdd", ORGO_VCAN_SH.read_text(encoding="utf-8"))
            self.assertNotIn("CapAdd", RUN_SIM_SH.read_text(encoding="utf-8"))

    def test_container_launch_rmw_auto_prefers_zenoh_and_fails_closed_on_missing_explicit(self) -> None:
        src = CONTAINER_LAUNCH_SH.read_text(encoding="utf-8")
        # Confirm default is auto -> zenoh when rmw_zenoh_cpp is installed, and pinned json5 paths stay intact.
        self.assertIn('RAW_RMW="${GAZEBO_SIM_RMW:-auto}"', src)
        self.assertIn('ZENOH_ROUTER_CFG="/opt/gazebo_sim/zenoh/router_local.json5"', src)
        self.assertIn('ZENOH_SESSION_CFG="/opt/gazebo_sim/zenoh/session_local.json5"', src)
        self.assertIn('emit_sim_fail RMW_ROUTER', src)
        self.assertIn('emit_sim_fail VCAN_SETUP', src)
        self.assertIn('emit_sim_fail WORLD_MISSING', src)
        self.assertIn('emit_sim_fail BRIDGE_READY_TIMEOUT', src)

        # Confirm bash syntax is valid for all edited shell scripts.
        for script in (RUN_SIM_SH, ORGO_VCAN_SH, CONTAINER_LAUNCH_SH,
                       SIM_ROOT / "scripts" / "runtime" / "sim_gpu_preflight.sh"):
            chk = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True, timeout=10)
            self.assertEqual(chk.returncode, 0, f"bash -n failed on {script}: {chk.stderr}")

        # Exercise container_launch.sh RMW selection & fail-closed paths with mocked ros2/world/bridge.
        with tempfile.TemporaryDirectory(prefix="ctr_launch_test_") as tmp_s:
            tmp = Path(tmp_s)
            bin_dir = tmp / "bin"
            bin_dir.mkdir()
            zenoh_prefix = tmp / "zenoh_pkg"
            zenoh_bin_dir = zenoh_prefix / "lib" / "rmw_zenoh_cpp"
            zenoh_bin_dir.mkdir(parents=True)
            _write_exec(zenoh_bin_dir / "rmw_zenohd", "#!/usr/bin/env bash\nexit 1\n")

            _write_exec(
                bin_dir / "ros2",
                f"""#!/usr/bin/env bash
if [ "$1" = "pkg" ] && [ "$2" = "prefix" ]; then
  if [ "$3" = "rmw_zenoh_cpp" ] && [ "${{MOCK_HAS_ZENOH:-0}}" = "1" ]; then
    echo "{zenoh_prefix}"
    exit 0
  fi
  if [ "$3" = "rmw_fastrtps_cpp" ] && [ "${{MOCK_HAS_FASTRTPS:-0}}" = "1" ]; then
    echo "/opt/ros/lyrical"
    exit 0
  fi
  exit 1
fi
exit 0
""",
            )
            # Extract and run only the RMW selection block from container_launch.sh in isolation.
            start = src.index('emit_sim_fail() {')
            end_emit = src.index('\n}', start) + 2
            rmw_start = src.index('ZENOH_ROUTER_CFG=')
            rmw_end = src.index('if [ "$SIM_RMW" = "zenoh" ]; then')
            harness_script = tmp / "test_rmw_select.sh"
            harness_script.write_text(
                "#!/usr/bin/env bash\nset -euo pipefail\n"
                'RAW_RMW="${GAZEBO_SIM_RMW:-auto}"\n'
                + src[start:end_emit] + "\n"
                + src[rmw_start:rmw_end]
                .replace("/opt/gazebo_sim/zenoh/router_local.json5", str(SIM_ROOT / "docker" / "zenoh" / "router_local.json5"))
                .replace("/opt/gazebo_sim/zenoh/session_local.json5", str(SIM_ROOT / "docker" / "zenoh" / "session_local.json5"))
                + '\necho "SELECTED=${SIM_RMW}"\n',
                encoding="utf-8",
            )
            harness_script.chmod(0o755)

            def run_sel(rmw_env: str | None, has_z: str, has_f: str) -> subprocess.CompletedProcess:
                env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}",
                           MOCK_HAS_ZENOH=has_z, MOCK_HAS_FASTRTPS=has_f)
                env.pop("GAZEBO_SIM_RMW", None)
                if rmw_env is not None:
                    env["GAZEBO_SIM_RMW"] = rmw_env
                return subprocess.run(["bash", str(harness_script)], env=env, capture_output=True, text=True, timeout=10)

            # Auto selects zenoh when both are installed.
            r1 = run_sel(None, "1", "1")
            self.assertEqual(r1.returncode, 0, r1.stderr)
            self.assertIn("SELECTED=zenoh", r1.stdout)

            # Auto falls back to fastrtps when zenoh is absent.
            r2 = run_sel("auto", "0", "1")
            self.assertEqual(r2.returncode, 0, r2.stderr)
            self.assertIn("SELECTED=fastrtps", r2.stdout)

            # Explicit zenoh fails closed with SIM_FAIL[RMW_ROUTER] when missing.
            r3 = run_sel("zenoh", "0", "1")
            self.assertEqual(r3.returncode, 1)
            self.assertIn("SIM_FAIL[RMW_ROUTER]:", r3.stderr)

            # Explicit fastrtps fails closed with SIM_FAIL[RMW_ROUTER] when missing.
            r4 = run_sel("fastrtps", "1", "0")
            self.assertEqual(r4.returncode, 1)
            self.assertIn("SIM_FAIL[RMW_ROUTER]:", r4.stderr)

            # Neither installed fails closed in auto mode.
            r5 = run_sel("auto", "0", "0")
            self.assertEqual(r5.returncode, 1)
            self.assertIn("SIM_FAIL[RMW_ROUTER]:", r5.stderr)

    def test_zenoh_configs_stay_pinned_and_no_artificial_175s_cap(self) -> None:
        import hashlib
        router_sha = hashlib.sha256((SIM_ROOT / "docker" / "zenoh" / "router_local.json5").read_bytes()).hexdigest()
        session_sha = hashlib.sha256((SIM_ROOT / "docker" / "zenoh" / "session_local.json5").read_bytes()).hexdigest()
        self.assertEqual(router_sha, "40db821c55650479fe2f9ce34738bbbfaa5dd93e32c337913f9d84d631a9baeb")
        self.assertEqual(session_sha, "0fb94459dbce7bc25f49229001e4c7695acea0052eb30baf8fe81bcc3aa3f921")

        # Continuous sessions wait on docker wait without any 175 s artificial cap.
        run_src = RUN_SIM_SH.read_text(encoding="utf-8")
        self.assertNotIn("175", run_src)
        self.assertIn('docker wait "$CONTAINER_ID"', run_src)


if __name__ == "__main__":
    unittest.main()
