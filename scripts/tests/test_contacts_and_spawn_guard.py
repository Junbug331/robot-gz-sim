#!/usr/bin/env python3
"""Unit tests for authoritative JSON contact recording, actor spawn clearance guard, docs, and dead wrapper cleanup."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


SIM_ROOT = Path(__file__).resolve().parents[2]
RUNTIME_DIR = SIM_ROOT / "scripts" / "runtime"
RECORD_CONTACTS_PY = RUNTIME_DIR / "record_contacts.py"
SPAWN_GUARD_PY = RUNTIME_DIR / "check_actor_spawn_clearance.py"


class AuthoritativeContactsAndDocsTests(unittest.TestCase):
    def test_protocol_and_contract_document_authoritative_contact_stream(self) -> None:
        proto = (SIM_ROOT / "PROTOCOL.md").read_text(encoding="utf-8")
        contract = (SIM_ROOT / "CONTRACT.md").read_text(encoding="utf-8")
        for doc_name, txt in (("PROTOCOL.md", proto), ("CONTRACT.md", contract)):
            with self.subTest(doc=doc_name):
                self.assertIn("/gazebo_sim/contacts", txt)
                self.assertIn("contacts_available", txt)
                self.assertIn("GZ_GROUND_TRUTH", txt)

    def test_record_contacts_parses_filters_and_writes_explicit_availability(self) -> None:
        self.assertTrue(RECORD_CONTACTS_PY.is_file(), "missing scripts/runtime/record_contacts.py")
        if str(RUNTIME_DIR) not in sys.path:
            sys.path.insert(0, str(RUNTIME_DIR))
        import record_contacts as rc  # noqa: E402

        lines = [
            json.dumps({
                "sim_ns": 1000000000,
                "contact_seq": 1,
                "contact_count": 4,
                "contacts": [
                    {"self": "trolley_cart::base_link::deck_col", "other": "ground_plane::link::collision", "px": 0.0, "py": 0.0, "pz": 0.0, "nx": 0.0, "ny": 0.0, "nz": 1.0, "depth_m": 0.001},
                    {"self": "trolley_cart::base_link::front_module_col", "other": "rack_a::link::post_col", "px": 1.2, "py": -0.1, "pz": 0.2, "nx": -1.0, "ny": 0.0, "nz": 0.0, "depth_m": 0.004},
                    {"self": "other_robot::base_link::body_col", "other": "rack_a::link::post_col", "px": 5.0, "py": 2.0, "pz": 0.2, "nx": -1.0, "ny": 0.0, "nz": 0.0, "depth_m": 0.002},
                    {"self": "trolley_cart::left_wheel::wheel_col", "other": "floor::collision", "px": 0.0, "py": 0.14, "pz": 0.0, "nx": 0.0, "ny": 0.0, "nz": 1.0, "depth_m": 0.001},
                ],
            }),
            # Wrapped gz topic --json-output line carrying a GZ_GROUND_TRUTH-style payload.
            json.dumps({
                "data": json.dumps({
                    "sim_time_ns": 2000000000,
                    "contact_seq": 2,
                    "contact_count": 1,
                    "contacts": [
                        {"self": "trolley_cart::base_link::handle_col", "other": "actor_1::link::body", "px": 1.0, "py": 0.2, "pz": 0.6, "nx": 0.0, "ny": -1.0, "nz": 0.0, "depth_m": 0.009},
                    ],
                }),
            }),
            "not valid json at all",
        ]
        with tempfile.TemporaryDirectory(prefix="rec_contacts_") as td:
            out_jsonl = Path(td) / "contacts.jsonl"
            summary_json = Path(td) / "summary.json"
            summary = rc.record_contacts_from_lines(
                lines,
                out_jsonl,
                summary_path=summary_json,
                robot_prefix="trolley_cart",
            )
            self.assertTrue(summary["contacts_available"])
            self.assertEqual(summary["stream"], "/gazebo_sim/contacts")
            self.assertEqual(summary["envelopes_seen"], 2)
            self.assertEqual(summary["filtered_contact_events"], 2)
            self.assertEqual(summary["ground_or_ignored_filtered"], 2)
            saved = json.loads(summary_json.read_text(encoding="utf-8"))
            self.assertEqual(saved, summary)

            recorded = [json.loads(ln) for ln in out_jsonl.read_text(encoding="utf-8").splitlines() if ln.strip()]
            self.assertEqual(len(recorded), 2)
            self.assertEqual(recorded[0]["other"], "rack_a::link::post_col")
            self.assertEqual(recorded[1]["other"], "actor_1::link::body")

            # Empty input must explicitly report contacts_available: false and fail --require-available.
            empty_in = Path(td) / "empty.jsonl"
            empty_in.write_text("", encoding="utf-8")
            empty_out = Path(td) / "empty_out.jsonl"
            empty_sum = Path(td) / "empty_sum.json"
            proc = subprocess.run(
                [
                    sys.executable, "-IB", str(RECORD_CONTACTS_PY),
                    "--input", str(empty_in),
                    "--out", str(empty_out),
                    "--summary-out", str(empty_sum),
                    "--require-available",
                ],
                cwd="/tmp", capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertNotEqual(proc.returncode, 0)
            s_empty = json.loads(empty_sum.read_text(encoding="utf-8"))
            self.assertFalse(s_empty["contacts_available"])
            self.assertEqual(s_empty["envelopes_seen"], 0)

        p_help = subprocess.run(
            [sys.executable, "-IB", str(RECORD_CONTACTS_PY), "--help"],
            cwd="/tmp", capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_help.returncode, 0, p_help.stderr)
        self.assertIn("--out", p_help.stdout)


class ActorSpawnClearanceGuardTests(unittest.TestCase):
    def test_exact_signed_distance_and_frame_conventions(self) -> None:
        self.assertTrue(SPAWN_GUARD_PY.is_file(), "missing scripts/runtime/check_actor_spawn_clearance.py")
        src = SPAWN_GUARD_PY.read_text(encoding="utf-8")
        for frame_name in ("world_t_robot", "world_t_actor", "robot_pt_actor"):
            self.assertIn(frame_name, src)

        if str(RUNTIME_DIR) not in sys.path:
            sys.path.insert(0, str(RUNTIME_DIR))
        import check_actor_spawn_clearance as guard  # noqa: E402

        cart_fp = [(0.30, 0.23), (-0.30, 0.23), (-0.30, -0.23), (0.30, -0.23)]

        # 1) Actor inside robot footprint -> negative signed distance, refused.
        r_in = guard.check_actor_spawn_clearance((0.0, 0.0, 0.0), cart_fp, (0.05, 0.0), actor_radius_m=0.30, margin_m=0.20)
        self.assertFalse(r_in.ok)
        self.assertAlmostEqual(r_in.center_signed_dist_m, -0.23, places=6)
        self.assertAlmostEqual(r_in.surface_clearance_m, -0.53, places=6)

        # 2) Actor outside outline by 0.40 m, radius 0.30 m -> surface clearance 0.10 m < margin 0.20 m -> refused.
        r_near = guard.check_actor_spawn_clearance((0.0, 0.0, 0.0), cart_fp, (0.70, 0.0), actor_radius_m=0.30, margin_m=0.20)
        self.assertFalse(r_near.ok)
        self.assertAlmostEqual(r_near.center_signed_dist_m, 0.40, places=6)
        self.assertAlmostEqual(r_near.surface_clearance_m, 0.10, places=6)
        self.assertAlmostEqual(r_near.margin_clearance_m, -0.10, places=6)

        # 3) Actor outside outline by 0.55 m, radius 0.30 m, margin 0.20 m -> surface 0.25 m >= 0.20 m -> allowed.
        r_ok = guard.check_actor_spawn_clearance((0.0, 0.0, 0.0), cart_fp, (0.85, 0.0), actor_radius_m=0.30, margin_m=0.20)
        self.assertTrue(r_ok.ok)
        self.assertAlmostEqual(r_ok.surface_clearance_m, 0.25, places=6)
        self.assertAlmostEqual(r_ok.margin_clearance_m, 0.05, places=6)

        # 4) Rotated + translated robot: world_t_robot=(2.0, -1.5), yaw=+pi/2 (facing +world_y).
        #    Actor at (2.0, -1.5 + 0.85) sits at robot_pt_actor=(0.85, 0.0) -> exact 0.25 m surface clearance.
        r_rot = guard.check_actor_spawn_clearance(
            (2.0, -1.5, math.pi / 2.0), cart_fp, (2.0, -0.65), actor_radius_m=0.30, margin_m=0.20
        )
        self.assertTrue(r_rot.ok)
        self.assertAlmostEqual(r_rot.robot_pt_actor[0], 0.85, places=6)
        self.assertAlmostEqual(r_rot.robot_pt_actor[1], 0.0, places=6)
        self.assertAlmostEqual(r_rot.surface_clearance_m, 0.25, places=6)

        # Diagonal corner case: actor at (0.30 + 0.30, 0.23 + 0.40) -> corner dist = 0.50 m.
        r_corner = guard.check_actor_spawn_clearance(
            (0.0, 0.0, 0.0), cart_fp, (0.60, 0.63), actor_radius_m=0.25, margin_m=0.25
        )
        self.assertTrue(r_corner.ok)
        self.assertAlmostEqual(r_corner.center_signed_dist_m, 0.50, places=6)
        self.assertAlmostEqual(r_corner.surface_clearance_m, 0.25, places=6)

        # Invalid NaN / negative margin refused cleanly.
        with self.assertRaises(ValueError):
            guard.check_actor_spawn_clearance((math.nan, 0.0, 0.0), cart_fp, (2.0, 0.0), 0.3, 0.2)
        with self.assertRaises(ValueError):
            guard.check_actor_spawn_clearance((0.0, 0.0, 0.0), cart_fp, (2.0, 0.0), -0.1, 0.2)

    def test_cli_exit_codes_and_help(self) -> None:
        fp_json = json.dumps([[0.30, 0.23], [-0.30, 0.23], [-0.30, -0.23], [0.30, -0.23]])
        p_help = subprocess.run(
            [sys.executable, "-IB", str(SPAWN_GUARD_PY), "--help"],
            cwd="/tmp", capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_help.returncode, 0, p_help.stderr)

        p_ok = subprocess.run(
            [
                sys.executable, "-IB", str(SPAWN_GUARD_PY),
                "--robot-pose", "0", "0", "0",
                "--robot-footprint", fp_json,
                "--actor-xy", "1.5", "0",
                "--actor-radius", "0.30", "--margin", "0.20", "--json",
            ],
            cwd="/tmp", capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_ok.returncode, 0, p_ok.stdout + p_ok.stderr)
        self.assertTrue(json.loads(p_ok.stdout)["ok"])

        p_ref = subprocess.run(
            [
                sys.executable, "-IB", str(SPAWN_GUARD_PY),
                "--robot-pose", "0", "0", "0",
                "--robot-footprint", fp_json,
                "--actor-xy", "0.40", "0",
                "--actor-radius", "0.30", "--margin", "0.20", "--json",
            ],
            cwd="/tmp", capture_output=True, text=True, timeout=10, check=False,
        )
        self.assertEqual(p_ref.returncode, 1, p_ref.stdout + p_ref.stderr)
        self.assertFalse(json.loads(p_ref.stdout)["ok"])

    def test_shipped_walking_person_worlds_pass_and_launcher_refuses_close_actor_spawn(self) -> None:
        if str(RUNTIME_DIR) not in sys.path:
            sys.path.insert(0, str(RUNTIME_DIR))
        import check_actor_spawn_clearance as guard  # noqa: E402

        # 1) Every shipped world with WalkingPersonPlugin passes for both lifter_amr and trolley_cart.
        walking_worlds = [
            p for p in sorted((SIM_ROOT / "worlds").rglob("*.sdf"))
            if "WalkingPersonPlugin" in p.read_text(encoding="utf-8", errors="replace")
        ]
        self.assertGreaterEqual(len(walking_worlds), 8)
        for robot in ("lifter_amr", "trolley_cart"):
            model_yaml = SIM_ROOT / "models" / robot / "model.yaml"
            for world_sdf in walking_worlds:
                verdict = guard.check_world_actor_spawns(world_sdf, model_yaml)
                self.assertTrue(
                    verdict["ok"],
                    f"{world_sdf.name} failed for {robot}: {verdict['violations']}",
                )

        # 2) Synthetic world placing a walking person 0.17 m in front of trolley_cart nose -> refused by launcher.
        close_world_xml = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="close_actor_test">
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
      </link>
    </model>
    <model name="walking_worker">
      <pose>0.90 0.0 0.0 0 0 0</pose>
      <link name="torso">
        <collision name="torso_col"><geometry><cylinder><radius>0.30</radius><length>1.2</length></cylinder></geometry></collision>
      </link>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <waypoint>0.90 0.0 0.0</waypoint>
        <waypoint>3.00 0.0 0.0</waypoint>
      </plugin>
    </model>
  </world>
</sdf>
"""
        with tempfile.TemporaryDirectory(prefix="gz_close_actor_") as td:
            sdf_path = Path(td) / "close_actor_test.sdf"
            sdf_path.write_text(close_world_xml, encoding="utf-8")

            env = dict(os.environ)
            env.pop("BUILDPOOL_SIM_SLOT", None)
            env.pop("GAZEBO_SIM_SLOT", None)
            base_cmd = [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                str(sdf_path),
                "--image",
                "gazebo_sim:local",
            ]
            proc_bad = subprocess.run(base_cmd, capture_output=True, text=True, env=env, timeout=20, check=False)
            self.assertEqual(proc_bad.returncode, 2, proc_bad.stdout + proc_bad.stderr)
            self.assertIn("SIM_FAIL[ACTOR_SPAWN_OVERLAP]", proc_bad.stderr)

            # Moving robot spawn away via spawn_x:=-2.0 clears the actor cleanly.
            proc_clear = subprocess.run(
                [*base_cmd, "--", "spawn_x:=-2.0"],
                capture_output=True, text=True, env=env, timeout=20, check=False,
            )
            self.assertNotIn("ACTOR_SPAWN_OVERLAP", proc_clear.stderr)
            if proc_clear.returncode != 0 and "docker" not in (proc_clear.stderr + proc_clear.stdout).lower():
                self.fail(f"unexpected failure with cleared spawn_x=-2.0: {proc_clear.stdout}\n{proc_clear.stderr}")

            # Explicit --allow-close-actor-spawn bypasses the actor-spawn refusal.
            proc_bypass = subprocess.run(
                [*base_cmd, "--allow-close-actor-spawn"],
                capture_output=True, text=True, env=env, timeout=20, check=False,
            )
            self.assertNotIn("ACTOR_SPAWN_OVERLAP", proc_bypass.stderr)

            # Explicit --actor-spawn-margin 0.05 permits intentional close-up starts (>= 0.05 m)
            # while still keeping negative rigid-body overlap checks active.
            proc_margin_ok = subprocess.run(
                [*base_cmd, "--actor-spawn-margin", "0.05"],
                capture_output=True, text=True, env=env, timeout=20, check=False,
            )
            self.assertNotIn("ACTOR_SPAWN_OVERLAP", proc_margin_ok.stderr)

            # Negative --actor-spawn-margin is refused fail-closed.
            proc_margin_neg = subprocess.run(
                [*base_cmd, "--actor-spawn-margin", "-0.05"],
                capture_output=True, text=True, env=env, timeout=20, check=False,
            )
            self.assertEqual(proc_margin_neg.returncode, 2, proc_margin_neg.stdout + proc_margin_neg.stderr)
            self.assertIn("--actor-spawn-margin", proc_margin_neg.stderr)

            # 3) Scripted <actor> with close waypoint_0 (no top-level <pose>) is also caught with --json exit 2.
            actor_wp_sdf = Path(td) / "close_scripted_actor.sdf"
            actor_wp_sdf.write_text(
                """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="close_scripted_actor_test">
    <actor name="skin_close">
      <script>
        <trajectory id="0" type="walk">
          <waypoint><time>0.0</time><pose>0.60 0.0 0.9 0 0 0</pose></waypoint>
          <waypoint><time>5.0</time><pose>4.00 0.0 0.9 0 0 0</pose></waypoint>
        </trajectory>
      </script>
    </actor>
  </world>
</sdf>
""",
                encoding="utf-8",
            )
            proc_json = subprocess.run(
                [
                    sys.executable,
                    str(SPAWN_GUARD_PY),
                    "--world-sdf",
                    str(actor_wp_sdf),
                    "--robot-model-yaml",
                    str(SIM_ROOT / "models" / "trolley_cart" / "model.yaml"),
                    "--json",
                ],
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )
            self.assertEqual(proc_json.returncode, 2, proc_json.stdout + proc_json.stderr)
            verdict_json = json.loads(proc_json.stdout)
            self.assertFalse(verdict_json["ok"])
            self.assertEqual(verdict_json["violations"][0]["source"], "actor_waypoint_0")


class DeadLegacyWrapperRemovalTests(unittest.TestCase):
    def test_zero_caller_legacy_wrappers_removed_and_canonical_check_kept(self) -> None:
        self.assertFalse((SIM_ROOT / "scripts" / "check_gazebo_sim_meshes.py").exists())
        self.assertFalse((SIM_ROOT / "scripts" / "generators" / "generate_arm_amr_meshes.py").exists())
        self.assertFalse((SIM_ROOT / "scripts" / "generators" / "generate_trolley_cart_meshes.py").exists())
        self.assertTrue((SIM_ROOT / "scripts" / "checks" / "check_gazebo_sim_meshes.py").is_file())


if __name__ == "__main__":
    unittest.main()
