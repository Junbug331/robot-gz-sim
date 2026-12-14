#!/usr/bin/env python3
"""Unit tests for check_world_primitives.py (strict allowlist + recursive <include> verification)."""

import os
import subprocess
import sys
import tempfile
import unittest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CHECKS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "checks"))
GENERATORS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "generators"))
WORLDS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", "worlds"))
for _p in (CHECKS_DIR, GENERATORS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


class WorldPrimitivesGuardTests(unittest.TestCase):
    def test_shipped_worlds_pass(self) -> None:
        script_path = os.path.join(CHECKS_DIR, "check_world_primitives.py")
        for name in (
            "basic/calibration_room.sdf",
            "basic/corridor_corner.sdf",
            "basic/oversized_step_test.sdf",
            "human_interaction/worker_follow.sdf",
            "cp_on_cells/cp_on_long_side_pick.sdf",
            "cp_on_cells/cp_on_carried_turn.sdf",
            "cp_on_cells/cp_on_person_beside_caster.sdf",
            "warehouse/warehouse_slip_patches.sdf",
            "human_interaction/walking_person_kinematic_contacts.sdf",
            "warehouse/dynamic_logistics_warehouse.sdf",
        ):
            world_path = os.path.join(WORLDS_DIR, name)
            self.assertTrue(os.path.isfile(world_path), f"missing world {world_path}")
            count, violations = check_world_primitives.inspect_sdf_collisions(world_path)
            self.assertGreater(count, 0, f"expected primitive collisions in {name}")
            self.assertEqual(violations, [], f"unexpected violations in {name}: {violations}")
            proc = subprocess.run(
                [sys.executable, "-B", script_path, world_path],
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("WORLD_PRIMITIVES: PASS", proc.stdout)

    def test_refuses_collision_mesh_citing_world_and_uri(self) -> None:
        script_path = os.path.join(CHECKS_DIR, "check_world_primitives.py")
        bad_sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="mesh_collision_world">
    <model name="rack_mesh">
      <static>true</static>
      <link name="body">
        <collision name="bad_mesh_col">
          <geometry>
            <mesh><uri>model://warehouse/meshes/rack_collider.dae</uri></mesh>
          </geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>
"""
        with tempfile.TemporaryDirectory(prefix="world_mesh_", dir=_temp_parent()) as scratch:
            bad_path = os.path.join(scratch, "bad_mesh.sdf")
            with open(bad_path, "w", encoding="utf-8") as fh:
                fh.write(bad_sdf)
            proc = subprocess.run(
                [sys.executable, "-B", script_path, bad_path],
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn(bad_path, proc.stderr)
            self.assertIn("model://warehouse/meshes/rack_collider.dae", proc.stderr)
            self.assertIn("bad_mesh_col", proc.stderr)

    def test_refuses_capsule_ellipsoid_heightmap_polyline_and_tilted_plane(self) -> None:
        disallowed_snippets = [
            ("capsule", "<capsule><radius>0.2</radius><length>1.0</length></capsule>"),
            ("ellipsoid", "<ellipsoid><radii>0.3 0.2 0.1</radii></ellipsoid>"),
            ("heightmap", "<heightmap><uri>file://terrain.png</uri></heightmap>"),
            ("polyline", "<polyline><point>0 0</point><point>1 0</point><height>1</height></polyline>"),
            ("plane", "<plane><normal>1 0 0</normal><size>2 2</size></plane>"),
        ]
        with tempfile.TemporaryDirectory(prefix="world_shapes_", dir=_temp_parent()) as scratch:
            for shape_name, snippet in disallowed_snippets:
                sdf_text = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="bad_{shape_name}">
    <model name="obstacle">
      <link name="body">
        <collision name="col_{shape_name}">
          <geometry>{snippet}</geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>
"""
                path = os.path.join(scratch, f"bad_{shape_name}.sdf")
                with open(path, "w", encoding="utf-8") as fh:
                    fh.write(sdf_text)
                _, violations = check_world_primitives.inspect_sdf_collisions(path)
                self.assertEqual(len(violations), 1, f"expected refusal for {shape_name}: {violations}")
                self.assertIn(f"<{shape_name}>", violations[0])

    def test_expands_included_model_and_refuses_mesh_or_unresolved_include(self) -> None:
        with tempfile.TemporaryDirectory(prefix="world_inc_", dir=_temp_parent()) as scratch:
            ok_dir = os.path.join(scratch, "ok_box_model")
            bad_dir = os.path.join(scratch, "bad_mesh_model")
            os.makedirs(ok_dir)
            os.makedirs(bad_dir)
            with open(os.path.join(ok_dir, "model.sdf"), "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><model name='ok_box'><link name='b'>"
                    "<collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>"
                    "</link></model></sdf>"
                )
            with open(os.path.join(bad_dir, "model.sdf"), "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><model name='bad_rack'><link name='b'>"
                    "<collision name='mesh_c'><geometry><mesh><uri>meshes/rack.dae</uri></mesh></geometry></collision>"
                    "</link></model></sdf>"
                )

            world_ok = os.path.join(scratch, "world_ok.sdf")
            with open(world_ok, "w", encoding="utf-8") as fh:
                fh.write("<sdf version='1.9'><world name='w'><include><uri>model://ok_box_model</uri></include></world></sdf>")
            cnt, viol = check_world_primitives.inspect_sdf_collisions(world_ok, extra_search_dirs=[scratch])
            self.assertEqual(cnt, 1)
            self.assertEqual(viol, [])

            world_bad = os.path.join(scratch, "world_bad.sdf")
            with open(world_bad, "w", encoding="utf-8") as fh:
                fh.write("<sdf version='1.9'><world name='w'><include><uri>model://bad_mesh_model</uri></include></world></sdf>")
            _, viol_bad = check_world_primitives.inspect_sdf_collisions(world_bad, extra_search_dirs=[scratch])
            self.assertEqual(len(viol_bad), 1)
            self.assertIn("meshes/rack.dae", viol_bad[0])

            world_missing = os.path.join(scratch, "world_missing_inc.sdf")
            with open(world_missing, "w", encoding="utf-8") as fh:
                fh.write("<sdf version='1.9'><world name='w'><include><uri>model://no_such_model</uri></include></world></sdf>")
            _, viol_missing = check_world_primitives.inspect_sdf_collisions(world_missing, extra_search_dirs=[scratch])
            self.assertEqual(len(viol_missing), 1)
            self.assertIn("no_such_model", viol_missing[0])

    def test_allows_visual_only_mesh_with_primitive_collision(self) -> None:
        ok_sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="visual_mesh_ok">
    <model name="decor_box">
      <static>true</static>
      <link name="body">
        <collision name="box_col">
          <geometry><box><size>1 1 1</size></box></geometry>
        </collision>
        <visual name="decor_vis">
          <geometry><mesh><uri>model://decor/pretty.dae</uri></mesh></geometry>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""
        with tempfile.TemporaryDirectory(prefix="world_vis_mesh_", dir=_temp_parent()) as scratch:
            ok_path = os.path.join(scratch, "visual_mesh_ok.sdf")
            with open(ok_path, "w", encoding="utf-8") as fh:
                fh.write(ok_sdf)
            count, violations = check_world_primitives.inspect_sdf_collisions(ok_path)
            self.assertEqual(count, 1)
            self.assertEqual(violations, [])

    def test_missing_or_malformed_world_returns_cannot_run(self) -> None:
        script_path = os.path.join(CHECKS_DIR, "check_world_primitives.py")
        with tempfile.TemporaryDirectory(prefix="world_badxml_", dir=_temp_parent()) as scratch:
            missing = os.path.join(scratch, "does_not_exist.sdf")
            proc_missing = subprocess.run(
                [sys.executable, "-B", script_path, missing],
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_missing.returncode, 2)

            broken = os.path.join(scratch, "broken.sdf")
            with open(broken, "w", encoding="utf-8") as fh:
                fh.write("<sdf><world>")
            proc_broken = subprocess.run(
                [sys.executable, "-B", script_path, broken],
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc_broken.returncode, 2)

    def test_refuses_rotated_ground_plane_poses_and_world_name_spoofing(self) -> None:
        cases = [
            (
                "rotated_model_pose",
                "<sdf version='1.9'><world name='w'><model name='ground_plane'>"
                "<pose>0 2 0 1.5708 0 0</pose><link name='l'><collision name='c'>"
                "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                "</collision></link></model></world></sdf>",
            ),
            (
                "rotated_link_pose",
                "<sdf version='1.9'><world name='w'><model name='ground_plane'>"
                "<link name='l'><pose>0 0 0 0 1.5708 0</pose><collision name='c'>"
                "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                "</collision></link></model></world></sdf>",
            ),
            (
                "world_name_spoof",
                "<sdf version='1.9'><world name='ground_plane_lab'><model name='wall'>"
                "<link name='l'><collision name='c'><pose>0 0 0 1.5708 0 0</pose>"
                "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                "</collision></link></model></world></sdf>",
            ),
            (
                "world_name_spoof_unrotated_non_ground_model",
                "<sdf version='1.9'><world name='ground_plane_lab'><model name='wall'>"
                "<link name='l'><collision name='c'>"
                "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                "</collision></link></model></world></sdf>",
            ),
        ]
        with tempfile.TemporaryDirectory(prefix="world_plane_pose_", dir=_temp_parent()) as scratch:
            for name, xml_text in cases:
                path = os.path.join(scratch, f"{name}.sdf")
                with open(path, "w", encoding="utf-8") as fh:
                    fh.write(xml_text)
                cnt, violations = check_world_primitives.inspect_sdf_collisions(path)
                self.assertEqual(cnt, 1, name)
                self.assertEqual(len(violations), 1, f"{name}: expected refusal, got {violations}")
                self.assertIn("<plane>", violations[0], name)

            # Rotated <include> of an otherwise horizontal ground_plane model must be refused.
            gp_dir = os.path.join(scratch, "gp_model")
            os.makedirs(gp_dir)
            with open(os.path.join(gp_dir, "model.sdf"), "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><model name='ground_plane'><link name='l'><collision name='c'>"
                    "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                    "</collision></link></model></sdf>"
                )
            inc_rot = os.path.join(scratch, "inc_rotated_gp.sdf")
            with open(inc_rot, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<pose>0 0 0 1.5708 0 0</pose><uri>model://gp_model</uri>"
                    "</include></world></sdf>"
                )
            _, viol_inc = check_world_primitives.inspect_sdf_collisions(inc_rot, extra_search_dirs=[scratch])
            self.assertEqual(len(viol_inc), 1, f"expected rotated include refusal, got {viol_inc}")

            # Pure-yaw ground_plane remains world-horizontal and passes.
            yaw_ok = os.path.join(scratch, "yaw_ground_plane.sdf")
            with open(yaw_ok, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><model name='ground_plane'>"
                    "<pose>0 0 0 0 0 0.785</pose><link name='l'><collision name='c'>"
                    "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                    "</collision></link></model></world></sdf>"
                )
            cnt_yaw, viol_yaw = check_world_primitives.inspect_sdf_collisions(yaw_ok)
            self.assertEqual(cnt_yaw, 1)
            self.assertEqual(viol_yaw, [])

    def test_include_pose_replaces_model_pose_and_refuses_placement_frame_or_rename(self) -> None:
        with tempfile.TemporaryDirectory(prefix="world_inc_override_", dir=_temp_parent()) as scratch:
            # Included model carries a -90 deg roll <model><pose>; <include><pose> carries +90 deg roll.
            # Per SDFormat 1.8+ //include/pose override, the effective model pose is +90 deg (NOT cancelled to 0).
            neg_dir = os.path.join(scratch, "gp_neg_roll")
            os.makedirs(neg_dir)
            with open(os.path.join(neg_dir, "model.sdf"), "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><model name='ground_plane'>"
                    "<pose>0 0 0 -1.5707963 0 0</pose>"
                    "<link name='l'><collision name='c'>"
                    "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                    "</collision></link></model></sdf>"
                )

            counter_tilt = os.path.join(scratch, "counter_tilt.sdf")
            with open(counter_tilt, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<pose>0 0 0 1.5707963 0 0</pose><uri>model://gp_neg_roll</uri>"
                    "</include></world></sdf>"
                )
            cnt_ct, viol_ct = check_world_primitives.inspect_sdf_collisions(
                counter_tilt, extra_search_dirs=[scratch]
            )
            self.assertEqual(cnt_ct, 1)
            self.assertEqual(len(viol_ct), 1, f"counter-tilted include must be refused, got {viol_ct}")

            # Include with zero <pose> overrides the model's tilted <pose> to identity -> horizontal PASS.
            zero_override = os.path.join(scratch, "zero_override.sdf")
            with open(zero_override, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<pose>1 2 0 0 0 0</pose><uri>model://gp_neg_roll</uri>"
                    "</include></world></sdf>"
                )
            cnt_zo, viol_zo = check_world_primitives.inspect_sdf_collisions(
                zero_override, extra_search_dirs=[scratch]
            )
            self.assertEqual(cnt_zo, 1)
            self.assertEqual(viol_zo, [], f"level include pose overrides tilted model pose, got {viol_zo}")

            # Include WITHOUT <pose> preserves the included model's tilted <pose> -> REFUSED.
            no_inc_pose = os.path.join(scratch, "no_inc_pose.sdf")
            with open(no_inc_pose, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<uri>model://gp_neg_roll</uri>"
                    "</include></world></sdf>"
                )
            _, viol_no_pose = check_world_primitives.inspect_sdf_collisions(
                no_inc_pose, extra_search_dirs=[scratch]
            )
            self.assertEqual(len(viol_no_pose), 1)

            # <include><placement_frame> on a plane chain is refused fail-closed.
            pf_inc = os.path.join(scratch, "pf_inc.sdf")
            with open(pf_inc, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<pose>0 0 0 0 0 0</pose><placement_frame>tilted_f</placement_frame>"
                    "<uri>model://gp_neg_roll</uri>"
                    "</include></world></sdf>"
                )
            _, viol_pf_inc = check_world_primitives.inspect_sdf_collisions(
                pf_inc, extra_search_dirs=[scratch]
            )
            self.assertEqual(len(viol_pf_inc), 1)

            # <model placement_frame="..."> on a direct plane chain is refused fail-closed.
            pf_model = os.path.join(scratch, "pf_model.sdf")
            with open(pf_model, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><model name='ground_plane' placement_frame='tilted_f'>"
                    "<pose>0 0 0 0 0 0</pose><link name='l'><collision name='c'>"
                    "<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>"
                    "</collision></link></model></world></sdf>"
                )
            _, viol_pf_model = check_world_primitives.inspect_sdf_collisions(pf_model)
            self.assertEqual(len(viol_pf_model), 1)

            # <include><name>wall</name> overrides ground_plane model name -> REFUSED.
            renamed_inc = os.path.join(scratch, "renamed_inc.sdf")
            with open(renamed_inc, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><include>"
                    "<name>wall</name><pose>0 0 0 0 0 0</pose><uri>model://gp_neg_roll</uri>"
                    "</include></world></sdf>"
                )
            _, viol_ren = check_world_primitives.inspect_sdf_collisions(
                renamed_inc, extra_search_dirs=[scratch]
            )
            self.assertEqual(len(viol_ren), 1)

    def test_real_rack_preset_poses_and_parameter_guards(self) -> None:
        import math
        from pathlib import Path
        import rolltainer_real_rack_sdf as rr_sdf
        import rolltainer_world_gen as rwg

        real_rack_world = os.path.join(WORLDS_DIR, "rolltainer", "rolltainer_real_rack.sdf")
        self.assertTrue(os.path.isfile(real_rack_world), f"missing world {real_rack_world}")
        cnt, viol = check_world_primitives.inspect_sdf_collisions(real_rack_world)
        self.assertGreaterEqual(cnt, 19)
        self.assertEqual(viol, [], f"unexpected violations in rolltainer_real_rack.sdf: {viol}")

        # Both named poses must render valid primitive-only SDF worlds carrying robot spawn + lift pose spec.
        preset_rr = rwg.get_cart_preset("real_rack")
        self.assertAlmostEqual(preset_rr.length_nom_m, 1.400, places=6)
        self.assertAlmostEqual(preset_rr.width_m, 0.480, places=6)
        with tempfile.TemporaryDirectory(prefix="real_rack_poses_", dir=_temp_parent()) as scratch:
            for pose_name in ("rack_long_entry_start", "rack_on_deck_turn"):
                pose_spec = rwg.get_named_pose(pose_name)
                self.assertEqual(pose_spec.preset_name, "real_rack")
                sdf_text = rwg.render_rolltainer_pose_world_sdf(pose_name)
                parsed = rwg.parse_world_pose_spec(sdf_text)
                self.assertIsNotNone(parsed, pose_name)
                assert parsed is not None
                self.assertAlmostEqual(parsed["spawn_x"], pose_spec.robot_spawn_xyz[0], places=4)
                self.assertAlmostEqual(parsed["spawn_y"], pose_spec.robot_spawn_xyz[1], places=4)
                self.assertAlmostEqual(parsed["spawn_z"], pose_spec.robot_spawn_xyz[2], places=4)
                self.assertAlmostEqual(parsed["spawn_yaw"], pose_spec.robot_spawn_yaw_rad, places=5)
                self.assertAlmostEqual(parsed["lift_height_m"], pose_spec.lift_height_m, places=4)
                launch_args = rwg.render_rolltainer_pose_launch_args(pose_name)
                self.assertIn(f"initial_lift_height_m:={pose_spec.lift_height_m:.4f}", launch_args)
                out_path = os.path.join(scratch, f"{pose_name}.sdf")
                with open(out_path, "w", encoding="utf-8") as fh:
                    fh.write(sdf_text)
                p_cnt, p_viol = check_world_primitives.inspect_sdf_collisions(out_path)
                self.assertGreaterEqual(p_cnt, 19, pose_name)
                self.assertEqual(p_viol, [], f"{pose_name}: {p_viol}")

            # Missing mesh directory must fail closed.
            with self.assertRaises(FileNotFoundError):
                rr_sdf.verify_rack_meshes_present(Path(scratch) / "absent_meshes")

            # Per-caster swivel patterns, deterministic seed, and explicit 4-angle sets.
            for pat in rwg.SWIVEL_PATTERNS:
                sdf_pat = rwg.render_rolltainer_pose_world_sdf("rack_long_entry_start", swivel_pattern=pat)
                self.assertIn("caster_0_fork_leg_l_col", sdf_pat)
                self.assertNotIn("caster_0_fork_col", sdf_pat)
            y_seed_a = rwg.resolve_swivel_yaws(swivel_seed=42)
            y_seed_b = rwg.resolve_swivel_yaws(swivel_seed=42)
            self.assertEqual(y_seed_a, y_seed_b)
            self.assertEqual(len(set(y_seed_a)), 4)
            y_custom = rwg.resolve_swivel_yaws(swivel_yaws_rad=(0.1, -0.5, 1.2, 2.7))
            self.assertEqual(y_custom, (0.1, -0.5, 1.2, 2.7))
            with self.assertRaises(ValueError):
                rwg.resolve_swivel_yaws(swivel_pattern="bogus_pattern")
            with self.assertRaises(ValueError):
                rwg.resolve_swivel_yaws(swivel_yaws_rad=(0.0, float("nan"), 0.0, 0.0))

        # Unknown preset/pose names and zero/NaN parameters must be refused.
        with self.assertRaises(ValueError):
            rwg.get_cart_preset("no_such_preset")
        with self.assertRaises(ValueError):
            rwg.get_named_pose("no_such_pose")
        with self.assertRaises(ValueError):
            rr_sdf.RealRackParams(underside_z_m=0.0)
        with self.assertRaises(ValueError):
            rr_sdf.RealRackParams(length_nom_m=float("nan"))
        with self.assertRaises(ValueError):
            rwg.render_rolltainer_world_sdf(rwg.get_cart_preset("real_rack"), caster_z_offset_m=float("nan"))

    def test_warehouse_world_generator_matches_checked_in_and_clears_robot_poses(self) -> None:
        import json
        import math
        import generate_world_map as gwm
        import warehouse_world_gen as wwg

        # Checked-in warehouse.sdf and warehouse_nodes.json must match the generator byte-for-byte.
        warehouse_sdf = os.path.join(WORLDS_DIR, "warehouse", "warehouse.sdf")
        warehouse_nodes = os.path.join(WORLDS_DIR, "warehouse", "warehouse_nodes.json")
        self.assertTrue(os.path.isfile(warehouse_sdf), f"missing world {warehouse_sdf}")
        self.assertTrue(os.path.isfile(warehouse_nodes), f"missing nav graph {warehouse_nodes}")
        with open(warehouse_sdf, encoding="utf-8") as fh:
            checked_in_sdf = fh.read()
        self.assertEqual(
            wwg.render_warehouse_world_sdf(),
            checked_in_sdf,
            "checked-in warehouse.sdf drifted from warehouse_world_gen.py",
        )
        cnt, viol = check_world_primitives.inspect_sdf_collisions(warehouse_sdf)
        self.assertGreaterEqual(cnt, 70)
        self.assertEqual(viol, [], f"unexpected violations in warehouse.sdf: {viol}")

        with open(warehouse_nodes, encoding="utf-8") as fh:
            checked_in_nodes = fh.read()
        self.assertEqual(
            wwg.render_warehouse_nav_graph_json(),
            checked_in_nodes,
            "checked-in warehouse_nodes.json drifted from warehouse_world_gen.py",
        )
        graph = json.loads(checked_in_nodes)
        nodes_by_id = {n["id"]: n for n in graph["nodes"]}
        self.assertGreaterEqual(len(nodes_by_id), 25)
        self.assertGreaterEqual(len(graph["edges"]), 30)
        adj = {nid: set() for nid in nodes_by_id}
        obstacles = wwg.list_obstacle_boxes_2d()
        for edge in graph["edges"]:
            a, b = nodes_by_id[edge["from_id"]], nodes_by_id[edge["to_id"]]
            adj[a["id"]].add(b["id"])
            adj[b["id"]].add(a["id"])
            dist = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            steps = max(2, int(math.ceil(dist / 0.15)))
            for k in range(steps + 1):
                t = k / float(steps)
                probe = wwg.OrientedBox2D("nav_edge", a["x"] + t * (b["x"] - a["x"]), a["y"] + t * (b["y"] - a["y"]), 0.72, 0.72, 0.0)
                hits = [o.name for o in obstacles if wwg.obbs_overlap(probe, o, pad_m=0.10)]
                self.assertEqual(hits, [], f"nav edge {a['id']}-{b['id']} collides with {hits}")
        seen: set[int] = set()
        stack = [next(iter(nodes_by_id))]
        while stack:
            cur = stack.pop()
            if cur not in seen:
                seen.add(cur)
                stack.extend(adj[cur] - seen)
        self.assertEqual(len(seen), len(nodes_by_id), "warehouse nav graph is disconnected")

        # Every robot start pose and default origin pose must be collision-free; a rack-post pose must collide.
        for robot in ("arm_amr", "trolley_cart", "lifter_amr"):
            self.assertIn(robot, wwg.ROBOT_START_POSES)
            self.assertEqual(
                wwg.check_robot_pose_clearance(robot, wwg.ROBOT_START_POSES[robot], margin_m=0.20),
                [],
                f"{robot} start pose collides with an obstacle",
            )
        for robot in (
            "arm_amr",
            "compact_amr_wb461",
            "compact_amr_wb474",
            "dual_lidar_amr",
            "generic_diff_drive",
            "lifter_amr",
            "trolley_cart",
        ):
            self.assertIn(robot, wwg.ROBOT_FOOTPRINTS_M)
            self.assertEqual(
                wwg.check_robot_pose_clearance(robot, (0.0, 0.0, 0.02, 0.0), margin_m=0.20),
                [],
                f"{robot} origin pose collides with an obstacle",
            )
        with tempfile.TemporaryDirectory(prefix="wwg_models_", dir=_temp_parent()) as custom_models:
            custom_dir = os.path.join(custom_models, "custom_bot")
            os.makedirs(custom_dir)
            with open(os.path.join(custom_dir, "model.yaml"), "w", encoding="utf-8") as fh:
                fh.write("model_schema_version: 1\ngeometry:\n  chassis_length_m: 0.90\n  chassis_width_m: 0.55\n")
            self.assertEqual(wwg.load_robot_footprints(custom_models), {"custom_bot": (0.90, 0.55)})
            self.assertEqual(
                wwg.check_robot_pose_clearance("custom_bot", (0.0, 0.0, 0.02, 0.0), margin_m=0.20, models_root=custom_models),
                [],
            )
        rack_hit = wwg.check_robot_pose_clearance("arm_amr", (0.51, 2.40, 0.02, 0.0), margin_m=0.0)
        self.assertTrue(any(name.startswith("rack_") for name in rack_hit), f"expected rack collision, got {rack_hit}")

        # Deterministic 2D map derivation via generate_world_map.py.
        with tempfile.TemporaryDirectory(prefix="warehouse_map_", dir=_temp_parent()) as scratch:
            pcd_a = os.path.join(scratch, "a.pcd")
            pcd_b = os.path.join(scratch, "b.pcd")
            n_a = gwm.generate_map_pcd_from_world(warehouse_sdf, pcd_a)
            n_b = gwm.generate_map_pcd_from_world(warehouse_sdf, pcd_b)
            self.assertGreater(n_a, 10000)
            self.assertEqual(n_a, n_b)
            with open(pcd_a, "rb") as fa, open(pcd_b, "rb") as fb:
                self.assertEqual(fa.read(), fb.read())

        # Parameter and pose validation guards fail closed.
        for kwargs in (
            {"hall_len_x_m": float("nan")},
            {"hall_wid_y_m": 0.0},
            {"rack_aisle_count": 3},
            {"occupied_rolltainer_bays": (0, 0)},
            {"occupied_rolltainer_bays": (3,)},
            {"doorway_width_m": 31.0},
        ):
            with self.assertRaises(ValueError, msg=f"expected ValueError for {kwargs}"):
                wwg.WarehouseParams(**kwargs)
        with self.assertRaises(ValueError):
            wwg.check_robot_pose_clearance("unknown_robot", (0.0, 0.0, 0.02, 0.0))
        with self.assertRaises(ValueError):
            wwg.check_robot_pose_clearance("arm_amr", (float("nan"), 0.0, 0.02, 0.0))
        with self.assertRaises(ValueError):
            wwg.check_robot_pose_clearance("arm_amr", (0.0, 0.0, 0.02, 0.0), margin_m=-0.1)

    def test_catalog_rolltainer_presets_row_and_pose_spec_edge_cases(self) -> None:
        from pathlib import Path
        import xml.etree.ElementTree as ET
        import rolltainer_catalog_presets as rcp
        import rolltainer_catalog_sdf as rcs
        import rolltainer_real_rack_sdf as rr_sdf
        import rolltainer_world_gen as rwg

        # Every checked-in generated rolltainer world matches generator output and is primitive-only.
        for name, spec in rcp.CATALOG_PRESETS.items():
            wpath = os.path.join(WORLDS_DIR, "rolltainer", f"rolltainer_{name}.sdf")
            self.assertTrue(os.path.isfile(wpath), f"missing generated world {wpath}")
            self.assertEqual(Path(wpath).read_text(encoding="utf-8"), rwg.render_rolltainer_world_sdf(rwg.get_cart_preset(name)), name)
            cnt, viol = check_world_primitives.inspect_sdf_collisions(wpath)
            self.assertGreater(cnt, 10, name)
            self.assertEqual(viol, [], f"{name}: {viol}")
            # Fixed casters must omit swivel joints; swivel casters must carry revolute swivel joints.
            root = ET.parse(wpath).getroot()
            swivel_joints = {j.attrib.get("name") for j in root.iter("joint") if (j.attrib.get("name") or "").endswith("_swivel_joint")}
            wheel_joints = {j.attrib.get("name") for j in root.iter("joint") if (j.attrib.get("name") or "").endswith("_wheel_joint")}
            self.assertEqual(len(wheel_joints), len(spec.casters), name)
            expected_swivel = {f"caster_{i}_swivel_joint" for i, c in enumerate(spec.casters) if c.swivel}
            self.assertEqual(swivel_joints, expected_swivel, name)

        # Checked-in parked row matches generator, is primitive-only, and keeps exact 0.30 m gaps.
        row_path = os.path.join(WORLDS_DIR, "rolltainer", "rolltainer_parked_row.sdf")
        self.assertEqual(Path(row_path).read_text(encoding="utf-8"), rwg.render_parked_row_world_sdf())
        rcnt, rviol = check_world_primitives.inspect_sdf_collisions(row_path)
        self.assertGreater(rcnt, 50)
        self.assertEqual(rviol, [])
        row_root = ET.parse(row_path).getroot()
        row_poses = {
            m.attrib["name"]: [float(v) for v in m.find("pose").text.split()]
            for m in row_root.iter("model")
            if (m.attrib.get("name") or "").startswith("rolltainer_")
        }
        self.assertEqual(sorted(row_poses), ["rolltainer_0", "rolltainer_1", "rolltainer_2"])
        l0 = rcp.get_catalog_preset(rcp.DEFAULT_PARKED_ROW[0]).outer_len_m
        l1 = rcp.get_catalog_preset(rcp.DEFAULT_PARKED_ROW[1]).outer_len_m
        l2 = rcp.get_catalog_preset(rcp.DEFAULT_PARKED_ROW[2]).outer_len_m
        self.assertAlmostEqual((row_poses["rolltainer_1"][1] - l1 * 0.5) - (row_poses["rolltainer_0"][1] + l0 * 0.5), 0.300, places=3)
        self.assertAlmostEqual((row_poses["rolltainer_2"][1] - l2 * 0.5) - (row_poses["rolltainer_1"][1] + l1 * 0.5), 0.300, places=3)

        # Out-of-scope geometry invariants: trapezoid taper, 6-wheel center rigid, low dolly crossing z=0.125 m.
        aframe = rcp.get_catalog_preset("out_aframe_rotom_46260")
        self.assertNotAlmostEqual(abs(aframe.casters[0].y_m), abs(aframe.casters[2].y_m), places=2)
        low = rcp.get_catalog_preset("out_low_dolly_rotom_41562")
        self.assertLess(low.underside_z_m, 0.120)
        self.assertGreater(low.underside_z_m + low.base_thick_m, 0.130)

        # Enterable presets work with rack_long_entry_start; non-enterable presets and bad inputs are refused.
        for ent in ("long_kt4_1706x806", "danish_cc_1350x560", "wide_euro_rotom_48279"):
            self.assertIn(f"{ent}_long_entry_start", rwg.NAMED_POSES)
            sdf_ent = rwg.render_rolltainer_pose_world_sdf("rack_long_entry_start", preset_name=ent)
            self.assertIn(f"preset={ent}:", sdf_ent)
        for non_ent in ("asia_std_tht5a", "compact_retail_hoza_820x680", "out_low_dolly_rotom_41562"):
            with self.assertRaises(ValueError):
                rwg.render_rolltainer_pose_world_sdf("rack_long_entry_start", preset_name=non_ent)
        with self.assertRaises(ValueError):
            rcp.CasterSpec(0.5, 0.3, 0.125, 0.04, trail_m=0.045, swivel=False)
        with self.assertRaises(ValueError):
            rwg.render_parked_row_world_sdf(("asia_std_tht5a",), gap_m=0.30)
        with self.assertRaises(ValueError):
            rwg.render_parked_row_world_sdf(gap_m=float("nan"))
        # Reference & narrow_long presets now generate dynamic multi-body swivel + rolling casters.
        ref_mix = rwg.render_rolltainer_world_sdf(rwg.get_cart_preset("reference"), swivel_pattern="mixed")
        ref_root = ET.fromstring(ref_mix)
        ref_model = ref_root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(ref_model)
        self.assertEqual(ref_model.findtext("./static").strip(), "false")
        self.assertEqual(
            {j.attrib.get("name") for j in ref_model.findall("./joint") if (j.attrib.get("name") or "").endswith("_swivel_joint")},
            {f"caster_{i}_swivel_joint" for i in range(4)},
        )
        self.assertEqual(
            {j.attrib.get("name") for j in ref_model.findall("./joint") if (j.attrib.get("name") or "").endswith("_wheel_joint")},
            {f"caster_{i}_wheel_joint" for i in range(4)},
        )
        with self.assertRaises(ValueError):
            rwg.render_rolltainer_world_sdf(rwg.get_cart_preset("reference"), swivel_pattern="bogus_pattern")
        with tempfile.TemporaryDirectory(prefix="sim-rolltainer-types_miss_", dir=_temp_parent()) as scratch:
            with self.assertRaises(FileNotFoundError):
                rcs.verify_catalog_meshes_present(Path(scratch))

        # F13: rig_pose_spec accepts negative values and fails loudly on malformed/empty comments.
        neg_sdf = "<!-- rig_pose_spec: spawn_x=-2.0000 spawn_y=-1.2500 spawn_z=0.0200 spawn_yaw=-1.570796 lift_height_m=0.0000 -->"
        parsed_neg = rr_sdf.parse_world_pose_spec(neg_sdf)
        assert parsed_neg is not None
        self.assertAlmostEqual(parsed_neg["spawn_x"], -2.0, places=4)
        self.assertAlmostEqual(parsed_neg["spawn_y"], -1.25, places=4)
        self.assertAlmostEqual(parsed_neg["spawn_yaw"], -1.570796, places=6)
        with self.assertRaises(ValueError):
            rr_sdf.parse_world_pose_spec("<!-- rig_pose_spec: spawn_x=-2.0")
        with self.assertRaises(ValueError):
            rr_sdf.parse_world_pose_spec("<!-- rig_pose_spec:   -->")

    def test_slip_map_square_png_invariant_and_generator_match(self) -> None:
        import generate_slip_map as gsm

        slip_png = os.path.join(WORLDS_DIR, "warehouse", "warehouse_slip_map.png")
        self.assertTrue(os.path.isfile(slip_png), f"missing slip map {slip_png}")
        with open(slip_png, "rb") as fh:
            self.assertEqual(fh.read(), gsm.render_warehouse_slip_map_png())

        with tempfile.TemporaryDirectory(prefix="world_slip_map_", dir=_temp_parent()) as scratch:
            sq_png = os.path.join(scratch, "sq.png")
            rect_png = os.path.join(scratch, "rect.png")
            with open(sq_png, "wb") as fh:
                fh.write(gsm.encode_rgb_png(16, 16, [b"\x80\x80\x80" * 16 for _ in range(16)]))
            with open(rect_png, "wb") as fh:
                fh.write(gsm.encode_rgb_png(32, 16, [b"\x80\x80\x80" * 32 for _ in range(16)]))

            ok_sdf = os.path.join(scratch, "ok.sdf")
            with open(ok_sdf, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><model name='m'><link name='l'>"
                    "<collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>"
                    "</link><plugin filename='gz-sim-lookup-wheel-slip-system' name='gz::sim::systems::LookupWheelSlip'>"
                    "<slip_map>sq.png</slip_map></plugin></model></world></sdf>"
                )
            _, viol_ok = check_world_primitives.inspect_sdf_collisions(ok_sdf)
            self.assertEqual(viol_ok, [])

            bad_sdf = os.path.join(scratch, "bad_rect.sdf")
            with open(bad_sdf, "w", encoding="utf-8") as fh:
                fh.write(
                    "<sdf version='1.9'><world name='w'><model name='m'><link name='l'>"
                    "<collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>"
                    "</link><plugin filename='gz-sim-lookup-wheel-slip-system' name='gz::sim::systems::LookupWheelSlip'>"
                    "<slip_map>rect.png</slip_map></plugin></model></world></sdf>"
                )
            _, viol_bad = check_world_primitives.inspect_sdf_collisions(bad_sdf)
            self.assertEqual(len(viol_bad), 1)
            self.assertIn("non-square", viol_bad[0])

            miss_sdf = os.path.join(scratch, "bad_miss.sdf")
            with open(miss_sdf, "w", encoding="utf-8") as fh:
                fh.write(
                    "<!-- slip_map: absent.png -->"
                    "<sdf version='1.9'><world name='w'><model name='m'><link name='l'>"
                    "<collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>"
                    "</link></model></world></sdf>"
                )
            _, viol_miss = check_world_primitives.inspect_sdf_collisions(miss_sdf)
            self.assertEqual(len(viol_miss), 1)
            self.assertIn("not found", viol_miss[0])


if __name__ == "__main__":
    unittest.main()
