#!/usr/bin/env python3
"""Generate the three deterministic D1 Smart-Cart crossing scenes (A, B, C).

All three scenes reuse the exact static warehouse shell, central pallet-rack
island, perimeter props, ceiling blobs, and standing bystander from
worker_follow_world_gen.py so one SLAM map applies identically across all three
scenes and the existing worker_follow.sdf baseline.

Each scene uses walking_worker (1.05 m/s, stable identity across pauses and
blind-sector disappearance) with scoring-only truth published on
/gazebo_sim/person_truth -> GZ_GROUND_TRUTH.people[] (never fed to the robot controller).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

import worker_follow_world_gen as wf  # noqa: E402

D1_CORRIDOR_START_XY = (0.0, -4.0)
D1_CORRIDOR_GOAL_XY = (14.0, -4.0)
D1_WALK_SPEED_MPS = 1.05


def _waypoints_for_scene(scene_id: str, start_delay_s: float | None = None) -> tuple[tuple[float, float, float, float, float], ...]:
    """Return 5-field (x, y, yaw, pause_s, speed_mps) waypoints for scene A, B, or C."""
    v = D1_WALK_SPEED_MPS
    if scene_id == "d1_crossing_a_stop_resume":
        d0 = 16.0 if start_delay_s is None else float(start_delay_s)
        return (
            (7.0, -5.8, math.pi / 2.0, d0, v),
            (7.0, -4.0, math.pi / 2.0, 8.0, v),
            (7.0, -2.0, math.pi / 2.0, 120.0, v),
        )
    if scene_id == "d1_crossing_b_enter_turn_sweep":
        d0 = 18.0 if start_delay_s is None else float(start_delay_s)
        return (
            (7.0, -5.8, math.pi / 2.0, d0, v),
            (7.0, -4.45, math.pi / 2.0, 6.0, v),
            (7.0, -2.0, math.pi / 2.0, 120.0, v),
        )
    if scene_id == "d1_crossing_c_rear_blind_pause":
        d0 = 15.0 if start_delay_s is None else float(start_delay_s)
        yaw_sw = math.atan2(-4.00 - (-3.05), 5.20 - 5.80)
        return (
            (7.0, -3.05, math.pi, d0, v),
            (5.8, -3.05, math.pi, 0.0, v),
            (5.2, -4.00, yaw_sw, 8.0, v),
            (5.2, -2.00, math.pi / 2.0, 120.0, v),
        )
    raise ValueError(f"Unknown D1 scene_id: {scene_id}")


SCENE_SPECS: dict[str, dict[str, str]] = {
    "d1_crossing_a_stop_resume": {
        "label": "A",
        "summary": "Walker crosses at x=7 walking north at 1.05 m/s, stops at y=-4 for 8 s, then resumes north to y=-2.",
        "default_start_delay_s": "16.0",
    },
    "d1_crossing_b_enter_turn_sweep": {
        "label": "B",
        "summary": "Walker starts outside the cart swept turn outline at (7.0,-5.8), walks north at 1.05 m/s into the turn sweep at (7.0,-4.45) with >1.2 s braking approach, pauses 6 s, then clears to (7.0,-2.0).",
        "default_start_delay_s": "18.0",
    },
    "d1_crossing_c_rear_blind_pause": {
        "label": "C",
        "summary": "Walker starts visible beside the front scanner at (7.0,-3.05), walks west past the scanner into the rear blind sector at (5.2,-4.00), pauses 8 s unseen, then emerges clear to (5.2,-2.00).",
        "default_start_delay_s": "15.0",
    },
}


def compute_schedule(waypoints: tuple[tuple[float, float, float, float, float], ...]) -> list[dict]:
    """Compute exact sim-time arrival and departure schedule for each waypoint."""
    out: list[dict] = []
    t = 0.0
    for idx, (wx, wy, wyaw, pause_s, spd) in enumerate(waypoints):
        if idx > 0:
            px, py, _, _, prev_spd = waypoints[idx - 1]
            t += math.hypot(wx - px, wy - py) / max(prev_spd, 1e-6)
        arrive = round(t, 4)
        depart = round(t + pause_s, 4)
        out.append({
            "index": idx,
            "x_m": wx,
            "y_m": wy,
            "yaw_rad": round(wyaw, 4),
            "arrive_sim_s": arrive,
            "pause_s": pause_s,
            "depart_sim_s": depart,
            "depart_speed_mps": spd,
        })
        t += pause_s
    return out


def render_d1_scene_sdf(scene_id: str, *, start_delay_s: float | None = None) -> str:
    waypoints = _waypoints_for_scene(scene_id, start_delay_s=start_delay_s)
    wx0, wy0, wyaw0, _, _ = waypoints[0]

    envelope_xml = wf._render_warehouse_envelope_xml()
    ceiling_xml = wf.render_warehouse_ceiling_xml(
        wf.HALL_X_MIN_M, wf.HALL_X_MAX_M, wf.HALL_Y_MIN_M, wf.HALL_Y_MAX_M, wf.CEILING_Z_M
    )
    ceiling_blobs_xml = wf.render_ceiling_blobs_xml(wf.generate_worker_follow_ceiling_blobs())
    floor_markings_xml = wf._render_floor_markings_xml()
    central_racking_xml = wf._render_central_pallet_racking_xml()
    perimeter_racking_xml = wf._render_perimeter_racking_and_props_xml()

    walking_worker_xml = wf._render_person_model_xml(
        model_name="walking_worker",
        pose_xyz_yaw=(wx0, wy0, 0.0, wyaw0),
        look=wf.TRACKED_WORKER_LOOK,
        static_model=False,
        waypoints=waypoints,
        loop=False,
        speed_mps=D1_WALK_SPEED_MPS,
        publish_truth=True,
        truth_id="walking_worker",
        truth_role="crossing_pedestrian",
    )
    bystander_xml = wf._render_person_model_xml(
        model_name="bystander_worker",
        pose_xyz_yaw=wf.BYSTANDER_POSE,
        look=wf.BYSTANDER_LOOK,
        static_model=True,
    )
    overhead_lights_xml = "\n".join(
        f"""    <light type="point" name="warehouse_bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 3.72 0 0 0</pose>
      <diffuse>0.40 0.41 0.42 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>22</range><constant>0.45</constant><linear>0.03</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(((4.0, -4.0), (12.0, -4.0), (4.0, 4.0), (12.0, 4.0)), start=1)
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/d1_crossing_scenes_gen.py ({scene_id}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="worker_follow">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.48 0.49 0.51 1</ambient>
      <background>0.26 0.29 0.33 1</background>
      <grid>false</grid>
    </scene>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.50 0.51 0.53</ambient_light>
        <background_color>0.26 0.29 0.33</background_color>
        <camera_pose>-2.15 -5.25 1.55 0 0.22 0.28</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager">
        <gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui>
      </plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui><property type="string" key="state">docked</property></gz-gui>
      </plugin>
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui>
      </plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>10 0 16 0 0 0</pose>
      <diffuse>0.82 0.81 0.79 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.35 0.25 -0.90</direction>
    </light>
{overhead_lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.34 0.36 0.38 1</ambient><diffuse>0.37 0.39 0.41 1</diffuse><specular>0.09 0.09 0.09 1</specular></material>
        </visual>
      </link>
    </model>

{envelope_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_markings_xml}

{central_racking_xml}

{perimeter_racking_xml}

{walking_worker_xml}

{bystander_xml}
  </world>
</sdf>
"""


def build_d1_scene_metadata(scene_id: str, *, start_delay_s: float | None = None) -> dict:
    waypoints = _waypoints_for_scene(scene_id, start_delay_s=start_delay_s)
    spec = SCENE_SPECS[scene_id]
    return {
        "schema_version": 1,
        "scene_id": scene_id,
        "scene_label": spec["label"],
        "summary": spec["summary"],
        "world_name": "worker_follow",
        "world_sdf": f"worlds/human_interaction/{scene_id}.sdf",
        "shared_map_shell": "worker_follow",
        "corridor": {
            "start_xy_m": list(D1_CORRIDOR_START_XY),
            "goal_xy_m": list(D1_CORRIDOR_GOAL_XY),
        },
        "robot_start_pose": {
            "x_m": wf.ROBOT_START_POSE[0],
            "y_m": wf.ROBOT_START_POSE[1],
            "z_m": wf.ROBOT_START_POSE[2],
            "yaw_rad": wf.ROBOT_START_POSE[3],
        },
        "scoring_only_truth": {
            "gz_topic": "/gazebo_sim/person_truth",
            "ground_truth_field": "people",
            "wheel_caster_contacts_field": "wheel_caster_contacts",
            "robot_controller_input": False,
        },
        "walking_worker": {
            "id": "walking_worker",
            "model_name": "walking_worker",
            "role": "crossing_pedestrian",
            "speed_mps": D1_WALK_SPEED_MPS,
            "loop": False,
            "schedule": compute_schedule(waypoints),
        },
    }


def generate_all(out_dir: Path, *, scene_filter: str | None = None, start_delay_s: float | None = None) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    scene_ids = [scene_filter] if scene_filter else list(SCENE_SPECS.keys())
    for sid in scene_ids:
        sdf_path = out_dir / f"{sid}.sdf"
        meta_path = out_dir / f"{sid}_route.json"
        sdf_path.write_text(render_d1_scene_sdf(sid, start_delay_s=start_delay_s), encoding="utf-8")
        meta_path.write_text(json.dumps(build_d1_scene_metadata(sid, start_delay_s=start_delay_s), indent=2) + "\n", encoding="utf-8")
        written.extend([sdf_path, meta_path])
    return written


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"
    ap.add_argument("--out-dir", type=Path, default=default_out)
    ap.add_argument("--scene", choices=tuple(SCENE_SPECS.keys()), default=None)
    ap.add_argument("--start-delay-s", type=float, default=None, help="Override initial walker start delay (s)")
    args = ap.parse_args()
    written = generate_all(args.out_dir, scene_filter=args.scene, start_delay_s=args.start_delay_s)
    for p in written:
        print(f"Wrote {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
