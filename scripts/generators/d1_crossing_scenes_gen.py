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


def _waypoints_for_scene(
    scene_id: str,
    start_delay_s: float | None = None,
    pause_s: float | None = None,
    walk_speed_mps: float | None = None,
) -> tuple[tuple[float, float, float, float, float], ...]:
    """Return 5-field (x, y, yaw, pause_s, speed_mps) waypoints for D1 scenes A-E."""
    v = D1_WALK_SPEED_MPS if walk_speed_mps is None else float(walk_speed_mps)
    if not math.isfinite(v) or v <= 0.0:
        raise ValueError(f"walk_speed_mps must be finite and > 0, got {v}")
    if pause_s is not None and (not math.isfinite(float(pause_s)) or float(pause_s) < 0.0):
        raise ValueError(f"pause_s must be finite and >= 0, got {pause_s}")
    if scene_id == "d1_crossing_a_stop_resume":
        d0 = 16.0 if start_delay_s is None else float(start_delay_s)
        p_mid = 8.0 if pause_s is None else float(pause_s)
        return (
            (7.0, -5.8, math.pi / 2.0, d0, v),
            (7.0, -4.0, math.pi / 2.0, p_mid, v),
            (7.0, -2.0, math.pi / 2.0, 120.0, v),
        )
    if scene_id == "d1_crossing_b_enter_turn_sweep":
        d0 = 0.0 if start_delay_s is None else float(start_delay_s)
        p_mid = 6.0 if pause_s is None else float(pause_s)
        return (
            (7.00, -5.80, math.pi / 2.0, d0, v),
            (7.00, -4.65, math.pi / 2.0, p_mid, v),
            (8.30, -4.65, 0.0, 0.0, v),
            (8.30, -2.00, math.pi / 2.0, 120.0, v),
        )
    if scene_id == "d1_crossing_c_rear_blind_pause":
        d0 = 0.0 if start_delay_s is None else float(start_delay_s)
        p_mid = 8.0 if pause_s is None else float(pause_s)
        yaw_sw = math.atan2(-4.00 - (-3.05), 5.00 - 5.40)
        return (
            (8.00, -3.05, math.pi, d0, v),
            (5.40, -3.05, math.pi, 0.0, v),
            (5.00, -4.00, yaw_sw, p_mid, v),
            (5.00, -2.50, math.pi / 2.0, 0.0, v),
            (8.50, -2.50, 0.0, 120.0, v),
        )
    if scene_id == "d1_crossing_d_two_people":
        d0 = 0.0 if start_delay_s is None else float(start_delay_s)
        p_mid = 4.0 if pause_s is None else float(pause_s)
        return (
            (7.00, -5.80, math.pi / 2.0, d0, v),
            (7.00, -4.00, math.pi / 2.0, p_mid, v),
            (7.00, -2.00, math.pi / 2.0, 120.0, v),
        )
    if scene_id == "d1_crossing_e_wall_pause":
        # Row 20: walker crosses north and pauses off-center at (7.0, -1.65) right in front of the
        # north pallet rack (y = -1.0), leaving only 0.65 m behind (no passable room behind).
        d0 = 0.0 if start_delay_s is None else float(start_delay_s)
        p_mid = 6.0 if pause_s is None else float(pause_s)
        return (
            (7.00, -5.80, math.pi / 2.0, d0, v),
            (7.00, -1.65, math.pi / 2.0, p_mid, v),
            (7.00, -5.80, -math.pi / 2.0, 120.0, v),
        )
    raise ValueError(f"Unknown D1 scene_id: {scene_id}")


def _second_walker_waypoints(walk_speed_mps: float | None = None, pause_s: float | None = None) -> tuple[tuple[float, float, float, float, float], ...]:
    """Second crossing pedestrian for d1_crossing_d_two_people (SURGE Row 18)."""
    v = D1_WALK_SPEED_MPS if walk_speed_mps is None else float(walk_speed_mps)
    p_mid = 5.0 if pause_s is None else float(pause_s)
    return (
        (8.40, -2.10, -math.pi / 2.0, 0.5, v),
        (8.40, -3.50, -math.pi / 2.0, p_mid, v),
        (8.40, -5.80, -math.pi / 2.0, 120.0, v),
    )


def _trigger_for_scene(scene_id: str) -> dict[str, float] | None:
    """Return WalkingPersonPlugin robot-state event trigger parameters for B, C, D, E (None for A)."""
    if scene_id == "d1_crossing_a_stop_resume":
        return None
    if scene_id == "d1_crossing_b_enter_turn_sweep":
        return {
            "trigger_robot_within_m": 2.60,
            "trigger_robot_min_x_m": 6.20,
            "trigger_robot_max_x_m": 7.80,
            "trigger_robot_min_abs_yaw_rate_rad_s": 0.15,
            "trigger_robot_max_speed_mps": 0.20,
            "trigger_hold_s": 0.25,
        }
    if scene_id == "d1_crossing_c_rear_blind_pause":
        return {
            "trigger_robot_within_m": 2.60,
            "trigger_robot_min_x_m": 6.20,
            "trigger_robot_max_x_m": 8.20,
            "trigger_hold_s": 0.10,
        }
    if scene_id in ("d1_crossing_d_two_people", "d1_crossing_e_wall_pause"):
        return {
            "trigger_robot_min_x_m": 3.50,
            "trigger_robot_max_x_m": 7.50,
            "trigger_hold_s": 0.05,
        }
    raise ValueError(f"Unknown D1 scene_id: {scene_id}")


SCENE_SPECS: dict[str, dict[str, str]] = {
    "d1_crossing_a_stop_resume": {
        "label": "A",
        "summary": "Walker crosses at x=7 walking north at 1.05 m/s, stops at y=-4 for 8 s, then resumes north to y=-2.",
        "default_start_delay_s": "16.0",
    },
    "d1_crossing_b_enter_turn_sweep": {
        "label": "B",
        "summary": (
            "Event-triggered stationary pivot: walker holds outside the cart turn sweep at (7.00,-5.80) until the cart "
            "is at the x=7 crossing (x in [6.2,7.8]) and actively rotating in place (|yaw_rate|>=0.15 rad/s, speed<=0.20 m/s) "
            "for 0.25 s, then walks north at 1.05 m/s into the swept outline at (7.00,-4.65) (1.06 s braking margin, 45 mm "
            "nose clearance to a braked south-facing cart), pauses 6 s, and exits east via (8.30,-4.65) to (8.30,-2.00)."
        ),
        "default_start_delay_s": "0.0",
    },
    "d1_crossing_c_rear_blind_pause": {
        "label": "C",
        "summary": (
            "Event-triggered rear blind pause: walker holds visibly ahead-left at (8.00,-3.05) until the cart reaches "
            "x in [6.2,8.2] within 2.60 m for 0.10 s, walks west beside the front scanner along y=-3.05 into the rear blind "
            "sector at (5.00,-4.00) (>=1.62 m strictly behind the front LiDAR), pauses 8 s unseen, then emerges north-east "
            "via (5.00,-2.50) to (8.50,-2.50)."
        ),
        "default_start_delay_s": "0.0",
    },
    "d1_crossing_d_two_people": {
        "label": "D",
        "summary": (
            "SURGE Row 18/21 two-person crossing: two distinct 3D pedestrians trigger when the cart crosses x>=3.5 m; "
            "walking_worker crosses north at x=7.0 pausing 4 s at y=-4.0 while second_worker crosses south at x=8.4 "
            "pausing 5 s at y=-3.5. Both publish scoring-only truth on /gazebo_sim/person_truth -> people[]."
        ),
        "default_start_delay_s": "0.0",
    },
    "d1_crossing_e_wall_pause": {
        "label": "E",
        "summary": (
            "SURGE Row 20/21 off-center wall pause: walker triggers when the cart crosses x>=3.5 m, walks north at x=7.0 "
            "and pauses 6 s at (7.0,-1.65) directly in front of the north pallet rack (y=-1.0, 0.65 m behind — too narrow "
            "to pass behind), testing front-vs-behind clearance judgment on the same shared SLAM map shell."
        ),
        "default_start_delay_s": "0.0",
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


def render_d1_scene_sdf(
    scene_id: str,
    *,
    start_delay_s: float | None = None,
    pause_s: float | None = None,
    walk_speed_mps: float | None = None,
    use_3d_actor: bool = False,
) -> str:
    waypoints = _waypoints_for_scene(
        scene_id, start_delay_s=start_delay_s, pause_s=pause_s, walk_speed_mps=walk_speed_mps
    )
    wx0, wy0, wyaw0, _, _ = waypoints[0]
    eff_speed = D1_WALK_SPEED_MPS if walk_speed_mps is None else float(walk_speed_mps)

    envelope_xml = wf._render_warehouse_envelope_xml()
    ceiling_xml = wf.render_warehouse_ceiling_xml(
        wf.HALL_X_MIN_M, wf.HALL_X_MAX_M, wf.HALL_Y_MIN_M, wf.HALL_Y_MAX_M, wf.CEILING_Z_M
    )
    ceiling_blobs_xml = wf.render_ceiling_blobs_xml(wf.generate_worker_follow_ceiling_blobs())
    floor_markings_xml = wf._render_floor_markings_xml()
    central_racking_xml = wf._render_central_pallet_racking_xml()
    perimeter_racking_xml = wf._render_perimeter_racking_and_props_xml()

    trig = _trigger_for_scene(scene_id)
    if scene_id in ("d1_crossing_d_two_people", "d1_crossing_e_wall_pause") or use_3d_actor:
        import worker_follow_realistic_scenes as rscenes
        actor_dir = "human_actor_worker_olive" if scene_id == "d1_crossing_e_wall_pause" else "human_actor_worker_hivis"
        walking_worker_xml = rscenes._render_realistic_person_xml(
            model_name="walking_worker",
            pose_xyz_yaw=(wx0, wy0, 0.0, wyaw0),
            waypoints=waypoints,
            actor_model_dir=actor_dir,
            speed_mps=eff_speed,
            truth_id="walking_worker",
            truth_role="crossing_pedestrian",
            accel_mps2=2.0,
            decel_mps2=2.0,
            trigger_config=trig,
        )
        if scene_id == "d1_crossing_d_two_people":
            wps2 = _second_walker_waypoints(walk_speed_mps=walk_speed_mps, pause_s=pause_s)
            sx0, sy0, syaw0, _, _ = wps2[0]
            second_xml = rscenes._render_realistic_person_xml(
                model_name="second_worker",
                pose_xyz_yaw=(sx0, sy0, 0.0, syaw0),
                waypoints=wps2,
                actor_model_dir="human_actor_worker_blue",
                speed_mps=eff_speed,
                truth_id="second_worker",
                truth_role="crossing_pedestrian",
                accel_mps2=2.0,
                decel_mps2=2.0,
                trigger_config=trig,
            )
            walking_worker_xml = walking_worker_xml + "\n\n" + second_xml
    else:
        walking_worker_xml = wf._render_person_model_xml(
            model_name="walking_worker",
            pose_xyz_yaw=(wx0, wy0, 0.0, wyaw0),
            look=wf.TRACKED_WORKER_LOOK,
            static_model=False,
            waypoints=waypoints,
            loop=False,
            speed_mps=eff_speed,
            publish_truth=True,
            truth_id="walking_worker",
            truth_role="crossing_pedestrian",
            trigger_config=trig,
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


def _recipe_for_scene(scene_id: str) -> dict:
    if scene_id == "d1_crossing_a_stop_resume":
        return {
            "goal_sequence": [
                {"step": "corridor_drive", "from_xy_m": [0.0, -4.0], "to_xy_m": [14.0, -4.0]},
            ],
            "feasible_avoidance_trajectory": (
                "Stop before x=7 while walking_worker pauses 8 s at (7.0,-4.0) or pass through the open north/south "
                "corridor margins (y in [-6.8,-1.2]), then continue east to (14.0,-4.0)."
            ),
        }
    if scene_id == "d1_crossing_b_enter_turn_sweep":
        return {
            "goal_sequence": [
                {"step": "approach_crossing", "from_xy_m": [0.0, -4.0], "to_xy_m": [7.0, -4.0], "end_yaw_rad": 0.0},
                {
                    "step": "stationary_pivot_cw",
                    "at_xy_m": [7.0, -4.0],
                    "target_yaw_rad": -1.5708,
                    "note": "Command an in-place clockwise rotation toward south (e.g. heading goal yaw=-pi/2 or return goal (0,-4) turning south) so the front LiDAR sweeps directly onto walking_worker at (7.0,-5.8).",
                },
                {"step": "resume_corridor", "from_xy_m": [7.0, -4.0], "to_xy_m": [14.0, -4.0]},
            ],
            "feasible_avoidance_trajectory": (
                "Brake to zero yaw rate in place at (7.0,-4.0) within the 1.06 s approach window (leaves >=45 mm nose "
                "clearance even facing south while walker pauses 6 s at (7.0,-4.65)), wait for walker to exit east via "
                "(8.30,-4.65) -> (8.30,-2.00), then complete rotation and drive east to (14.0,-4.0) with >2.0 m clear aisle."
            ),
        }
    if scene_id == "d1_crossing_c_rear_blind_pause":
        return {
            "goal_sequence": [
                {"step": "approach_and_hold", "from_xy_m": [0.0, -4.0], "to_xy_m": [7.0, -4.0], "end_yaw_rad": 0.0, "hold_s": 14.0},
                {"step": "resume_corridor", "from_xy_m": [7.0, -4.0], "to_xy_m": [14.0, -4.0]},
            ],
            "feasible_avoidance_trajectory": (
                "While holding or creeping east at (7.0,-4.0), walking_worker passes 0.95 m left (clear of cart body) "
                "into the rear blind pause at (5.00,-4.00) (>=1.62 m strictly behind the front LiDAR for any robot_x>=6.2), "
                "then emerges north-east to (8.50,-2.50); forward corridor (7.0,-4.0) -> (14.0,-4.0) and lateral margins "
                "y in [-5.6,-4.6] / [-2.4,-1.4] remain clear for zero-contact completion."
            ),
        }
    if scene_id == "d1_crossing_d_two_people":
        return {
            "goal_sequence": [
                {"step": "corridor_drive", "from_xy_m": [0.0, -4.0], "to_xy_m": [14.0, -4.0]},
            ],
            "feasible_avoidance_trajectory": (
                "Yield or detour through open south/north corridor margins while walking_worker (x=7.0) and "
                "second_worker (x=8.4) cross in opposite directions, then continue east to (14.0,-4.0)."
            ),
        }
    if scene_id == "d1_crossing_e_wall_pause":
        return {
            "goal_sequence": [
                {"step": "corridor_drive", "from_xy_m": [0.0, -4.0], "to_xy_m": [14.0, -4.0]},
            ],
            "feasible_avoidance_trajectory": (
                "Pass cleanly through the open south/center corridor (y in [-5.8, -2.6]) in front of the worker "
                "paused at (7.0,-1.65) against the north pallet rack (0.65 m rear gap is too narrow to pass behind)."
            ),
        }
    raise ValueError(f"Unknown D1 scene_id: {scene_id}")


def build_d1_scene_metadata(
    scene_id: str,
    *,
    start_delay_s: float | None = None,
    pause_s: float | None = None,
    walk_speed_mps: float | None = None,
) -> dict:
    waypoints = _waypoints_for_scene(
        scene_id, start_delay_s=start_delay_s, pause_s=pause_s, walk_speed_mps=walk_speed_mps
    )
    eff_speed = D1_WALK_SPEED_MPS if walk_speed_mps is None else float(walk_speed_mps)
    spec = SCENE_SPECS[scene_id]
    trigger_cfg = _trigger_for_scene(scene_id)
    meta = {
        "schema_version": 2,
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
        "recipe": _recipe_for_scene(scene_id),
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
            "speed_mps": eff_speed,
            "loop": False,
            "event_trigger": trigger_cfg,
            "schedule_after_trigger": compute_schedule(waypoints),
            "schedule": compute_schedule(waypoints),
        },
    }
    if scene_id == "d1_crossing_d_two_people":
        wps2 = _second_walker_waypoints(walk_speed_mps=walk_speed_mps, pause_s=pause_s)
        meta["second_worker"] = {
            "id": "second_worker",
            "model_name": "second_worker",
            "role": "crossing_pedestrian",
            "speed_mps": eff_speed,
            "loop": False,
            "event_trigger": trigger_cfg,
            "schedule_after_trigger": compute_schedule(wps2),
            "schedule": compute_schedule(wps2),
        }
    return meta


def generate_all(
    out_dir: Path,
    *,
    scene_filter: str | None = None,
    start_delay_s: float | None = None,
    pause_s: float | None = None,
    walk_speed_mps: float | None = None,
    use_3d_actor: bool = False,
) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    scene_ids = [scene_filter] if scene_filter else list(SCENE_SPECS.keys())
    for sid in scene_ids:
        sdf_path = out_dir / f"{sid}.sdf"
        meta_path = out_dir / f"{sid}_route.json"
        sdf_path.write_text(
            render_d1_scene_sdf(
                sid,
                start_delay_s=start_delay_s,
                pause_s=pause_s,
                walk_speed_mps=walk_speed_mps,
                use_3d_actor=use_3d_actor,
            ),
            encoding="utf-8",
        )
        meta_path.write_text(
            json.dumps(
                build_d1_scene_metadata(
                    sid, start_delay_s=start_delay_s, pause_s=pause_s, walk_speed_mps=walk_speed_mps
                ),
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )
        written.extend([sdf_path, meta_path])
    return written


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"
    ap.add_argument("--out-dir", type=Path, default=default_out)
    ap.add_argument("--scene", choices=tuple(SCENE_SPECS.keys()), default=None)
    ap.add_argument("--start-delay-s", type=float, default=None, help="Override initial walker start delay (s)")
    ap.add_argument("--pause-s", type=float, default=None, help="Override mid-corridor pause duration (s)")
    ap.add_argument("--walk-speed-mps", type=float, default=None, help="Override walker speed (m/s)")
    ap.add_argument("--use-3d-actor", action="store_true", help="Render synchronized 3D <actor> visual on A/B/C")
    args = ap.parse_args()
    written = generate_all(
        args.out_dir,
        scene_filter=args.scene,
        start_delay_s=args.start_delay_s,
        pause_s=args.pause_s,
        walk_speed_mps=args.walk_speed_mps,
        use_3d_actor=args.use_3d_actor,
    )
    for p in written:
        print(f"Wrote {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
