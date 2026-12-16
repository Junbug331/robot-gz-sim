#!/usr/bin/env python3
"""Per-robot fleet lifecycle control (reset, despawn, spawn, status) inside a running Gazebo fleet."""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile

import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_P1 = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
_P2 = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
SIM_DIR = _P1 if os.path.isdir(os.path.join(_P1, "models")) else _P2
CHECKS_DIR = os.path.join(SIM_DIR, "scripts", "checks")
for _p in (SCRIPT_DIR, CHECKS_DIR):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

from check_fleet_config import load_fleet_file  # noqa: E402


def _run_cmd(cmd: list[str], container: str = "") -> str:
    full = cmd
    if container:
        full = ["docker", "exec", container, "/usr/local/bin/gazebo_sim_entrypoint.sh", *cmd]
    res = subprocess.run(full, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"command failed (rc={res.returncode}): {' '.join(cmd)}\n{res.stderr.strip()}")
    return res.stdout


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def _resolve_world_name(world_path: str) -> str:
    import re

    if world_path and os.path.isfile(world_path):
        with open(world_path, encoding="utf-8") as fh:
            m = re.search(r'<world\s+name="([^"]+)"', fh.read())
            if m:
                return m.group(1)
    return "calibration_room"


def cmd_reset(world_name: str, robot: dict, pose_override: list[float] | None, container: str) -> None:
    name = robot["name"]
    if pose_override is not None:
        x, y, z, yaw = pose_override
    else:
        sp = robot["spawn"]
        x, y, z, yaw = sp["x"], sp["y"], sp["z"], sp["yaw"]
    qx, qy, qz, qw = _yaw_to_quat(yaw)
    # 1. Reset DiffDrive + SweptLidar plugins on /<name>/reset.
    _run_cmd(["gz", "topic", "-t", f"/{name}/reset", "-m", "gz.msgs.Empty", "-p", "unused: true"], container)
    # 2. Reset ImuNoiseDelayNode on ROS 2 topic /<name>/reset.
    _run_cmd(["ros2", "topic", "pub", "--once", f"/{name}/reset", "std_msgs/msg/Empty", "{}"], container)
    # 3. Teleport model entity via Gazebo UserCommands /world/<w>/set_pose.
    req = (
        f'name: "{name}" position {{ x: {x:.6f} y: {y:.6f} z: {z:.6f} }} '
        f'orientation {{ x: {qx:.6f} y: {qy:.6f} z: {qz:.6f} w: {qw:.6f} }}'
    )
    _run_cmd(
        [
            "gz", "service", "-s", f"/world/{world_name}/set_pose",
            "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", req,
        ],
        container,
    )
    print(f"[fleet_ctl] RESET_OK robot={name} world={world_name} pose=({x:.3f},{y:.3f},{z:.3f},{yaw:.4f})")


def cmd_despawn(world_name: str, robot: dict, container: str) -> None:
    name = robot["name"]
    req = f'name: "{name}" type: MODEL'
    _run_cmd(
        [
            "gz", "service", "-s", f"/world/{world_name}/remove",
            "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", req,
        ],
        container,
    )
    print(f"[fleet_ctl] DESPAWN_OK robot={name} world={world_name}")


def resolve_body_visual_spec(models_root: str, model: str) -> tuple[str, str] | None:
    """Return (generator_script, output_xacro) when launch_defaults.yaml requires generated visuals."""
    if not model or "/" in model or "\\" in model or model in (".", ".."):
        raise ValueError(f"invalid model stem '{model}'")
    defaults_path = os.path.join(models_root, model, "launch_defaults.yaml")
    if not os.path.isfile(defaults_path):
        return None
    with open(defaults_path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    if not isinstance(data, dict) or not data.get("requires_body_visual_xacro"):
        return None
    raw_gen = data.get("body_visual_generator")
    raw_out = data.get("body_visual_output")
    gen = raw_gen.strip() if isinstance(raw_gen, str) else ""
    out = raw_out.strip() if isinstance(raw_out, str) else ""
    for label, val in (("body_visual_generator", gen), ("body_visual_output", out)):
        if not val or "/" in val or "\\" in val or val in (".", ".."):
            raise ValueError(f"invalid {label}='{val}' in {defaults_path}")
    return gen, out


def prepare_body_visual_xacro(models_root: str, model: str, out_dir: str) -> str | None:
    """Run the model's data-driven visual generator into out_dir and return the generated xacro path."""
    spec = resolve_body_visual_spec(models_root, model)
    if spec is None:
        return None
    gen, out = spec
    gen_path = os.path.join(models_root, model, gen)
    if not os.path.isfile(gen_path):
        raise FileNotFoundError(f"body visual generator not found: {gen_path}")
    subprocess.run([sys.executable, "-B", gen_path, "--out-dir", out_dir], check=True)
    out_path = os.path.join(out_dir, out)
    if not os.path.isfile(out_path):
        raise FileNotFoundError(f"body visual generator did not produce expected file: {out_path}")
    return out_path


def _build_spawn_script(
    world_name: str,
    robot: dict,
    pose: tuple[float, float, float, float],
    models_root: str = "/opt/gazebo_sim/models",
) -> str:
    name = robot["name"]
    model = robot["model"]
    x, y, z, yaw = pose
    seeds = robot["sensor_seeds"]
    xacro_args = [
        f"robot_ns:={name}",
        f"enable_lidar_1:={'true' if robot['enable_lidar_1'] else 'false'}",
        f"slices_per_rev:={robot['slices_per_rev']}",
        f"wheel_noise_seed:={seeds['wheel']}",
        f"lidar_0_noise_seed:={seeds['lidar_0']}",
        f"lidar_1_noise_seed:={seeds['lidar_1']}",
        f"lidar_phase_offset_ns:={robot['lidar_phase_offset_ns']}",
        f"depth_0_noise_seed:={seeds['depth_0']}",
        f"depth_1_noise_seed:={seeds['depth_1']}",
        f"arm_noise_seed:={seeds['arm']}",
    ]
    if robot["enable_arm"]:
        xacro_args.append("enable_arm:=true")
    return "\n".join([
        "import math, os, re, shutil, subprocess, sys, tempfile, time, yaml",
        f"model = {model!r}",
        f"name = {name!r}",
        f"wname = {world_name!r}",
        f"xargs = {xacro_args!r}",
        f"pose = ({x:.6f}, {y:.6f}, {z:.6f}, {yaw:.6f})",
        f"mroot = os.environ.get('GAZEBO_SIM_MODELS_ROOT', {models_root!r})",
        "tdir = tempfile.mkdtemp(prefix='fleet_spawn_', dir='/tmp')",
        "try:",
        "    dpath = os.path.join(mroot, model, 'launch_defaults.yaml')",
        "    if os.path.isfile(dpath):",
        "        with open(dpath, encoding='utf-8') as _dfh:",
        "            ddata = yaml.safe_load(_dfh) or {}",
        "        if isinstance(ddata, dict) and ddata.get('requires_body_visual_xacro'):",
        "            raw_gen = ddata.get('body_visual_generator')",
        "            raw_out = ddata.get('body_visual_output')",
        "            gen = raw_gen.strip() if isinstance(raw_gen, str) else ''",
        "            out = raw_out.strip() if isinstance(raw_out, str) else ''",
        "            if not gen or not out or '/' in gen or '\\\\' in gen or '/' in out or '\\\\' in out or gen in ('.', '..') or out in ('.', '..'):",
        "                sys.exit(f'invalid body_visual_generator/output in {dpath}')",
        "            gpath = os.path.join(mroot, model, gen)",
        "            if not os.path.isfile(gpath):",
        "                sys.exit(f'body visual generator not found: {gpath}')",
        "            subprocess.run([sys.executable, '-B', gpath, '--out-dir', tdir], check=True)",
        "            opath = os.path.join(tdir, out)",
        "            if not os.path.isfile(opath):",
        "                sys.exit(f'body visual output not produced: {opath}')",
        "            xargs.append(f'body_visual_xacro:={opath}')",
        "    urdf = subprocess.check_output(['xacro', f'{mroot}/{model}/{model}.urdf.xacro', *xargs], text=True)",
        "    urdf = re.sub(r'<robot\\s+name=\"[^\"]+\"', f'<robot name=\"{name}\"', urdf, count=1)",
        "    ufile = os.path.join(tdir, f'{name}.urdf')",
        "    with open(ufile, 'w', encoding='utf-8') as _ufh:",
        "        _ufh.write(urdf)",
        "    sdf = subprocess.check_output(['gz', 'sdf', '-p', ufile], text=True)",
        "    sfile = os.path.join(tdir, f'{name}.sdf')",
        "    with open(sfile, 'w', encoding='utf-8') as _sfh:",
        "        _sfh.write(sdf)",
        "    qx, qy, qz, qw = 0.0, 0.0, math.sin(pose[3] / 2.0), math.cos(pose[3] / 2.0)",
        "    req = f'sdf_filename: \"{sfile}\" name: \"{name}\" pose {{ position {{ x: {pose[0]} y: {pose[1]} z: {pose[2]} }} orientation {{ x: {qx} y: {qy} z: {qz} w: {qw} }} }}'",
        "    out = subprocess.check_output(['gz', 'service', '-s', f'/world/{wname}/create', '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req], text=True)",
        "    if 'data: true' not in out:",
        "        sys.exit(f'EntityFactory create failed: {out!r}')",
        "    deadline = time.monotonic() + 8.0",
        "    while time.monotonic() < deadline:",
        "        mlist = subprocess.check_output(['gz', 'model', '--list'], text=True)",
        "        if any(ln.strip() == f'- {name}' for ln in mlist.splitlines()):",
        "            break",
        "        time.sleep(0.1)",
        "    else:",
        "        sys.exit(f'spawned model {name!r} did not appear in gz model --list')",
        "finally:",
        "    shutil.rmtree(tdir, ignore_errors=True)",
    ])


def cmd_spawn(world_name: str, robot: dict, pose_override: list[float] | None, container: str) -> None:
    name = robot["name"]
    model = robot["model"]
    if pose_override is not None:
        x, y, z, yaw = pose_override
    else:
        sp = robot["spawn"]
        x, y, z, yaw = sp["x"], sp["y"], sp["z"], sp["yaw"]
    # Expand URDF -> SDF inside container (so generated body_visual_xacro and models root resolve cleanly),
    # invoke /world/<w>/create, and wait for the model to appear in `gz model --list` before removing temp files.
    py_spawn = _build_spawn_script(world_name, robot, (x, y, z, yaw))
    _run_cmd(["python3", "-B", "-c", py_spawn], container)
    print(f"[fleet_ctl] SPAWN_OK robot={name} model={model} world={world_name} pose=({x:.3f},{y:.3f},{z:.3f},{yaw:.4f})")


def _load_target_fleet(fleet_path: str | None, manifest_path: str | None, sim_dir: str) -> dict:
    if manifest_path:
        with open(manifest_path, encoding="utf-8") as fh:
            manifest = json.load(fh)
        robots = []
        for entry in manifest.get("robots", []):
            robots.append(
                {
                    "name": entry["name"],
                    "model": entry["model"],
                    "spawn": entry["spawn"],
                    "sensor_seeds": entry["sensor_seeds"],
                    "enable_lidar_1": bool(entry.get("enable_lidar_1", False)),
                    "enable_arm": bool(entry.get("enable_arm", False)),
                    "slices_per_rev": int(entry.get("slices_per_rev", 20)),
                    "lidar_phase_offset_ns": int(entry.get("lidar_phase_offset_ns", 0)),
                }
            )
        return {
            "world_host_path": manifest.get("world_host_path", ""),
            "world_container_path": manifest.get("world_container_path", ""),
            "robots": robots,
        }
    return load_fleet_file(fleet_path or "", sim_dir=sim_dir, allow_single=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    src_grp = parser.add_mutually_exclusive_group(required=True)
    src_grp.add_argument("--fleet", default=None, help="Path to fleet.yaml.")
    src_grp.add_argument("--manifest", default=None, help="Path to fleet_manifest.json from fleet_allocator.py.")
    parser.add_argument("--sim-dir", default=SIM_DIR, help="Path to robot-gz-sim root (containing models/ and worlds/).")
    parser.add_argument("--container", default="", help="Optional Docker container name/ID (omit when inside container).")
    parser.add_argument("--world-name", default="", help="Override Gazebo world name.")
    sub = parser.add_subparsers(dest="action", required=True)

    for act in ("reset", "spawn"):
        sp = sub.add_parser(act)
        sp.add_argument("robot", help="Robot name from fleet.yaml or fleet_manifest.json.")
        sp.add_argument("--pose", nargs=4, type=float, metavar=("X", "Y", "Z", "YAW"), default=None)

    dp = sub.add_parser("despawn")
    dp.add_argument("robot", help="Robot name from fleet.yaml or fleet_manifest.json.")

    sub.add_parser("status")

    args = parser.parse_args(argv)
    resolved = _load_target_fleet(args.fleet, args.manifest, args.sim_dir)
    world_name = args.world_name or _resolve_world_name(resolved["world_host_path"] or resolved["world_container_path"])

    if args.action == "status":
        out = _run_cmd(["gz", "model", "--list"], args.container)
        print(json.dumps({"world": world_name, "robots": [r["name"] for r in resolved["robots"]], "gz_models": out.strip().splitlines()}, indent=2))
        return 0

    by_name = {r["name"]: r for r in resolved["robots"]}
    if args.robot not in by_name:
        print(f"[fleet_ctl] REFUSED: unknown robot '{args.robot}' (known: {', '.join(sorted(by_name))})", file=sys.stderr)
        return 2
    robot = by_name[args.robot]
    if args.action == "reset":
        cmd_reset(world_name, robot, args.pose, args.container)
    elif args.action == "despawn":
        cmd_despawn(world_name, robot, args.container)
    elif args.action == "spawn":
        cmd_spawn(world_name, robot, args.pose, args.container)
    return 0


if __name__ == "__main__":
    sys.exit(main())
