#!/usr/bin/env bash
# Generic N-robot multi-model Gazebo Jetty launcher for agent_drive.
# Supports homogeneous (--robot smart_cart --count N) and heterogeneous
# (--robots smart_cart,smart_cart,ulamr_a600_vesc) fleets in any selected world.
# Default (--sim-only): launches one Gazebo world with N isolated robots, reuses
# checked-in smart_cart/smart_cart2/smart_cart3 configs (auto-staging any missing
# N>=4 or custom profiles), and prints copy-paste manual agent_drive_web_live
# commands for Terminals 1..N.
# All-in-one (--launch-agents): delegates to run_gazebo_fleet.sh (N>=2) or
# run_gazebo_robot.sh (N=1) to start Gazebo + all N agent_drive_web_live instances.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"

_BOOT_SIM_SCRIPTS="$(cd "${SCRIPT_DIR}/../../../scripts" && pwd)"

WORLD_ARG="calibration_room.sdf"
ROBOT_ARG=""
ROBOTS_CSV=""
COUNT_ARG=""
NAMES_CSV=""
POSES_ARG=""
ORIGIN_ARG=""
SPACING_ARG="1.8"
LAYOUT_ARG="auto"
MIN_SEP_ARG="0.80"
SPAWN_Z_ARG="0.02"
PORT_BASE_ARG="26550"
PORT_STRIDE_ARG="100"
WEB_PORT_BASE_ARG="9091"
SEED_ARG="20261215"
MODE="headless"
GPU_ARG="auto"
BIND_IP=""
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
    IMAGE_EXPLICIT=1
fi
ENABLE_CAMERAS=0
CAMERA_WIDTH=""
CAMERA_HEIGHT=""
CAMERA_FPS=""
ENABLE_DEPTH=0
ENABLE_ARM=0
ENABLE_BLOB_TRACKER=0
FUSION_MODE="lidar"
SIM_ONLY=1
SIM_ONLY_EXPLICIT=0
LAUNCH_AGENTS=0
DRY_RUN=0
CONFIG_OUT_DIR=""
AGENT_DRIVE_ROOT_ARG=""
WEB_BIN_ARG=""
AGENT_CONTAINER_ARG="auto"
WEB_IMAGE_ARG=""
LOG_DIR_ARG=""
TIMEOUT_S="60"
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE=""

usage() {
    cat <<'EOF'
Usage: run_gazebo_multi_robots.sh [options]

Launch ANY count N (1..32) of homogeneous or heterogeneous robots in ANY world.

Robot & world selection:
  --world <name-or-path>        World name (with or without .sdf), category/name.sdf, or host path
                                (default: calibration_room.sdf; validated via --resolve-world)
  --robot <name>                Single robot/profile/model name (use with --count N; default: smart_cart)
  --count <N>                   Number of robots when using --robot (N >= 1; default: 1)
  --robots <r1,r2,...>          Comma-separated robot/profile/model list for mixed fleets
  --names <n1,n2,...>           Optional comma-separated robot names (length N)
  --poses "x,y,yaw;..."         Optional semicolon-separated explicit spawn poses (length N)
  --origin "x,y,yaw"            Optional anchor pose for automatic placement (omit for centered floor)
  --spacing <m>                 Automatic placement spacing in metres (default: 1.8)
  --layout auto|row|grid        Automatic placement layout (default: auto)
  --min-separation <m>          Minimum pairwise XY spawn separation in metres (default: 0.80)
  --spawn-z <m>                 Default spawn Z height in metres (default: 0.02)

Ports, sensors & simulation:
  --port-base <int>             First robot GZS1 port base (default: 26550)
  --port-stride <int>           Per-robot GZS1 port stride >= 50 (default: 100)
  --web-port-base <int>         First robot agent_drive_web_live HTTP port (default: 9091)
  --enable-cameras              Enable RGB/fisheye cameras on all robots (requires GPU)
  --camera-width <W>            Override camera width in pixels
  --camera-height <H>           Override camera height in pixels
  --camera-fps <Hz>             Override camera frame rate in Hz
  --enable-depth                Enable depth sensors on all robots
  --enable-arm                  Enable manipulator arm on all robots
  --enable-blob-tracker         Enable ceiling blob tracker (implies --enable-cameras)
  --fusion-mode <mode>          SLAM fusion mode: lidar|vision_lidar|vision_only (default: lidar)
  --seed <uint32>               Master fleet RNG seed 1..4294967295 (default: 20261215)
  --headless|--gui              Gazebo display mode (default: headless)
  --gpu cpu|nvidia|auto         GPU selection (default: auto)
  --fleet-bind-ip <ip>          Optional RFC1918 IPv4 bind override for multi-host fleet mode
  --image <tag>                 Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>           Startup timeout in seconds (default: 60)

Execution mode:
  --sim-only                    Launch Gazebo only and print manual Terminal 1..N commands (default)
  --launch-agents               All-in-one mode: launch Gazebo + all N agent_drive_web_live instances
  --config-out-dir <dir>        Write generated fleet.yaml and staged configs here (preserved on exit)
  --agent-drive-root <path>     Path to agent_drive checkout (forwarded in --launch-agents mode)
  --binary <path>               Path to agent_drive_web_live binary (forwarded in --launch-agents mode)
  --agent-container <mode>      Agent container mode (forwarded in --launch-agents mode)
  --web-image <tag|none>        Ephemeral agent_drive Docker image (forwarded in --launch-agents mode)
  --log-dir <path>              Persistent log folder (forwarded in --launch-agents mode)
  --joystick                    Enable host joystick passthrough
  --joystick-device <path>      Host input device path under /dev/input/* (implies --joystick)
  --dry-run                     Validate world/robots/poses/ports, stage configs, print commands, exit 0
  -h, --help                    Show this help and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_multi_robots] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --world) require_val "$@"; WORLD_ARG="$2"; shift 2 ;;
        --robot) require_val "$@"; ROBOT_ARG="$2"; shift 2 ;;
        --robots) require_val "$@"; ROBOTS_CSV="$2"; shift 2 ;;
        --count) require_val "$@"; COUNT_ARG="$2"; shift 2 ;;
        --names) require_val "$@"; NAMES_CSV="$2"; shift 2 ;;
        --poses) require_val "$@"; POSES_ARG="$2"; shift 2 ;;
        --origin) require_val "$@"; ORIGIN_ARG="$2"; shift 2 ;;
        --spacing) require_val "$@"; SPACING_ARG="$2"; shift 2 ;;
        --layout) require_val "$@"; LAYOUT_ARG="$2"; shift 2 ;;
        --min-separation) require_val "$@"; MIN_SEP_ARG="$2"; shift 2 ;;
        --spawn-z) require_val "$@"; SPAWN_Z_ARG="$2"; shift 2 ;;
        --port-base) require_val "$@"; PORT_BASE_ARG="$2"; shift 2 ;;
        --port-stride) require_val "$@"; PORT_STRIDE_ARG="$2"; shift 2 ;;
        --web-port-base) require_val "$@"; WEB_PORT_BASE_ARG="$2"; shift 2 ;;
        --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
        --headless) MODE="headless"; shift ;;
        --gui) MODE="gui"; shift ;;
        --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
        --fleet-bind-ip) require_val "$@"; BIND_IP="$2"; shift 2 ;;
        --image) require_val "$@"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --enable-cameras) ENABLE_CAMERAS=1; shift ;;
        --camera-width) require_val "$@"; CAMERA_WIDTH="$2"; shift 2 ;;
        --camera-height) require_val "$@"; CAMERA_HEIGHT="$2"; shift 2 ;;
        --camera-fps) require_val "$@"; CAMERA_FPS="$2"; shift 2 ;;
        --enable-depth) ENABLE_DEPTH=1; shift ;;
        --enable-arm) ENABLE_ARM=1; shift ;;
        --enable-blob-tracker) ENABLE_BLOB_TRACKER=1; shift ;;
        --fusion-mode) require_val "$@"; FUSION_MODE="$2"; shift 2 ;;
        --sim-only) SIM_ONLY=1; SIM_ONLY_EXPLICIT=1; shift ;;
        --launch-agents|--all-in-one) LAUNCH_AGENTS=1; SIM_ONLY=0; shift ;;
        --config-out-dir) require_val "$@"; CONFIG_OUT_DIR="$2"; shift 2 ;;
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --binary) require_val "$@"; WEB_BIN_ARG="$2"; shift 2 ;;
        --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
        --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; shift 2 ;;
        --log-dir) require_val "$@"; LOG_DIR_ARG="$2"; shift 2 ;;
        --timeout-s) require_val "$@"; TIMEOUT_S="$2"; shift 2 ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device) require_val "$@"; ENABLE_JOYSTICK=1; JOYSTICK_DEVICE="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[run_gazebo_multi_robots] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done

if [ "$SIM_ONLY_EXPLICIT" -eq 1 ] && [ "$LAUNCH_AGENTS" -eq 1 ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --sim-only and --launch-agents are mutually exclusive" >&2
    exit 2
fi
if [ -n "$ROBOT_ARG" ] && [ -n "$ROBOTS_CSV" ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --robot and --robots are mutually exclusive" >&2
    exit 2
fi
if [ -n "$ROBOTS_CSV" ] && [ -n "$COUNT_ARG" ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --count cannot be combined with --robots" >&2
    exit 2
fi
if [ -z "$ROBOT_ARG" ] && [ -z "$ROBOTS_CSV" ]; then
    ROBOT_ARG="smart_cart"
fi
if [ -n "$ROBOT_ARG" ]; then
    [ -n "$COUNT_ARG" ] || COUNT_ARG="1"
    if ! [[ "$COUNT_ARG" =~ ^[1-9][0-9]*$ ]]; then
        echo "[run_gazebo_multi_robots] REFUSED: --count must be an integer >= 1 (got '${COUNT_ARG}')" >&2
        exit 2
    fi
fi

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_multi_robots" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"

# Validate world resolution using run_gazebo_sim.sh --resolve-world for built-in worlds.
RESOLVED_WORLD=""
if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
    RESOLVED_WORLD="$WORLD_ARG"
elif [ -f "$WORLD_ARG" ]; then
    RESOLVED_WORLD="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
else
    if RESOLVED_WORLD="$(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$WORLD_ARG" 2>/dev/null)"; then
        :
    elif [[ "$WORLD_ARG" != *.sdf ]] && RESOLVED_WORLD="$(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "${WORLD_ARG}.sdf" 2>/dev/null)"; then
        :
    else
        echo "[run_gazebo_multi_robots] REFUSED: world '${WORLD_ARG}' not found (run 'bash scripts/run_gazebo_sim.sh --list-worlds' to see built-in worlds)" >&2
        exit 2
    fi
fi

EPHEMERAL_RUN_DIR=""
WORK_DIR=""
CHILD_PID=""
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }
on_sighup() { SIGNAL_RC=129; exit 129; }

cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    if [ -n "$CHILD_PID" ] && kill -0 "$CHILD_PID" 2>/dev/null; then
        kill -TERM "$CHILD_PID" 2>/dev/null || true
        wait "$CHILD_PID" 2>/dev/null || true
    fi
    if [ -n "$EPHEMERAL_RUN_DIR" ] && [ -d "$EPHEMERAL_RUN_DIR" ]; then
        rm -rf "$EPHEMERAL_RUN_DIR"
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

if [ -n "$CONFIG_OUT_DIR" ]; then
    mkdir -p "$CONFIG_OUT_DIR"
    WORK_DIR="$(cd "$CONFIG_OUT_DIR" && pwd)"
else
    RUN_BASE="${TMPDIR:-/tmp}"
    WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
    if [ "$DRY_RUN" -eq 0 ] && [ "$SIM_ONLY" -eq 1 ] && [ -w "$WORKSPACE_PARENT" ]; then
        RUN_BASE="$WORKSPACE_PARENT"
    fi
    checked_mktemp -d -p "$RUN_BASE" .gazebo_multi_robots.XXXXXX || exit 1
    EPHEMERAL_RUN_DIR="$CHECKED_MKTEMP_PATH"
    chmod 0700 "$EPHEMERAL_RUN_DIR"
    WORK_DIR="$EPHEMERAL_RUN_DIR"
fi

FLEET_YAML="${WORK_DIR}/fleet.yaml"
RESOLVED_JSON="${WORK_DIR}/fleet_resolved.json"
MANIFEST_JSON="${WORK_DIR}/manual_manifest.json"
STAGED_CONFIGS_DIR="${WORK_DIR}/configs"

# Resolve requested robots -> sim models + profiles, generate validated fleet.yaml,
# reuse checked-in configs when exact match (smart_cart/smart_cart2/smart_cart3) and
# auto-stage any additional or custom configs under WORK_DIR/configs/<name>/.
python3 -B - \
    "$SIM_DIR" \
    "$GAZEBO_DIR" \
    "$RESOLVED_WORLD" \
    "$ROBOT_ARG" \
    "$COUNT_ARG" \
    "$ROBOTS_CSV" \
    "$NAMES_CSV" \
    "$POSES_ARG" \
    "$ORIGIN_ARG" \
    "$SPACING_ARG" \
    "$LAYOUT_ARG" \
    "$MIN_SEP_ARG" \
    "$SPAWN_Z_ARG" \
    "$PORT_BASE_ARG" \
    "$PORT_STRIDE_ARG" \
    "$WEB_PORT_BASE_ARG" \
    "$SEED_ARG" \
    "$BIND_IP" \
    "$ENABLE_CAMERAS" \
    "$CAMERA_WIDTH" \
    "$CAMERA_HEIGHT" \
    "$CAMERA_FPS" \
    "$ENABLE_DEPTH" \
    "$ENABLE_ARM" \
    "$ENABLE_BLOB_TRACKER" \
    "$FUSION_MODE" \
    "$FLEET_YAML" \
    "$RESOLVED_JSON" \
    "$STAGED_CONFIGS_DIR" \
    "$MANIFEST_JSON" <<'PY'
import json
import os
from pathlib import Path
import subprocess
import sys
import yaml

(
    sim_dir_s,
    gazebo_dir_s,
    resolved_world,
    robot_arg,
    count_arg,
    robots_csv,
    names_csv,
    poses_arg,
    origin_arg,
    spacing_arg,
    layout_arg,
    min_sep_arg,
    spawn_z_arg,
    port_base_arg,
    port_stride_arg,
    web_port_base_arg,
    seed_arg,
    bind_ip,
    en_cam_s,
    cam_w_s,
    cam_h_s,
    cam_fps_s,
    en_depth_s,
    en_arm_s,
    en_blob_s,
    fusion_mode,
    fleet_yaml_out,
    resolved_json_out,
    staged_configs_dir_s,
    manifest_json_out,
) = sys.argv[1:]

sim_dir = Path(sim_dir_s).resolve()
gazebo_dir = Path(gazebo_dir_s).resolve()
sys.path.insert(0, str(gazebo_dir / "scripts"))
import stage_robot_profile as srp  # noqa: E402

def refuse(msg: str) -> None:
    print(f"[run_gazebo_multi_robots] REFUSED: {msg}", file=sys.stderr, flush=True)
    raise SystemExit(2)

if robots_csv:
    requested = [r.strip() for r in robots_csv.split(",") if r.strip()]
    if not requested:
        refuse("--robots must contain at least one robot name")
else:
    count = int(count_arg)
    if count < 1:
        refuse(f"--count must be >= 1 (got {count})")
    requested = [robot_arg.strip()] * count

sim_models: list[str] = []
base_profiles: list[str] = []
robot_stems: list[str] = []
for req in requested:
    try:
        profile_name, robot_stem, _ = srp.resolve_profile_and_robot(gazebo_dir, req)
    except SystemExit as exc:
        refuse(str(exc).replace("[stage_robot_profile] REFUSED: ", ""))
    ry = gazebo_dir / "robots" / f"{robot_stem}.robot.yaml"
    if not ry.is_file():
        refuse(f"missing robot descriptor '{ry}' for '{req}'")
    rdata = yaml.safe_load(ry.read_text(encoding="utf-8")) or {}
    sim_model = str(rdata.get("sim_model", "")).strip()
    if not sim_model:
        refuse(f"missing sim_model in '{ry}'")
    base_profiles.append(profile_name)
    robot_stems.append(robot_stem)
    sim_models.append(sim_model)

if names_csv:
    names = [n.strip() for n in names_csv.split(",") if n.strip()]
else:
    occ: dict[str, int] = {}
    names = []
    for prof in base_profiles:
        c = occ.get(prof, 0) + 1
        occ[prof] = c
        names.append(prof if c == 1 else f"{prof}{c}")

# Use checked-in profile name if adapters/agent_drive/config/<name>/main.yaml exists, else base_profile.
cfg_root = gazebo_dir / "config"
profiles_for_fleet: list[str] = []
for name, base_prof in zip(names, base_profiles):
    if (cfg_root / name / "main.yaml").is_file():
        profiles_for_fleet.append(name)
    else:
        profiles_for_fleet.append(base_prof)

gen_cmd = [
    sys.executable,
    "-B",
    str(sim_dir / "scripts" / "generators" / "generate_fleet_config.py"),
    "--sim-dir", str(sim_dir),
    "--world", resolved_world,
    "--models", ",".join(sim_models),
    "--names", ",".join(names),
    "--profiles", ",".join(profiles_for_fleet),
    "--spacing", spacing_arg,
    "--layout", layout_arg,
    "--min-separation", min_sep_arg,
    "--spawn-z", spawn_z_arg,
    "--port-base", port_base_arg,
    "--port-stride", port_stride_arg,
    "--web-port-base", web_port_base_arg,
    "--seed", seed_arg,
    "--fusion-mode", fusion_mode,
    "--out", fleet_yaml_out,
    "--json",
]
if bind_ip:
    gen_cmd.extend(["--bind-host", bind_ip])
if poses_arg:
    gen_cmd.extend(["--poses", poses_arg])
if origin_arg:
    gen_cmd.extend(["--origin", origin_arg])
if en_cam_s == "1":
    gen_cmd.append("--enable-cameras")
if cam_w_s:
    gen_cmd.extend(["--camera-width", cam_w_s])
if cam_h_s:
    gen_cmd.extend(["--camera-height", cam_h_s])
if cam_fps_s:
    gen_cmd.extend(["--camera-fps", cam_fps_s])
if en_depth_s == "1":
    gen_cmd.append("--enable-depth")
if en_arm_s == "1":
    gen_cmd.append("--enable-arm")
if en_blob_s == "1":
    gen_cmd.append("--enable-blob-tracker")

proc = subprocess.run(gen_cmd, capture_output=True, text=True, check=False)
if proc.returncode != 0:
    msg = (proc.stderr or proc.stdout).strip()
    msg = msg.replace("[generate_fleet_config] REFUSED: ", "")
    refuse(msg or f"generate_fleet_config.py exited {proc.returncode}")

resolved = json.loads(proc.stdout)
Path(resolved_json_out).write_text(json.dumps(resolved, indent=2), encoding="utf-8")

# Single-robot mode in run_gazebo_sim.sh binds fixed port_base=26550.
if len(resolved["robots"]) == 1 and int(resolved["robots"][0]["port_base"]) != 26550:
    refuse(
        f"N=1 single-robot mode uses fixed port_base 26550 (got --port-base {resolved['robots'][0]['port_base']}); "
        "omit --port-base or use N >= 2 for custom port bases"
    )

ws_root = os.environ.get("AGENT_DRIVE_CONTAINER_WORKSPACE", "/root/workspace").rstrip("/")
repo_name = sim_dir.name
ws_parent = sim_dir.parent

def checked_in_matches(cfg_dir: Path, robot: dict) -> bool:
    main_p = cfg_dir / "main.yaml"
    motor_p = cfg_dir / "motor.yaml"
    if not (main_p.is_file() and motor_p.is_file()):
        return False
    if (
        robot.get("enable_cameras")
        or robot.get("enable_depth")
        or robot.get("enable_arm")
        or robot.get("enable_blob_tracker")
        or robot.get("fusion_mode", "lidar") != "lidar"
    ):
        return False
    m_cfg = yaml.safe_load(main_p.read_text(encoding="utf-8")) or {}
    mot_cfg = yaml.safe_load(motor_p.read_text(encoding="utf-8")) or {}
    ports = robot["ports"]
    l0 = ((m_cfg.get("lidar") or {}).get("lidar_0") or {})
    if int(l0.get("lidar_port", -1)) != int(ports["lidar_0"]):
        return False
    imu_ep = (((m_cfg.get("imu") or {}).get("gazebo") or {}).get("endpoint") or "")
    if imu_ep != f"tcp://127.0.0.1:{int(ports['imu'])}":
        return False
    gz_mot = mot_cfg.get("gazebo") or {}
    if gz_mot.get("state_endpoint") != f"tcp://127.0.0.1:{int(ports['wheel_state'])}":
        return False
    if gz_mot.get("command_endpoint") != f"tcp://127.0.0.1:{int(ports['wheel_cmd'])}":
        return False
    return True

def container_path_for(host_path: Path) -> str:
    hp = host_path.resolve()
    try:
        rel = hp.relative_to(sim_dir).as_posix()
        return f"{ws_root}/{repo_name}/{rel}"
    except ValueError:
        pass
    try:
        rel_ws = hp.relative_to(ws_parent).as_posix()
        return f"{ws_root}/{rel_ws}"
    except ValueError:
        return str(hp)

staged_root = Path(staged_configs_dir_s)
manifest_entries: list[dict] = []
for idx, (robot, base_prof, rstem) in enumerate(zip(resolved["robots"], base_profiles, robot_stems)):
    rname = robot["name"]
    ports = robot["ports"]
    cand_dir = cfg_root / rname
    if checked_in_matches(cand_dir, robot):
        cfg_dir = cand_dir
        reused = True
    else:
        cfg_dir = staged_root / rname
        srp.stage_profile(
            gazebo_dir,
            sim_dir,
            base_prof,
            rstem,
            cfg_dir,
            enable_cameras=bool(robot.get("enable_cameras")),
            enable_depth=bool(robot.get("enable_depth")),
            enable_arm=bool(robot.get("enable_arm")),
            enable_blob_tracker=bool(robot.get("enable_blob_tracker")),
            fusion_mode=str(robot.get("fusion_mode", "lidar")),
        )
        # Rewrite name & per-robot GZS1/tool ports in staged config.
        main_p = cfg_dir / "main.yaml"
        if main_p.is_file():
            m_cfg = yaml.safe_load(main_p.read_text(encoding="utf-8")) or {}
            rblk = m_cfg.get("robot")
            if not isinstance(rblk, dict):
                rblk = {}
                m_cfg["robot"] = rblk
            rblk["name"] = rname
            rblk.setdefault("description", rstem)
            lidar = m_cfg.get("lidar")
            if isinstance(lidar, dict):
                if isinstance(lidar.get("lidar_0"), dict):
                    lidar["lidar_0"]["lidar_ip"] = "127.0.0.1"
                    lidar["lidar_0"]["lidar_port"] = int(ports["lidar_0"])
                if isinstance(lidar.get("lidar_1"), dict) and robot.get("enable_lidar_1"):
                    lidar["lidar_1"]["lidar_ip"] = "127.0.0.1"
                    lidar["lidar_1"]["lidar_port"] = int(ports["lidar_1"])
            imu = m_cfg.get("imu")
            if isinstance(imu, dict) and isinstance(imu.get("gazebo"), dict):
                imu["gazebo"]["endpoint"] = f"tcp://127.0.0.1:{int(ports['imu'])}"
            main_p.write_text(yaml.safe_dump(m_cfg, sort_keys=False), encoding="utf-8")

        motor_p = cfg_dir / "motor.yaml"
        if motor_p.is_file():
            mot_cfg = yaml.safe_load(motor_p.read_text(encoding="utf-8")) or {}
            gz_blk = mot_cfg.get("gazebo")
            if isinstance(gz_blk, dict):
                gz_blk["state_endpoint"] = f"tcp://127.0.0.1:{int(ports['wheel_state'])}"
                gz_blk["command_endpoint"] = f"tcp://127.0.0.1:{int(ports['wheel_cmd'])}"
            motor_p.write_text(yaml.safe_dump(mot_cfg, sort_keys=False), encoding="utf-8")

        for tname, tport in (
            ("rgr_node_link", 5610 + idx * 10),
            ("rgr_action_link", 5611 + idx * 10),
            ("dm_gripper_remote", 7710 + idx * 10),
        ):
            tcfg_p = cfg_dir / "tools" / tname / "config.yaml"
            if tcfg_p.is_file():
                tcfg = yaml.safe_load(tcfg_p.read_text(encoding="utf-8")) or {}
                if isinstance(tcfg, dict) and "port" in tcfg:
                    tcfg["port"] = int(tport)
                    tcfg_p.write_text(yaml.safe_dump(tcfg, sort_keys=False), encoding="utf-8")
        reused = False

    main_yaml = cfg_dir / "main.yaml"
    cont_main = container_path_for(main_yaml)
    web_port = int(robot["web_port"])
    manifest_entries.append(
        {
            "index": idx + 1,
            "name": rname,
            "model": robot["model"],
            "profile": robot["profile"],
            "base_profile": base_prof,
            "reused_checked_in": reused,
            "host_main_yaml": str(main_yaml),
            "container_main_yaml": cont_main,
            "web_port": web_port,
            "port_base": int(robot["port_base"]),
            "ports": ports,
            "spawn": robot["spawn"],
            "enable_cameras": bool(robot.get("enable_cameras")),
            "manual_cmd": f"./build/app/agent_drive_web_live {cont_main} --port={web_port}",
        }
    )

Path(manifest_json_out).write_text(
    json.dumps(
        {
            "world": resolved["world_arg"],
            "world_host_path": resolved["world_host_path"],
            "count": len(manifest_entries),
            "fleet_yaml": fleet_yaml_out,
            "robots": manifest_entries,
        },
        indent=2,
    ),
    encoding="utf-8",
)
PY

ROBOT_COUNT="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["count"])' "$MANIFEST_JSON")"

print_manual_commands() {
    python3 -B - "$MANIFEST_JSON" "$SIM_ONLY" <<'PY'
import json, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
sim_only = sys.argv[2] == "1"
print("========================================================================")
print(f"MULTI_ROBOT_SIM_PLAN count={data['count']} world={data['world']} mode={'sim-only' if sim_only else 'launch-agents'}")
print(f"  Fleet YAML: {data['fleet_yaml']}")
for r in data["robots"]:
    p = r["ports"]
    sp = r["spawn"]
    src_tag = "checked-in" if r["reused_checked_in"] else "staged"
    cam_note = f" cameras={p['camera_0']}/{p['camera_1']}/ctrl={p['camera_control']}" if r["enable_cameras"] else ""
    print(
        f"  Terminal {r['index']} [{r['name']} ({r['model']}, {src_tag})]: "
        f"pose=({sp['x']},{sp['y']},{sp['yaw']}) "
        f"wheels={p['wheel_state']}/{p['wheel_cmd']} lidar0={p['lidar_0']} imu={p['imu']}{cam_note}"
    )
    print(f"    {r['manual_cmd']}")
print("========================================================================")
PY
}

if [ "$ROBOT_COUNT" -eq 1 ]; then
    # Single-robot path: delegate cleanly to run_gazebo_sim.sh (--sim-only) or run_gazebo_robot.sh (--launch-agents).
    SINGLE_MODEL="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["model"])' "$MANIFEST_JSON")"
    SINGLE_PROFILE="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["base_profile"])' "$MANIFEST_JSON")"
    SINGLE_WEB_PORT="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["web_port"])' "$MANIFEST_JSON")"
    SINGLE_SX="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["spawn"]["x"])' "$MANIFEST_JSON")"
    SINGLE_SY="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["spawn"]["y"])' "$MANIFEST_JSON")"
    SINGLE_SZ="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["spawn"]["z"])' "$MANIFEST_JSON")"
    SINGLE_SYAW="$(python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["robots"][0]["spawn"]["yaw"])' "$MANIFEST_JSON")"

    if [ "$SIM_ONLY" -eq 1 ]; then
        print_manual_commands
        LAUNCH_CMD=(
            bash "${SIM_SCRIPTS}/run_gazebo_sim.sh"
            "--${MODE}"
            --gpu "$GPU_ARG"
            --robot "$SINGLE_MODEL"
            --world "$RESOLVED_WORLD"
            --seed "$SEED_ARG"
            --timeout-s "$TIMEOUT_S"
        )
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ "$ENABLE_CAMERAS" -eq 1 ] && LAUNCH_CMD+=(--enable-cameras)
        [ "$ENABLE_DEPTH" -eq 1 ] && LAUNCH_CMD+=(--enable-depth)
        [ "$ENABLE_ARM" -eq 1 ] && LAUNCH_CMD+=(--enable-arm)
        if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
            LAUNCH_CMD+=(--joystick)
            [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        fi
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
        EXTRA_LAUNCH=(
            "spawn_x:=${SINGLE_SX}"
            "spawn_y:=${SINGLE_SY}"
            "spawn_z:=${SINGLE_SZ}"
            "spawn_yaw:=${SINGLE_SYAW}"
        )
        [ -n "$CAMERA_WIDTH" ] && EXTRA_LAUNCH+=("camera_width:=${CAMERA_WIDTH}")
        [ -n "$CAMERA_HEIGHT" ] && EXTRA_LAUNCH+=("camera_height:=${CAMERA_HEIGHT}")
        [ -n "$CAMERA_FPS" ] && EXTRA_LAUNCH+=("camera_fps:=${CAMERA_FPS}")
        LAUNCH_CMD+=(-- "${EXTRA_LAUNCH[@]}")
    else
        print_manual_commands
        LAUNCH_CMD=(
            bash "${SCRIPT_DIR}/run_gazebo_robot.sh"
            "--${MODE}"
            --gpu "$GPU_ARG"
            --robot "$SINGLE_PROFILE"
            --world "$RESOLVED_WORLD"
            --port "$SINGLE_WEB_PORT"
            --seed "$SEED_ARG"
            --timeout-s "$TIMEOUT_S"
            --agent-container "$AGENT_CONTAINER_ARG"
        )
        [ -n "$AGENT_DRIVE_ROOT_ARG" ] && LAUNCH_CMD+=(--agent-drive-root "$AGENT_DRIVE_ROOT_ARG")
        [ -n "$WEB_BIN_ARG" ] && LAUNCH_CMD+=(--binary "$WEB_BIN_ARG")
        [ -n "$WEB_IMAGE_ARG" ] && LAUNCH_CMD+=(--web-image "$WEB_IMAGE_ARG")
        [ -n "$LOG_DIR_ARG" ] && LAUNCH_CMD+=(--log-dir "$LOG_DIR_ARG")
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ "$ENABLE_CAMERAS" -eq 1 ] && LAUNCH_CMD+=(--enable-cameras)
        [ -n "$CAMERA_WIDTH" ] && LAUNCH_CMD+=(--camera-width "$CAMERA_WIDTH")
        [ -n "$CAMERA_HEIGHT" ] && LAUNCH_CMD+=(--camera-height "$CAMERA_HEIGHT")
        [ -n "$CAMERA_FPS" ] && LAUNCH_CMD+=(--camera-fps "$CAMERA_FPS")
        [ "$ENABLE_DEPTH" -eq 1 ] && LAUNCH_CMD+=(--enable-depth)
        [ "$ENABLE_ARM" -eq 1 ] && LAUNCH_CMD+=(--enable-arm)
        [ "$ENABLE_BLOB_TRACKER" -eq 1 ] && LAUNCH_CMD+=(--enable-blob-tracker)
        [ "$FUSION_MODE" != "lidar" ] && LAUNCH_CMD+=(--fusion-mode "$FUSION_MODE")
        if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
            LAUNCH_CMD+=(--joystick)
            [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        fi
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
    fi
else
    # Multi-robot path (N >= 2): fleet mode via run_gazebo_sim.sh (--sim-only) or run_gazebo_fleet.sh (--launch-agents).
    print_manual_commands
    if [ "$SIM_ONLY" -eq 1 ]; then
        LAUNCH_CMD=(
            bash "${SIM_SCRIPTS}/run_gazebo_sim.sh"
            "--${MODE}"
            --gpu "$GPU_ARG"
            --fleet "$FLEET_YAML"
            --parent-pid "$$"
            --timeout-s "$TIMEOUT_S"
        )
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ -n "$BIND_IP" ] && LAUNCH_CMD+=(--fleet-bind-ip "$BIND_IP")
        if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
            LAUNCH_CMD+=(--joystick)
            [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        fi
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
    else
        LAUNCH_CMD=(
            bash "${SCRIPT_DIR}/run_gazebo_fleet.sh"
            --fleet "$FLEET_YAML"
            "--${MODE}"
            --gpu "$GPU_ARG"
            --timeout-s "$TIMEOUT_S"
            --agent-container "$AGENT_CONTAINER_ARG"
        )
        [ -n "$AGENT_DRIVE_ROOT_ARG" ] && LAUNCH_CMD+=(--agent-drive-root "$AGENT_DRIVE_ROOT_ARG")
        [ -n "$WEB_BIN_ARG" ] && LAUNCH_CMD+=(--binary "$WEB_BIN_ARG")
        [ -n "$WEB_IMAGE_ARG" ] && LAUNCH_CMD+=(--web-image "$WEB_IMAGE_ARG")
        [ -n "$LOG_DIR_ARG" ] && LAUNCH_CMD+=(--log-dir "$LOG_DIR_ARG")
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ -n "$BIND_IP" ] && LAUNCH_CMD+=(--fleet-bind-ip "$BIND_IP")
        if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
            LAUNCH_CMD+=(--joystick)
            [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        fi
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
    fi
fi

if [ "$DRY_RUN" -eq 1 ]; then
    "${LAUNCH_CMD[@]}"
    echo "DRY_RUN_MULTI_ROBOTS: PASS count=${ROBOT_COUNT} world=${RESOLVED_WORLD} sim_only=${SIM_ONLY} fleet_yaml=${FLEET_YAML}"
    exit 0
fi

"${LAUNCH_CMD[@]}" &
CHILD_PID=$!
wait "$CHILD_PID"
CHILD_RC=$?
CHILD_PID=""
exit "$CHILD_RC"
