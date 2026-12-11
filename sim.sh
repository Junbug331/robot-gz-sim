#!/usr/bin/env bash
# Universal intuitive simulation launcher for Gazebo Sim + 3D robots, fleets, and worlds.
# Supports interactive TUI selection, short aliases, discovery flags, dynamic web ports, and GPU GUI mode.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$SCRIPT_DIR"
CLIENT_MOD="agent"_"drive"
ADAPTER_DIR="${SIM_DIR}/adapters/${CLIENT_MOD}"
ADAPTER_LAUNCHER="${ADAPTER_DIR}/scripts/run_gazebo_robot.sh"
FLEET_LAUNCHER="${ADAPTER_DIR}/scripts/run_gazebo_fleet.sh"
STANDALONE_LAUNCHER="${SIM_DIR}/scripts/run_gazebo_sim.sh"

ROBOT=""
WORLD=""
FLEET=""
MODE="gui"
GPU="auto"
PORT=""
TARGET="adapter"
EXTRA_ARGS=()

# Color formatting
BOLD="\033[1m"
GREEN="\033[32m"
CYAN="\033[36m"
YELLOW="\033[33m"
RESET="\033[0m"

list_robots() {
    printf "${BOLD}Available 3D Robot Models:${RESET}\n"
    printf "  ${CYAN}1. dual_lidar_amr${RESET}       Standard AMR: dual SICK TiM571 LiDARs, Yost IMU (wb=0.552m, r=0.080m)\n"
    printf "  ${CYAN}2. leadshine2_amr${RESET}       Compact AMR: opposite-diagonal TiM571s, Yost IMU (wb=0.474m, r=0.080m)\n"
    printf "  ${CYAN}3. leadshine3_amr${RESET}       Compact AMR: opposite-diagonal TiM571s, Yost IMU (wb=0.461m, r=0.080m)\n"
    printf "  ${CYAN}4. lifter_amr${RESET}           Lifter AMR: dual LiDARs, dual RealSense D455, WT901 IMU, CAN lift\n"
    printf "  ${CYAN}5. trolley_cart${RESET}         Trolley Cart: dual LiDARs, dual wideangle/fisheye cameras, WT901\n"
    printf "  ${CYAN}6. arm_amr${RESET}              Manipulator AMR: dual LiDARs, inverted WT901, 6-DOF arm\n"
    printf "  ${CYAN}7. generic_diff_drive${RESET}   Generic differential-drive baseline model\n"
    printf "\n${BOLD}Accepted Aliases:${RESET} lead1, lead2, lead3, lifter, trolley, compact, arm, dual, generic\n"
}

list_worlds() {
    printf "${BOLD}Available Simulation Worlds:${RESET}\n\n"
    printf "  ${GREEN}Warehouses (Full Dynamic & Static):${RESET}\n"
    printf "    - ${CYAN}dynamic${RESET}     (warehouse/dynamic_logistics_warehouse.sdf) - 234 colliders + 7 walking workers\n"
    printf "    - ${CYAN}jetty${RESET}       (warehouse/jetty_warehouse_dynamic.sdf) - Distribution warehouse with pallet racks\n"
    printf "    - ${CYAN}warehouse${RESET}   (warehouse/warehouse.sdf) - Standard static logistics warehouse\n\n"
    printf "  ${GREEN}Rolltainer & Logistics Docking:${RESET}\n"
    printf "    - ${CYAN}pick${RESET}        (rolltainer/rolltainer_pick.sdf) - Rolltainer dock, under-cart alignment & pick\n"
    printf "    - ${CYAN}parked${RESET}      (rolltainer/rolltainer_parked_row.sdf) - Aisle with row of parked rolltainers\n\n"
    printf "  ${GREEN}Calibration & Basic Rooms:${RESET}\n"
    printf "    - ${CYAN}calib${RESET}       (basic/calibration_room.sdf) - Rectangular room with reference walls\n"
    printf "    - ${CYAN}corridor${RESET}    (basic/corridor_corner.sdf) - L-shaped corner corridor for turns\n"
}

# Resolve user alias to internal model stem
resolve_model() {
    local in_val
    in_val="$(echo "${1:-}" | tr '[:upper:]' '[:lower:]')"
    case "$in_val" in
        *lead*3*|*compact*3*)        echo "leadshine3_amr" ;;
        *lead*2*|*compact*2*)        echo "leadshine2_amr" ;;
        *lead*|*dual*|*tim*)         echo "dual_lidar_amr" ;;
        *lift*|*ula*|*vesc*)         echo "lifter_amr" ;;
        *trolley*|*cart*|*kt*)       echo "trolley_cart" ;;
        *arm*|*moon*|*manip*)        echo "arm_amr" ;;
        *generic*|*diff*)            echo "generic_diff_drive" ;;
        "")                          echo "" ;;
        *)                           echo "$1" ;;
    esac
}

# Resolve model to profile name for adapter launcher
model_to_profile() {
    local m="$1"
    case "$m" in
        lifter_amr)                  echo "ulamr_a600_vesc" ;;
        trolley_cart)                echo "kt_cart_oci" ;;
        dual_lidar_amr)              echo "leadshine1" ;;
        leadshine2_amr)              echo "leadshine2" ;;
        leadshine3_amr)              echo "leadshine3" ;;
        arm_amr)                     echo "mo""ons" ;;
        generic_diff_drive)          echo "gazebo_generic" ;;
        *)                           echo "$m" ;;
    esac
}

# Resolve short world alias to world SDF path
resolve_world() {
    local in_val
    in_val="$(echo "${1:-}" | tr '[:upper:]' '[:lower:]')"
    case "$in_val" in
        *dynamic*|*worker*)          echo "warehouse/dynamic_logistics_warehouse.sdf" ;;
        *jetty*|*rack*)              echo "warehouse/jetty_warehouse_dynamic.sdf" ;;
        *static*|*warehouse*)        echo "warehouse/warehouse.sdf" ;;
        *pick*|*dock*)               echo "rolltainer/rolltainer_pick.sdf" ;;
        *parked*|*row*)              echo "rolltainer/rolltainer_parked_row.sdf" ;;
        *calib*|*room*)              echo "basic/calibration_room.sdf" ;;
        *corridor*|*corner*)         echo "basic/corridor_corner.sdf" ;;
        *.sdf)                       echo "$1" ;;
        "")                          echo "" ;;
        *)                           echo "$1" ;;
    esac
}

# Parse CLI flags
while [[ $# -gt 0 ]]; do
    case "$1" in
        --help|-h)
            printf "${BOLD}Usage:${RESET} ./sim.sh [options]\n"
            printf "Intuitive 3D robot, fleet, and world simulator launcher with automatic GPU acceleration.\n\n"
            printf "${BOLD}Options:${RESET}\n"
            printf "  --robot <name>       Robot model or alias (e.g. lifter, trolley, compact, arm, dual)\n"
            printf "  --world <name>       World or alias (e.g. dynamic, jetty, warehouse, pick, calib)\n"
            printf "  --fleet <path>       Multi-robot fleet configuration (e.g. 2-cart or 3-cart convoy)\n"
            printf "  --port <N>           Web UI port (default: auto -> 9090, or next free port if 9090 is busy)\n"
            printf "  --sim-only           Launch standalone 3D Gazebo simulator without client app\n"
            printf "  --headless           Run simulator in background without opening 3D GUI window\n"
            printf "  --gpu cpu|nvidia     Force GPU renderer (default: auto -> NVIDIA if present)\n"
            printf "  --list-robots        Show all available 3D robot models and exit\n"
            printf "  --list-worlds        Show all available simulation worlds and exit\n"
            printf "  --dry-run            Validate configuration, print launch commands, and exit\n"
            printf "\nRunning ${BOLD}./sim.sh${RESET} with no arguments opens the interactive picker menu.\n"
            exit 0
            ;;
        --list-robots|--list-models)
            list_robots
            exit 0
            ;;
        --list-worlds)
            list_worlds
            exit 0
            ;;
        --robot|-r)
            ROBOT="$2"
            shift 2
            ;;
        --world|-w)
            WORLD="$2"
            shift 2
            ;;
        --fleet|-f)
            FLEET="$2"
            TARGET="fleet"
            shift 2
            ;;
        --port|-p)
            PORT="$2"
            shift 2
            ;;
        --sim-only)
            TARGET="standalone"
            shift
            ;;
        --headless)
            MODE="headless"
            shift
            ;;
        --gpu)
            GPU="$2"
            shift 2
            ;;
        --dry-run)
            EXTRA_ARGS+=(--dry-run)
            shift
            ;;
        *)
            EXTRA_ARGS+=("$1")
            shift
            ;;
    esac
done

# If no arguments provided, open interactive menu
if [ -z "$ROBOT" ] && [ -z "$WORLD" ] && [ -z "$FLEET" ] && [ ${#EXTRA_ARGS[@]} -eq 0 ]; then
    printf "${BOLD}====================================================${RESET}\n"
    printf "  ${GREEN}ROBOT-GZ-SIM: Interactive Simulation Launcher${RESET}\n"
    printf "${BOLD}====================================================${RESET}\n\n"

    printf "${BOLD}Select Simulation Type [Default: 1]:${RESET}\n"
    printf "  1) Single Robot + Web UI + 3D GUI Window\n"
    printf "  2) Multi-Robot Convoy (2 Trolley Carts in Dynamic Warehouse)\n"
    printf "  3) Multi-Robot Convoy (3 Trolley Carts in Dynamic Warehouse)\n"
    printf "  4) Mixed Warehouse Fleet (Lifter + Trolley + AMR)\n"
    printf "  5) Standalone 3D Simulator GUI Only (No client app)\n"
    read -r -p "Enter choice [1-5, default 1]: " MAIN_CHOICE

    case "${MAIN_CHOICE:-1}" in
        2)
            TARGET="fleet"
            FLEET="${SIM_DIR}/fleets/trolley_cart_convoy_2.fleet.yaml"
            ;;
        3)
            TARGET="fleet"
            FLEET="${SIM_DIR}/fleets/trolley_cart_convoy_3.fleet.yaml"
            ;;
        4)
            TARGET="fleet"
            FLEET="${SIM_DIR}/fleets/mixed_warehouse_fleet.fleet.yaml"
            ;;
        5)
            TARGET="standalone"
            MODE="gui"
            ;;
        *)
            TARGET="adapter"
            MODE="gui"
            ;;
    esac

    if [ "$TARGET" != "fleet" ]; then
        printf "\n${BOLD}Select 3D Robot Model [Default: 1]:${RESET}\n"
        printf "  1) Standard Dual-LiDAR AMR    (dual TiM571 LiDARs, Yost IMU)\n"
        printf "  2) Compact Opposite-LiDAR AMR (leadshine2_amr opposite-diagonal)\n"
        printf "  3) Compact Opposite-LiDAR AMR (leadshine3_amr opposite-diagonal)\n"
        printf "  4) Heavy Lifter & Pallet AMR  (dual LiDARs, D455 depth, CAN lift)\n"
        printf "  5) Logistics Trolley Cart     (dual LiDARs, dual cameras, trolley)\n"
        printf "  6) Manipulator Arm AMR        (dual LiDARs, inverted WT901, 6-DOF arm)\n"
        printf "  7) Generic Diff-Drive Rig     (baseline test model)\n"
        read -r -p "Enter choice [1-7, default 1]: " R_CHOICE
        case "${R_CHOICE:-1}" in
            1) ROBOT="dual_lidar_amr" ;;
            2) ROBOT="leadshine2_amr" ;;
            3) ROBOT="leadshine3_amr" ;;
            4) ROBOT="lifter_amr" ;;
            5) ROBOT="trolley_cart" ;;
            6) ROBOT="arm_amr" ;;
            7) ROBOT="generic_diff_drive" ;;
            *) ROBOT="$(resolve_model "$R_CHOICE")" ;;
        esac

        printf "\n${BOLD}Select Simulation World [Default: 1]:${RESET}\n"
        printf "  1) Dynamic Logistics Warehouse (234 colliders + 7 moving workers) [Recommended]\n"
        printf "  2) Jetty Distribution Center   (Pallet racks, DART 1 ms physics)\n"
        printf "  3) Static Logistics Warehouse  (Standard static warehouse)\n"
        printf "  4) Rolltainer Pick Station     (Docking station for cart pickup)\n"
        printf "  5) Calibration Room            (Basic clean room with boundary walls)\n"
        printf "  6) Corridor Corner             (L-shaped corner corridor)\n"
        read -r -p "Enter choice [1-6, default 1]: " W_CHOICE
        case "${W_CHOICE:-1}" in
            1) WORLD="warehouse/dynamic_logistics_warehouse.sdf" ;;
            2) WORLD="warehouse/jetty_warehouse_dynamic.sdf" ;;
            3) WORLD="warehouse/warehouse.sdf" ;;
            4) WORLD="rolltainer/rolltainer_pick.sdf" ;;
            5) WORLD="basic/calibration_room.sdf" ;;
            6) WORLD="basic/corridor_corner.sdf" ;;
            *) WORLD="$(resolve_world "$W_CHOICE")" ;;
        esac
    fi
fi

# Execute launch based on selected target
if [ "$TARGET" = "fleet" ]; then
    printf "\n${BOLD}>>> Launching Multi-Robot Fleet Simulation:${RESET}\n"
    printf "  ${CYAN}Fleet:${RESET} %s\n" "$FLEET"
    printf "  ${CYAN}GPU:${RESET}   %s\n\n" "$GPU"

    FLEET_ARGS=(
        "--fleet" "$FLEET"
        "--gpu" "$GPU"
        "--${MODE}"
    )
    [ ${#EXTRA_ARGS[@]} -eq 0 ] || FLEET_ARGS+=("${EXTRA_ARGS[@]}")
    exec bash "$FLEET_LAUNCHER" "${FLEET_ARGS[@]}"

elif [ "$TARGET" = "adapter" ] && [ -f "$ADAPTER_LAUNCHER" ]; then
    RES_MODEL="$(resolve_model "${ROBOT:-dual_lidar_amr}")"
    RES_PROFILE="$(model_to_profile "$RES_MODEL")"
    RES_WORLD="$(resolve_world "${WORLD:-warehouse/dynamic_logistics_warehouse.sdf}")"

    printf "\n${BOLD}>>> Launching Robot + Client Web UI:${RESET}\n"
    printf "  ${CYAN}Robot:${RESET}   %s (%s)\n" "$RES_MODEL" "$RES_PROFILE"
    printf "  ${CYAN}World:${RESET}   %s\n" "$RES_WORLD"
    printf "  ${CYAN}Mode:${RESET}    %s\n" "$MODE"
    printf "  ${CYAN}GPU:${RESET}     %s\n" "$GPU"
    [ -z "$PORT" ] || printf "  ${CYAN}Web Port:${RESET} %s\n" "$PORT"
    printf "\n"

    EXEC_ARGS=(
        "--robot" "$RES_PROFILE"
        "--world" "$RES_WORLD"
        "--gpu" "$GPU"
        "--${MODE}"
    )
    [ -z "$PORT" ] || EXEC_ARGS+=(--port "$PORT")
    [ ${#EXTRA_ARGS[@]} -eq 0 ] || EXEC_ARGS+=("${EXTRA_ARGS[@]}")
    exec bash "$ADAPTER_LAUNCHER" "${EXEC_ARGS[@]}"

else
    RES_MODEL="$(resolve_model "${ROBOT:-dual_lidar_amr}")"
    RES_WORLD="$(resolve_world "${WORLD:-warehouse/dynamic_logistics_warehouse.sdf}")"

    printf "\n${BOLD}>>> Launching Standalone 3D Simulator:${RESET}\n"
    printf "  ${CYAN}Robot:${RESET} %s\n" "$RES_MODEL"
    printf "  ${CYAN}World:${RESET} %s\n" "$RES_WORLD"
    printf "  ${CYAN}Mode:${RESET}  %s\n" "$MODE"
    printf "  ${CYAN}GPU:${RESET}   %s\n\n" "$GPU"

    EXEC_ARGS=(
        "--robot" "$RES_MODEL"
        "--world" "$RES_WORLD"
        "--gpu" "$GPU"
        "--${MODE}"
    )
    [ ${#EXTRA_ARGS[@]} -eq 0 ] || EXEC_ARGS+=("${EXTRA_ARGS[@]}")
    exec bash "$STANDALONE_LAUNCHER" "${EXEC_ARGS[@]}"
fi
