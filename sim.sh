#!/usr/bin/env bash
# Universal dynamic simulation launcher for Gazebo Sim, 3D robots, fleets, and worlds.
# Delegates to scripts/runtime/sim_launcher.py for automatic resource discovery.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 -B "${SCRIPT_DIR}/scripts/runtime/sim_launcher.py" "$@"
