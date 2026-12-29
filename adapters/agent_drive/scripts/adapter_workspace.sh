# Shared standalone + nested workspace resolver for adapters/agent_drive/scripts/ (sourced only).
# Resolves SIM_DIR unconditionally from SCRIPT_DIR/../../.. and resolves AGENT_DRIVE_ROOT with
# deterministic precedence: explicit --agent-drive-root -> AGENT_DRIVE_ROOT env -> nested parent
# (SIM_DIR/../.. when parent dir is 'sim') -> sibling (SIM_DIR/../agent_drive) -> empty.

adapter_is_agent_drive_root() {
    local cand="${1:-}"
    [ -n "$cand" ] && [ -d "$cand" ] && {
        { [ -f "${cand}/CMakeLists.txt" ] && [ -d "${cand}/app" ]; } ||
        { [ -d "${cand}/config" ] && [ -f "${cand}/GIT_SHA.txt" ]; }
    }
}

adapter_resolve_workspace() {
    local explicit_root="${1:-}"
    local caller="${2:-adapter}"
    local base_dir="${SCRIPT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"

    if [ ! -d "${base_dir}/../../.." ]; then
        echo "[${caller}] REFUSED: cannot derive robot-gz-sim root from '${base_dir}'" >&2
        return 2
    fi
    SIM_DIR="$(cd "${base_dir}/../../.." && pwd)"
    if [ ! -d "${SIM_DIR}/models" ] || [ ! -f "${SIM_DIR}/scripts/run_gazebo_sim.sh" ]; then
        echo "[${caller}] REFUSED: invalid robot-gz-sim checkout at '${SIM_DIR}' (missing models/ or scripts/run_gazebo_sim.sh)" >&2
        return 2
    fi
    GAZEBO_DIR="${SIM_DIR}/adapters/agent_drive"
    SIM_SCRIPTS="${SIM_DIR}/scripts"

    local resolved=""
    if [ -n "$explicit_root" ]; then
        if ! adapter_is_agent_drive_root "$explicit_root"; then
            echo "[${caller}] REFUSED: --agent-drive-root '${explicit_root}' is not a valid agent_drive checkout (missing CMakeLists.txt or app/)" >&2
            return 2
        fi
        resolved="$(cd "$explicit_root" && pwd)"
    elif [ -n "${AGENT_DRIVE_ROOT:-}" ]; then
        if ! adapter_is_agent_drive_root "${AGENT_DRIVE_ROOT}"; then
            echo "[${caller}] REFUSED: AGENT_DRIVE_ROOT='${AGENT_DRIVE_ROOT}' is not a valid agent_drive checkout (missing CMakeLists.txt or app/)" >&2
            return 2
        fi
        resolved="$(cd "${AGENT_DRIVE_ROOT}" && pwd)"
    elif [ "$(basename "$(dirname "$SIM_DIR")")" = "sim" ] && adapter_is_agent_drive_root "${SIM_DIR}/../.."; then
        resolved="$(cd "${SIM_DIR}/../.." && pwd)"
    elif adapter_is_agent_drive_root "${SIM_DIR}/../agent_drive"; then
        resolved="$(cd "${SIM_DIR}/../agent_drive" && pwd)"
    fi

    AGENT_DRIVE_ROOT="$resolved"
    REPO_ROOT="$resolved"
    return 0
}

adapter_require_agent_drive_root() {
    local caller="${1:-adapter}"
    if [ -z "${AGENT_DRIVE_ROOT:-}" ]; then
        echo "[${caller}] REFUSED: could not locate an agent_drive checkout (checked nested parent and sibling ../agent_drive). Pass --agent-drive-root <path> or set AGENT_DRIVE_ROOT=<path>." >&2
        return 2
    fi
    return 0
}
