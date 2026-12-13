#!/usr/bin/env bash
# Fail-closed validation and least-privilege Docker flag builder for host joystick passthrough
# (/dev/input/js*, /dev/input/event*, /dev/input/by-id/*, /dev/input/by-path/*) with USB hotplug.
# Sourced by launchers under set -euo pipefail.

JOYSTICK_DEFAULT_DEVICE="/dev/input/js0"
JOYSTICK_CGROUP_RULE="c 13:* rw"

# Allowlist only canonical Linux input device paths under /dev/input/.
# Rejects relative paths, path traversal, wildcards, /dev/uinput, block/TTY devices, and shell metachars.
validate_joystick_device_path() {
    local dev="$1"
    local caller="${2:-joystick_passthrough}"
    if [ -z "$dev" ]; then
        echo "[${caller}] REFUSED: joystick device path must not be empty" >&2
        return 2
    fi
    case "$dev" in
        *$'\n'*|*$'\r'*|*$'\t'*|*" "*)
            echo "[${caller}] REFUSED: invalid joystick device path '${dev}' (whitespace/control characters disallowed)" >&2
            return 2
            ;;
    esac
    if [[ "$dev" =~ ^/dev/input/(js|event)[0-9]+$ ]]; then
        return 0
    fi
    if [[ "$dev" =~ ^/dev/input/(by-id|by-path)/([A-Za-z0-9._:+-]+)$ ]]; then
        local leaf="${BASH_REMATCH[2]}"
        if [ "$leaf" != "." ] && [ "$leaf" != ".." ] && [[ "$leaf" != *..* ]]; then
            return 0
        fi
    fi
    echo "[${caller}] REFUSED: invalid joystick device path '${dev}' (allowed: /dev/input/js<N>, /dev/input/event<N>, /dev/input/by-id/<name>, or /dev/input/by-path/<name>)" >&2
    return 2
}

# Verify host /dev/input directory and (when present) ensure target resolves to a char major-13 input node.
validate_joystick_host_state() {
    local dev="$1"
    local dry_run="$2"
    local caller="${3:-joystick_passthrough}"
    if [ "$dry_run" -ne 0 ]; then
        return 0
    fi
    if [ ! -d /dev/input ]; then
        echo "[${caller}] REFUSED: host /dev/input directory is not present; cannot enable joystick passthrough" >&2
        return 2
    fi
    if [ -e "$dev" ] || [ -L "$dev" ]; then
        local resolved=""
        if ! resolved="$(realpath -e -- "$dev" 2>/dev/null)"; then
            echo "[${caller}] REFUSED: joystick device '${dev}' is a broken symlink or unreadable" >&2
            return 2
        fi
        if ! [[ "$resolved" =~ ^/dev/input/(js|event)[0-9]+$ ]]; then
            echo "[${caller}] REFUSED: joystick device '${dev}' resolves outside /dev/input/(js|event)<N> ('${resolved}')" >&2
            return 2
        fi
        if [ ! -c "$resolved" ]; then
            echo "[${caller}] REFUSED: joystick device '${dev}' ('${resolved}') is not a character device" >&2
            return 2
        fi
        local major_hex=""
        major_hex="$(stat -L -c '%t' "$resolved" 2>/dev/null | tr '[:upper:]' '[:lower:]' || true)"
        if [ "$major_hex" != "d" ]; then
            echo "[${caller}] REFUSED: joystick device '${dev}' ('${resolved}') has char major 0x${major_hex:-?} (required 0xd / 13 Linux input)" >&2
            return 2
        fi
    else
        echo "[${caller}] WARN: joystick device '${dev}' is not currently connected; hotplug/replug is armed via /dev/input + cgroup '${JOYSTICK_CGROUP_RULE}'" >&2
    fi
    return 0
}

# Resolve a positive non-zero numeric host GID for /dev/input access so container /etc/group mismatches
# cannot trigger EACCES under non-root --user. Never returns 0 (root).
resolve_joystick_input_gid() {
    local dev="${1:-$JOYSTICK_DEFAULT_DEVICE}"
    local gid=""
    if [ -n "${GAZEBO_SIM_INPUT_GID:-}" ]; then
        if [[ "${GAZEBO_SIM_INPUT_GID}" =~ ^[1-9][0-9]{0,9}$ ]] && [ "${GAZEBO_SIM_INPUT_GID}" -le 4294967295 ]; then
            printf '%s\n' "${GAZEBO_SIM_INPUT_GID}"
            return 0
        fi
        echo "[joystick_passthrough] WARN: ignoring invalid GAZEBO_SIM_INPUT_GID='${GAZEBO_SIM_INPUT_GID}' (expected numeric 1..4294967295)" >&2
    fi
    if [ -e "$dev" ]; then
        gid="$(stat -L -c '%g' "$dev" 2>/dev/null || true)"
        if [[ "$gid" =~ ^[1-9][0-9]*$ ]]; then
            printf '%s\n' "$gid"
            return 0
        fi
    fi
    gid="$(getent group input 2>/dev/null | awk -F: 'NR==1 {print $3}' || true)"
    if [[ "$gid" =~ ^[1-9][0-9]*$ ]]; then
        printf '%s\n' "$gid"
        return 0
    fi
    return 0
}

# Append least-privilege joystick hotplug flags to a named bash array (preserves --cap-drop ALL,
# --network=none, --security-opt no-new-privileges:true, and non-root --user).
append_joystick_docker_args() {
    local _arr_name="$1"
    local dev="$2"
    local input_gid=""
    input_gid="$(resolve_joystick_input_gid "$dev")"
    local -n _target_arr="$_arr_name"
    _target_arr+=(
        --device-cgroup-rule "$JOYSTICK_CGROUP_RULE"
        -v /dev/input:/dev/input:ro
    )
    if [[ "$input_gid" =~ ^[1-9][0-9]*$ ]]; then
        _target_arr+=(--group-add "$input_gid")
    fi
    _target_arr+=(
        -e "GAZEBO_SIM_JOYSTICK_ENABLED=1"
        -e "GAZEBO_SIM_JOYSTICK_DEVICE=${dev}"
    )
}
