#!/usr/bin/env bash
# Multi-host GPU preflight for Gazebo Jetty simulator (zero host modifications).
# Default is CPU (no GPU use unless caller opts in with --gpu nvidia or --gpu auto).
# Checks nvidia-smi / NVML health, foreign-user GPU compute & graphics processes, EGL vendor JSON,
# NVIDIA container toolkit, and (optionally) in-container surfaceless EGL renderer (--pull=never).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CHECKS_DIR="$(cd "${SCRIPT_DIR}/../checks" && pwd)"

GPU_MODE="cpu"
GPU_SET=0
IMAGE=""
CHECK_CONTAINER_EGL=0
PRINT_ENV=0
DIAGNOSE_MODE=0
DIAGNOSE_ERROR=""
PROBE_ID=""
SIGNAL_RC=0

on_sigint() {
    SIGNAL_RC=130
    exit 130
}

on_sigterm() {
    SIGNAL_RC=143
    exit 143
}

cleanup_probe() {
    local rc=$?
    trap - EXIT INT TERM
    if [ "$SIGNAL_RC" -ne 0 ]; then
        rc="$SIGNAL_RC"
    fi
    if [ -n "$PROBE_ID" ]; then
        local cid
        while IFS= read -r cid; do
            [ -n "$cid" ] && docker rm -f "$cid" >/dev/null 2>&1 || true
        done < <(docker ps -a -q --no-trunc --filter "label=gazebo_sim_probe_id=${PROBE_ID}" 2>/dev/null || true)
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap cleanup_probe EXIT

usage() {
    cat <<'EOF'
Usage: sim_gpu_preflight.sh [--gpu cpu|nvidia|auto] [--image <tag>] [--check-container-egl] [--print-env] [--diagnose-error <text>]
EOF
}

find_cdi_file_referencing() {
    local needle="$1"
    [ -n "$needle" ] || return 1
    local cdi_list="${SIM_GPU_CDI_FILES:-/var/run/cdi/nvidia.yaml:/etc/cdi/nvidia.yaml}"
    local -a paths=()
    local path
    IFS=':' read -r -a paths <<<"$cdi_list"
    for path in "${paths[@]}"; do
        if [ -n "$path" ] && [ -f "$path" ] && [ -r "$path" ] && grep -Fq -- "$needle" "$path" 2>/dev/null; then
            printf '%s\n' "$path"
            return 0
        fi
    done
    return 1
}

read_nvidia_toolkit_mode() {
    local cfg="${SIM_GPU_NCTK_CONFIG:-/etc/nvidia-container-runtime/config.toml}"
    [ -f "$cfg" ] && [ -r "$cfg" ] || return 1
    sed -nE 's/^[[:space:]]*mode[[:space:]]*=[[:space:]]*"([^"]+)".*/\1/p' "$cfg" | sed -n '1,1p'
}

diagnose_gpu_start_failure() {
    local err_text
    err_text="$(printf '%s' "$1" | tr '\r\n' '  ' | sed 's/  */ /g; s/^ //; s/ $//')"
    local persist_sock="${SIM_GPU_PERSISTENCED_SOCKET:-/run/nvidia-persistenced/socket}"
    local stale_cdi="" missing_path="" nctk_mode="" mode_note="" detail=""
    nctk_mode="$(read_nvidia_toolkit_mode || true)"
    if [ "$nctk_mode" = "cdi" ]; then
        mode_note=" (nvidia-container-runtime mode=cdi requires the CDI spec)"
    elif [ -n "$nctk_mode" ]; then
        mode_note=" (nvidia-container-runtime mode=${nctk_mode})"
    fi

    if grep -Fq -- "$persist_sock" <<<"$err_text" \
        || grep -qi 'nvidia-persistenced/socket' <<<"$err_text"; then
        stale_cdi="$(find_cdi_file_referencing "$persist_sock" || find_cdi_file_referencing "nvidia-persistenced/socket" || true)"
        if [ ! -S "$persist_sock" ]; then
            if [ -n "$stale_cdi" ]; then
                printf 'missing %s (checked: socket absent) referenced by stale CDI file %s%s; restart nvidia-persistenced (user step) or run with --gpu cpu\n' \
                    "$persist_sock" "$stale_cdi" "$mode_note"
            else
                printf 'missing %s (checked: socket absent)%s; restart nvidia-persistenced (user step) or run with --gpu cpu\n' \
                    "$persist_sock" "$mode_note"
            fi
        elif [ -n "$stale_cdi" ]; then
            printf 'failed to mount %s (socket exists on host) referenced by CDI file %s%s; check permissions or run with --gpu cpu\n' \
                "$persist_sock" "$stale_cdi" "$mode_note"
        else
            printf 'failed to mount %s (socket exists on host)%s; check permissions or run with --gpu cpu\n' \
                "$persist_sock" "$mode_note"
        fi
        return 0
    fi

    if grep -qiE 'failed to fulfil mount request|mount.*no such file or directory' <<<"$err_text"; then
        missing_path="$(sed -nE 's/.*(open|l?stat|stat failed:) ([^:[:space:]]+): no such file or directory.*/\2/Ip' <<<"$err_text" | sed -n '1,1p')"
        if [ -n "$missing_path" ]; then
            stale_cdi="$(find_cdi_file_referencing "$missing_path" || true)"
            if [ -n "$stale_cdi" ]; then
                printf 'missing host mount %s referenced by stale CDI file %s%s; regenerate host CDI spec (user step) or run with --gpu cpu\n' \
                    "$missing_path" "$stale_cdi" "$mode_note"
                return 0
            fi
            printf 'missing host mount %s (see docker error)\n' "$missing_path"
            return 0
        fi
        printf 'GPU container start failed (see docker error)\n'
        return 0
    fi

    if grep -qiE 'libnvidia-ml[^[:space:]:]*.*(cannot open shared object|no such file|not found)' <<<"$err_text"; then
        detail="$(grep -oiE 'libnvidia-ml[^[:space:]:]*' <<<"$err_text" | sed -n '1,1p' || true)"
        printf 'missing %s inside container (NVIDIA libraries not injected); check NVIDIA Container Toolkit or run with --gpu cpu\n' \
            "${detail:-libnvidia-ml}"
    elif grep -qiE 'version mismatch|failed to initialize nvml' <<<"$err_text"; then
        detail="$(grep -oiE '(driver/library version mismatch|version mismatch|failed to initialize nvml[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf 'host NVIDIA driver/NVML failure (%s); verify host driver or run with --gpu cpu\n' \
            "${detail:-NVML error}"
    elif grep -qiE 'eglInitialize failed|EGL_NOT_INITIALIZED|libEGL_nvidia|cannot open shared object' <<<"$err_text"; then
        detail="$(grep -oiE '(eglInitialize failed|EGL_NOT_INITIALIZED|libEGL_nvidia[^[:space:]:]*|[^[:space:]:]*\.so[^[:space:]:]*: cannot open shared object[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf 'NVIDIA GLVND/EGL libraries unavailable in container (%s); check NVIDIA Container Toolkit or run with --gpu cpu\n' \
            "${detail:-EGL init failed}"
    elif grep -qiE 'unable to find image|no such image|pull access denied' <<<"$err_text"; then
        printf "local simulator image '%s' not found (--pull=never); build or load the image first\n" "${IMAGE:-unknown}"
    elif grep -qiE 'unknown or invalid runtime name|could not select device driver|nvidia-container-runtime.*(not found|no such file|executable file not found)' <<<"$err_text"; then
        detail="$(grep -oiE '(unknown or invalid runtime name: [^;]*|could not select device driver[^;]*|nvidia-container-runtime[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf "NVIDIA Container Toolkit runtime 'nvidia' unavailable in Docker (%s)%s; check Docker daemon config or run with --gpu cpu\n" \
            "${detail:-runtime unavailable}" "$mode_note"
    else
        printf 'GPU container start failed (see docker error)\n'
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --gpu)
            if [ $# -lt 2 ]; then
                echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2
                usage >&2
                exit 2
            fi
            GPU_MODE="$2"
            GPU_SET=1
            shift 2
            ;;
        --image)
            if [ $# -lt 2 ]; then
                echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2
                usage >&2
                exit 2
            fi
            IMAGE="$2"
            shift 2
            ;;
        --check-container-egl)
            CHECK_CONTAINER_EGL=1
            shift
            ;;
        --print-env)
            PRINT_ENV=1
            shift
            ;;
        --diagnose-error)
            if [ $# -lt 2 ]; then
                echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2
                usage >&2
                exit 2
            fi
            DIAGNOSE_MODE=1
            DIAGNOSE_ERROR="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[sim_gpu_preflight] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ "$DIAGNOSE_MODE" = "1" ]; then
    if [ "$GPU_SET" = "1" ] || [ "$CHECK_CONTAINER_EGL" = "1" ] || [ "$PRINT_ENV" = "1" ]; then
        echo "[sim_gpu_preflight] REFUSED: --diagnose-error cannot be combined with --gpu, --check-container-egl, or --print-env" >&2
        exit 2
    fi
    diagnose_gpu_start_failure "$DIAGNOSE_ERROR"
    exit 0
fi

case "$GPU_MODE" in
    auto|nvidia|cpu) ;;
    *)
        echo "[sim_gpu_preflight] REFUSED: --gpu must be cpu, nvidia, or auto (got '${GPU_MODE}')" >&2
        exit 2
        ;;
esac

emit_cpu_result() {
    local reason="$1"
    local detail="${2:-}"
    detail="$(printf '%s' "$detail" | tr '\r\n' '  ' | sed -e 's/[[:space:]]\+/ /g' -e 's/^ //;s/ $//')"
    if [ "$PRINT_ENV" = "1" ]; then
        echo "RESOLVED_GPU=cpu"
        echo "GPU_RENDERER=llvmpipe"
        if [ -n "$detail" ]; then
            echo "GPU_REASON=${reason} (${detail})"
        else
            echo "GPU_REASON=${reason}"
        fi
    else
        if [ -n "$detail" ]; then
            echo "GPU_PREFLIGHT: PASS mode=cpu renderer=llvmpipe reason=${reason} detail=\"${detail}\""
        else
            echo "GPU_PREFLIGHT: PASS mode=cpu renderer=llvmpipe reason=${reason}"
        fi
    fi
}

if [ "$GPU_MODE" = "cpu" ]; then
    emit_cpu_result "explicit_cpu"
    exit 0
fi

# Check 1: nvidia-smi health (catches NVML driver/library mismatch immediately).
NVSMI_OK=0
NVSMI_OUT=""
if command -v nvidia-smi >/dev/null 2>&1; then
    set +e
    NVSMI_OUT="$(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>&1)"
    NVSMI_RC=$?
    set -e
    if [ "$NVSMI_RC" -eq 0 ] && [ -n "$NVSMI_OUT" ]; then
        NVSMI_OK=1
    fi
else
    NVSMI_OUT="nvidia-smi not found on host"
fi

if [ "$NVSMI_OK" -ne 1 ]; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: --gpu nvidia requested but nvidia-smi failed: ${NVSMI_OUT}" >&2
        echo "SIM_FAIL[GPU_GATE]: --gpu nvidia requested but nvidia-smi failed: ${NVSMI_OUT}" >&2
        if grep -qi "version mismatch" <<<"$NVSMI_OUT"; then
            echo "[sim_gpu_preflight] ACTION: host kernel/user NVIDIA NVML mismatch detected; reboot host (user step) or run with --gpu cpu / --gpu auto" >&2
        else
            echo "[sim_gpu_preflight] ACTION: verify NVIDIA driver on host (zero host changes by launcher) or run with --gpu cpu" >&2
        fi
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): nvidia-smi unavailable (${NVSMI_OUT})" >&2
    emit_cpu_result "nvidia_smi_unavailable" "${NVSMI_OUT}"
    exit 0
fi

# Check 1b: Fail-closed GPU process audit via `nvidia-smi -q -x` (compute + graphics processes).
# Empty <processes/> passes; failed query, N/A/malformed XML, unreadable /proc/<pid>, or any
# foreign-UID process (C, G, or C+G) is refused. Same-UID processes (e.g. desktop display) pass.
set +e
GPU_PROC_OUT="$(python3 -B "${CHECKS_DIR}/check_gpu_processes.py" 2>&1)"
GPU_PROC_RC=$?
set -e
if [ "$GPU_PROC_RC" -eq 2 ]; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: GPU process query (nvidia-smi -q -x) failed: ${GPU_PROC_OUT}" >&2
        echo "SIM_FAIL[GPU_GATE]: GPU process query failed: ${GPU_PROC_OUT}" >&2
        echo "[sim_gpu_preflight] ACTION: fix nvidia-smi query on host or run with --gpu cpu" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): GPU process query failed (${GPU_PROC_OUT})" >&2
    emit_cpu_result "gpu_process_query_failed" "${GPU_PROC_OUT}"
    exit 0
elif [ "$GPU_PROC_RC" -ne 0 ]; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: GPU holds a foreign or unreadable process: ${GPU_PROC_OUT}" >&2
        echo "SIM_FAIL[GPU_GATE]: GPU holds a foreign or unreadable process: ${GPU_PROC_OUT}" >&2
        echo "[sim_gpu_preflight] ACTION: use --gpu cpu or run on a host whose GPU is not held by another workload" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): GPU holds a foreign or unreadable process (${GPU_PROC_OUT})" >&2
    emit_cpu_result "gpu_busy_or_unreadable_process" "${GPU_PROC_OUT}"
    exit 0
fi

# Check 2: Host EGL vendor JSON for GLVND.
EGL_NVIDIA_JSON="${SIM_GPU_EGL_VENDOR_JSON:-/usr/share/glvnd/egl_vendor.d/10_nvidia.json}"
if [ ! -f "$EGL_NVIDIA_JSON" ]; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: missing host EGL vendor file '${EGL_NVIDIA_JSON}' (install is a user step; zero host changes)" >&2
        echo "SIM_FAIL[GPU_GATE]: missing host EGL vendor file '${EGL_NVIDIA_JSON}'" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): missing ${EGL_NVIDIA_JSON}" >&2
    emit_cpu_result "missing_egl_vendor_json"
    exit 0
fi

# Check 3: NVIDIA Container Toolkit registered in Docker daemon.
set +e
DOCKER_RUNTIMES="$(docker info --format '{{range $k, $v := .Runtimes}}{{$k}} {{end}}' 2>&1)"
DOCKER_INFO_RC=$?
set -e
if [ "$DOCKER_INFO_RC" -ne 0 ]; then
    DOCKER_RUNTIMES="$(printf '%s' "$DOCKER_RUNTIMES" | tr '\r\n' '  ' | sed 's/  */ /g; s/^ //; s/ $//')"
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: docker daemon unreachable (${DOCKER_RUNTIMES:-docker info failed})" >&2
        echo "SIM_FAIL[GPU_GATE]: docker daemon unreachable" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): docker daemon unreachable (${DOCKER_RUNTIMES:-docker info failed})" >&2
    emit_cpu_result "docker_daemon_unreachable" "${DOCKER_RUNTIMES}"
    exit 0
fi
if ! grep -qw "nvidia" <<<"$DOCKER_RUNTIMES"; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: NVIDIA Container Toolkit runtime 'nvidia' missing in docker info (found: '${DOCKER_RUNTIMES}')" >&2
        echo "SIM_FAIL[GPU_GATE]: NVIDIA Container Toolkit runtime 'nvidia' missing in docker info" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): docker nvidia runtime absent" >&2
    emit_cpu_result "missing_nvidia_container_toolkit"
    exit 0
fi

ACTIVE_RENDERER="$(printf '%s\n' "$NVSMI_OUT" | sed -n '1,1p')"

# Check 4: In-container surfaceless EGL renderer query under DISPLAY="" when requested.
if [ "$CHECK_CONTAINER_EGL" = "1" ]; then
    if [ -z "$IMAGE" ]; then
        echo "[sim_gpu_preflight] REFUSED: --check-container-egl requires --image <tag>" >&2
        exit 2
    fi
    PROBE_ID="${$}_$(date +%s%N)"
    set +e
    EGL_OUT="$(docker run --rm --pull=never --network=none --runtime=nvidia \
        --label "gazebo_sim_probe_id=${PROBE_ID}" \
        --security-opt no-new-privileges:true --cap-drop ALL \
        -e DISPLAY= \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
        -e __NV_PRIME_RENDER_OFFLOAD=1 \
        -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
        -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
        -e OGRE_RTT_MODE=Copy \
        "$IMAGE" \
        bash -c 'eglinfo -B -p surfaceless 2>&1 || eglinfo -B 2>&1' 2>&1)"
    EGL_RC=$?
    set -e
    PROBE_ID=""
    RENDERER_LINE="$(grep -E 'OpenGL core profile renderer:|OpenGL compatibility profile renderer:|OpenGL ES profile renderer:|EGL vendor string:' <<<"$EGL_OUT" || true)"
    if [ "$EGL_RC" -ne 0 ] || [ -z "$RENDERER_LINE" ]; then
        REFUSAL_CAUSE="$(diagnose_gpu_start_failure "$EGL_OUT")"
        if [ "$GPU_MODE" = "auto" ]; then
            echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): container EGL probe failed (${REFUSAL_CAUSE})" >&2
            emit_cpu_result "container_egl_failed" "${REFUSAL_CAUSE}"
            exit 0
        fi
        echo "[sim_gpu_preflight] REFUSED: ${REFUSAL_CAUSE}" >&2
        echo "[sim_gpu_preflight] DOCKER_ERROR: ${EGL_OUT}" >&2
        echo "SIM_FAIL[GPU_GATE]: ${REFUSAL_CAUSE}" >&2
        exit 1
    fi
    if grep -qiE 'llvmpipe|softpipe|Intel' <<<"$RENDERER_LINE"; then
        if [ "$GPU_MODE" = "auto" ]; then
            echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): active in-container EGL renderer is non-NVIDIA (${RENDERER_LINE})" >&2
            emit_cpu_result "container_egl_non_nvidia" "${RENDERER_LINE}"
            exit 0
        fi
        echo "[sim_gpu_preflight] REFUSED: active in-container EGL renderer is non-NVIDIA (software/Intel): ${RENDERER_LINE}" >&2
        echo "SIM_FAIL[GPU_GATE]: active in-container EGL renderer is non-NVIDIA: ${RENDERER_LINE}" >&2
        exit 1
    fi
    if ! grep -qi 'NVIDIA' <<<"$RENDERER_LINE"; then
        if [ "$GPU_MODE" = "auto" ]; then
            echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): active in-container EGL renderer is not NVIDIA" >&2
            emit_cpu_result "container_egl_non_nvidia" "${RENDERER_LINE:-no NVIDIA EGL string}"
            exit 0
        fi
        echo "[sim_gpu_preflight] REFUSED: active in-container EGL renderer is not NVIDIA: ${EGL_OUT}" >&2
        echo "SIM_FAIL[GPU_GATE]: active in-container EGL renderer is not NVIDIA" >&2
        exit 1
    fi
    FIRST_RENDERER="$(grep -i 'NVIDIA' <<<"$RENDERER_LINE" | sed -n '1,1p')"
    ACTIVE_RENDERER="${FIRST_RENDERER}"
fi

if [ "$PRINT_ENV" = "1" ]; then
    echo "RESOLVED_GPU=nvidia"
    echo "GPU_RENDERER=${ACTIVE_RENDERER}"
    echo "GPU_REASON=ok"
    echo "__NV_PRIME_RENDER_OFFLOAD=1"
    echo "__GLX_VENDOR_LIBRARY_NAME=nvidia"
    echo "__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    echo "OGRE_RTT_MODE=Copy"
else
    NCTK_MODE="$(read_nvidia_toolkit_mode || true)"
    TOOLKIT_SUFFIX=""
    [ -n "$NCTK_MODE" ] && TOOLKIT_SUFFIX=" toolkit_mode=${NCTK_MODE}"
    echo "GPU_PREFLIGHT: PASS mode=nvidia renderer=\"${ACTIVE_RENDERER}\" host_gpu=\"$(printf '%s\n' "$NVSMI_OUT" | sed -n '1,1p')\"${TOOLKIT_SUFFIX}"
fi
