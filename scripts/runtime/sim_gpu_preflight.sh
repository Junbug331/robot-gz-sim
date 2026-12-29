#!/usr/bin/env bash
# Multi-host GPU preflight for Gazebo Jetty simulator (zero host modifications).
# Supports official Docker --gpus all (NVIDIA Container Toolkit / CDI) and --runtime=nvidia
# with automatic detection/fallback, plus in-container surfaceless EGL and OGRE2 checks.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CHECKS_DIR="$(cd "${SCRIPT_DIR}/../checks" && pwd)"

GPU_MODE="cpu"
GPU_SET=0
GPU_RUNTIME_MODE="${GAZEBO_SIM_DOCKER_GPU_MODE:-auto}"
IMAGE=""
CHECK_CONTAINER_EGL=0
CHECK_OGRE2=0
PRINT_ENV=0
DIAGNOSE_MODE=0
DIAGNOSE_ERROR=""
PROBE_ID=""
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }

cleanup_probe() {
    local rc=$?
    trap - EXIT INT TERM
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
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
Usage: sim_gpu_preflight.sh [--gpu cpu|nvidia|auto] [--gpu-runtime auto|gpus|runtime] [--image <tag>] [--check-container-egl] [--check-ogre2] [--print-env] [--diagnose-error <text>]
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

has_cdi_nvidia_spec() {
    local cdi_list="${SIM_GPU_CDI_FILES:-/var/run/cdi/nvidia.yaml:/etc/cdi/nvidia.yaml}"
    local -a paths=()
    local path
    IFS=':' read -r -a paths <<<"$cdi_list"
    for path in "${paths[@]}"; do
        [ -n "$path" ] && [ -f "$path" ] && [ -r "$path" ] && return 0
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

    if grep -Fq -- "$persist_sock" <<<"$err_text" || grep -qi 'nvidia-persistenced/socket' <<<"$err_text"; then
        stale_cdi="$(find_cdi_file_referencing "$persist_sock" || find_cdi_file_referencing "nvidia-persistenced/socket" || true)"
        if [ ! -S "$persist_sock" ]; then
            if [ -n "$stale_cdi" ]; then
                printf 'missing %s (checked: socket absent) referenced by stale CDI file %s%s; restart nvidia-persistenced (user step) or run with --gpu cpu\n' "$persist_sock" "$stale_cdi" "$mode_note"
            else
                printf 'missing %s (checked: socket absent)%s; restart nvidia-persistenced (user step) or run with --gpu cpu\n' "$persist_sock" "$mode_note"
            fi
        elif [ -n "$stale_cdi" ]; then
            printf 'failed to mount %s (socket exists on host) referenced by CDI file %s%s; check permissions or run with --gpu cpu\n' "$persist_sock" "$stale_cdi" "$mode_note"
        else
            printf 'failed to mount %s (socket exists on host)%s; check permissions or run with --gpu cpu\n' "$persist_sock" "$mode_note"
        fi
        return 0
    fi

    if grep -qiE 'failed to fulfil mount request|mount.*no such file or directory' <<<"$err_text"; then
        missing_path="$(sed -nE 's/.*(open|l?stat|stat failed:) ([^:[:space:]]+): no such file or directory.*/\2/Ip' <<<"$err_text" | sed -n '1,1p')"
        if [ -n "$missing_path" ]; then
            stale_cdi="$(find_cdi_file_referencing "$missing_path" || true)"
            if [ -n "$stale_cdi" ]; then
                printf 'missing host mount %s referenced by stale CDI file %s%s; regenerate host CDI spec (user step) or run with --gpu cpu\n' "$missing_path" "$stale_cdi" "$mode_note"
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
        printf 'missing %s inside container (NVIDIA libraries not injected); check NVIDIA Container Toolkit or run with --gpu cpu\n' "${detail:-libnvidia-ml}"
    elif grep -qiE 'version mismatch|failed to initialize nvml' <<<"$err_text"; then
        detail="$(grep -oiE '(driver/library version mismatch|version mismatch|failed to initialize nvml[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf 'host NVIDIA driver/NVML failure (%s); verify host driver or run with --gpu cpu\n' "${detail:-NVML error}"
    elif grep -qiE 'eglInitialize failed|EGL_NOT_INITIALIZED|libEGL_nvidia|cannot open shared object' <<<"$err_text"; then
        detail="$(grep -oiE '(eglInitialize failed|EGL_NOT_INITIALIZED|libEGL_nvidia[^[:space:]:]*|[^[:space:]:]*\.so[^[:space:]:]*: cannot open shared object[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf 'NVIDIA GLVND/EGL libraries unavailable in container (%s); check NVIDIA Container Toolkit or run with --gpu cpu\n' "${detail:-EGL init failed}"
    elif grep -qiE 'unable to find image|no such image|pull access denied' <<<"$err_text"; then
        printf "local simulator image '%s' not found (--pull=never); build or load the image first\n" "${IMAGE:-unknown}"
    elif grep -qiE 'unknown or invalid runtime name|could not select device driver|nvidia-container-runtime.*(not found|no such file|executable file not found)' <<<"$err_text"; then
        detail="$(grep -oiE '(unknown or invalid runtime name: [^;]*|could not select device driver[^;]*|nvidia-container-runtime[^;]*)' <<<"$err_text" | sed -n '1,1p' || true)"
        printf "NVIDIA Container Toolkit runtime 'nvidia' unavailable in Docker (%s)%s; check Docker daemon config or run with --gpu cpu\n" "${detail:-runtime unavailable}" "$mode_note"
    else
        printf 'GPU container start failed (see docker error)\n'
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --gpu)
            [ $# -ge 2 ] || { echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2; usage >&2; exit 2; }
            GPU_MODE="$2"; GPU_SET=1; shift 2 ;;
        --gpu-runtime)
            [ $# -ge 2 ] || { echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2; usage >&2; exit 2; }
            GPU_RUNTIME_MODE="${2,,}"; shift 2 ;;
        --image)
            [ $# -ge 2 ] || { echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2; usage >&2; exit 2; }
            IMAGE="$2"; shift 2 ;;
        --check-container-egl) CHECK_CONTAINER_EGL=1; shift ;;
        --check-ogre2) CHECK_OGRE2=1; CHECK_CONTAINER_EGL=1; shift ;;
        --print-env) PRINT_ENV=1; shift ;;
        --diagnose-error)
            [ $# -ge 2 ] || { echo "[sim_gpu_preflight] REFUSED: $1 requires an argument" >&2; usage >&2; exit 2; }
            DIAGNOSE_MODE=1; DIAGNOSE_ERROR="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[sim_gpu_preflight] REFUSED: unknown option '$1'" >&2; usage >&2; exit 2 ;;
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
    *) echo "[sim_gpu_preflight] REFUSED: --gpu must be cpu, nvidia, or auto (got '${GPU_MODE}')" >&2; exit 2 ;;
esac
case "$GPU_RUNTIME_MODE" in
    auto|gpus|runtime) ;;
    *) echo "[sim_gpu_preflight] REFUSED: --gpu-runtime must be auto, gpus, or runtime (got '${GPU_RUNTIME_MODE}')" >&2; exit 2 ;;
esac

emit_cpu_result() {
    local reason="$1" detail="${2:-}"
    detail="$(printf '%s' "$detail" | tr '\r\n' '  ' | sed -e 's/[[:space:]]\+/ /g' -e 's/^ //;s/ $//')"
    if [ "$PRINT_ENV" = "1" ]; then
        printf 'RESOLVED_GPU=cpu\nGPU_RENDERER=llvmpipe\nGPU_DOCKER_MODE=none\nOGRE2_READY=0\n'
        if [ -n "$detail" ]; then echo "GPU_REASON=${reason} (${detail})"; else echo "GPU_REASON=${reason}"; fi
    elif [ -n "$detail" ]; then
        echo "GPU_PREFLIGHT: PASS mode=cpu renderer=llvmpipe reason=${reason} detail=\"${detail}\""
    else
        echo "GPU_PREFLIGHT: PASS mode=cpu renderer=llvmpipe reason=${reason}"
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
    if [ "$NVSMI_RC" -eq 0 ] && [ -n "$NVSMI_OUT" ]; then NVSMI_OK=1; fi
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

# Check 1b: Fail-closed GPU process audit via nvidia-smi -q -x (compute + graphics processes).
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
ACCEPTED_GREETER_PROCS=""
if [[ "$GPU_PROC_OUT" == *"accepted_greeter_processes="* ]]; then
    ACCEPTED_GREETER_PROCS="${GPU_PROC_OUT#*accepted_greeter_processes=}"
    echo "[sim_gpu_preflight] INFO: accepted display-manager greeter GPU process(es): ${ACCEPTED_GREETER_PROCS}" >&2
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

# Check 3: Docker daemon & NVIDIA Container Toolkit (--runtime=nvidia and/or official --gpus all / CDI).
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

HAS_NVIDIA_RUNTIME=0
if grep -qw "nvidia" <<<"$DOCKER_RUNTIMES"; then HAS_NVIDIA_RUNTIME=1; fi
HAS_GPUS_TOOLKIT=0
if [ "$HAS_NVIDIA_RUNTIME" -eq 1 ] || has_cdi_nvidia_spec || command -v nvidia-container-cli >/dev/null 2>&1 || command -v nvidia-ctk >/dev/null 2>&1; then
    HAS_GPUS_TOOLKIT=1
fi

GPU_DOCKER_MODE=""
FALLBACK_GPU_DOCKER_MODE=""
if [ "$GPU_RUNTIME_MODE" = "gpus" ]; then
    if [ "$HAS_GPUS_TOOLKIT" -eq 1 ]; then
        GPU_DOCKER_MODE="gpus"
        if [ "$HAS_NVIDIA_RUNTIME" -eq 1 ]; then FALLBACK_GPU_DOCKER_MODE="runtime"; fi
    fi
elif [ "$GPU_RUNTIME_MODE" = "runtime" ]; then
    if [ "$HAS_NVIDIA_RUNTIME" -eq 1 ]; then GPU_DOCKER_MODE="runtime"; fi
else
    if [ "$HAS_NVIDIA_RUNTIME" -eq 1 ]; then
        GPU_DOCKER_MODE="runtime"
        FALLBACK_GPU_DOCKER_MODE="gpus"
    elif [ "$HAS_GPUS_TOOLKIT" -eq 1 ]; then
        GPU_DOCKER_MODE="gpus"
    fi
fi

if [ -z "$GPU_DOCKER_MODE" ]; then
    if [ "$GPU_MODE" = "nvidia" ]; then
        echo "[sim_gpu_preflight] REFUSED: NVIDIA Container Toolkit unavailable in Docker (runtimes: '${DOCKER_RUNTIMES}'; neither --runtime=nvidia nor --gpus all/CDI detected)" >&2
        echo "SIM_FAIL[GPU_GATE]: NVIDIA Container Toolkit unavailable in Docker" >&2
        exit 1
    fi
    echo "[sim_gpu_preflight] INFO: falling back to CPU (llvmpipe): docker NVIDIA Container Toolkit absent" >&2
    emit_cpu_result "missing_nvidia_container_toolkit"
    exit 0
fi

FIRST_GPU_LINE="$(printf '%s\n' "$NVSMI_OUT" | sed -n '1,1p')"
ACTIVE_RENDERER="$FIRST_GPU_LINE"
GPU_HOST_MODEL="${FIRST_GPU_LINE%%,*}"
GPU_DRIVER_VERSION="${FIRST_GPU_LINE#*, }"
if [ "$GPU_DRIVER_VERSION" = "$FIRST_GPU_LINE" ]; then GPU_DRIVER_VERSION="unknown"; fi
OGRE2_READY=0
OGRE2_DETAIL=""

DOCKER_PROBE_TIMEOUT_S="${GAZEBO_SIM_DOCKER_TIMEOUT_S:-45}"
if ! [[ "$DOCKER_PROBE_TIMEOUT_S" =~ ^[1-9][0-9]*$ ]]; then
    DOCKER_PROBE_TIMEOUT_S=45
fi

cleanup_probe_container_by_id() {
    local pid_label="$1"
    [ -n "$pid_label" ] || return 0
    local cids cid
    cids="$(timeout 5 docker ps -aq --filter "label=gazebo_sim_probe_id=${pid_label}" 2>/dev/null || true)"
    for cid in $cids; do
        timeout 5 docker rm -f "$cid" >/dev/null 2>&1 || true
    done
}

run_egl_probe_mode() {
    local mode="$1"
    local probe_id="$2"
    local -a gpu_flags=()
    if [ "$mode" = "gpus" ]; then
        gpu_flags=(--gpus all)
    else
        gpu_flags=(--runtime=nvidia)
    fi
    local -a extra_labels=()
    if [ -n "${BUILDPOOL_SIM_RUN_ID:-}" ]; then
        extra_labels+=(--label "buildpool_run=${BUILDPOOL_SIM_RUN_ID}")
    fi
    local probe_script='eglinfo -B -p surfaceless 2>&1 || eglinfo -B 2>&1'
    if [ "$CHECK_OGRE2" = "1" ]; then
        probe_script='(eglinfo -B -p surfaceless 2>&1 || eglinfo -B 2>&1); '
        probe_script+='for _s in /opt/ros/*/setup.bash; do [ -f "$_s" ] && source "$_s" >/dev/null 2>&1; break; done; '
        probe_script+='ogre_so=$(find /opt/ros /usr/lib /usr/local/lib -name "libgz-rendering*-ogre2.so*" 2>/dev/null | head -n1 || true); '
        probe_script+='sens_so=$(find /opt/ros /usr/lib /usr/local/lib -name "libgz-sim*-sensors-system.so*" 2>/dev/null | head -n1 || true); '
        probe_script+='gz_ver=$(gz sim --versions 2>/dev/null | head -n1 || true); '
        probe_script+='if [ -n "$ogre_so" ] && [ -n "$sens_so" ]; then echo "OGRE2_PROBE: READY gz=${gz_ver:-unknown} ogre2=$(basename "$ogre_so")"; else echo "OGRE2_PROBE: MISSING"; fi'
    fi
    timeout --kill-after=5s "${DOCKER_PROBE_TIMEOUT_S}s" \
        docker run --rm --pull=never --network=none "${gpu_flags[@]}" \
        --label "gazebo_sim_probe_id=${probe_id}" \
        "${extra_labels[@]}" \
        --security-opt no-new-privileges:true --cap-drop ALL \
        -e DISPLAY= \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
        -e __NV_PRIME_RENDER_OFFLOAD=1 \
        -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
        -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
        -e OGRE_RTT_MODE=Copy \
        "$IMAGE" \
        bash -c "$probe_script" 2>&1
}

# Check 4: In-container surfaceless EGL (and optional Gazebo OGRE2) probe under DISPLAY="".
if [ "$CHECK_CONTAINER_EGL" = "1" ]; then
    if [ -z "$IMAGE" ]; then
        echo "[sim_gpu_preflight] REFUSED: --check-container-egl requires --image <tag>" >&2
        exit 2
    fi
    EGL_CACHE_HIT=0
    EGL_CACHE_FILE=""
    if [ "$CHECK_OGRE2" = "0" ] && [ "${GAZEBO_SIM_EGL_CACHE:-1}" != "0" ]; then
        _img_id_raw="$(docker image inspect --format '{{.Id}}' "$IMAGE" 2>/dev/null | head -n 1 || true)"
        _boot_id="$(cat /proc/sys/kernel/random/boot_id 2>/dev/null | tr -cd '0-9a-fA-F-' || true)"
        if [[ "$_img_id_raw" =~ ^sha256:[0-9a-fA-F]{64}$ ]] && [ -n "$_boot_id" ] && [ -n "$GPU_DRIVER_VERSION" ] && [ "$GPU_DRIVER_VERSION" != "unknown" ]; then
            _cfg_sig="$(stat -c '%n:%Y:%s' "${SIM_GPU_NCTK_CONFIG:-/etc/nvidia-container-runtime/config.toml}" /var/run/cdi/nvidia.yaml /etc/cdi/nvidia.yaml 2>/dev/null || true)"
            _egl_key="$(printf '%s|%s|%s|%s|%s|%s' "$_boot_id" "$GPU_DRIVER_VERSION" "$_img_id_raw" "$GPU_DOCKER_MODE" "$GPU_RUNTIME_MODE" "$_cfg_sig" | sha256sum | cut -c1-24)"
            _egl_dir="/tmp/gazebo_sim_egl_cache_$(id -u)"
            EGL_CACHE_FILE="${_egl_dir}/${_egl_key}.txt"
            if [ -f "$EGL_CACHE_FILE" ]; then
                _c_mode="$(sed -n '1p' "$EGL_CACHE_FILE" 2>/dev/null || true)"
                _c_rend="$(sed -n '2p' "$EGL_CACHE_FILE" 2>/dev/null || true)"
                if { [ "$_c_mode" = "gpus" ] || [ "$_c_mode" = "runtime" ]; } && grep -qi 'NVIDIA' <<<"$_c_rend"; then
                    GPU_DOCKER_MODE="$_c_mode"
                    ACTIVE_RENDERER="$_c_rend"
                    EGL_CACHE_HIT=1
                fi
            fi
        fi
    fi
    if [ "$EGL_CACHE_HIT" = "0" ]; then
    PROBE_ID="${$}_$(date +%s%N)"
    set +e
    EGL_OUT="$(run_egl_probe_mode "$GPU_DOCKER_MODE" "$PROBE_ID")"
    EGL_RC=$?
    set -e
    if [ "$EGL_RC" -eq 124 ] || [ "$EGL_RC" -eq 137 ]; then
        cleanup_probe_container_by_id "$PROBE_ID"
        PROBE_ID=""
        _host_tag="$(hostname 2>/dev/null || echo unknown)"
        echo "[sim_gpu_preflight] FATAL: docker run EGL probe timed out after ${DOCKER_PROBE_TIMEOUT_S}s on ${_host_tag} (image=${IMAGE}, mode=${GPU_DOCKER_MODE}); dockerd/containerd may be stalled (check 'docker ps -a' for Created containers)." >&2
        echo "SIM_FAIL[DOCKER_RUN_TIMEOUT]: sim_gpu_preflight EGL probe timed out after ${DOCKER_PROBE_TIMEOUT_S}s on ${_host_tag} (image=${IMAGE}, mode=${GPU_DOCKER_MODE})" >&2
        exit 124
    fi
    PROBE_ID=""
    if [ "$EGL_RC" -ne 0 ] && [ -n "$FALLBACK_GPU_DOCKER_MODE" ]; then
        if grep -qiE 'unknown or invalid runtime name|could not select device driver|invalid argument.*gpus' <<<"$EGL_OUT"; then
            PROBE_ID="${$}_$(date +%s%N)"
            set +e
            FB_OUT="$(run_egl_probe_mode "$FALLBACK_GPU_DOCKER_MODE" "$PROBE_ID")"
            FB_RC=$?
            set -e
            if [ "$FB_RC" -eq 124 ] || [ "$FB_RC" -eq 137 ]; then
                cleanup_probe_container_by_id "$PROBE_ID"
                PROBE_ID=""
                _host_tag="$(hostname 2>/dev/null || echo unknown)"
                echo "[sim_gpu_preflight] FATAL: docker run EGL fallback probe timed out after ${DOCKER_PROBE_TIMEOUT_S}s on ${_host_tag} (image=${IMAGE}, mode=${FALLBACK_GPU_DOCKER_MODE})." >&2
                echo "SIM_FAIL[DOCKER_RUN_TIMEOUT]: sim_gpu_preflight EGL fallback probe timed out after ${DOCKER_PROBE_TIMEOUT_S}s on ${_host_tag} (image=${IMAGE}, mode=${FALLBACK_GPU_DOCKER_MODE})" >&2
                exit 124
            fi
            PROBE_ID=""
            if [ "$FB_RC" -eq 0 ]; then
                GPU_DOCKER_MODE="$FALLBACK_GPU_DOCKER_MODE"
                EGL_OUT="$FB_OUT"
                EGL_RC=0
            fi
        fi
    fi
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
    ACTIVE_RENDERER="$(grep -iE 'OpenGL.*renderer:.*NVIDIA' <<<"$RENDERER_LINE" | sed -n '1,1p' || true)"
    if [ -z "$ACTIVE_RENDERER" ]; then
        ACTIVE_RENDERER="$(grep -i 'NVIDIA' <<<"$RENDERER_LINE" | sed -n '1,1p')"
    fi
    if [ -n "$EGL_CACHE_FILE" ]; then
        mkdir -p "$(dirname "$EGL_CACHE_FILE")" 2>/dev/null || true
        _egl_tmp="${EGL_CACHE_FILE}.tmp.$$"
        if printf '%s\n%s\n' "$GPU_DOCKER_MODE" "$ACTIVE_RENDERER" > "$_egl_tmp" 2>/dev/null; then
            mv -f "$_egl_tmp" "$EGL_CACHE_FILE" 2>/dev/null || rm -f "$_egl_tmp" 2>/dev/null || true
        fi
    fi
    fi
    if [ "$CHECK_OGRE2" = "1" ]; then
        OGRE2_LINE="$(grep '^OGRE2_PROBE:' <<<"$EGL_OUT" | sed -n '1,1p' || true)"
        if grep -q 'READY' <<<"$OGRE2_LINE"; then
            OGRE2_READY=1
            OGRE2_DETAIL="${OGRE2_LINE#OGRE2_PROBE: READY }"
        fi
    fi
fi

if [ "$PRINT_ENV" = "1" ]; then
    printf 'RESOLVED_GPU=nvidia\nGPU_RENDERER=%s\nGPU_HOST_MODEL=%s\nGPU_DRIVER_VERSION=%s\nGPU_DOCKER_MODE=%s\nOGRE2_READY=%s\n' \
        "$ACTIVE_RENDERER" "$GPU_HOST_MODEL" "$GPU_DRIVER_VERSION" "$GPU_DOCKER_MODE" "$OGRE2_READY"
    if [ -n "$OGRE2_DETAIL" ]; then echo "OGRE2_DETAIL=${OGRE2_DETAIL}"; fi
    printf 'GPU_REASON=ok\n__NV_PRIME_RENDER_OFFLOAD=1\n__GLX_VENDOR_LIBRARY_NAME=nvidia\n__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json\nOGRE_RTT_MODE=Copy\n'
else
    NCTK_MODE="$(read_nvidia_toolkit_mode || true)"
    TOOLKIT_SUFFIX=""
    if [ -n "$NCTK_MODE" ]; then TOOLKIT_SUFFIX=" toolkit_mode=${NCTK_MODE}"; fi
    OGRE_SUFFIX=""
    if [ "$CHECK_OGRE2" = "1" ]; then OGRE_SUFFIX=" ogre2_ready=${OGRE2_READY}"; fi
    GREETER_SUFFIX=""
    if [ -n "$ACCEPTED_GREETER_PROCS" ]; then GREETER_SUFFIX=" accepted_greeter_processes=\"${ACCEPTED_GREETER_PROCS}\""; fi
    echo "GPU_PREFLIGHT: PASS mode=nvidia docker_gpu_mode=${GPU_DOCKER_MODE} renderer=\"${ACTIVE_RENDERER}\" host_gpu=\"${FIRST_GPU_LINE}\"${TOOLKIT_SUFFIX}${OGRE_SUFFIX}${GREETER_SUFFIX}"
fi
