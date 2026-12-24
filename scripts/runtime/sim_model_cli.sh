#!/usr/bin/env bash
# Module version, model schema validation, and inspection CLI helpers sourced by run_gazebo_sim.sh.

EXPECTED_PROTOCOL_VERSION="1"
EXPECTED_MODEL_SCHEMA_VERSION="1"

read_module_version() {
    local vfile="${SIM_DIR}/VERSION"
    if [ ! -f "$vfile" ]; then
        echo "[run_gazebo_sim] FATAL: missing module version file '${vfile}'" >&2
        exit 1
    fi
    tr -d '[:space:]' < "$vfile"
}

validate_model_spec() {
    local model_yaml="$1" require_lift="$2"
    python3 -B - "$model_yaml" "$EXPECTED_MODEL_SCHEMA_VERSION" "$require_lift" "${3:-0}" <<'PY'
import sys, yaml
path, want_schema, need_lift = sys.argv[1], int(sys.argv[2]), sys.argv[3] == "1"
try:
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
except Exception as exc:
    print(f"[run_gazebo_sim] REFUSED: cannot read model spec '{path}': {exc}", file=sys.stderr)
    sys.exit(2)
if not isinstance(data, dict):
    print(f"[run_gazebo_sim] REFUSED: model spec '{path}' must be a YAML mapping", file=sys.stderr)
    sys.exit(2)
ver = data.get("model_schema_version")
if ver != want_schema or isinstance(ver, bool):
    print(
        f"[run_gazebo_sim] REFUSED: unsupported model_schema_version={ver!r} in '{path}' (required {want_schema})",
        file=sys.stderr,
    )
    sys.exit(2)
if sys.argv[4] == "1":
    sensors = data.get("sensors") or {}
    if not isinstance(sensors, dict) or not any(isinstance(sensors.get(key), dict) for key in ("front_depth", "back_depth")):
        print(f"[run_gazebo_sim] REFUSED: --enable-depth requires front_depth or back_depth in '{path}'", file=sys.stderr)
        sys.exit(2)
if need_lift:
    caps = data.get("capabilities") if isinstance(data.get("capabilities"), dict) else {}
    if caps.get("can_lift_deck") is not True:
        print(
            f"[run_gazebo_sim] REFUSED: --can-lift-deck requires capabilities.can_lift_deck=true in '{path}'",
            file=sys.stderr,
        )
        sys.exit(2)
PY
}

read_model_launch_caps() {
    local model_yaml="$1"
    local parsed
    parsed="$(python3 -B - "$model_yaml" <<'PY'
import sys, yaml
with open(sys.argv[1], encoding="utf-8") as fh:
    data = yaml.safe_load(fh) or {}
caps = data.get("capabilities") if isinstance(data.get("capabilities"), dict) else {}
sensors = data.get("sensors") if isinstance(data.get("sensors"), dict) else {}
front_depth = sensors.get("front_depth") if isinstance(sensors.get("front_depth"), dict) else {}
gpu_only = 1 if caps.get("gpu_only_depth") is True else 0
front_model = str(front_depth.get("model") or "").strip().lower()
print(f"{gpu_only}\t{front_model}")
PY
)"
    IFS=$'\t' read -r MODEL_GPU_ONLY_DEPTH MODEL_FRONT_DEPTH_MODEL <<<"$parsed"
    MODEL_GPU_ONLY_DEPTH="${MODEL_GPU_ONLY_DEPTH:-0}"
    MODEL_FRONT_DEPTH_MODEL="${MODEL_FRONT_DEPTH_MODEL:-}"
}

resolve_wrist_camera_from_registry() {
    local raw_model="$1"
    local registry_yaml="${SIM_DIR}/models/common/sensor_registry.yaml"
    python3 -B - "$registry_yaml" "$raw_model" <<'PY'
import sys, yaml
reg_path, raw = sys.argv[1], sys.argv[2].strip().lower()
with open(reg_path, encoding="utf-8") as fh:
    doc = yaml.safe_load(fh) or {}
cams = doc.get("depth_cameras") if isinstance(doc.get("depth_cameras"), dict) else {}
alias_map = {}
for canon, spec in cams.items():
    if not isinstance(spec, dict) or not spec.get("swappable_wrist"):
        continue
    alias_map[str(canon).lower()] = (str(canon), str(spec.get("display_name") or canon))
    for alias in spec.get("aliases") or []:
        alias_map[str(alias).strip().lower()] = (str(canon), str(spec.get("display_name") or canon))
if raw not in alias_map:
    expected = "|".join(sorted(alias_map.keys()))
    print(f"[run_gazebo_sim] REFUSED: unsupported --wrist-camera '{sys.argv[2]}' (expected {expected})", file=sys.stderr)
    sys.exit(2)
canon, disp = alias_map[raw]
print(f"{canon}\t{disp}")
PY
}

depth_camera_display_name_from_registry() {
    local raw_model="$1"
    local registry_yaml="${SIM_DIR}/models/common/sensor_registry.yaml"
    python3 -B - "$registry_yaml" "$raw_model" <<'PY'
import sys, yaml
reg_path, raw = sys.argv[1], sys.argv[2].strip().lower()
try:
    with open(reg_path, encoding="utf-8") as fh:
        doc = yaml.safe_load(fh) or {}
    cams = doc.get("depth_cameras") if isinstance(doc.get("depth_cameras"), dict) else {}
    for canon, spec in cams.items():
        if not isinstance(spec, dict):
            continue
        names = [str(canon).lower()] + [str(a).strip().lower() for a in (spec.get("aliases") or [])]
        if raw in names and spec.get("display_name"):
            print(str(spec["display_name"]))
            sys.exit(0)
except Exception:
    pass
print("RealSense D435")
PY
}

build_gz_resource_path() {
    local host_root="$1"
    local emit_root="${2:-$host_root}"
    local include_jetty="${3:-1}"
    local res="${emit_root}/models"
    if [ -d "${host_root}/models/simready" ]; then
        res="${res}:${emit_root}/models/simready"
    fi
    if [ "$include_jetty" -eq 1 ]; then
        res="${res}:${emit_root}/models/jetty_demo"
    fi
    res="${res}:${emit_root}/worlds"
    if [ -d "${host_root}/worlds" ]; then
        local _wdir _wbase
        while IFS= read -r _wdir; do
            [ -n "$_wdir" ] || continue
            _wbase="$(basename "$_wdir")"
            res="${res}:${emit_root}/worlds/${_wbase}"
        done < <(find "${host_root}/worlds" -mindepth 1 -maxdepth 1 -type d ! -name '.*' | LC_ALL=C sort)
    fi
    printf '%s\n' "$res"
}

resolve_builtin_world() {
    local arg="$1"
    if [ -z "$arg" ] || [ "$arg" = "." ] || [ "$arg" = ".." ] || [[ "$arg" == /* ]] || [[ "$arg" == *..* ]] || [[ "$arg" == *\\* ]]; then
        return 1
    fi
    if [ -f "${SIM_DIR}/worlds/${arg}" ]; then
        printf '%s\n' "${SIM_DIR}/worlds/${arg}"
        return 0
    fi
    if [[ "$arg" == worlds/* ]] && [ -f "${SIM_DIR}/${arg}" ]; then
        printf '%s\n' "${SIM_DIR}/${arg}"
        return 0
    fi
    if [[ "$arg" != */* ]]; then
        local matches=()
        local cand
        for cand in "${SIM_DIR}/worlds/"*/"${arg}"; do
            [ -f "$cand" ] && matches+=("$cand")
        done
        if [ "${#matches[@]}" -eq 1 ]; then
            printf '%s\n' "${matches[0]}"
            return 0
        fi
    fi
    return 1
}

handle_sim_query_cli() {
    if [ "$SHOW_VERSION" -eq 1 ]; then
        echo "gazebo_sim ${MODULE_VERSION} protocol_version=${EXPECTED_PROTOCOL_VERSION} model_schema_version=${EXPECTED_MODEL_SCHEMA_VERSION}"
        exit 0
    fi
    if [ "$PRINT_RESOURCE_PATH" -eq 1 ]; then
        build_gz_resource_path "$SIM_DIR" "$SIM_DIR" 0
        exit 0
    fi
    if [ -n "$RESOLVE_WORLD" ]; then
        if [ "$RESOLVE_WORLD" = "." ] || [ "$RESOLVE_WORLD" = ".." ] || [[ "$RESOLVE_WORLD" == /* ]] || [[ "$RESOLVE_WORLD" == *..* ]]; then
            echo "[run_gazebo_sim] REFUSED: --resolve-world expects a built-in world name or category/name (got '${RESOLVE_WORLD}')" >&2
            exit 2
        fi
        local resolved_w=""
        if ! resolved_w="$(resolve_builtin_world "$RESOLVE_WORLD")"; then
            echo "[run_gazebo_sim] REFUSED: built-in world '${RESOLVE_WORLD}' not found" >&2
            exit 2
        fi
        printf '%s\n' "$resolved_w"
        exit 0
    fi
    if [ -n "$EXPORT_URDF_MODEL" ]; then
        if [[ "$EXPORT_URDF_MODEL" == */* ]] || [ "$EXPORT_URDF_MODEL" = "." ] || [ "$EXPORT_URDF_MODEL" = ".." ]; then
            echo "[run_gazebo_sim] REFUSED: invalid model stem '${EXPORT_URDF_MODEL}'" >&2
            exit 2
        fi
        if [ -z "$EXPORT_OUT" ]; then
            echo "[run_gazebo_sim] REFUSED: --export-urdf requires --out <path>" >&2
            exit 2
        fi
        local exp_yaml="${SIM_DIR}/models/${EXPORT_URDF_MODEL}/model.yaml"
        local exp_xacro="${SIM_DIR}/models/${EXPORT_URDF_MODEL}/${EXPORT_URDF_MODEL}.urdf.xacro"
        if [ ! -f "$exp_yaml" ] || [ ! -f "$exp_xacro" ]; then
            echo "[run_gazebo_sim] REFUSED: model '${EXPORT_URDF_MODEL}' not found" >&2
            exit 2
        fi
        validate_model_spec "$exp_yaml" 0
        if ! command -v xacro >/dev/null 2>&1; then
            echo "[run_gazebo_sim] REFUSED: xacro not found on PATH (source ROS 2 environment before --export-urdf)" >&2
            exit 2
        fi
        local exp_tmp=""
        export_cleanup() {
            if [ -n "${exp_tmp:-}" ] && [ -d "$exp_tmp" ]; then
                rm -rf "$exp_tmp"
            fi
        }
        trap export_cleanup EXIT
        local exp_args=()
        local exp_defaults="${SIM_DIR}/models/${EXPORT_URDF_MODEL}/launch_defaults.yaml"
        if [ -f "$exp_defaults" ]; then
            local exp_vis
            exp_vis="$(python3 -B - "$exp_defaults" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
if d.get("requires_body_visual_xacro"):
    print(f"{d.get('body_visual_generator', '')}\t{d.get('body_visual_output', '')}")
PY
)"
            if [ -n "$exp_vis" ]; then
                checked_mktemp -d -p "${TMPDIR:-/tmp}" gazebo_sim_urdf.XXXXXX || exit 1
                exp_tmp="$CHECKED_MKTEMP_PATH"
                local exp_gen="${exp_vis%%	*}"
                local exp_out_x="${exp_vis#*	}"
                python3 -B "${SIM_DIR}/models/${EXPORT_URDF_MODEL}/${exp_gen}" --out-dir "$exp_tmp"
                exp_args+=("body_visual_xacro:=${exp_tmp}/${exp_out_x}")
            fi
        fi
        if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
            exp_args+=("${EXTRA_LAUNCH_ARGS[@]}")
        fi
        mkdir -p "$(dirname "$EXPORT_OUT")"
        xacro "$exp_xacro" "${exp_args[@]}" > "${EXPORT_OUT}.tmp.$$"
        mv "${EXPORT_OUT}.tmp.$$" "$EXPORT_OUT"
        exit 0
    fi
    if [ "$LIST_MODELS" -eq 1 ]; then
        python3 -B - "${SIM_DIR}/models" <<'PY'
import os, sys
models_dir = sys.argv[1]
for entry in sorted(os.listdir(models_dir)):
    if os.path.isfile(os.path.join(models_dir, entry, "model.yaml")):
        print(entry)
PY
        exit 0
    fi
    if [ "${LIST_WORLDS:-0}" -eq 1 ]; then
        python3 -B - "${SIM_DIR}/worlds" "$JSON_OUT" <<'PY'
import json, os, sys
from pathlib import Path
worlds_dir = Path(sys.argv[1])
as_json = sys.argv[2] == "1"
entries = []
if worlds_dir.is_dir():
    for sdf in sorted(worlds_dir.rglob("*.sdf")):
        rel = sdf.relative_to(worlds_dir).as_posix()
        category = rel.split("/")[0] if "/" in rel else "root"
        entries.append({
            "rel_path": rel,
            "stem": sdf.stem,
            "category": category,
            "path": str(sdf.resolve()),
        })
if as_json:
    print(json.dumps({"worlds": entries}, indent=2, sort_keys=True))
else:
    for item in entries:
        print(item["rel_path"])
PY
        exit 0
    fi
    if [ "$DESCRIBE_MODELS" -eq 1 ]; then
        python3 -B - "${SIM_DIR}/models" "$JSON_OUT" "$EXPECTED_MODEL_SCHEMA_VERSION" <<'PY'
import json, os, sys, yaml
models_dir, as_json, want_schema = sys.argv[1], sys.argv[2] == "1", int(sys.argv[3])
out = {}
for entry in sorted(os.listdir(models_dir)):
    spec_path = os.path.join(models_dir, entry, "model.yaml")
    if os.path.isfile(spec_path):
        with open(spec_path, encoding="utf-8") as fh:
            spec = yaml.safe_load(fh) or {}
        if spec.get("model_schema_version") != want_schema or isinstance(spec.get("model_schema_version"), bool):
            print(f"[run_gazebo_sim] REFUSED: unsupported model_schema_version in '{spec_path}'", file=sys.stderr)
            sys.exit(2)
        out[entry] = spec
if as_json:
    print(json.dumps({"model_schema_version": want_schema, "models": out}, indent=2, sort_keys=True))
else:
    for name, spec in out.items():
        g = spec.get("geometry", {})
        print(f"{name}: kind={spec.get('kind')} wb={g.get('wheel_base_m')} wr={g.get('wheel_radius_m')}")
PY
        exit 0
    fi
}
