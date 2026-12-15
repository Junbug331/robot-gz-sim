#!/usr/bin/env bash
# Generate a paired 2D localization + 3D SURGE map folder for a rolltainer SDF world.
# Always writes into a fresh destination folder (refuses to overwrite existing destinations).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

AGENT_DRIVE_ROOT_ARG=""
KEEP_SCRATCH=0
SCAN_Z="0.120"
POSITIONAL=()

usage() {
    cat <<'EOF'
Usage: build_rolltainer_map.sh [options] [dest_folder [world_sdf]]
Generates a self-contained paired 2D localization + SURGE map folder for a static rolltainer room.

Arguments:
  dest_folder                  New output folder path (default: <agent_drive>/maps/gz_rolltainer)
  world_sdf                    World SDF path or built-in name (default: worlds/rolltainer/rolltainer_real_rack.sdf)

Options:
  --agent-drive-root <path>    Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env,
                               nested parent, and sibling ../agent_drive auto-detection)
  --scan-z <metres>            LiDAR slice height above floor in metres (default: 0.120)
  --keep-scratch               Preserve temporary scratch directory after exit for inspection
  -h, --help                   Show this usage and prerequisites and exit 0

Prerequisites / Environment:
  AGENT_DRIVE_ROOT             agent_drive checkout containing tools/surge/build_map_folder.sh
  P2D_EXTRACT_MAP              Path to built p2d_extract_map binary (default: <agent_drive>/build/perception2d/examples/p2d_extract_map
                               or build_gazebo/perception2d/examples/p2d_extract_map)
  SURGE_TOPOLOGY_DIR           Local surge_topology checkout (default: $HOME/workspace/rovimapper/ref/surge_topology)
  MAP_IMAGE                    Local Docker image for extraction (default: rovifylab/agent_drive_dev:latest)
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[build_rolltainer_map] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --scan-z) require_val "$@"; SCAN_Z="$2"; shift 2 ;;
        --keep-scratch) KEEP_SCRATCH=1; shift ;;
        -h|--help) usage; exit 0 ;;
        --) shift; POSITIONAL+=("$@"); break ;;
        -*)
            echo "[build_rolltainer_map] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
        *) POSITIONAL+=("$1"); shift ;;
    esac
done

if [ "${#POSITIONAL[@]}" -gt 2 ]; then
    echo "[build_rolltainer_map] REFUSED: expected at most 2 positional arguments [dest_folder [world_sdf]]" >&2
    usage >&2
    exit 2
fi

if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and 0.0 < v <= 3.0 else 1)' "$SCAN_Z" 2>/dev/null; then
    echo "[build_rolltainer_map] REFUSED: --scan-z must be a finite number in (0, 3.0] (got '${SCAN_Z}')" >&2
    exit 2
fi

# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "build_rolltainer_map" || exit $?
adapter_require_agent_drive_root "build_rolltainer_map" || exit $?

sim="$SIM_DIR"
product="$AGENT_DRIVE_ROOT"
builder="$product/tools/surge/build_map_folder.sh"
dest="${POSITIONAL[0]:-$product/maps/gz_rolltainer}"
world_arg="${POSITIONAL[1]:-$sim/worlds/rolltainer/rolltainer_real_rack.sdf}"

if [ -f "$world_arg" ]; then
    world="$(cd "$(dirname "$world_arg")" && pwd)/$(basename "$world_arg")"
elif world="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$world_arg" 2>/dev/null)" && [ -f "$world" ]; then
    :
else
    echo "[build_rolltainer_map] REFUSED: world SDF '${world_arg}' not found" >&2
    exit 2
fi

name="$(basename -- "$dest")"
if [[ ! "$name" =~ ^[a-zA-Z0-9_-]{1,128}$ ]] || [ "$name" = "3d" ]; then
    echo "[build_rolltainer_map] REFUSED: invalid map folder name '${name}' (must match [a-zA-Z0-9_-]{1,128} and not be '3d')" >&2
    exit 2
fi
if [ -e "$dest" ] || [ -L "$dest" ]; then
    echo "[build_rolltainer_map] REFUSED: destination already exists: ${dest}" >&2
    exit 1
fi
if [ ! -f "$builder" ]; then
    echo "[build_rolltainer_map] REFUSED: missing SURGE map builder at '${builder}' (check --agent-drive-root / AGENT_DRIVE_ROOT)" >&2
    exit 2
fi

extractor="${P2D_EXTRACT_MAP:-}"
if [ -z "$extractor" ]; then
    for _cand in \
        "$product/build/perception2d/examples/p2d_extract_map" \
        "$product/build_gazebo/perception2d/examples/p2d_extract_map"; do
        if [ -f "$_cand" ] && [ -x "$_cand" ]; then
            extractor="$_cand"
            break
        fi
    done
fi
if [ -z "$extractor" ] || [ ! -f "$extractor" ] || [ ! -x "$extractor" ]; then
    cat >&2 <<EOF
[build_rolltainer_map] REFUSED: p2d_extract_map executable not found (checked P2D_EXTRACT_MAP, ${product}/build/perception2d/examples/p2d_extract_map, ${product}/build_gazebo/perception2d/examples/p2d_extract_map).
Build it inside your build container (e.g. with -S ${product} -B ${product}/build):
  cmake -G Ninja -S "${product}" -B "${product}/build" -DCMAKE_BUILD_TYPE=Release && \\
  cmake --build "${product}/build" --target p2d_extract_map -j "\$(nproc)"
or set P2D_EXTRACT_MAP=/path/to/p2d_extract_map.
EOF
    exit 2
fi

surge_topology_dir="${SURGE_TOPOLOGY_DIR:-}"
if [ -z "$surge_topology_dir" ]; then
    for _topo_cand in \
        "${product}/../rovimapper/ref/surge_topology" \
        "${SIM_DIR}/../rovimapper/ref/surge_topology" \
        "${HOME}/workspace/rovimapper/ref/surge_topology"; do
        if [ -d "$_topo_cand" ]; then
            surge_topology_dir="$_topo_cand"
            break
        fi
    done
fi
if [ -z "$surge_topology_dir" ] || [ ! -d "$surge_topology_dir" ]; then
    echo "[build_rolltainer_map] REFUSED: SURGE_TOPOLOGY_DIR not found (set SURGE_TOPOLOGY_DIR to your local surge_topology checkout)" >&2
    exit 2
fi

map_image="${MAP_IMAGE:-rovifylab/agent_drive_dev:latest}"
if ! command -v docker >/dev/null 2>&1 || ! docker image inspect "$map_image" >/dev/null 2>&1; then
    echo "[build_rolltainer_map] REFUSED: Docker image '${map_image}' is not available locally (set MAP_IMAGE or pull/build '${map_image}')" >&2
    exit 2
fi

scratch="$(mktemp -d "${TMPDIR:-/tmp}/rolltainer-map.XXXXXXXX")"
cleanup() {
    local rc=$?
    if [ "$KEEP_SCRATCH" -eq 0 ] && [ -n "$scratch" ] && [ -d "$scratch" ]; then
        rm -rf "$scratch"
    elif [ -n "$scratch" ] && [ -d "$scratch" ]; then
        echo "[build_rolltainer_map] Scratch preserved in: ${scratch}" >&2
    fi
    exit "$rc"
}
trap cleanup EXIT

mkdir "$scratch/input" "$scratch/output"
docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" --cap-drop ALL --security-opt no-new-privileges:true \
    -v "$sim/adapters/agent_drive/scripts:/work/adapters/agent_drive/scripts:ro" \
    -v "$sim/scripts/generators:/work/scripts/generators:ro" \
    -v "$world:/input/world.sdf:ro" -v "$scratch/input:/output" \
    --entrypoint python3 "$map_image" -B \
    /work/adapters/agent_drive/scripts/export_rolltainer_maps.py --world /input/world.sdf --scan-z "$SCAN_Z" "/output/$name"

cloud="$scratch/input/$name"
folder="$scratch/output/$name"
mkdir "$scratch/extracted"
# Gazebo has a level world with its floor at zero. Older extractors use a pole height prior.
cat > "$scratch/extracted/input.yaml" <<EOF
input_pcd: /in.pcd
output_dir: /output
geometry: {pole_height: 0.0, lidar_height: ${SCAN_Z}}
slice: {half_thickness: 0.050}
align: {enabled: false}
EOF

docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" --cap-drop ALL --security-opt no-new-privileges:true \
    -v "$extractor:/extract:ro" -v "$cloud/$name.pcd:/in.pcd:ro" -v "$scratch/extracted:/output" \
    -e OMP_NUM_THREADS=3 --entrypoint /extract "$map_image" \
    /output/input.yaml | tee "$scratch/extract.log"

grep -Eq '^floor_fitted +yes' "$scratch/extracted/floor_report.txt" || {
    echo "[build_rolltainer_map] FAIL: Room floor could not be fitted" >&2
    exit 1
}

SURGE_TOPOLOGY_DIR="$surge_topology_dir" bash "$builder" "$cloud/$name.pcd" "$folder" | tee "$scratch/build.log"
cp "$cloud/$name.pcd" "$cloud/world.sha256" "$scratch/extracted/floor_report.txt" "$folder/"
cp "$scratch/extracted/map.pcd" "$folder/${name}_2d.pcd"
printf '%s  p2d_extract_map\n' "$(sha256sum "$extractor" | awk '{print $1}')" > "$folder/extractor.sha256"
sed -i "s|^source_pcd: .*|source_pcd: $name.pcd|" "$folder/map.yaml"
printf 'format: agent_drive_map_folder\nversion: 1\n' >> "$folder/map.yaml"
(cd "$folder" && sha256sum -- *.pcd map.yaml world.sha256 extractor.sha256 floor_report.txt provenance.yaml render.yaml tiles/* topology/* > inputs.sha256)
mkdir -p "$(dirname -- "$dest")"
mkdir "$dest"
cp -R "$folder/." "$dest/"
echo "Load $dest/${name}_2d.pcd with the matching Gazebo world"
