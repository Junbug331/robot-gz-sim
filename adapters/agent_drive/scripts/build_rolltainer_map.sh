#!/usr/bin/env bash
# Generate into an unused folder. Do not reuse a previous world's tiles.
set -euo pipefail
sim=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
product=${AGENT_DRIVE_ROOT:-"$sim/../agent_drive"}
builder="$product/tools/surge/build_map_folder.sh"
dest=${1:-"$product/maps/gz_rolltainer"}
world=${2:-"$sim/worlds/rolltainer/rolltainer_real_rack.sdf"}
name=$(basename "$dest")
[[ $name =~ ^[a-zA-Z0-9_-]{1,128}$ && $name != 3d && -f $builder && -f $world ]] || {
    echo "Expected a map folder name, a local rolltainer SDF and AGENT_DRIVE_ROOT with the SURGE builder" >&2
    exit 2
}
[[ ! -e $dest && ! -L $dest ]] || { echo "Destination exists: $dest" >&2; exit 1; }
extractor=${P2D_EXTRACT_MAP:-"$product/build/perception2d/examples/p2d_extract_map"}
[[ -f $extractor && -x $extractor ]] || {
    echo "Set P2D_EXTRACT_MAP to the agent_drive p2d_extract_map executable" >&2
    exit 2
}
scratch=$(mktemp -d "${TMPDIR:-/tmp}/rolltainer-map.XXXXXXXX")
echo "Map build inputs and logs remain in $scratch"
mkdir "$scratch/input" "$scratch/output"
docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" --cap-drop ALL \
    -v "$sim/adapters/agent_drive/scripts:/work/adapters/agent_drive/scripts:ro" \
    -v "$sim/scripts/generators:/work/scripts/generators:ro" \
    -v "$world:/input/world.sdf:ro" -v "$scratch/input:/output" \
    --entrypoint python3 "${MAP_IMAGE:-rovifylab/agent_drive_dev:latest}" -B \
    /work/adapters/agent_drive/scripts/export_rolltainer_maps.py --world /input/world.sdf "/output/$name"
cloud="$scratch/input/$name"
folder="$scratch/output/$name"
mkdir "$scratch/extracted"
# Gazebo has a level world with its floor at zero. Older extractors use a pole height prior.
cat > "$scratch/extracted/input.yaml" <<'EOF'
input_pcd: /in.pcd
output_dir: /output
geometry: {pole_height: 0.0, lidar_height: 0.120}
slice: {half_thickness: 0.050}
align: {enabled: false}
EOF
docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" --cap-drop ALL \
    -v "$extractor:/extract:ro" -v "$cloud/$name.pcd:/in.pcd:ro" -v "$scratch/extracted:/output" \
    -e OMP_NUM_THREADS=3 --entrypoint /extract "${MAP_IMAGE:-rovifylab/agent_drive_dev:latest}" \
    /output/input.yaml | tee "$scratch/extract.log"
grep -Eq '^floor_fitted +yes' "$scratch/extracted/floor_report.txt" || {
    echo "Room floor could not be fitted" >&2
    exit 1
}
bash "$builder" "$cloud/$name.pcd" "$folder" | tee "$scratch/build.log"
cp "$cloud/$name.pcd" "$cloud/world.sha256" "$scratch/extracted/floor_report.txt" "$folder/"
cp "$scratch/extracted/map.pcd" "$folder/${name}_2d.pcd"
sha256sum "$extractor" > "$folder/extractor.sha256"
sed -i "s|^source_pcd: .*|source_pcd: $name.pcd|" "$folder/map.yaml"
printf 'format: agent_drive_map_folder\nversion: 1\n' >> "$folder/map.yaml"
(cd "$folder" && sha256sum -- *.pcd map.yaml world.sha256 extractor.sha256 floor_report.txt provenance.yaml render.yaml tiles/* topology/* > inputs.sha256)
mkdir -p "$(dirname "$dest")"
mkdir "$dest"
cp -R "$folder/." "$dest/"
echo "Load $dest/${name}_2d.pcd with the matching Gazebo world"
