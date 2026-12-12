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
bash "$builder" "$cloud/$name.pcd" "$folder" | tee "$scratch/build.log"
cp "$cloud/"* "$folder/"
sed -i "s|^source_pcd: .*|source_pcd: $name.pcd|" "$folder/map.yaml"
printf 'format: agent_drive_map_folder\nversion: 1\n' >> "$folder/map.yaml"
(cd "$folder" && sha256sum -- *.pcd map.yaml world.sha256 tiles/* topology/topo_map.yaml > inputs.sha256)
mkdir -p "$(dirname "$dest")"
mkdir "$dest"
cp -R "$folder/." "$dest/"
echo "Load $dest/${name}_2d.pcd with the matching Gazebo world"
