#!/usr/bin/env python3
"""Stage a generated room folder into a fresh agent_drive run."""
import argparse
import hashlib
from pathlib import Path
import re
import shutil


def stage(source: Path, world: Path, maps: Path):
    name = source.name
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", name) or name == "3d":
        raise ValueError("Invalid map folder name")
    if source.is_symlink() or any(path.is_symlink() for path in source.rglob("*")):
        raise ValueError("Expected a self-contained map folder")
    expected = {}
    for line in (source / "inputs.sha256").read_text().splitlines():
        digest, file = line.split("  ", 1)
        expected[file] = digest
    required = {f"{name}.pcd", f"{name}_2d.pcd", "world.sha256", "map.yaml",
                "tiles/tiles.yaml", "topology/topo_map.yaml"}
    files = {p.relative_to(source).as_posix(): p for p in source.rglob("*") if p.is_file()}
    if not required <= expected.keys() or not expected.keys() <= files.keys():
        raise ValueError("Incomplete map folder")
    tiles = {p for p in files if p.startswith("tiles/") and p.endswith(".bin")}
    if not tiles or not tiles <= expected.keys():
        raise ValueError("Missing or unverified obstacle tiles")
    reports = {"inputs.sha256", "extractor.sha256", "floor_report.txt", "provenance.yaml", "render.yaml", "sim.pcd"}
    reports.update("topology/" + f for f in ("grid.yaml", "floor_z.npy", "grid.png", "overlay.png", "build.log"))
    allowed = required | reports | tiles
    if files.keys() - allowed or any(not re.fullmatch(r"tiles/t_-?[0-9]+_-?[0-9]+[.]bin", t) for t in tiles):
        raise ValueError("Unexpected file in room export")
    for file, digest in expected.items():
        if hashlib.sha256(files[file].read_bytes()).hexdigest() != digest:
            raise ValueError(f"Map content changed: {file}")
    if hashlib.sha256(world.read_bytes()).hexdigest() != files["world.sha256"].read_text().split()[0]:
        raise ValueError("Map was built for a different world SDF")
    target = maps / name
    shutil.copytree(source, target)
    return target / f"{name}_2d.pcd"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("world", type=Path)
    parser.add_argument("maps", type=Path)
    args = parser.parse_args()
    print(stage(args.source, args.world, args.maps))
