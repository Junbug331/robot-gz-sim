#!/usr/bin/env python3
"""Census law: every mesh used by robot-gz-sim lives inside models/, is valid binary STL,
Collada DAE, or Wavefront OBJ, matches deterministic generators, and carries zero forbidden CAD copies.

Usage:
  check_gazebo_sim_meshes.py [--module-root <path>] [--skip-determinism] [--selftest]
Exit 0 = GREEN, 1 = RED (violations), 2 = setup error.
"""
from __future__ import annotations

import argparse
import hashlib
import math
import os
import posixpath
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

FORBIDDEN_CAD_SHA256 = {
    "8a75c2edab7caaf21359d9ace28383651422aa5fa38fb27ae05312c001e2e00d": "forbidden external CAD hull #1 (UNKNOWN redistribution right)",
    "3568a65a69488cce552560e1d9c91b23e8dbc1b6bf6a4b127c34d9439098d6ff": "forbidden external CAD hull #2 (UNKNOWN redistribution right)",
}

ALLOWED_MODEL_URI_PREFIX = "file:///opt/gazebo_sim/models/"

MESH_URI_RE = re.compile(
    r'(?:<mesh[^>]*\bfilename\s*=\s*"([^"]+)"|<uri>\s*([^<]+?\.(?:stl|dae|obj|glb))\s*</uri>|(file://[^\s"\'<>]+\.(?:stl|dae|obj|glb)))',
    re.IGNORECASE,
)
XACRO_PROP_RE = re.compile(r'<xacro:property\s+name="([^"]+)"\s+value="([^"]+)"')
SELF_FILE = Path(__file__).resolve().name


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_binary_stl(path: Path) -> str | None:
    if not path.is_file():
        return f"missing mesh file: {path}"
    data = path.read_bytes()
    if len(data) <= 84:
        return f"STL too small ({len(data)} bytes): {path}"
    tri_count = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + 50 * tri_count
    if tri_count == 0 or len(data) != expected:
        return f"invalid binary STL size={len(data)} expected={expected} tris={tri_count}: {path}"
    mn = [math.inf, math.inf, math.inf]
    mx = [-math.inf, -math.inf, -math.inf]
    for idx in range(tri_count):
        vals = struct.unpack_from("<12fH", data, 84 + 50 * idx)
        for v in vals[:12]:
            if not math.isfinite(v):
                return f"non-finite vertex/normal in STL: {path}"
        for k in range(3):
            for axis in range(3):
                coord = vals[3 + 3 * k + axis]
                if coord < mn[axis]:
                    mn[axis] = coord
                if coord > mx[axis]:
                    mx[axis] = coord
    if max(mx[a] - mn[a] for a in range(3)) <= 1e-9:
        return f"degenerate zero-extent STL: {path}"
    return None


def verify_collada_dae(path: Path, models_root: Path) -> str | None:
    if not path.is_file():
        return f"missing Collada DAE file: {path}"
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as exc:
        return f"invalid Collada XML in {path}: {exc}"
    local_root = root.tag.rsplit("}", 1)[-1]
    if local_root != "COLLADA":
        return f"expected <COLLADA> root tag, got <{local_root}>: {path}"
    has_positions = False
    for elem in root.iter():
        tag = elem.tag.rsplit("}", 1)[-1]
        if tag == "float_array" and (elem.text or "").strip():
            has_positions = True
            break
    if not has_positions:
        return f"Collada DAE has no geometry/animation float_array data: {path}"
    for img in root.iter():
        if img.tag.rsplit("}", 1)[-1] != "image":
            continue
        for child in img:
            if child.tag.rsplit("}", 1)[-1] != "init_from" or not child.text:
                continue
            tex_ref = child.text.strip()
            if not tex_ref:
                continue
            if tex_ref.startswith(("http://", "https://", "file://", "/")):
                return f"Collada texture URI must be local relative path, got {tex_ref!r}: {path}"
            tex_path = (path.parent / tex_ref).resolve()
            try:
                tex_path.relative_to(models_root)
            except ValueError:
                return f"Collada texture {tex_ref!r} escapes models/: {path}"
            if not tex_path.is_file() or tex_path.stat().st_size == 0:
                return f"missing or empty Collada texture {tex_ref!r} -> {tex_path}: {path}"
    return None


def verify_wavefront_obj(path: Path, models_root: Path) -> str | None:
    if not path.is_file():
        return f"missing Wavefront OBJ file: {path}"
    if path.stat().st_size == 0:
        return f"empty Wavefront OBJ file: {path}"
    v_count = 0
    f_count = 0
    mn = [math.inf, math.inf, math.inf]
    mx = [-math.inf, -math.inf, -math.inf]
    try:
        with path.open("r", encoding="utf-8", errors="strict") as fh:
            for lineno, raw in enumerate(fh, start=1):
                line = raw.strip()
                if not line or line.startswith("#"):
                    continue
                if line.startswith("v "):
                    parts = line.split()
                    if len(parts) < 4:
                        return f"malformed vertex at {path}:{lineno}"
                    try:
                        x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    except ValueError:
                        return f"non-numeric vertex at {path}:{lineno}"
                    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                        return f"non-finite vertex at {path}:{lineno}"
                    v_count += 1
                    for axis, coord in enumerate((x, y, z)):
                        if coord < mn[axis]:
                            mn[axis] = coord
                        if coord > mx[axis]:
                            mx[axis] = coord
                elif line.startswith("f "):
                    parts = line.split()[1:]
                    if len(parts) < 3:
                        return f"degenerate face (<3 verts) at {path}:{lineno}"
                    for tok in parts:
                        v_str = tok.split("/", 1)[0]
                        try:
                            vi = int(v_str)
                        except ValueError:
                            return f"invalid face vertex index {tok!r} at {path}:{lineno}"
                        if vi == 0 or (vi > 0 and vi > v_count) or (vi < 0 and -vi > v_count):
                            return f"out-of-range face vertex index {vi} (v_count={v_count}) at {path}:{lineno}"
                    f_count += 1
                elif line.startswith("mtllib "):
                    mtl_ref = line[len("mtllib ") :].strip()
                    if not mtl_ref or mtl_ref.startswith(("http://", "https://", "file://", "/")):
                        return f"OBJ mtllib must be local relative path, got {mtl_ref!r}: {path}"
                    mtl_path = (path.parent / mtl_ref).resolve()
                    try:
                        mtl_path.relative_to(models_root)
                    except ValueError:
                        return f"OBJ mtllib {mtl_ref!r} escapes models/: {path}"
                    if not mtl_path.is_file() or mtl_path.stat().st_size == 0:
                        return f"missing or empty OBJ mtllib {mtl_ref!r} -> {mtl_path}: {path}"
    except (OSError, UnicodeDecodeError) as exc:
        return f"unreadable Wavefront OBJ {path}: {exc}"
    if v_count < 3 or f_count < 1:
        return f"Wavefront OBJ has insufficient geometry (verts={v_count}, faces={f_count}): {path}"
    if max(mx[a] - mn[a] for a in range(3)) <= 1e-9:
        return f"degenerate zero-extent Wavefront OBJ: {path}"
    return None


def scan_module(module_root: Path, check_determinism: bool = True) -> tuple[list[str], dict[str, int]]:
    problems: list[str] = []
    counts = {"files_scanned": 0, "mesh_refs": 0, "unique_stls": 0}
    models_root = (module_root / "models").resolve()
    if not models_root.is_dir():
        return [f"models directory missing under {module_root}"], counts

    referenced_stls: set[Path] = set()

    # 1. Scan all files for forbidden CAD hashes and text files for forbidden tokens / mesh URIs.
    for dirpath, dirnames, filenames in os.walk(module_root):
        dirnames[:] = sorted(d for d in dirnames if d not in (".git", "__pycache__", "build"))
        for fname in sorted(filenames):
            fpath = Path(dirpath) / fname
            rel = fpath.relative_to(module_root).as_posix()
            if fpath.is_file():
                digest = sha256_file(fpath)
                if digest in FORBIDDEN_CAD_SHA256:
                    problems.append(f"FORBIDDEN_CAD {rel}: matches SHA-256 of {FORBIDDEN_CAD_SHA256[digest]}")
            if not (rel.endswith((".xacro", ".urdf", ".sdf", ".py", ".sh")) or fname == "Dockerfile"):
                continue
            if rel in (f"scripts/{SELF_FILE}", f"scripts/checks/{SELF_FILE}"):
                continue
            counts["files_scanned"] += 1
            text = fpath.read_text(encoding="utf-8", errors="replace")

            if rel.endswith((".xacro", ".urdf", ".sdf")):
                props = dict(XACRO_PROP_RE.findall(text))
                for match in MESH_URI_RE.finditer(text):
                    raw_uri = next(g for g in match.groups() if g is not None).strip()
                    expanded = raw_uri
                    for k, v in props.items():
                        expanded = expanded.replace(f"${{{k}}}", v)
                    counts["mesh_refs"] += 1
                    if not expanded.startswith(ALLOWED_MODEL_URI_PREFIX):
                        problems.append(
                            f"MESH_ESCAPE {rel}: mesh URI {expanded!r} does not start with {ALLOWED_MODEL_URI_PREFIX!r}"
                        )
                        continue
                    sub_rel = posixpath.normpath(expanded[len(ALLOWED_MODEL_URI_PREFIX):])
                    if sub_rel.startswith("..") or sub_rel.startswith("/"):
                        problems.append(f"MESH_ESCAPE {rel}: path traversal in mesh URI {expanded!r}")
                        continue
                    disk_path = (models_root / sub_rel).resolve()
                    try:
                        disk_path.relative_to(models_root)
                    except ValueError:
                        problems.append(f"MESH_ESCAPE {rel}: resolved mesh escapes models/: {disk_path}")
                        continue
                    suffix = disk_path.suffix.lower()
                    if suffix == ".stl":
                        err = verify_binary_stl(disk_path)
                    elif suffix == ".dae":
                        err = verify_collada_dae(disk_path, models_root)
                    elif suffix == ".obj":
                        err = verify_wavefront_obj(disk_path, models_root)
                    else:
                        err = f"unsupported mesh extension {suffix!r}: {disk_path}"
                    if err:
                        problems.append(f"MESH_INVALID {rel}: {err}")
                    elif suffix == ".stl":
                        referenced_stls.add(disk_path)

    # 2. Verify every committed .stl and .dae under models/ passes format integrity.
    all_stls = sorted(models_root.rglob("*.stl"))
    counts["unique_stls"] = len(all_stls)
    if counts["unique_stls"] == 0:
        problems.append(f"NO_MESHES: zero .stl files found under {models_root}")
    for stl_path in all_stls:
        err = verify_binary_stl(stl_path)
        if err:
            problems.append(f"STL_CORRUPT {stl_path.relative_to(module_root).as_posix()}: {err}")
    for dae_path in sorted(models_root.rglob("*.dae")):
        err = verify_collada_dae(dae_path, models_root)
        if err:
            problems.append(f"DAE_CORRUPT {dae_path.relative_to(module_root).as_posix()}: {err}")
    for obj_path in sorted(models_root.rglob("*.obj")):
        err = verify_wavefront_obj(obj_path, models_root)
        if err:
            problems.append(f"OBJ_CORRUPT {obj_path.relative_to(module_root).as_posix()}: {err}")

    # 3. Verify trolley_visuals.py deterministic regeneration matches committed models/trolley_cart/meshes/.
    trolley_gen = models_root / "trolley_cart" / "trolley_visuals.py"
    trolley_meshes = models_root / "trolley_cart" / "meshes"
    if check_determinism and trolley_gen.is_file():
        with tempfile.TemporaryDirectory(prefix="trolley_det_") as tmp:
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(trolley_gen),
                    "--out-dir", tmp,
                    "--mesh-uri-prefix", "file:///opt/gazebo_sim/models/trolley_cart/meshes",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"TROLLEY_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            else:
                gen_files = sorted(p.name for p in Path(tmp).iterdir() if p.is_file())
                cur_files = sorted(p.name for p in trolley_meshes.iterdir() if p.is_file()) if trolley_meshes.is_dir() else []
                if gen_files != cur_files:
                    problems.append(f"TROLLEY_DETERMINISM: file list drift committed={cur_files} vs generated={gen_files}")
                else:
                    for name in gen_files:
                        if sha256_file(Path(tmp) / name) != sha256_file(trolley_meshes / name):
                            problems.append(f"TROLLEY_DETERMINISM: byte drift on models/trolley_cart/meshes/{name}")

    # 4. Verify generate_realsense_d455_meshes.py deterministic regeneration matches committed common sensor STLs.
    d455_gen = models_root / "common" / "generate_realsense_d455_meshes.py"
    common_meshes = models_root / "common" / "meshes"
    if check_determinism and d455_gen.is_file():
        with tempfile.TemporaryDirectory(prefix="d455_det_") as tmp:
            proc = subprocess.run(
                [sys.executable, "-B", str(d455_gen), "--out-dir", tmp],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"D455_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            else:
                for gen_path in sorted(Path(tmp).glob("*.stl")):
                    cur_path = common_meshes / gen_path.name
                    if not cur_path.is_file():
                        problems.append(f"D455_DETERMINISM: missing committed models/common/meshes/{gen_path.name}")
                    elif sha256_file(gen_path) != sha256_file(cur_path):
                        problems.append(f"D455_DETERMINISM: byte drift on models/common/meshes/{gen_path.name}")

    # 5. Verify generate_rig_cart_meshes.py deterministic regeneration matches committed lifter_amr & rolltainer STLs.
    rig_gen = models_root / "lifter_amr" / "generate_rig_cart_meshes.py"
    if check_determinism and rig_gen.is_file():
        with tempfile.TemporaryDirectory(prefix="rig_det_") as tmp:
            proc = subprocess.run(
                [sys.executable, "-B", str(rig_gen), "--models-root", tmp],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"RIG_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            else:
                for gen_path in sorted(Path(tmp).rglob("*.stl")):
                    rel_stl = gen_path.relative_to(Path(tmp))
                    cur_path = models_root / rel_stl
                    if not cur_path.is_file():
                        problems.append(f"RIG_DETERMINISM: missing committed models/{rel_stl.as_posix()}")
                    elif sha256_file(gen_path) != sha256_file(cur_path):
                        problems.append(f"RIG_DETERMINISM: byte drift on models/{rel_stl.as_posix()}")

    # 6. Verify generate_bench_amr_hull.py --all-models deterministic regeneration matches committed AMR hulls & model.stl.
    amr_gen = models_root / "common" / "generate_bench_amr_hull.py"
    if check_determinism and amr_gen.is_file():
        with tempfile.TemporaryDirectory(prefix="amr_det_") as tmp:
            proc = subprocess.run(
                [sys.executable, "-B", str(amr_gen), "--all-models", "--models-root", tmp],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"AMR_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            else:
                for gen_path in sorted(Path(tmp).rglob("*.stl")):
                    rel_stl = gen_path.relative_to(Path(tmp))
                    cur_path = models_root / rel_stl
                    if not cur_path.is_file():
                        problems.append(f"AMR_DETERMINISM: missing committed models/{rel_stl.as_posix()}")
                    elif sha256_file(gen_path) != sha256_file(cur_path):
                        problems.append(f"AMR_DETERMINISM: byte drift on models/{rel_stl.as_posix()}")

    # 7. Verify trolley_visuals.py --export-model-stl matches committed models/trolley_cart/model.stl.
    trolley_model_stl = models_root / "trolley_cart" / "model.stl"
    if check_determinism and trolley_gen.is_file() and trolley_model_stl.is_file():
        with tempfile.TemporaryDirectory(prefix="trolley_model_det_") as tmp:
            gen_stl = Path(tmp) / "model.stl"
            proc = subprocess.run(
                [sys.executable, "-B", str(trolley_gen), "--export-model-stl", str(gen_stl)],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"TROLLEY_MODEL_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            elif sha256_file(gen_stl) != sha256_file(trolley_model_stl):
                problems.append("TROLLEY_MODEL_DETERMINISM: byte drift on models/trolley_cart/model.stl")

    # 8. Verify generate_arm_amr_meshes.py deterministic regeneration matches committed arm_amr STLs.
    arm_amr_gen = models_root / "arm_amr" / "generate_arm_amr_meshes.py"
    if check_determinism and arm_amr_gen.is_file():
        with tempfile.TemporaryDirectory(prefix="arm_amr_det_") as tmp:
            proc = subprocess.run(
                [sys.executable, "-B", str(arm_amr_gen), "--models-root", tmp],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(f"ARM_AMR_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}")
            else:
                for gen_path in sorted(Path(tmp).rglob("*.stl")):
                    rel_stl = gen_path.relative_to(Path(tmp))
                    cur_path = models_root / rel_stl
                    if not cur_path.is_file():
                        problems.append(f"ARM_AMR_DETERMINISM: missing committed models/{rel_stl.as_posix()}")
                    elif sha256_file(gen_path) != sha256_file(cur_path):
                        problems.append(f"ARM_AMR_DETERMINISM: byte drift on models/{rel_stl.as_posix()}")

    # 9. Verify generate_generic_diff_drive_model.py deterministic regeneration matches models/generic_diff_drive/model.stl.
    generic_gen = models_root / "generic_diff_drive" / "generate_generic_diff_drive_model.py"
    generic_model_stl = models_root / "generic_diff_drive" / "model.stl"
    if check_determinism and generic_gen.is_file() and generic_model_stl.is_file():
        with tempfile.TemporaryDirectory(prefix="generic_model_det_") as tmp:
            gen_stl = Path(tmp) / "model.stl"
            proc = subprocess.run(
                [sys.executable, "-B", str(generic_gen), "--out", str(gen_stl)],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode != 0:
                problems.append(
                    f"GENERIC_MODEL_DETERMINISM: generator failed rc={proc.returncode}: {proc.stderr.strip()}"
                )
            elif sha256_file(gen_stl) != sha256_file(generic_model_stl):
                problems.append("GENERIC_MODEL_DETERMINISM: byte drift on models/generic_diff_drive/model.stl")

    return problems, counts


def run_selftest(real_module_root: Path) -> int:
    with tempfile.TemporaryDirectory(prefix="gazebo_mesh_law_selftest_") as tmp:
        base = Path(tmp) / "mod"
        shutil.copytree(real_module_root / "models", base / "models")
        shutil.copytree(real_module_root / "worlds", base / "worlds")
        (base / "scripts").mkdir()

        # 1. Clean copy must be GREEN.
        probs, _ = scan_module(base, check_determinism=True)
        if probs:
            print(f"FAIL selftest clean copy not GREEN: {probs}")
            return 1

        # 2. Planted out-of-folder URI must be RED.
        bad_xacro = base / "models" / "arm_amr" / "arm_amr.urdf.xacro"
        orig = bad_xacro.read_text(encoding="utf-8")
        bad_xacro.write_text(
            orig.replace(
                "${mesh_root}/arm_amr_hull_lower.stl",
                "file:///opt/external_shared/cad/body.stl",
            ),
            encoding="utf-8",
        )
        probs, _ = scan_module(base, check_determinism=False)
        bad_xacro.write_text(orig, encoding="utf-8")
        if not any("MESH_ESCAPE" in p for p in probs):
            print(f"FAIL selftest planted escape not caught: {probs}")
            return 1

        # 3. Planted missing mesh reference must be RED.
        bad_xacro.write_text(
            orig.replace(
                "arm_amr_hull_lower.stl",
                "does_not_exist_hull.stl",
            ),
            encoding="utf-8",
        )
        probs, _ = scan_module(base, check_determinism=False)
        bad_xacro.write_text(orig, encoding="utf-8")
        if not any("MESH_INVALID" in p for p in probs):
            print(f"FAIL selftest planted missing mesh not caught: {probs}")
            return 1

        # 4. Planted forbidden CAD hash check (inject exact hash into table on a dummy file).
        dummy = base / "models" / "common" / "planted_cad.bin"
        dummy.write_bytes(b"planted-cad-test-payload")
        planted_hash = sha256_file(dummy)
        FORBIDDEN_CAD_SHA256[planted_hash] = "planted selftest CAD"
        try:
            probs, _ = scan_module(base, check_determinism=False)
        finally:
            FORBIDDEN_CAD_SHA256.pop(planted_hash, None)
            dummy.unlink()
        if not any("FORBIDDEN_CAD" in p for p in probs):
            print(f"FAIL selftest planted forbidden CAD hash not caught: {probs}")
            return 1

    print("VERDICT: GREEN -- selftest 4/4 cases passed (clean GREEN, escape RED, missing RED, CAD hash RED)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--module-root",
        default=str(Path(__file__).resolve().parents[2] if (Path(__file__).resolve().parents[2] / "models").is_dir() else Path(__file__).resolve().parent.parent),
        help="Path to robot-gz-sim root",
    )
    parser.add_argument("--skip-determinism", action="store_true")
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()

    root = Path(args.module_root).resolve()
    if not root.is_dir():
        print(f"VERDICT: CANNOT RUN -- module root missing: {root}")
        return 2
    if args.selftest:
        return run_selftest(root)

    problems, counts = scan_module(root, check_determinism=not args.skip_determinism)
    for p in problems:
        print(p)
    verdict = "GREEN" if not problems else "RED"
    print(
        f"VERDICT: {verdict} -- module_root={root} scanned={counts['files_scanned']} "
        f"mesh_refs={counts['mesh_refs']} unique_stls={counts['unique_stls']} problems={len(problems)}"
    )
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
