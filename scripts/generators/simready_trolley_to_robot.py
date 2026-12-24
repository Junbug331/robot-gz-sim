#!/usr/bin/env python3
"""Offline converter: NVIDIA SimReady equipment_robot_trolley_a01 -> drivable straddle_trolley_amr meshes.

Downloads equipment_robot_trolley_a01 (CC-BY-4.0) from HuggingFace, transforms from USD (+Y fwd, -X left, +Z up)
to ROS REP-103 (+X fwd, +Y left, +Z up) via -90 deg yaw, separates articulated visual sub-assemblies
(chassis, safetypad, deduplicated wheel_unit, mast_left, mast_right, clamps_left, clamps_right),
splits faces by UDIM tile (1001..1009) shifting UVs into [0, 1], decimates with UV preservation via
pymeshlab, generates 42-deg crease vertex normals, writes Wavefront OBJ + relative MTL + resized 768px
JPEG albedo textures, builds a compact binary model.stl preview, and copies verbatim LICENSE.txt.

Runs inside an offline converter container only (usd-core, numpy, Pillow, pymeshlab).
Never installed inside the runtime simulator image.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import shutil
import struct
import tempfile
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom

ASSET_NAME = "equipment_robot_trolley_a01"
HF_API_BASE = f"https://huggingface.co/api/datasets/nvidia/simready-assets/tree/main/{ASSET_NAME}?recursive=true"
HF_RESOLVE_BASE = "https://huggingface.co/datasets/nvidia/simready-assets/resolve/main"

# Exact ROS-frame center of wheelleft_01_obj_00 (from USD joint_wheelleft_01_joint_00:
# usd=(-0.724767, +0.516635, +0.100753) -> ros=(+0.516635, +0.724767, +0.100753), visual center (+0.5166, +0.7227, +0.1008))
WHEEL_UNIT_ORIGIN_ROS = np.array([0.5166, 0.7227, 0.1008], dtype=np.float64)

PART_RULES: dict[str, tuple[str, ...]] = {
    "chassis": ("base_01_obj_00", "leverleft_01_obj_00", "leverright_01_obj_00"),
    "safetypad": ("safetypad_01_obj_00",),
    "wheel_unit": ("wheelleft_01_obj_00",),
    "mast_left": ("sliderackleft_01_obj_00",),
    "mast_right": ("sliderackright_01_obj_00",),
    "clamps_left": ("retainer_01_obj_00", "retainer_02_obj_00", "retainerLock_01_obj_00", "retainerLock_02_obj_00"),
    "clamps_right": ("retainer_03_obj_00", "retainer_04_obj_00", "retainerLock_03_obj_00", "retainerLock_04_obj_00"),
}

PART_TRI_BUDGETS: dict[str, int] = {
    "chassis": 36000,
    "safetypad": 6000,
    "wheel_unit": 3200,
    "mast_left": 10000,
    "mast_right": 10000,
    "clamps_left": 6000,
    "clamps_right": 6000,
}


def _http_get_json(url: str) -> Any:
    req = urllib.request.Request(url, headers={"User-Agent": "simready-trolley-converter/1.0"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _http_download(pair: tuple[str, Path]) -> int:
    url, dst = pair
    dst.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(url, headers={"User-Agent": "simready-trolley-converter/1.0"})
    with urllib.request.urlopen(req, timeout=240) as resp, open(dst, "wb") as fh:
        shutil.copyfileobj(resp, fh)
    return dst.stat().st_size


def download_asset(download_root: Path) -> Path:
    tree = _http_get_json(HF_API_BASE)
    files = [x for x in tree if x.get("type") == "file"]
    to_fetch: list[tuple[str, Path]] = []
    for item in files:
        rel = item["path"]
        if "/.thumbs/" in rel or "/source_assets/" in rel:
            continue
        if any(k in rel for k in ("instances_mujoco", "instances_newton", "instances_physx", "/MuJoCo/", "/Newton/", "/PhysX/")):
            continue
        # Skip huge normal & orm maps that we don't emit; keep albedo 1001..1009, USD payloads, and LICENSE.txt
        if "/Textures/" in rel and "_alb." not in rel:
            continue
        if "/.metadata/" in rel and not rel.endswith("LICENSE.txt"):
            continue
        dst = download_root / rel
        if dst.exists() and dst.stat().st_size == int(item.get("size", -1)):
            continue
        to_fetch.append((f"{HF_RESOLVE_BASE}/{rel}", dst))

    if to_fetch:
        print(f"Downloading {len(to_fetch)} files for {ASSET_NAME}...", flush=True)
        with ThreadPoolExecutor(max_workers=8) as pool:
            total = sum(pool.map(_http_download, to_fetch))
        print(f"Downloaded {total / 1e6:.2f} MB", flush=True)
    return download_root / ASSET_NAME


def _read_uvs(mesh: UsdGeom.Mesh) -> tuple[np.ndarray | None, str]:
    pv_api = UsdGeom.PrimvarsAPI(mesh)
    for name in ("st", "st0", "UVMap", "uv", "map1"):
        pv = pv_api.GetPrimvar(name)
        if pv and pv.HasValue():
            vals = pv.ComputeFlattened()
            if vals is not None and len(vals) > 0:
                return np.asarray(vals, dtype=np.float64), pv.GetInterpolation()
    return None, ""


def _write_raw_obj(
    path: Path,
    verts: np.ndarray,
    uvs: np.ndarray,
    tris_v: np.ndarray,
    tris_uv: np.ndarray,
) -> None:
    lines = ["# temp obj\n"]
    lines.extend(f"v {x:.6f} {y:.6f} {z:.6f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.6f} {v:.6f}\n" for u, v in uvs)
    for (v0, v1, v2), (t0, t1, t2) in zip(tris_v, tris_uv):
        lines.append(f"f {v0+1}/{t0+1} {v1+1}/{t1+1} {v2+1}/{t2+1}\n")
    path.write_text("".join(lines), encoding="utf-8")


def _decimate_obj_with_pymeshlab(
    src_obj: Path,
    dst_obj: Path,
    target_tris: int,
) -> tuple[int, int]:
    import pymeshlab  # type: ignore[import-not-found]

    ms = pymeshlab.MeshSet()
    ms.load_new_mesh(str(src_obj))
    in_tris = int(ms.current_mesh().face_number())
    if in_tris > target_tris and target_tris >= 16:
        ms.meshing_decimation_quadric_edge_collapse_with_texture(
            targetfacenum=int(target_tris),
            qualitythr=0.5,
            extratcoordw=2.0,
            preserveboundary=False,
            preservenormal=True,
            planarquadric=False,
        )
    out_tris = int(ms.current_mesh().face_number())
    ms.save_current_mesh(
        str(dst_obj),
        save_vertex_normal=False,
        save_wedge_texcoord=True,
        save_wedge_normal=False,
    )
    return in_tris, out_tris


def _rewrite_obj_with_crease_normals_and_mtl(
    path: Path,
    mtl_filename: str,
    mtl_name: str,
    crease_deg: float = 42.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute crease-angle split vertex normals (vn) and attach mtllib/usemtl. Returns (verts, tri_indices)."""
    text = path.read_text(encoding="utf-8")
    verts: list[tuple[float, float, float]] = []
    uvs: list[str] = []
    faces: list[list[tuple[int, int]]] = []
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("v "):
            p = line.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith("vt "):
            uvs.append(line)
        elif line.startswith("f "):
            corners: list[tuple[int, int]] = []
            for tok in line.split()[1:]:
                parts = tok.split("/")
                vi = int(parts[0]) - 1
                ti = (int(parts[1]) - 1) if (len(parts) > 1 and parts[1]) else -1
                corners.append((vi, ti))
            for k in range(1, len(corners) - 1):
                faces.append([corners[0], corners[k], corners[k + 1]])

    v_arr = np.asarray(verts, dtype=np.float64)
    f_vi = np.array([[c[0] for c in f] for f in faces], dtype=np.int32)
    e1 = v_arr[f_vi[:, 1]] - v_arr[f_vi[:, 0]]
    e2 = v_arr[f_vi[:, 2]] - v_arr[f_vi[:, 0]]
    cross = np.cross(e1, e2)
    norms = np.linalg.norm(cross, axis=1)
    unit_n = np.zeros_like(cross)
    ok = norms > 1e-12
    unit_n[ok] = cross[ok] / norms[ok, None]
    unit_n[~ok] = np.array([0.0, 0.0, 1.0])

    v_faces: list[list[int]] = [[] for _ in range(len(verts))]
    for fi in range(len(faces)):
        for ci in range(3):
            v_faces[int(f_vi[fi, ci])].append(fi)

    cos_thresh = math.cos(math.radians(crease_deg))
    n_map: dict[tuple[int, int, int], int] = {}
    n_out: list[tuple[float, float, float]] = []
    f_ni = np.empty((len(faces), 3), dtype=np.int32)

    for fi in range(len(faces)):
        nf = unit_n[fi]
        for ci in range(3):
            vi = int(f_vi[fi, ci])
            acc = np.zeros(3, dtype=np.float64)
            for gi in v_faces[vi]:
                if float(np.dot(nf, unit_n[gi])) >= cos_thresh:
                    acc += cross[gi]
            al = float(np.linalg.norm(acc))
            cn = (acc / al) if al > 1e-12 else nf
            k = (int(round(cn[0] * 1e4)), int(round(cn[1] * 1e4)), int(round(cn[2] * 1e4)))
            ni = n_map.get(k)
            if ni is None:
                ni = len(n_out)
                n_map[k] = ni
                n_out.append((float(cn[0]), float(cn[1]), float(cn[2])))
            f_ni[fi, ci] = ni

    out_lines = [
        "# Derived from NVIDIA SimReady equipment_robot_trolley_a01 (CC-BY-4.0)\n",
        f"mtllib {mtl_filename}\n",
        f"usemtl {mtl_name}\n",
    ]
    out_lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    out_lines.extend(f"{u}\n" for u in uvs)
    out_lines.extend(f"vn {nx:.4f} {ny:.4f} {nz:.4f}\n" for nx, ny, nz in n_out)
    for fi, f in enumerate(faces):
        toks = []
        for ci, (vi, ti) in enumerate(f):
            ov = vi + 1
            on = int(f_ni[fi, ci]) + 1
            if ti >= 0:
                toks.append(f"{ov}/{ti + 1}/{on}")
            else:
                toks.append(f"{ov}//{on}")
        out_lines.append("f " + " ".join(toks) + "\n")
    path.write_text("".join(out_lines), encoding="utf-8")
    return v_arr, f_vi


def _write_binary_stl(path: Path, tri_verts: np.ndarray) -> None:
    """Write binary STL from (N, 3, 3) float array."""
    n = int(tri_verts.shape[0])
    v0 = tri_verts[:, 0, :]
    v1 = tri_verts[:, 1, :]
    v2 = tri_verts[:, 2, :]
    cross = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(cross, axis=1, keepdims=True)
    normals = np.where(norms > 1e-12, cross / np.where(norms > 1e-12, norms, 1.0), np.array([0.0, 0.0, 1.0]))

    header = b"straddle_trolley_amr preview (NVIDIA SimReady CC-BY-4.0)".ljust(80, b"\x00")[:80]
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", n))
        for i in range(n):
            fh.write(
                struct.pack(
                    "<12fH",
                    float(normals[i, 0]), float(normals[i, 1]), float(normals[i, 2]),
                    float(v0[i, 0]), float(v0[i, 1]), float(v0[i, 2]),
                    float(v1[i, 0]), float(v1[i, 1]), float(v1[i, 2]),
                    float(v2[i, 0]), float(v2[i, 1]), float(v2[i, 2]),
                    0,
                )
            )


def _classify_part(prim_path: str) -> str | None:
    parts = prim_path.split("/")
    if len(parts) < 4:
        return None
    grp = parts[3]
    for part_name, prefixes in PART_RULES.items():
        if grp in prefixes:
            return part_name
    return None


def convert_trolley(out_model_dir: Path, tex_size: int = 768, jpeg_quality: int = 88) -> dict[str, Any]:
    meshes_dir = out_model_dir / "meshes"
    tex_dir = out_model_dir / "textures"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    tex_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="simready_trolley_dl_") as tmp_s:
        tmp = Path(tmp_s)
        asset_dir = download_asset(tmp / "dl")

        # 1. Copy verbatim CC-BY-4.0 LICENSE.txt
        lic_src = asset_dir / ".metadata" / "LICENSE.txt"
        if not lic_src.is_file():
            raise FileNotFoundError(f"Missing LICENSE.txt at {lic_src}")
        shutil.copy2(lic_src, out_model_dir / "LICENSE.txt")

        # 2. Export resized UDIM albedo textures (1001..1009) + relative MTL files
        src_tex_dir = asset_dir / "simready_usd" / "Textures"
        available_tiles: set[int] = set()
        for tile in range(1001, 1010):
            src_png = src_tex_dir / f"t_dt_automotive_factory_robot_trolley_a01_alb.{tile}.png"
            if not src_png.is_file():
                continue
            available_tiles.add(tile)
            dst_jpg = tex_dir / f"alb_{tile}.jpg"
            with Image.open(src_png) as im:
                im = im.convert("RGB")
                if max(im.size) > tex_size:
                    im = im.resize((tex_size, tex_size), Image.LANCZOS)
                im.save(dst_jpg, format="JPEG", quality=jpeg_quality, optimize=True)
            mtl_path = meshes_dir / f"tile_{tile}.mtl"
            mtl_path.write_text(
                f"# UDIM tile {tile} material for straddle_trolley_amr (CC-BY-4.0)\n"
                f"newmtl tile_{tile}\n"
                f"Ka 0.2500 0.2500 0.2500\n"
                f"Kd 1.0000 1.0000 1.0000\n"
                f"Ks 0.2200 0.2200 0.2200\n"
                f"Ns 48.0000\n"
                f"d 1.0000\n"
                f"illum 2\n"
                f"map_Kd ../textures/alb_{tile}.jpg\n",
                encoding="utf-8",
            )

        # 3. Traverse USD (with instance proxies) and bucket triangles by (part, udim_tile)
        sim_dir = asset_dir / "simready_usd"
        root_usd = sorted(sim_dir.glob("sm_*.usd*"))[0]
        stage = Usd.Stage.Open(str(root_usd))
        xform_cache = UsdGeom.XformCache()

        # buckets[part][tile] = list of (verts_Nx3, uvs_Mx2, tris_v_Kx3, tris_uv_Kx3)
        buckets: dict[str, dict[int, list[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]]] = {
            p: {} for p in PART_RULES
        }

        for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh):
                continue
            purpose = UsdGeom.Imageable(prim).ComputePurpose()
            if purpose in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
                continue
            path_str = str(prim.GetPath())
            if "collision" in path_str.lower() or "collider" in path_str.lower():
                continue
            part = _classify_part(path_str)
            if part is None:
                continue

            mesh = UsdGeom.Mesh(prim)
            pts = np.asarray(mesh.GetPointsAttr().Get() or [], dtype=np.float64)
            fvc = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=np.int32)
            fvi = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=np.int32)
            if len(pts) == 0 or len(fvc) == 0:
                continue

            M = np.array(xform_cache.GetLocalToWorldTransform(prim), dtype=np.float64)
            w_usd = pts @ M[:3, :3] + M[3, :3]
            # Rotate -90 deg about Z: USD (+Y fwd, -X left, +Z up) -> ROS (+X fwd, +Y left, +Z up)
            w_ros = np.column_stack([w_usd[:, 1], -w_usd[:, 0], w_usd[:, 2]])
            if part == "wheel_unit":
                w_ros = w_ros - WHEEL_UNIT_ORIGIN_ROS

            # Check orientation flip (leftHanded or negative det)
            det = float(np.linalg.det(M[:3, :3]))
            orient = mesh.GetOrientationAttr().Get()
            flip_winding = (det < 0.0) ^ (orient == UsdGeom.Tokens.leftHanded)

            uv_arr, uv_interp = _read_uvs(mesh)
            has_fv_uv = uv_arr is not None and uv_interp == "faceVarying" and len(uv_arr) == len(fvi)
            has_v_uv = uv_arr is not None and uv_interp in ("vertex", "varying") and len(uv_arr) == len(pts)
            if not (has_fv_uv or has_v_uv):
                uv_arr = np.zeros((len(pts), 2), dtype=np.float64)
                has_v_uv = True

            # Triangulate polygons (fast vectorized path for triangles & quads, fallback for n-gons)
            tri_v_list: list[np.ndarray] = []
            tri_t_list: list[np.ndarray] = []
            if np.all(fvc == 3):
                idx = fvi.reshape(-1, 3)
                tri_v_list.append(idx)
                if has_fv_uv:
                    tri_t_list.append(np.arange(len(fvi), dtype=np.int32).reshape(-1, 3))
                else:
                    tri_t_list.append(idx)
            else:
                tv: list[tuple[int, int, int]] = []
                tt: list[tuple[int, int, int]] = []
                offset = 0
                for c in fvc:
                    ci = int(c)
                    for k in range(1, ci - 1):
                        tv.append((int(fvi[offset]), int(fvi[offset + k]), int(fvi[offset + k + 1])))
                        if has_fv_uv:
                            tt.append((offset, offset + k, offset + k + 1))
                        else:
                            tt.append((int(fvi[offset]), int(fvi[offset + k]), int(fvi[offset + k + 1])))
                    offset += ci
                if tv:
                    tri_v_list.append(np.asarray(tv, dtype=np.int32))
                    tri_t_list.append(np.asarray(tt, dtype=np.int32))

            if not tri_v_list:
                continue
            tris_v = np.concatenate(tri_v_list, axis=0)
            tris_t = np.concatenate(tri_t_list, axis=0)
            if flip_winding:
                tris_v = tris_v[:, [0, 2, 1]]
                tris_t = tris_t[:, [0, 2, 1]]

            # Compute UDIM tile per triangle from UV centroid
            tri_uvs = uv_arr[tris_t]  # (K, 3, 2)
            uv_ctr = tri_uvs.mean(axis=1)
            u_tile = np.floor(np.clip(uv_ctr[:, 0], 0.0, 9.999)).astype(np.int32)
            v_tile = np.floor(np.clip(uv_ctr[:, 1], 0.0, 9.999)).astype(np.int32)
            tiles = 1001 + u_tile + 10 * v_tile

            for tile in np.unique(tiles):
                ti = int(tile)
                if ti not in available_tiles:
                    ti = min(available_tiles, key=lambda x: abs(x - ti))
                mask = tiles == tile
                sub_tv = tris_v[mask]
                sub_tt = tris_t[mask]
                # Compact vertices and UVs for this tile, shifting UVs into [0, 1]
                uniq_v, inv_v = np.unique(sub_tv, return_inverse=True)
                uniq_t, inv_t = np.unique(sub_tt, return_inverse=True)
                c_verts = w_ros[uniq_v]
                ut = (ti - 1001) % 10
                vt = (ti - 1001) // 10
                c_uvs = uv_arr[uniq_t].copy()
                c_uvs[:, 0] -= float(ut)
                c_uvs[:, 1] -= float(vt)
                c_uvs = np.clip(c_uvs, 0.0, 1.0)
                buckets[part].setdefault(ti, []).append(
                    (c_verts, c_uvs, inv_v.reshape(-1, 3).astype(np.int32), inv_t.reshape(-1, 3).astype(np.int32))
                )

        # 4. Merge, decimate, compute crease normals, and export per-(part, tile) OBJ
        manifest: dict[str, Any] = {"asset": ASSET_NAME, "license": "CC-BY-4.0", "parts": {}}
        preview_tris_list: list[np.ndarray] = []

        for part, tile_dict in buckets.items():
            total_part_tris = sum(
                sum(chunk[2].shape[0] for chunk in chunks) for chunks in tile_dict.values()
            )
            budget = PART_TRI_BUDGETS[part]
            part_files: list[dict[str, Any]] = []

            for tile in sorted(tile_dict):
                chunks = tile_dict[tile]
                v_list, u_list, tv_list, tu_list = [], [], [], []
                v_off = 0
                u_off = 0
                for cv, cu, ctv, ctu in chunks:
                    v_list.append(cv)
                    u_list.append(cu)
                    tv_list.append(ctv + v_off)
                    tu_list.append(ctu + u_off)
                    v_off += cv.shape[0]
                    u_off += cu.shape[0]
                all_v = np.concatenate(v_list, axis=0)
                all_u = np.concatenate(u_list, axis=0)
                all_tv = np.concatenate(tv_list, axis=0)
                all_tu = np.concatenate(tu_list, axis=0)
                raw_tris = int(all_tv.shape[0])
                if raw_tris == 0:
                    continue

                # Proportional target triangle budget for this tile (min 80 tris if raw > 80)
                share = max(80, int(round(budget * (raw_tris / float(max(1, total_part_tris))))))
                target = min(raw_tris, share)

                raw_obj = tmp / f"raw_{part}_u{tile}.obj"
                out_obj = meshes_dir / f"{part}_u{tile}.obj"
                _write_raw_obj(raw_obj, all_v, all_u, all_tv, all_tu)
                in_t, out_t = _decimate_obj_with_pymeshlab(raw_obj, out_obj, target)
                dec_v, dec_f = _rewrite_obj_with_crease_normals_and_mtl(
                    out_obj, f"tile_{tile}.mtl", f"tile_{tile}", crease_deg=42.0
                )

                # Collect sampled triangles for compact binary model.stl preview
                if part != "wheel_unit":
                    preview_tris_list.append(dec_v[dec_f])
                else:
                    # Place 8 wheel instances into model.stl preview
                    for xw in (0.5166, 0.2867, -0.2858, -0.5157):
                        for yw, flip_z in ((0.7227, 1.0), (-0.7227, -1.0)):
                            wv = dec_v.copy()
                            if flip_z < 0:
                                wv[:, 0] = -wv[:, 0]
                                wv[:, 1] = -wv[:, 1]
                            wv += np.array([xw, yw, 0.1008])
                            preview_tris_list.append(wv[dec_f])

                sz_kb = out_obj.stat().st_size / 1024.0
                print(f"  {part:13s} tile={tile}: {in_t:7d} -> {out_t:5d} tris ({sz_kb:6.1f} KB)", flush=True)
                part_files.append(
                    {
                        "file": f"meshes/{out_obj.name}",
                        "tile": tile,
                        "raw_tris": in_t,
                        "out_tris": out_t,
                        "bytes": out_obj.stat().st_size,
                    }
                )
            manifest["parts"][part] = part_files

        # 5. Build compact watertight-ish binary model.stl preview (decimated to ~4500 tris)
        if preview_tris_list:
            all_prev = np.concatenate(preview_tris_list, axis=0)
            prev_raw = tmp / "preview_raw.stl"
            _write_binary_stl(prev_raw, all_prev)
            import pymeshlab  # type: ignore[import-not-found]

            ms = pymeshlab.MeshSet()
            ms.load_new_mesh(str(prev_raw))
            ms.meshing_merge_close_vertices()
            if ms.current_mesh().face_number() > 4500:
                ms.meshing_decimation_quadric_edge_collapse(targetfacenum=4500, preservenormal=True)
            ms.save_current_mesh(str(out_model_dir / "model.stl"), binary=True)
            print(
                f"  model.stl preview: {ms.current_mesh().face_number()} tris "
                f"({(out_model_dir / 'model.stl').stat().st_size / 1024.0:.1f} KB)",
                flush=True,
            )

        # Clean up any unused tile_*.mtl or alb_*.jpg if a tile had zero faces
        used_tiles = {
            entry["tile"]
            for entries in manifest["parts"].values()
            for entry in entries
        }
        for tile in range(1001, 1010):
            if tile not in used_tiles:
                for p in (meshes_dir / f"tile_{tile}.mtl", tex_dir / f"alb_{tile}.jpg"):
                    if p.exists():
                        p.unlink()

        manifest["used_tiles"] = sorted(used_tiles)
        total_bytes = sum(p.stat().st_size for p in out_model_dir.rglob("*") if p.is_file())
        manifest["total_bytes"] = total_bytes
        (out_model_dir / "meshes_manifest.json").write_text(
            json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
        )
        print(f"TOTAL MODEL ASSETS: {total_bytes / (1024 * 1024):.2f} MB", flush=True)
        return manifest


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out-dir", type=Path, required=True, help="Output models/straddle_trolley_amr directory")
    ap.add_argument("--tex-size", type=int, default=768)
    ap.add_argument("--jpeg-quality", type=int, default=88)
    args = ap.parse_args()
    convert_trolley(args.out_dir.resolve(), tex_size=args.tex_size, jpeg_quality=args.jpeg_quality)


if __name__ == "__main__":
    main()
