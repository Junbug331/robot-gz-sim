#!/usr/bin/env python3
"""Offline converter: NVIDIA SimReady OpenUSD assets -> Gazebo Jetty SDF + deduplicated OBJ + PBR + primitive collisions.

Requires (offline converter container only): usd-core (pxr), Pillow (PIL), numpy, and optionally pymeshlab
for UV-preserving quadric decimation of ultra-dense meshes (--max-tris).
Never installed inside the runtime simulator container.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import re
import shutil
import tempfile
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

HF_API_BASE = "https://huggingface.co/api/datasets/nvidia/simready-assets/tree/main"
HF_RESOLVE_BASE = "https://huggingface.co/datasets/nvidia/simready-assets/resolve/main"


def _http_get_json(url: str) -> Any:
    req = urllib.request.Request(url, headers={"User-Agent": "simready-to-gazebo/1.1"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read().decode("utf-8"))


def _http_download(url: str, dst: Path) -> int:
    dst.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(url, headers={"User-Agent": "simready-to-gazebo/1.1"})
    with urllib.request.urlopen(req, timeout=180) as r, open(dst, "wb") as fh:
        shutil.copyfileobj(r, fh)
    return dst.stat().st_size


def download_simready_asset(asset_name: str, download_root: Path) -> dict[str, Any]:
    """Selectively download only needed USD, Textures, and LICENSE files (skipping .thumbs and source_assets)."""
    tree = _http_get_json(f"{HF_API_BASE}/{asset_name}?recursive=true")
    files = [x for x in tree if x.get("type") == "file"]
    raw_repo_bytes = sum(int(x.get("size", 0)) for x in files)

    asset_dir = download_root / asset_name
    asset_dir.mkdir(parents=True, exist_ok=True)
    downloaded_bytes = 0
    downloaded_files = 0
    to_fetch: list[tuple[str, Path]] = []
    for item in files:
        rel = item["path"]
        sub = rel[len(asset_name) + 1 :] if rel.startswith(asset_name + "/") else rel
        if "/.thumbs/" in rel or ".thumbs/" in sub:
            continue
        if "/source_assets/" in rel or sub.startswith("source_assets/"):
            continue
        if sub.startswith(".metadata/") and not sub.endswith("LICENSE.txt"):
            continue
        dst = download_root / rel
        if dst.exists() and dst.stat().st_size == int(item.get("size", -1)):
            downloaded_bytes += dst.stat().st_size
            downloaded_files += 1
            continue
        to_fetch.append((f"{HF_RESOLVE_BASE}/{rel}", dst))

    if to_fetch:
        with ThreadPoolExecutor(max_workers=8) as pool:
            for sz in pool.map(lambda pair: _http_download(pair[0], pair[1]), to_fetch):
                downloaded_bytes += sz
                downloaded_files += 1

    return {
        "asset_name": asset_name,
        "raw_repo_bytes": raw_repo_bytes,
        "downloaded_bytes": downloaded_bytes,
        "downloaded_files": downloaded_files,
        "local_dir": str(asset_dir),
    }


def _find_root_usd(asset_dir: Path) -> Path:
    sim_dir = asset_dir / "simready_usd"
    candidates = (
        sorted(sim_dir.glob("sm_*.usd"))
        + sorted(sim_dir.glob("sm_*.usda"))
        + sorted(sim_dir.glob("*.usd"))
        + sorted(sim_dir.glob("*.usda"))
    )
    if not candidates:
        raise FileNotFoundError(f"No root .usd/.usda found in {sim_dir}")
    return candidates[0]


def _resolve_asset_path(raw_path: str, base_dirs: list[Path]) -> Path | None:
    if not raw_path:
        return None
    p = Path(raw_path)
    if p.is_file():
        return p
    for bd in base_dirs:
        cand = (bd / raw_path).resolve()
        if cand.is_file():
            return cand
    name = Path(raw_path.replace("\\", "/")).name
    for bd in base_dirs:
        for hit in bd.rglob(name):
            if hit.is_file():
                return hit
    return None


def _is_normal_filename(name: str) -> bool:
    low = name.lower()
    return bool(re.search(r"(^|[^a-z])(normal|norm|nor|nrm)([^a-z]|$)", low)) or "normal" in low


def _is_orm_filename(name: str) -> bool:
    low = name.lower()
    if _is_normal_filename(low):
        return False
    return bool(re.search(r"(^|[^a-z])orm([^a-z]|$)", low))


def _extract_material_info(mat_prim: Usd.Prim | None, base_dirs: list[Path]) -> dict[str, Any]:
    info: dict[str, Any] = {
        "name": mat_prim.GetName() if (mat_prim and mat_prim.IsValid()) else "default",
        "albedo_path": None,
        "normal_path": None,
        "orm_path": None,
        "roughness_path": None,
        "metalness_path": None,
        "diffuse_rgb": [0.75, 0.75, 0.75],
        "roughness": 0.65,
        "metalness": 0.05,
    }
    if not mat_prim or not mat_prim.IsValid():
        return info

    for child in mat_prim.GetChildren():
        if not child.IsA(UsdShade.Shader):
            continue
        shader = UsdShade.Shader(child)
        sid = shader.GetIdAttr().Get() or ""
        sname = child.GetName().lower()

        if "omnipbr" in str(sid).lower() or "omnipbr" in sname:
            for inp_name, key in (
                ("diffuse_texture", "albedo_path"),
                ("normalmap_texture", "normal_path"),
                ("reflectionroughness_texture", "roughness_path"),
                ("metallic_texture", "metalness_path"),
            ):
                inp = shader.GetInput(inp_name)
                val = inp.Get() if inp else None
                if val is not None:
                    ap = val.resolvedPath or val.path if isinstance(val, Sdf.AssetPath) else ""
                    rp = _resolve_asset_path(ap, base_dirs)
                    if rp is not None:
                        if _is_orm_filename(rp.name) and key in ("roughness_path", "metalness_path"):
                            info["orm_path"] = rp
                        else:
                            info[key] = rp
            for inp_name, key in (
                ("diffuse_color_constant", "diffuse_rgb"),
                ("reflection_roughness_constant", "roughness"),
                ("metallic_constant", "metalness"),
            ):
                inp = shader.GetInput(inp_name)
                val = inp.Get() if inp else None
                if val is not None:
                    if key == "diffuse_rgb" and hasattr(val, "__len__"):
                        info[key] = [float(val[0]), float(val[1]), float(val[2])]
                    elif key != "diffuse_rgb":
                        info[key] = float(val)

        if str(sid) == "UsdUVTexture":
            inp = shader.GetInput("file")
            val = inp.Get() if inp else None
            if val is not None:
                ap = val.resolvedPath or val.path if isinstance(val, Sdf.AssetPath) else ""
                rp = _resolve_asset_path(ap, base_dirs)
                if rp is not None:
                    low = rp.name.lower()
                    if _is_normal_filename(low) or "normal" in sname:
                        info["normal_path"] = info["normal_path"] or rp
                    elif _is_orm_filename(low) or sname == "orm":
                        info["orm_path"] = rp
                    elif "alb" in low or "diff" in low or "basecolor" in low or "albedo" in sname:
                        info["albedo_path"] = info["albedo_path"] or rp

    return info


def _optimize_textures(
    mat_info: dict[str, Any],
    tex_out_dir: Path,
    *,
    max_tex_size: int,
    jpeg_quality: int = 86,
    dedup_cache: dict[str, str],
) -> dict[str, Any]:
    """Downscale textures to <= max_tex_size and unpack ORM -> roughness + metalness maps."""
    tex_out_dir.mkdir(parents=True, exist_ok=True)
    res: dict[str, Any] = {
        "albedo_rel": None,
        "normal_rel": None,
        "roughness_rel": None,
        "metalness_rel": None,
        "diffuse_rgb": mat_info["diffuse_rgb"],
        "roughness": mat_info["roughness"],
        "metalness": mat_info["metalness"],
    }

    def _resize(im: Image.Image) -> Image.Image:
        w, h = im.size
        if max(w, h) > max_tex_size:
            scale = max_tex_size / float(max(w, h))
            im = im.resize((max(1, int(round(w * scale))), max(1, int(round(h * scale)))), Image.LANCZOS)
        return im

    def _save_dedup(im: Image.Image, stem: str, ext: str, **save_kw: Any) -> str:
        safe = "".join(c if (c.isalnum() or c in "_-") else "_" for c in stem)[:48]
        tmp = tex_out_dir / f".tmp_{safe}.{ext}"
        im.save(tmp, **save_kw)
        h = hashlib.sha256(tmp.read_bytes()).hexdigest()[:12]
        key = f"{h}.{ext}"
        if key in dedup_cache:
            tmp.unlink()
            return dedup_cache[key]
        final_name = f"{safe}_{h}.{ext}"
        final_path = tex_out_dir / final_name
        tmp.rename(final_path)
        dedup_cache[key] = f"materials/textures/{final_name}"
        return dedup_cache[key]

    if mat_info["albedo_path"]:
        with Image.open(mat_info["albedo_path"]) as im:
            im = _resize(im)
            if im.mode in ("RGBA", "LA") and im.getchannel("A").getextrema()[0] < 250:
                res["albedo_rel"] = _save_dedup(im.convert("RGBA"), f"{mat_info['name']}_alb", "png", optimize=True)
            else:
                res["albedo_rel"] = _save_dedup(im.convert("RGB"), f"{mat_info['name']}_alb", "jpg", quality=jpeg_quality, optimize=True)

    if mat_info["normal_path"]:
        with Image.open(mat_info["normal_path"]) as im:
            im = _resize(im.convert("RGB"))
            # Save normal map as high-quality JPEG (or PNG if tiny) to keep repo compact
            res["normal_rel"] = _save_dedup(im, f"{mat_info['name']}_nor", "jpg", quality=92, optimize=True)

    # Cap metalness <= 0.65 so metallic props retain diffuse shading in OGRE2 worlds without an HDR IBL cubemap.
    MAX_OGRE_METAL = 0.65
    MAX_OGRE_METAL_U8 = int(round(MAX_OGRE_METAL * 255))
    res["metalness"] = min(float(res["metalness"]), MAX_OGRE_METAL)

    if mat_info["orm_path"]:
        with Image.open(mat_info["orm_path"]) as im:
            im = _resize(im.convert("RGB"))
            arr = np.asarray(im, dtype=np.uint8)
            g_ch = arr[:, :, 1]  # Roughness
            b_ch = np.minimum(arr[:, :, 2], MAX_OGRE_METAL_U8)  # Metalness (capped for non-IBL OGRE2)
            if int(g_ch.max()) - int(g_ch.min()) <= 6:
                res["roughness"] = round(float(g_ch.mean()) / 255.0, 4)
            else:
                res["roughness_rel"] = _save_dedup(Image.fromarray(g_ch, mode="L"), f"{mat_info['name']}_rough", "jpg", quality=88, optimize=True)
            if int(b_ch.max()) - int(b_ch.min()) <= 6:
                res["metalness"] = round(min(float(b_ch.mean()) / 255.0, MAX_OGRE_METAL), 4)
            else:
                res["metalness_rel"] = _save_dedup(Image.fromarray(b_ch, mode="L"), f"{mat_info['name']}_metal", "jpg", quality=88, optimize=True)
    else:
        if mat_info["roughness_path"]:
            with Image.open(mat_info["roughness_path"]) as im:
                res["roughness_rel"] = _save_dedup(_resize(im.convert("L")), f"{mat_info['name']}_rough", "jpg", quality=88, optimize=True)
        if mat_info["metalness_path"]:
            with Image.open(mat_info["metalness_path"]) as im:
                arr_m = np.minimum(np.asarray(_resize(im.convert("L")), dtype=np.uint8), MAX_OGRE_METAL_U8)
                res["metalness_rel"] = _save_dedup(Image.fromarray(arr_m, mode="L"), f"{mat_info['name']}_metal", "jpg", quality=88, optimize=True)

    return res


def _read_primvar_uvs(mesh: UsdGeom.Mesh) -> tuple[np.ndarray | None, str]:
    pv_api = UsdGeom.PrimvarsAPI(mesh)
    for name in ("st", "st0", "UVMap", "uv", "map1"):
        pv = pv_api.GetPrimvar(name)
        if pv and pv.HasValue():
            vals = pv.ComputeFlattened()
            if vals is not None and len(vals) > 0:
                return np.asarray(vals, dtype=np.float64), pv.GetInterpolation()
    return None, ""


def _ensure_crease_normals_obj(path: Path, crease_deg: float = 42.0) -> bool:
    """Compute crease-angle split vertex normals (vn) for an OBJ that lacks them.

    OGRE2 PBR requires explicit vertex normals (vn) to shade Wavefront OBJ meshes;
    splitting at crease_deg keeps 90-deg box/shelf corners sharp while keeping curved
    drums/cones smooth. Returns True if the file was rewritten.
    """
    text = path.read_text(encoding="utf-8")
    verts: list[tuple[float, float, float]] = []
    uvs: list[str] = []
    faces: list[list[tuple[int, int]]] = []  # list of [(vi0, vti0_or_-1), ...]
    has_vn = False
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith(("mtllib ", "usemtl ")):
            continue
        if line.startswith("v "):
            p = line.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith("vt "):
            uvs.append(line)
        elif line.startswith("vn "):
            has_vn = True
        elif line.startswith("f "):
            corners: list[tuple[int, int]] = []
            for tok in line.split()[1:]:
                parts = tok.split("/")
                vi = int(parts[0]) - 1
                ti = (int(parts[1]) - 1) if (len(parts) > 1 and parts[1]) else -1
                corners.append((vi, ti))
            for k in range(1, len(corners) - 1):
                faces.append([corners[0], corners[k], corners[k + 1]])
    if has_vn or not verts or not faces:
        return False

    v_arr = np.asarray(verts, dtype=np.float64)
    n_faces = len(faces)
    f_vi = np.array([[c[0] for c in f] for f in faces], dtype=np.int32)
    e1 = v_arr[f_vi[:, 1]] - v_arr[f_vi[:, 0]]
    e2 = v_arr[f_vi[:, 2]] - v_arr[f_vi[:, 0]]
    cross = np.cross(e1, e2)
    norms = np.linalg.norm(cross, axis=1)
    unit_n = np.zeros_like(cross)
    ok = norms > 1e-12
    unit_n[ok] = cross[ok] / norms[ok, None]
    unit_n[~ok] = np.array([0.0, 0.0, 1.0])

    # Build vertex -> incident faces adjacency
    v_faces: list[list[int]] = [[] for _ in range(len(verts))]
    for fi in range(n_faces):
        for ci in range(3):
            v_faces[int(f_vi[fi, ci])].append(fi)

    cos_thresh = math.cos(math.radians(crease_deg))
    n_map: dict[tuple[int, int, int], int] = {}
    n_out: list[tuple[float, float, float]] = []
    f_ni = np.empty((n_faces, 3), dtype=np.int32)

    for fi in range(n_faces):
        nf = unit_n[fi]
        for ci in range(3):
            vi = int(f_vi[fi, ci])
            acc = np.zeros(3, dtype=np.float64)
            for gi in v_faces[vi]:
                if float(np.dot(nf, unit_n[gi])) >= cos_thresh:
                    acc += cross[gi]  # area-weighted normal
            al = float(np.linalg.norm(acc))
            cn = (acc / al) if al > 1e-12 else nf
            k = (int(round(cn[0] * 1e4)), int(round(cn[1] * 1e4)), int(round(cn[2] * 1e4)))
            ni = n_map.get(k)
            if ni is None:
                ni = len(n_out)
                n_map[k] = ni
                n_out.append((float(cn[0]), float(cn[1]), float(cn[2])))
            f_ni[fi, ci] = ni

    out_lines = ["# Converted from NVIDIA SimReady OpenUSD (CC-BY-4.0)\n"]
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
    return True


def _dedup_and_write_obj(
    path: Path,
    verts: np.ndarray,
    normals: np.ndarray | None,
    uvs: np.ndarray | None,
    tris: list[tuple[tuple[int, int, int], ...]],
    *,
    max_tris: int = 0,
) -> int:
    """Write a deduplicated Wavefront OBJ, optionally applying UV-preserving quadric decimation if > max_tris."""
    path.parent.mkdir(parents=True, exist_ok=True)

    # Deduplicate positions, UVs, and normals cleanly by quantized key
    v_map: dict[tuple[int, int, int], int] = {}
    v_out: list[tuple[float, float, float]] = []
    v_remap = np.empty(len(verts), dtype=np.int32)
    for i, (x, y, z) in enumerate(verts):
        k = (int(round(x * 1e5)), int(round(y * 1e5)), int(round(z * 1e5)))
        ni = v_map.get(k)
        if ni is None:
            ni = len(v_out)
            v_map[k] = ni
            v_out.append((float(x), float(y), float(z)))
        v_remap[i] = ni

    t_out: list[tuple[float, float]] = []
    t_remap: np.ndarray | None = None
    if uvs is not None and len(uvs) > 0:
        t_map: dict[tuple[int, int], int] = {}
        t_remap = np.empty(len(uvs), dtype=np.int32)
        for i, (u, v) in enumerate(uvs):
            k = (int(round(u * 1e5)), int(round(v * 1e5)))
            ni = t_map.get(k)
            if ni is None:
                ni = len(t_out)
                t_map[k] = ni
                t_out.append((float(u), float(v)))
            t_remap[i] = ni

    n_out: list[tuple[float, float, float]] = []
    n_remap: np.ndarray | None = None
    if normals is not None and len(normals) > 0:
        n_map: dict[tuple[int, int, int], int] = {}
        n_remap = np.empty(len(normals), dtype=np.int32)
        for i, (nx, ny, nz) in enumerate(normals):
            k = (int(round(nx * 1e4)), int(round(ny * 1e4)), int(round(nz * 1e4)))
            ni = n_map.get(k)
            if ni is None:
                ni = len(n_out)
                n_map[k] = ni
                n_out.append((float(nx), float(ny), float(nz)))
            n_remap[i] = ni

    lines = ["# Converted from NVIDIA SimReady OpenUSD (CC-BY-4.0)\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in v_out)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in t_out)
    lines.extend(f"vn {nx:.4f} {ny:.4f} {nz:.4f}\n" for nx, ny, nz in n_out)

    has_uv = t_remap is not None
    has_vn = n_remap is not None
    kept_tris = 0
    for tri in tris:
        v0 = int(v_remap[tri[0][0]])
        v1 = int(v_remap[tri[1][0]])
        v2 = int(v_remap[tri[2][0]])
        if v0 == v1 or v1 == v2 or v2 == v0:
            continue
        toks = []
        for vi, ti, ni in tri:
            ov = int(v_remap[vi]) + 1
            ot = (int(t_remap[ti]) + 1) if (has_uv and ti >= 0) else 0
            on = (int(n_remap[ni]) + 1) if (has_vn and ni >= 0) else 0
            if ot and on:
                toks.append(f"{ov}/{ot}/{on}")
            elif ot:
                toks.append(f"{ov}/{ot}")
            elif on:
                toks.append(f"{ov}//{on}")
            else:
                toks.append(f"{ov}")
        lines.append("f " + " ".join(toks) + "\n")
        kept_tris += 1

    path.write_text("".join(lines), encoding="utf-8")

    # Optional UV-preserving quadric decimation via pymeshlab when mesh exceeds max_tris
    if max_tris > 0 and kept_tris > max_tris:
        try:
            import pymeshlab  # type: ignore

            ms = pymeshlab.MeshSet()
            ms.load_new_mesh(str(path))
            dec_ok = False
            if has_uv:
                try:
                    ms.meshing_decimation_quadric_edge_collapse_with_texture(
                        targetfacenum=max_tris,
                        preservenormal=True,
                        planarquadric=True,
                    )
                    dec_ok = True
                except Exception:
                    ms = pymeshlab.MeshSet()
                    ms.load_new_mesh(str(path))
            if not dec_ok:
                ms.meshing_decimation_quadric_edge_collapse(
                    targetfacenum=max_tris,
                    preservenormal=True,
                    planarquadric=True,
                )
            # Save decimated OBJ without smoothed vertex normals (lets OGRE2 shade sharp 90-deg edges cleanly)
            with tempfile.TemporaryDirectory() as td:
                tmp_obj = Path(td) / "dec.obj"
                ms.save_current_mesh(str(tmp_obj), save_wedge_texcoord=(has_uv and dec_ok), save_vertex_normal=False, save_polygonal=False)
                # Strip mtllib/usemtl lines so Gazebo uses SDF <pbr><metal> cleanly
                clean = [ln for ln in tmp_obj.read_text(encoding="utf-8").splitlines(True) if not ln.startswith(("mtllib ", "usemtl "))]
                path.write_text("".join(clean), encoding="utf-8")
            _ensure_crease_normals_obj(path, crease_deg=42.0)
            kept_tris = int(ms.current_mesh().face_number())
        except Exception as exc:
            print(f"  [warn] pymeshlab decimation skipped for {path.name}: {exc}")

    return kept_tris


def convert_asset(
    asset_dir: Path,
    out_model_dir: Path,
    *,
    max_tex_size: int = 512,
    max_tris_per_model: int = 10000,
    collision_shape: str = "auto",
    static_model: bool = True,
    uri_prefix: str = "file:///opt/gazebo_sim/models/simready",
) -> dict[str, Any]:
    root_usd = _find_root_usd(asset_dir)
    stage = Usd.Stage.Open(str(root_usd))
    if stage is None:
        raise RuntimeError(f"Failed to open USD stage {root_usd}")

    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
    up_axis = UsdGeom.GetStageUpAxis(stage) or UsdGeom.Tokens.z
    y_to_z = str(up_axis).upper() == "Y"

    base_dirs = [root_usd.parent, root_usd.parent / "payloads", root_usd.parent / "Textures", asset_dir]

    friction_mu = 0.70
    density_kg_m3 = 400.0
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.MaterialAPI):
            pm = UsdPhysics.MaterialAPI(prim)
            sf = pm.GetStaticFrictionAttr().Get()
            if sf is not None and sf > 0:
                friction_mu = float(sf)
            dn = pm.GetDensityAttr().Get()
            if dn is not None and dn > 0:
                density_kg_m3 = float(dn)

    xform_cache = UsdGeom.XformCache()
    mat_groups: dict[str, dict[str, Any]] = {}
    all_pts_list: list[np.ndarray] = []

    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        purpose = img.ComputePurpose()
        if purpose in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
            continue
        p_low = prim.GetPath().pathString.lower()
        if "collid" in p_low or "collision" in p_low:
            continue

        mesh = UsdGeom.Mesh(prim)
        pts_raw = mesh.GetPointsAttr().Get()
        fvc_raw = mesh.GetFaceVertexCountsAttr().Get()
        fvi_raw = mesh.GetFaceVertexIndicesAttr().Get()
        if not pts_raw or not fvc_raw or not fvi_raw:
            continue

        xf = xform_cache.GetLocalToWorldTransform(prim)
        pts_np = np.empty((len(pts_raw), 3), dtype=np.float64)
        for i, p in enumerate(pts_raw):
            wp = xf.Transform(Gf.Vec3d(p[0], p[1], p[2])) * meters_per_unit
            pts_np[i] = (wp[0], -wp[2], wp[1]) if y_to_z else (wp[0], wp[1], wp[2])
        all_pts_list.append(pts_np)

        n_raw = mesh.GetNormalsAttr().Get()
        n_interp = mesh.GetNormalsInterpolation()
        n_np: np.ndarray | None = None
        if n_raw is not None and len(n_raw) > 0:
            rot_xf = xf.GetInverse().GetTranspose()
            n_np = np.empty((len(n_raw), 3), dtype=np.float64)
            for i, nv in enumerate(n_raw):
                wn = rot_xf.TransformDir(Gf.Vec3d(nv[0], nv[1], nv[2]))
                ln = wn.GetLength()
                if ln > 1e-9:
                    wn = wn / ln
                n_np[i] = (wn[0], -wn[2], wn[1]) if y_to_z else (wn[0], wn[1], wn[2])

        uv_np, uv_interp = _read_primvar_uvs(mesh)

        n_faces = len(fvc_raw)
        default_mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        default_mat_prim = default_mat.GetPrim() if default_mat else None
        face_mats: list[Usd.Prim | None] = [default_mat_prim] * n_faces

        for sub in UsdGeom.Subset.GetAllGeomSubsets(mesh):
            if sub.GetElementTypeAttr().Get() != UsdGeom.Tokens.face:
                continue
            sub_mat, _ = UsdShade.MaterialBindingAPI(sub.GetPrim()).ComputeBoundMaterial()
            if sub_mat and sub_mat.GetPrim().IsValid():
                idxs = sub.GetIndicesAttr().Get()
                if idxs is not None:
                    for fi in idxs:
                        if 0 <= int(fi) < n_faces:
                            face_mats[int(fi)] = sub_mat.GetPrim()

        fv_off = 0
        for fi, cnt in enumerate(fvc_raw):
            cnt = int(cnt)
            mprim = face_mats[fi]
            mkey = mprim.GetPath().pathString if (mprim and mprim.IsValid()) else "__default__"
            grp = mat_groups.get(mkey)
            if grp is None:
                grp = {"mat_prim": mprim, "verts": [], "normals": [], "uvs": [], "tris": []}
                mat_groups[mkey] = grp

            base_v = len(grp["verts"])
            base_t = len(grp["uvs"])
            base_n = len(grp["normals"])
            corner_triples: list[tuple[int, int, int]] = []
            for ci in range(cnt):
                fvi_pos = fv_off + ci
                vi = int(fvi_raw[fvi_pos])
                grp["verts"].append(pts_np[vi])
                out_vi = base_v + ci

                out_ti = -1
                if uv_np is not None:
                    if uv_interp == UsdGeom.Tokens.faceVarying and fvi_pos < len(uv_np):
                        grp["uvs"].append(uv_np[fvi_pos])
                        out_ti = base_t + ci
                    elif uv_interp == UsdGeom.Tokens.vertex and vi < len(uv_np):
                        grp["uvs"].append(uv_np[vi])
                        out_ti = base_t + ci

                out_ni = -1
                if n_np is not None:
                    if n_interp == UsdGeom.Tokens.faceVarying and fvi_pos < len(n_np):
                        grp["normals"].append(n_np[fvi_pos])
                        out_ni = base_n + ci
                    elif n_interp == UsdGeom.Tokens.vertex and vi < len(n_np):
                        grp["normals"].append(n_np[vi])
                        out_ni = base_n + ci
                    elif n_interp == UsdGeom.Tokens.uniform and fi < len(n_np):
                        grp["normals"].append(n_np[fi])
                        out_ni = base_n + ci

                corner_triples.append((out_vi, out_ti, out_ni))

            for k in range(1, cnt - 1):
                grp["tris"].append((corner_triples[0], corner_triples[k], corner_triples[k + 1]))
            fv_off += cnt

    if not all_pts_list:
        raise RuntimeError(f"No visible meshes extracted from {root_usd}")

    all_pts = np.concatenate(all_pts_list, axis=0)
    p_min = all_pts.min(axis=0)
    p_max = all_pts.max(axis=0)
    size = p_max - p_min
    shift = np.array([0.5 * (p_min[0] + p_max[0]), 0.5 * (p_min[1] + p_max[1]), p_min[2]], dtype=np.float64)

    if out_model_dir.exists():
        shutil.rmtree(out_model_dir)
    out_model_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = out_model_dir / "meshes"
    tex_dir = out_model_dir / "materials" / "textures"

    raw_total_tris = sum(len(g["tris"]) for g in mat_groups.values())
    model_name = out_model_dir.name
    base_uri = f"{uri_prefix.rstrip('/')}/{model_name}" if uri_prefix else ""

    dedup_cache: dict[str, str] = {}
    visual_xml_parts: list[str] = []
    final_total_tris = 0
    mat_reports: list[dict[str, Any]] = []

    for idx, (_mkey, grp) in enumerate(sorted(mat_groups.items())):
        if not grp["tris"]:
            continue
        v_arr = np.asarray(grp["verts"], dtype=np.float64) - shift
        n_arr = np.asarray(grp["normals"], dtype=np.float64) if grp["normals"] else None
        uv_arr = np.asarray(grp["uvs"], dtype=np.float64) if grp["uvs"] else None

        # Allocate per-material triangle budget proportionally when model exceeds max_tris_per_model
        part_budget = 0
        if max_tris_per_model > 0 and raw_total_tris > max_tris_per_model:
            part_budget = max(32, int(round(max_tris_per_model * (len(grp["tris"]) / float(raw_total_tris)))))

        mesh_name = f"part_{idx:02d}.obj"
        kept_tris = _dedup_and_write_obj(
            meshes_dir / mesh_name, v_arr, n_arr, uv_arr, grp["tris"], max_tris=part_budget
        )
        final_total_tris += kept_tris

        minfo = _extract_material_info(grp["mat_prim"], base_dirs)
        tex = _optimize_textures(minfo, tex_dir, max_tex_size=max_tex_size, dedup_cache=dedup_cache)
        mat_reports.append({"material": minfo["name"], "raw_tris": len(grp["tris"]), "tris": kept_tris, **tex})

        def _u(rel: str) -> str:
            return f"{base_uri}/{rel}" if base_uri else rel

        pbr_lines = []
        if tex["albedo_rel"]:
            pbr_lines.append(f"            <albedo_map>{_u(tex['albedo_rel'])}</albedo_map>")
        if tex["normal_rel"]:
            pbr_lines.append(f"            <normal_map>{_u(tex['normal_rel'])}</normal_map>")
        if tex["roughness_rel"]:
            pbr_lines.append(f"            <roughness_map>{_u(tex['roughness_rel'])}</roughness_map>")
        else:
            pbr_lines.append(f"            <roughness>{tex['roughness']:.4f}</roughness>")
        if tex["metalness_rel"]:
            pbr_lines.append(f"            <metalness_map>{_u(tex['metalness_rel'])}</metalness_map>")
        else:
            pbr_lines.append(f"            <metalness>{tex['metalness']:.4f}</metalness>")

        if tex["albedo_rel"]:
            dr, dg, db = (1.0, 1.0, 1.0)
        else:
            # Convert OpenUSD linear diffuse_color_constant to sRGB for Gazebo OGRE2 <diffuse>.
            dr, dg, db = tuple(max(0.0, min(1.0, float(c))) ** (1.0 / 2.2) for c in tex["diffuse_rgb"])
        visual_xml_parts.append(
            f"""      <visual name="vis_{idx:02d}">
        <geometry>
          <mesh><uri>{_u(f'meshes/{mesh_name}')}</uri></mesh>
        </geometry>
        <material>
          <ambient>{dr:.3f} {dg:.3f} {db:.3f} 1</ambient>
          <diffuse>{dr:.3f} {dg:.3f} {db:.3f} 1</diffuse>
          <specular>0.15 0.15 0.15 1</specular>
          <pbr>
            <metal>
{chr(10).join(pbr_lines)}
            </metal>
          </pbr>
        </material>
      </visual>"""
        )

    sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
    shape = collision_shape
    if shape == "auto":
        low_name = asset_dir.name.lower()
        if any(k in low_name for k in ("cup", "can", "bottle", "drum", "barrel", "jar", "cone")):
            shape = "cylinder"
        else:
            shape = "box"

    if shape == "cylinder":
        rad = 0.25 * (sx + sy)
        col_geom = f"<cylinder><radius>{rad:.5f}</radius><length>{sz:.5f}</length></cylinder>"
        vol = math.pi * rad * rad * sz
        mass = max(0.10, min(50.0, 0.20 * density_kg_m3 * vol))
        ixx = iyy = mass * (3.0 * rad * rad + sz * sz) / 12.0
        izz = 0.5 * mass * rad * rad
    else:
        col_geom = f"<box><size>{sx:.5f} {sy:.5f} {sz:.5f}</size></box>"
        vol = sx * sy * sz
        mass = max(0.20, min(120.0, 0.25 * density_kg_m3 * vol))
        ixx = mass * (sy * sy + sz * sz) / 12.0
        iyy = mass * (sx * sx + sz * sz) / 12.0
        izz = mass * (sx * sx + sy * sy) / 12.0

    sdf_text = f"""<?xml version="1.0"?>
<!-- Converted offline from NVIDIA SimReady ({asset_dir.name}, CC-BY-4.0) via simready_to_gazebo.py -->
<sdf version="1.9">
  <model name="{model_name}">
    <static>{"true" if static_model else "false"}</static>
    <link name="body">
      <inertial>
        <pose>0 0 {0.5 * sz:.5f} 0 0 0</pose>
        <mass>{mass:.4f}</mass>
        <inertia>
          <ixx>{max(ixx, 1e-5):.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{max(iyy, 1e-5):.6f}</iyy><iyz>0</iyz>
          <izz>{max(izz, 1e-5):.6f}</izz>
        </inertia>
      </inertial>
      <collision name="primitive_col">
        <pose>0 0 {0.5 * sz:.5f} 0 0 0</pose>
        <geometry>{col_geom}</geometry>
        <surface>
          <friction><ode><mu>{friction_mu:.3f}</mu><mu2>{friction_mu:.3f}</mu2></ode></friction>
        </surface>
      </collision>
{chr(10).join(visual_xml_parts)}
    </link>
  </model>
</sdf>
"""
    (out_model_dir / "model.sdf").write_text(sdf_text, encoding="utf-8")

    cfg_text = f"""<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>NVIDIA SimReady (CC-BY-4.0), converted offline for Gazebo Jetty</name></author>
  <description>Converted from huggingface.co/datasets/nvidia/simready-assets/{asset_dir.name} with primitive collision and optimized PBR textures.</description>
</model>
"""
    (out_model_dir / "model.config").write_text(cfg_text, encoding="utf-8")

    out_bytes = sum(p.stat().st_size for p in out_model_dir.rglob("*") if p.is_file())
    report = {
        "asset": asset_dir.name,
        "source_url": f"https://huggingface.co/datasets/nvidia/simready-assets/tree/main/{asset_dir.name}",
        "license": "CC-BY-4.0",
        "static": static_model,
        "up_axis": str(up_axis),
        "meters_per_unit": meters_per_unit,
        "bbox_xyz_m": [round(sx, 4), round(sy, 4), round(sz, 4)],
        "collision_shape": shape,
        "mass_kg": round(mass, 3),
        "friction_mu": round(friction_mu, 3),
        "raw_triangles": raw_total_tris,
        "final_triangles": final_total_tris,
        "materials": mat_reports,
        "converted_bytes": out_bytes,
    }
    (out_model_dir / "conversion_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--assets", nargs="+", required=True, help="SimReady asset folder names")
    parser.add_argument("--download-dir", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--max-tex-size", type=int, default=512)
    parser.add_argument("--max-tris", type=int, default=8000)
    parser.add_argument("--dynamic", action="store_true", help="Emit <static>false</static> (default: true)")
    parser.add_argument("--uri-prefix", default="file:///opt/gazebo_sim/models/simready")
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    summary = []
    license_copied = False
    for name in args.assets:
        dl = download_simready_asset(name, args.download_dir)
        if not license_copied:
            lic = Path(dl["local_dir"]) / ".metadata" / "LICENSE.txt"
            if lic.is_file():
                shutil.copy2(lic, args.out_dir / "LICENSE.txt")
                license_copied = True
        rep = convert_asset(
            Path(dl["local_dir"]),
            args.out_dir / name,
            max_tex_size=args.max_tex_size,
            max_tris_per_model=args.max_tris,
            static_model=not args.dynamic,
            uri_prefix=args.uri_prefix,
        )
        rep["raw_repo_mb"] = round(dl["raw_repo_bytes"] / (1024 * 1024), 2)
        rep["selective_download_mb"] = round(dl["downloaded_bytes"] / (1024 * 1024), 2)
        rep["converted_mb"] = round(rep["converted_bytes"] / (1024 * 1024), 3)
        rep["size_reduction_x"] = round(dl["raw_repo_bytes"] / max(1, rep["converted_bytes"]), 1)
        summary.append(rep)
        print(
            f"[OK] {name:36s} raw={rep['raw_repo_mb']:6.1f} MB -> conv={rep['converted_mb']:5.3f} MB "
            f"({rep['size_reduction_x']:5.1f}x) | tris={rep['raw_triangles']:7d}->{rep['final_triangles']:5d} | "
            f"bbox={rep['bbox_xyz_m']} | col={rep['collision_shape']}"
        )

    tot_raw_mb = round(sum(r["raw_repo_mb"] for r in summary), 2)
    tot_conv_mb = round(sum(r["converted_mb"] for r in summary), 3)
    manifest = {
        "schema_version": 1,
        "pack": "pack_b_warehouse",
        "license": "CC-BY-4.0",
        "source_dataset": "https://huggingface.co/datasets/nvidia/simready-assets",
        "max_tex_size_px": args.max_tex_size,
        "max_tris_per_model": args.max_tris,
        "asset_count": len(summary),
        "total_raw_repo_mb": tot_raw_mb,
        "total_converted_mb": tot_conv_mb,
        "assets": summary,
    }
    (args.out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"=== PACK TOTAL: {len(summary)} assets | raw={tot_raw_mb:.1f} MB -> converted={tot_conv_mb:.3f} MB ({tot_raw_mb/max(tot_conv_mb,0.001):.1f}x smaller) ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
