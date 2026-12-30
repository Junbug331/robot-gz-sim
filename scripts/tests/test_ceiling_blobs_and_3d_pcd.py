#!/usr/bin/env python3
"""Unit tests for warehouse ceilings, retro-reflective ceiling blobs, 3D XYZI PCD export, and blob-tracker staging."""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
CHECKS_DIR = SCRIPTS_ROOT / "checks"
WORLDS_DIR = REPO_ROOT / "worlds"

for _p in (str(GENERATORS_DIR), str(CHECKS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ceiling_blobs_lib as cbl  # noqa: E402
import check_world_primitives  # noqa: E402
import generate_world_map as gwm  # noqa: E402


def _discover_adapter_dir() -> Path:
    matches = sorted((REPO_ROOT / "adapters").glob("*/scripts/stage_robot_profile.py"))
    if not matches:
        raise AssertionError("expected a client adapter providing adapters/*/scripts/stage_robot_profile.py")
    return matches[0].parents[1]


def _parse_binary_xyzi_pcd(path: Path) -> tuple[dict[str, str], list[tuple[float, float, float, float]]]:
    raw = path.read_bytes()
    marker = b"DATA binary\n"
    idx = raw.index(marker)
    header_text = raw[: idx + len(marker)].decode("ascii")
    body = raw[idx + len(marker) :]

    meta: dict[str, str] = {}
    for line in header_text.splitlines():
        if not line or line.startswith("#"):
            continue
        key, _, val = line.partition(" ")
        meta[key.strip()] = val.strip()

    n_points = int(meta["POINTS"])
    if len(body) != n_points * 16:
        raise AssertionError(f"binary payload length {len(body)} != {n_points * 16}")

    pts = list(struct.iter_unpack("<ffff", body))
    return meta, pts


def _euclidean_clusters(
    pts: list[tuple[float, float, float, float]], tol_m: float
) -> list[list[tuple[float, float, float, float]]]:
    """Grid-hashed Euclidean clustering matching MarkerExtract / DBSCAN voxel neighborhood."""
    inv = 1.0 / tol_m
    tol_sq = tol_m * tol_m
    grid: dict[tuple[int, int, int], list[int]] = {}
    for i, (x, y, z, _) in enumerate(pts):
        key = (int(math.floor(x * inv)), int(math.floor(y * inv)), int(math.floor(z * inv)))
        grid.setdefault(key, []).append(i)

    visited = [False] * len(pts)
    clusters: list[list[tuple[float, float, float, float]]] = []
    for i in range(len(pts)):
        if visited[i]:
            continue
        visited[i] = True
        q: deque[int] = deque([i])
        comp: list[tuple[float, float, float, float]] = []
        while q:
            cur = q.popleft()
            cx, cy, cz, _ = pts[cur]
            comp.append(pts[cur])
            gx = int(math.floor(cx * inv))
            gy = int(math.floor(cy * inv))
            gz = int(math.floor(cz * inv))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        for nb in grid.get((gx + dx, gy + dy, gz + dz), ()):
                            if visited[nb]:
                                continue
                            nx, ny, nz, _ = pts[nb]
                            if (nx - cx) ** 2 + (ny - cy) ** 2 + (nz - cz) ** 2 <= tol_sq:
                                visited[nb] = True
                                q.append(nb)
        clusters.append(comp)
    return clusters


def _invert_rigid_4x4(m: list[float]) -> list[list[float]]:
    r = [
        [m[0], m[1], m[2]],
        [m[4], m[5], m[6]],
        [m[8], m[9], m[10]],
    ]
    t = [m[3], m[7], m[11]]
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    it = [-(rt[i][0] * t[0] + rt[i][1] * t[1] + rt[i][2] * t[2]) for i in range(3)]
    return [
        [rt[0][0], rt[0][1], rt[0][2], it[0]],
        [rt[1][0], rt[1][1], rt[1][2], it[1]],
        [rt[2][0], rt[2][1], rt[2][2], it[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _project_point_camera0(
    world_pt: tuple[float, float, float],
    robot_pose: tuple[float, float, float],
    c_T_b: list[list[float]],
    lens: dict,
) -> tuple[float, float, float, float] | None:
    """Project a 3D world point through camera_0 extrinsics + Brown-Conrady distortion.

    Returns `(u_px, v_px, range_m, sin_elevation)` when in front of camera and inside 1920x1080,
    or `None` otherwise.
    """
    rx, ry, yaw = robot_pose
    dx = world_pt[0] - rx
    dy = world_pt[1] - ry
    dz = world_pt[2]
    cy, sy = math.cos(yaw), math.sin(yaw)
    # World -> base_link
    bx = cy * dx + sy * dy
    by = -sy * dx + cy * dy
    bz = dz
    # base_link -> camera optical frame (z forward, x right, y down)
    xc = c_T_b[0][0] * bx + c_T_b[0][1] * by + c_T_b[0][2] * bz + c_T_b[0][3]
    yc = c_T_b[1][0] * bx + c_T_b[1][1] * by + c_T_b[1][2] * bz + c_T_b[1][3]
    zc = c_T_b[2][0] * bx + c_T_b[2][1] * by + c_T_b[2][2] * bz + c_T_b[2][3]
    if zc <= 0.1:
        return None
    xn = xc / zc
    yn = yc / zc
    r2 = xn * xn + yn * yn
    dist = lens["dist"]
    k1, k2 = float(dist[0]), float(dist[1])
    radial = 1.0 + k1 * r2 + k2 * r2 * r2
    if radial <= 0.2:
        return None
    xd = xn * radial
    yd = yn * radial
    u = float(lens["fx"]) * xd + float(lens["cx"])
    v = float(lens["fy"]) * yd + float(lens["cy"])
    w = int(lens["width"])
    h = int(lens["height"])
    if not (24.0 <= u <= w - 24.0 and 24.0 <= v <= h - 24.0):
        return None
    rng = math.sqrt(xc * xc + yc * yc + zc * zc)
    # Camera optical center in base_link is -(R^T t); elevation of ray to ceiling
    cam_z_m = -(c_T_b[0][2] * c_T_b[0][3] + c_T_b[1][2] * c_T_b[1][3] + c_T_b[2][2] * c_T_b[2][3])
    sin_elev = max(0.05, min(1.0, (world_pt[2] - cam_z_m) / rng))
    return (u, v, rng, sin_elev)


def _simulated_scaled_blob_area_px2(
    range_m: float,
    sin_elev: float,
    fx: float,
    *,
    core_diam_m: float = cbl.DEFAULT_BLOB_DIAMETER_M,
    bloom_diam_m: float = cbl.DEFAULT_BLOOM_DIAMETER_M,
    glow_diam_m: float = cbl.DEFAULT_OUTER_GLOW_DIAMETER_M,
    exposure_gain: float = 0.38,
    bg_luma: float = 16.0,
    min_contrast: float = 18.0,
    core_luma_override: float | None = None,
    bloom_luma_override: float | None = None,
    glow_luma_override: float | None = None,
) -> tuple[int, float]:
    """Simulate 1920x1080 render -> 2x2 INTER_AREA (960x540) -> 3x3 Gaussian blur -> tophat >= 18."""
    # Emissive 1.0 saturates to 255 in IR camera; concentric bloom layers model IR LED shine.
    core_luma = 255.0 if core_luma_override is None else float(core_luma_override)
    bloom_luma = (
        min(255.0, max(bg_luma, 0.62 * 255.0 * (0.55 + exposure_gain)))
        if bloom_luma_override is None
        else float(bloom_luma_override)
    )
    glow_luma = (
        min(255.0, max(bg_luma, 0.25 * 255.0 * (0.55 + exposure_gain)))
        if glow_luma_override is None
        else float(glow_luma_override)
    )

    a_core = 0.5 * core_diam_m * fx / range_m
    b_core = max(0.1, a_core * sin_elev)
    a_bloom = 0.5 * bloom_diam_m * fx / range_m
    b_bloom = max(0.1, a_bloom * sin_elev)
    a_glow = 0.5 * glow_diam_m * fx / range_m
    b_glow = max(0.1, a_glow * sin_elev)

    n_full = 64
    mid = n_full * 0.5
    full = [[bg_luma] * n_full for _ in range(n_full)]
    for y in range(n_full):
        for x in range(n_full):
            acc = 0.0
            for sy in range(2):
                py = (y + (sy + 0.5) * 0.5) - mid
                for sx in range(2):
                    px = (x + (sx + 0.5) * 0.5) - mid
                    if (px / a_core) ** 2 + (py / b_core) ** 2 <= 1.0:
                        acc += core_luma
                    elif (px / a_bloom) ** 2 + (py / b_bloom) ** 2 <= 1.0:
                        acc += bloom_luma
                    elif (px / a_glow) ** 2 + (py / b_glow) ** 2 <= 1.0:
                        acc += glow_luma
                    else:
                        acc += bg_luma
            full[y][x] = acc * 0.25

    n_half = n_full // 2
    half = [[0.0] * n_half for _ in range(n_half)]
    for y in range(n_half):
        for x in range(n_half):
            half[y][x] = 0.25 * (
                full[2 * y][2 * x]
                + full[2 * y][2 * x + 1]
                + full[2 * y + 1][2 * x]
                + full[2 * y + 1][2 * x + 1]
            )

    k = ((1, 2, 1), (2, 4, 2), (1, 2, 1))
    blur = [[bg_luma] * n_half for _ in range(n_half)]
    for y in range(1, n_half - 1):
        for x in range(1, n_half - 1):
            s = 0.0
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    s += k[dy + 1][dx + 1] * half[y + dy][x + dx]
            blur[y][x] = s / 16.0

    area = 0
    peak = 0.0
    for y in range(1, n_half - 1):
        for x in range(1, n_half - 1):
            tophat = blur[y][x] - bg_luma
            if tophat > peak:
                peak = tophat
            if tophat >= min_contrast:
                area += 1
    return area, peak


class CeilingBlobsAnd3DPcdTests(unittest.TestCase):
    def test_irregular_random_spacing_and_real_2cm_sticker_geometry(self) -> None:
        blobs_a = cbl.generate_sparse_ceiling_blobs(-3.0, 23.0, -7.0, 7.0, 3.85, seed=20261214)
        blobs_b = cbl.generate_sparse_ceiling_blobs(-3.0, 23.0, -7.0, 7.0, 3.85, seed=20261214)
        self.assertEqual(blobs_a, blobs_b, "sampler must be deterministic for a fixed seed")
        self.assertGreaterEqual(len(blobs_a), 60)
        self.assertLessEqual(len(blobs_a), 140, "ceiling blobs should be sparse, not tightly packed")

        # Pairwise separation >= 0.90 m (strictly >= 0.85 m) AND genuine random irregularity (CV >= 0.18).
        min_d = float("inf")
        nn_dists: list[float] = []
        nn_angles: list[float] = []
        for i, (ax, ay, az) in enumerate(blobs_a):
            self.assertAlmostEqual(az, 3.85, places=4)
            best_d = float("inf")
            best_ang = 0.0
            for j, (bx, by, _) in enumerate(blobs_a):
                if i == j:
                    continue
                d = math.hypot(bx - ax, by - ay)
                if d < best_d:
                    best_d = d
                    best_ang = math.atan2(by - ay, bx - ax)
            if best_d < min_d:
                min_d = best_d
            nn_dists.append(best_d)
            nn_angles.append(best_ang)
        self.assertGreaterEqual(min_d, 0.90, f"min blob spacing {min_d:.3f} m < 0.90 m")
        nn_mean = sum(nn_dists) / len(nn_dists)
        nn_cv = math.sqrt(sum((d - nn_mean) ** 2 for d in nn_dists) / len(nn_dists)) / nn_mean
        self.assertGreaterEqual(nn_cv, 0.18, f"nearest-neighbor CV {nn_cv:.3f} looks too uniform/grid-like")

        # Non-grid check: nearest-neighbor directions must span all 8 angular octants,
        # and rounded-to-5cm coordinates must not collapse to a small set of lattice rows/cols.
        octants = {int(((ang + math.pi) / (2.0 * math.pi)) * 8) % 8 for ang in nn_angles}
        self.assertEqual(len(octants), 8, f"nearest-neighbor directions look lattice-aligned: {octants}")
        unique_x_bins = {round(x * 20) for x, _, _ in blobs_a}
        unique_y_bins = {round(y * 20) for _, y, _ in blobs_a}
        self.assertGreater(len(unique_x_bins), int(0.65 * len(blobs_a)), "x coordinates look grid-aligned")
        self.assertGreater(len(unique_y_bins), int(0.60 * len(blobs_a)), "y coordinates look grid-aligned")

        # Verify all 6 self-contained warehouse worlds carry standalone ceiling + 2 cm physical blob visuals.
        standalone_worlds = (
            WORLDS_DIR / "human_interaction" / "worker_follow.sdf",
            WORLDS_DIR / "warehouse" / "dynamic_logistics_warehouse.sdf",
            WORLDS_DIR / "warehouse" / "loaded_aisle_warehouse.sdf",
            WORLDS_DIR / "warehouse" / "mega_distribution_center.sdf",
            WORLDS_DIR / "warehouse" / "warehouse.sdf",
            WORLDS_DIR / "warehouse" / "warehouse_slip_patches.sdf",
        )
        for sdf_path in standalone_worlds:
            with self.subTest(world=sdf_path.name):
                _, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
                self.assertEqual(violations, [], f"{sdf_path.name} primitive violations: {violations}")
                root = ET.parse(sdf_path).getroot()
                models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
                self.assertIn("warehouse_ceiling", models)
                self.assertIn("warehouse_ceiling_blobs", models)
                for mname in ("warehouse_ceiling", "warehouse_ceiling_blobs"):
                    self.assertEqual(models[mname].findall(".//mesh"), [])
                    self.assertEqual(models[mname].findall(".//uri"), [])
                parsed_blobs = gwm.extract_ceiling_blobs_from_world(str(sdf_path))
                self.assertGreaterEqual(len(parsed_blobs), 60)
                for _, _, _, diam_m in parsed_blobs:
                    self.assertAlmostEqual(diam_m, 0.020, places=4, msg="physical sticker diameter must be 2.0 cm")

        # Verify both jetty_demo Distribution_Warehouse worlds carry 2 cm ceiling blob stickers below roof rafters.
        jetty_worlds = (
            WORLDS_DIR / "warehouse" / "jetty_demo_warehouse.sdf",
            WORLDS_DIR / "warehouse" / "jetty_warehouse_dynamic.sdf",
        )
        for sdf_path in jetty_worlds:
            with self.subTest(world=sdf_path.name):
                root = ET.parse(sdf_path).getroot()
                models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
                self.assertIn("warehouse_ceiling_blobs", models)
                self.assertEqual(models["warehouse_ceiling_blobs"].findall(".//mesh"), [])
                self.assertEqual(models["warehouse_ceiling_blobs"].findall(".//uri"), [])
                self.assertEqual(models["warehouse_ceiling_blobs"].findall(".//collision"), [])
                parsed_blobs = gwm.extract_ceiling_blobs_from_world(str(sdf_path))
                self.assertGreaterEqual(len(parsed_blobs), 140)
                for _, _, bz, diam_m in parsed_blobs:
                    self.assertAlmostEqual(diam_m, 0.020, places=4)
                    self.assertAlmostEqual(bz, 10.95, places=3)

    def test_camera0_projection_and_scaled_blob_area_across_worker_follow_aisles(self) -> None:
        adapter_dir = _discover_adapter_dir()
        calib_path = adapter_dir / "config" / "smart_cart" / "camera0_calibration.json"
        self.assertTrue(calib_path.is_file(), f"missing {calib_path}")
        calib = json.loads(calib_path.read_text(encoding="utf-8"))
        lens = calib["lens"]
        c_T_b = _invert_rigid_4x4(calib["mount"]["b_T_c"])

        wf_sdf = WORLDS_DIR / "human_interaction" / "worker_follow.sdf"
        blobs = gwm.extract_ceiling_blobs_from_world(str(wf_sdf))
        self.assertGreaterEqual(len(blobs), 60)

        # Navigable aisle poses around the full warehouse loop in worker_follow.sdf.
        aisle_poses = (
            (0.0, -4.0, 0.0),
            (5.0, -4.0, 0.0),
            (10.0, -4.0, 0.0),
            (14.5, -4.0, 0.0),
            (17.5, -2.5, math.pi / 2.0),
            (17.5, 1.5, math.pi / 2.0),
            (14.0, 4.5, math.pi),
            (8.0, 4.5, math.pi),
            (2.5, 4.5, math.pi),
            (2.0, 1.0, -math.pi / 2.0),
        )
        fx = float(lens["fx"])
        for pose in aisle_poses:
            visible: list[tuple[float, float, float, float]] = []
            for bx, by, bz, _ in blobs:
                proj = _project_point_camera0((bx, by, bz), pose, c_T_b, lens)
                if proj is not None:
                    visible.append(proj)
            self.assertGreaterEqual(
                len(visible),
                4,
                f"pose {pose} sees only {len(visible)} ceiling blobs (need >= 4)",
            )
            in_gate_count = 0
            for _u, _v, rng, sin_elev in visible:
                area_px2, peak_tophat = _simulated_scaled_blob_area_px2(rng, sin_elev, fx)
                self.assertGreater(peak_tophat, 18.0, f"pose {pose} weak tophat {peak_tophat:.1f}")
                self.assertLessEqual(area_px2, 400, f"pose {pose} blob scaled area {area_px2} > 400 px^2")
                if 8 <= area_px2 <= 400:
                    in_gate_count += 1
            self.assertGreaterEqual(
                in_gate_count,
                4,
                f"pose {pose} has only {in_gate_count} blobs within [8, 400] scaled px^2",
            )

    def test_3d_binary_xyzi_pcd_and_blobs_txt_on_worker_follow(self) -> None:
        wf_sdf = WORLDS_DIR / "human_interaction" / "worker_follow.sdf"
        sdf_blobs = gwm.extract_ceiling_blobs_from_world(str(wf_sdf))

        with tempfile.TemporaryDirectory(prefix="wf_3d_pcd_") as tmp:
            tmp_dir = Path(tmp)
            out_pcd = tmp_dir / "worker_follow_3d.pcd"
            out_txt = tmp_dir / "markers.txt"

            proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(GENERATORS_DIR / "generate_world_map.py"),
                    "--world",
                    str(wf_sdf),
                    "--out-3d-pcd",
                    str(out_pcd),
                    "--out-blobs-txt",
                    str(out_txt),
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn("MAP_3D_GENERATED:", proc.stdout)
            self.assertIn("BLOBS_TXT_GENERATED:", proc.stdout)

            meta, pts = _parse_binary_xyzi_pcd(out_pcd)
            self.assertEqual(meta["VERSION"], "0.7")
            self.assertEqual(meta["FIELDS"], "x y z intensity")
            self.assertEqual(meta["SIZE"], "4 4 4 4")
            self.assertEqual(meta["TYPE"], "F F F F")
            self.assertEqual(meta["COUNT"], "1 1 1 1")
            self.assertEqual(meta["DATA"], "binary")

            # Floor checks: < 30% of cloud (actually < 25%) and >= 300 inliers within 5 m of origin.
            floor_pts = [p for p in pts if abs(p[2]) < 0.01]
            floor_frac = len(floor_pts) / float(len(pts))
            self.assertLess(floor_frac, 0.30, f"floor fraction {floor_frac:.3f} >= 0.30")
            self.assertLess(floor_frac, 0.25, f"floor fraction {floor_frac:.3f} >= 0.25")
            near_origin_floor = sum(1 for x, y, _, _ in floor_pts if x * x + y * y <= 25.0)
            self.assertGreaterEqual(near_origin_floor, 300, f"only {near_origin_floor} floor points within 5 m")

            # High-intensity (>= 160) cluster verification (full cloud and stride=8 subsampled cloud).
            hi_pts = [p for p in pts if p[3] >= 160.0]
            self.assertEqual(len(hi_pts), len(sdf_blobs) * 100)
            clusters = _euclidean_clusters(hi_pts, tol_m=0.14)
            self.assertEqual(
                len(clusters),
                len(sdf_blobs),
                f"expected {len(sdf_blobs)} marker clusters, got {len(clusters)}",
            )

            expected_xyz = [(x, y, z) for x, y, z, _ in sdf_blobs]
            matched_indices: set[int] = set()
            for comp in clusters:
                self.assertEqual(len(comp), 100)
                xs = [p[0] for p in comp]
                ys = [p[1] for p in comp]
                zs = [p[2] for p in comp]
                cx = sum(xs) / len(xs)
                cy = sum(ys) / len(ys)
                cz = sum(zs) / len(zs)
                dims = sorted([max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)])
                diam = dims[2]
                side_ratio = dims[1] / dims[2] if dims[2] > 0 else 0.0
                self.assertGreaterEqual(diam, 0.02, f"cluster diameter {diam:.4f} < 0.02 m")
                self.assertLessEqual(diam, 0.50, f"cluster diameter {diam:.4f} > 0.50 m")
                self.assertGreaterEqual(side_ratio, 0.60, f"cluster side_ratio {side_ratio:.3f} < 0.60")

                best_idx = min(
                    range(len(expected_xyz)),
                    key=lambda k: (expected_xyz[k][0] - cx) ** 2
                    + (expected_xyz[k][1] - cy) ** 2
                    + (expected_xyz[k][2] - cz) ** 2,
                )
                err_m = math.sqrt(
                    (expected_xyz[best_idx][0] - cx) ** 2
                    + (expected_xyz[best_idx][1] - cy) ** 2
                    + (expected_xyz[best_idx][2] - cz) ** 2
                )
                self.assertLess(err_m, 0.005, f"blob {best_idx} centroid error {err_m:.5f} m >= 0.005 m")
                matched_indices.add(best_idx)
            self.assertEqual(len(matched_indices), len(sdf_blobs))

            # Verify stride=8 subsampling (BlobDbGen default) retains >= 8 points per marker & > 70% above floor.
            sub_pts = pts[::8]
            sub_above = sum(1 for p in sub_pts if p[2] > 0.03)
            self.assertGreaterEqual(sub_above / float(len(sub_pts)), 0.70)
            sub_hi = [p for p in sub_pts if p[3] >= 160.0]
            sub_clusters = _euclidean_clusters(sub_hi, tol_m=0.14)
            self.assertEqual(len(sub_clusters), len(sdf_blobs))
            self.assertGreaterEqual(min(len(c) for c in sub_clusters), 8)

            # Verify markers.txt format and row count.
            txt_lines = out_txt.read_text(encoding="utf-8").splitlines()
            self.assertEqual(txt_lines[0], "# blob map: id x y z (metres, map frame)")
            self.assertEqual(len(txt_lines) - 1, len(sdf_blobs))
            first_toks = txt_lines[1].split()
            self.assertEqual(first_toks[0], "0")
            self.assertAlmostEqual(float(first_toks[1]), sdf_blobs[0][0], places=4)
            self.assertAlmostEqual(float(first_toks[2]), sdf_blobs[0][1], places=4)
            self.assertAlmostEqual(float(first_toks[3]), sdf_blobs[0][2], places=4)

    def test_stage_robot_profile_blob_tracker_and_fusion_modes(self) -> None:
        adapter_dir = _discover_adapter_dir()
        stager_py = adapter_dir / "scripts" / "stage_robot_profile.py"

        with tempfile.TemporaryDirectory(prefix="stage_blob_test_") as tmp:
            tmp_dir = Path(tmp)

            # 1. Default staging (no --enable-blob-tracker, no --fusion-mode): zero vision.blob_tracker/fusion added.
            out_default = tmp_dir / "default"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(stager_py),
                    "--gazebo-dir",
                    str(adapter_dir),
                    "--sim-dir",
                    str(REPO_ROOT),
                    "--profile",
                    "smart_cart",
                    "--robot",
                    "smart_cart",
                    "--out-dir",
                    str(out_default),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            default_cfg = yaml.safe_load((out_default / "main.yaml").read_text(encoding="utf-8"))
            # Since live Smart-Cart staging (999cbce / 8ad2f10e4c), real Smart-Cart/main.yaml natively defines
            # vision (including vision.camera.calibration) and map_generation; default staging keeps cameras
            # disabled and leaves vision.camera.device unset.
            self.assertEqual(default_cfg.get("camera_devices"), [])
            self.assertNotIn("camera_source", default_cfg)
            self.assertFalse(default_cfg.get("tool_capabilities", {}).get("camera", True))
            self.assertNotIn("device", (default_cfg.get("vision") or {}).get("camera") or {})
            self.assertFalse((default_cfg.get("vision") or {}).get("fusion", {}).get("vision_only", False))

            # 2. vision_only staging writes full blob_tracker, fusion, map_generation, and camera0_calibration.json.
            out_vo = tmp_dir / "vision_only"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(stager_py),
                    "--gazebo-dir",
                    str(adapter_dir),
                    "--sim-dir",
                    str(REPO_ROOT),
                    "--profile",
                    "smart_cart",
                    "--robot",
                    "smart_cart",
                    "--out-dir",
                    str(out_vo),
                    "--enable-cameras",
                    "--enable-blob-tracker",
                    "--fusion-mode",
                    "vision_only",
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            vo_cfg = yaml.safe_load((out_vo / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(vo_cfg["camera_source"], "gazebo")
            self.assertIn(0, vo_cfg["camera_devices"])
            self.assertTrue(vo_cfg["tool_capabilities"]["camera"])
            self.assertEqual(vo_cfg["vision"]["camera"]["device"], 0)
            self.assertEqual(vo_cfg["vision"]["camera"]["exposure"], 60)
            self.assertEqual(vo_cfg["vision"]["blob_tracker"], {"enabled": True, "detect_scale": 0.5})
            self.assertEqual(
                vo_cfg["vision"]["fusion"],
                {
                    "mode": "vision_only",
                    "enabled": True,
                    "vision_only": True,
                    "lag_compensation": True,
                    "lag_extra_ms": 26,
                    "w_cam_with_lidar": 0.1,
                },
            )
            self.assertEqual(
                vo_cfg["map_generation"],
                {"lidar_height_m": 0.135, "slice_half_thickness_m": 0.08},
            )
            calib_out = out_vo / "camera0_calibration.json"
            self.assertTrue(calib_out.is_file())
            calib_data = json.loads(calib_out.read_text(encoding="utf-8"))
            self.assertEqual(calib_data["lens"]["width"], 1920)
            self.assertEqual(calib_data["lens"]["height"], 1080)
            self.assertEqual(len(calib_data["mount"]["b_T_c"]), 16)

            # 3. vision_lidar staging sets enabled=True, vision_only=False.
            out_vl = tmp_dir / "vision_lidar"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(stager_py),
                    "--gazebo-dir",
                    str(adapter_dir),
                    "--sim-dir",
                    str(REPO_ROOT),
                    "--profile",
                    "smart_cart",
                    "--robot",
                    "smart_cart",
                    "--out-dir",
                    str(out_vl),
                    "--enable-cameras",
                    "--enable-blob-tracker",
                    "--fusion-mode",
                    "vision_lidar",
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            vl_cfg = yaml.safe_load((out_vl / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(vl_cfg["vision"]["camera"]["exposure"], 60)
            self.assertEqual(vl_cfg["vision"]["fusion"]["mode"], "vision_lidar")
            self.assertTrue(vl_cfg["vision"]["fusion"]["enabled"])
            self.assertFalse(vl_cfg["vision"]["fusion"]["vision_only"])

            # 4. --enable-blob-tracker WITHOUT --fusion-mode preserves real Smart-Cart fusion/lag/map_generation.
            out_preserve = tmp_dir / "preserve"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(stager_py),
                    "--gazebo-dir",
                    str(adapter_dir),
                    "--sim-dir",
                    str(REPO_ROOT),
                    "--profile",
                    "smart_cart",
                    "--robot",
                    "smart_cart",
                    "--out-dir",
                    str(out_preserve),
                    "--enable-cameras",
                    "--enable-blob-tracker",
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            pres_cfg = yaml.safe_load((out_preserve / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(pres_cfg["vision"]["fusion"]["mode"], "vision_lidar")
            self.assertTrue(pres_cfg["vision"]["fusion"]["enabled"])
            self.assertFalse(pres_cfg["vision"]["fusion"]["vision_only"])
            self.assertEqual(pres_cfg["vision"]["fusion"]["lag_extra_ms"], 26)
            self.assertEqual(pres_cfg["vision"]["blob_tracker"]["detect_scale"], 0.5)
            self.assertEqual(pres_cfg["map_generation"]["lidar_height_m"], 0.135)
            self.assertEqual(pres_cfg["map_generation"]["slice_half_thickness_m"], 0.08)

    def test_vision_lidar_benchmark_3zone_world_ir_lut_and_launcher_wiring(self) -> None:
        bench_sdf = WORLDS_DIR / "vision_lidar" / "vision_lidar_benchmark.sdf"
        self.assertTrue(bench_sdf.is_file(), f"missing {bench_sdf}")
        _, violations = check_world_primitives.inspect_sdf_collisions(str(bench_sdf))
        self.assertEqual(violations, [], f"primitive collision violations: {violations}")

        blobs = gwm.extract_ceiling_blobs_from_world(str(bench_sdf))
        self.assertGreaterEqual(len(blobs), 100)
        zone_a = [b for b in blobs if -6.0 <= b[0] <= 6.0 and -6.0 <= b[1] <= 6.0]
        zone_b = [b for b in blobs if 6.0 < b[0] <= 28.0]
        zone_c = [b for b in blobs if b[0] < -6.0]
        self.assertGreaterEqual(len(zone_a), 35, "Zone A needs dense blobs for calibration")
        self.assertGreaterEqual(len(zone_b), 60, "Zone B needs dense blobs for vision_only")
        self.assertEqual(zone_c, [], "Zone C (Dark Bay) must have strictly ZERO ceiling blobs")
        for _bx, _by, bz, diam in blobs:
            self.assertAlmostEqual(bz, 3.50, places=3)
            self.assertLessEqual(bz, 4.0, "ceiling must be <= 4.0 m for BlobDbGen")
            self.assertAlmostEqual(diam, 0.020, places=4)

        # Verify IR LUT (knee=175, bg_gain=0.06, gamma=0.75) + 0.90 bloom at H=3.50m & 3.85m
        # yields realistic 15..55 px^2 half-scale spots and strong contrast at ir_exposure=60 (gain=1.0).
        def ir_lut(luma: float, knee: float = 175.0, bg_gain: float = 0.06, gamma: float = 0.75) -> float:
            if luma <= knee:
                return luma * bg_gain
            t = max(0.0, min(1.0, (luma - knee) / (255.0 - knee)))
            bg_k = knee * bg_gain
            return bg_k + (255.0 - bg_k) * (t ** gamma)

        self.assertLessEqual(ir_lut(166.0), 12.0, "non-emissive wall must stay suppressed")
        self.assertGreaterEqual(ir_lut(230.0), 185.0, "0.90 bloom must clear IR knee strongly")

        adapter_dir = _discover_adapter_dir()
        calib = json.loads((adapter_dir / "config" / "smart_cart" / "camera0_calibration.json").read_text(encoding="utf-8"))
        fx = float(calib["lens"]["fx"])
        b_t_c = calib["mount"]["b_T_c"]
        cam_z_m = float(b_t_c[11])
        sin_elev = max(0.1, float(b_t_c[10]))
        core_luma_ir = ir_lut(255.0)
        bloom_luma_ir = ir_lut(255.0 * cbl.DEFAULT_BLOOM_EMISSIVE)
        glow_luma_ir = ir_lut(255.0 * cbl.DEFAULT_OUTER_GLOW_EMISSIVE)
        bg_luma_ir = ir_lut(60.0)
        for ceil_z in (3.50, 3.85):
            rng = (ceil_z - cam_z_m) / sin_elev
            area_px2, peak = _simulated_scaled_blob_area_px2(
                rng,
                sin_elev,
                fx,
                bg_luma=bg_luma_ir,
                core_luma_override=core_luma_ir,
                bloom_luma_override=bloom_luma_ir,
                glow_luma_override=glow_luma_ir,
            )
            self.assertGreaterEqual(area_px2, 15, f"H={ceil_z}m spot too small ({area_px2} px^2)")
            self.assertLessEqual(area_px2, 70, f"H={ceil_z}m spot too large ({area_px2} px^2)")
            self.assertGreater(peak, 150.0, f"H={ceil_z}m weak contrast ({peak:.1f})")

        # Verify run_gazebo_robot.sh wires --enable-blob-tracker, --fusion-mode, --build-blob-map, --no-seed-markers.
        launcher = adapter_dir / "scripts" / "run_gazebo_robot.sh"
        proc = subprocess.run(
            [
                "bash",
                str(launcher),
                "--robot",
                "smart_cart",
                "--world",
                str(bench_sdf),
                "--headless",
                "--gpu",
                "cpu",
                "--sim-only",
                "--enable-blob-tracker",
                "--fusion-mode",
                "vision_lidar",
                "--build-blob-map",
                "--no-seed-markers",
                "--dry-run",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("DRY_RUN_ROBOT: PASS", proc.stdout)
        self.assertIn("enable_blob_tracker=1", proc.stdout)
        self.assertIn("fusion_mode=vision_lidar", proc.stdout)
        self.assertIn("build_blob_map=1", proc.stdout)

    def test_chromatic_ir_key_material_is_lighting_independent(self) -> None:
        xml_key = cbl.render_ceiling_blobs_xml([(1.0, 2.0, 3.85)], ir_chromatic_key=True)
        self.assertIn("<ambient>0 0 0 1</ambient>", xml_key)
        self.assertIn("<diffuse>0 0 0 1</diffuse>", xml_key)
        self.assertIn("<specular>0 0 0 1</specular>", xml_key)
        self.assertIn("<emissive>1 0 1 1</emissive>", xml_key)
        self.assertIn("<emissive>0.90 0 0.90 1</emissive>", xml_key)

        xml_legacy = cbl.render_ceiling_blobs_xml([(1.0, 2.0, 3.85)], ir_chromatic_key=False)
        self.assertIn("<emissive>1 1 1 1</emissive>", xml_legacy)

    def test_vision_lidar_e2e_verifier_accepts_dead_reckoning_carried_by(self) -> None:
        src = (CHECKS_DIR / "verify_cart_vision_lidar_e2e.py").read_text(encoding="utf-8")
        self.assertIn('"dead-reckoning"', src)
        self.assertIn('"dead_reckon"', src)


if __name__ == "__main__":
    unittest.main()
