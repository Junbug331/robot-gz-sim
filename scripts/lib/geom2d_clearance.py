"""Shared 2D/3D frame transforms, convex polygon clearance, and rolling RTF helpers.

All frame-bearing arguments follow the explicit frame convention:
  - a_R_b: 3x3 rotation matrix mapping vectors from frame b into frame a
  - a_t_b: translation of frame b's origin in frame a
  - a_T_b: (a_R_b, a_t_b) rigid transform mapping points from frame b into frame a
  - a_pose_b: (a_x_b, a_y_b, a_yaw_b) 2D rigid pose of frame b in frame a
"""

from __future__ import annotations

import math
from typing import Sequence

Mat3 = tuple[tuple[float, float, float], ...]
Vec3 = tuple[float, float, float]
Tf3 = tuple[Mat3, Vec3]
Pt2 = tuple[float, float]


def wrap_angle_rad(delta_rad: float) -> float:
    """Wrap an angle in radians into (-pi, pi]."""
    return math.atan2(math.sin(delta_rad), math.cos(delta_rad))


def rot_z_3x3(angle_rad: float) -> Mat3:
    ca, sa = math.cos(angle_rad), math.sin(angle_rad)
    return ((ca, -sa, 0.0), (sa, ca, 0.0), (0.0, 0.0, 1.0))


def rot_y_3x3(angle_rad: float) -> Mat3:
    ca, sa = math.cos(angle_rad), math.sin(angle_rad)
    return ((ca, 0.0, sa), (0.0, 1.0, 0.0), (-sa, 0.0, ca))


def rpy_to_rot_3x3(roll_rad: float, pitch_rad: float, yaw_rad: float) -> Mat3:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def mul_3x3(a_R_b: Mat3, b_R_c: Mat3) -> Mat3:
    return tuple(
        tuple(sum(a_R_b[i][k] * b_R_c[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def mul_rot_vec(a_R_b: Mat3, b_vec: Vec3) -> Vec3:
    return (
        a_R_b[0][0] * b_vec[0] + a_R_b[0][1] * b_vec[1] + a_R_b[0][2] * b_vec[2],
        a_R_b[1][0] * b_vec[0] + a_R_b[1][1] * b_vec[1] + a_R_b[1][2] * b_vec[2],
        a_R_b[2][0] * b_vec[0] + a_R_b[2][1] * b_vec[1] + a_R_b[2][2] * b_vec[2],
    )


def compose_tf_3d(a_T_b: Tf3, b_T_c: Tf3) -> Tf3:
    a_R_b, a_t_b = a_T_b
    b_R_c, b_t_c = b_T_c
    a_R_c = mul_3x3(a_R_b, b_R_c)
    a_off = mul_rot_vec(a_R_b, b_t_c)
    return (a_R_c, (a_t_b[0] + a_off[0], a_t_b[1] + a_off[1], a_t_b[2] + a_off[2]))


def compose_pose_2d(
    a_t_b: Pt2,
    a_yaw_b: float,
    b_t_c: Pt2,
    b_yaw_c: float,
) -> tuple[Pt2, float]:
    ca, sa = math.cos(a_yaw_b), math.sin(a_yaw_b)
    a_x_c = a_t_b[0] + ca * b_t_c[0] - sa * b_t_c[1]
    a_y_c = a_t_b[1] + sa * b_t_c[0] + ca * b_t_c[1]
    return (a_x_c, a_y_c), wrap_angle_rad(a_yaw_b + b_yaw_c)


def obb_corners_2d(
    w_cx_m: float,
    w_cy_m: float,
    half_x_m: float,
    half_y_m: float,
    w_yaw_rad: float,
) -> tuple[Pt2, ...]:
    ca, sa = math.cos(w_yaw_rad), math.sin(w_yaw_rad)
    return (
        (w_cx_m + ca * half_x_m - sa * half_y_m, w_cy_m + sa * half_x_m + ca * half_y_m),
        (w_cx_m - ca * half_x_m - sa * half_y_m, w_cy_m - sa * half_x_m + ca * half_y_m),
        (w_cx_m - ca * half_x_m + sa * half_y_m, w_cy_m - sa * half_x_m - ca * half_y_m),
        (w_cx_m + ca * half_x_m + sa * half_y_m, w_cy_m + sa * half_x_m - ca * half_y_m),
    )


def transform_poly_2d(
    a_pose_b: tuple[float, float, float],
    b_poly_verts_m: Sequence[Pt2],
) -> tuple[Pt2, ...]:
    a_x_b, a_y_b, a_yaw_b = a_pose_b
    cy, sy = math.cos(a_yaw_b), math.sin(a_yaw_b)
    return tuple(
        (a_x_b + cy * b_vx - sy * b_vy, a_y_b + sy * b_vx + cy * b_vy)
        for b_vx, b_vy in b_poly_verts_m
    )


def convex_hull_2d(a_pts: Sequence[Pt2]) -> tuple[Pt2, ...]:
    """Monotone-chain 2D convex hull in frame a (CCW vertex order)."""
    uniq = sorted(set((round(p[0], 7), round(p[1], 7)) for p in a_pts))
    if len(uniq) <= 2:
        return tuple(uniq)

    def _cross(o: Pt2, p_a: Pt2, p_b: Pt2) -> float:
        return (p_a[0] - o[0]) * (p_b[1] - o[1]) - (p_a[1] - o[1]) * (p_b[0] - o[0])

    lower: list[Pt2] = []
    for p in uniq:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 1e-12:
            lower.pop()
        lower.append(p)
    upper: list[Pt2] = []
    for p in reversed(uniq):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 1e-12:
            upper.pop()
        upper.append(p)
    return tuple(lower[:-1] + upper[:-1])


def point_to_segment_dist_sq(a_pt: Pt2, a_seg_p0: Pt2, a_seg_p1: Pt2) -> float:
    vx = a_seg_p1[0] - a_seg_p0[0]
    vy = a_seg_p1[1] - a_seg_p0[1]
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq <= 1e-24:
        dx = a_pt[0] - a_seg_p0[0]
        dy = a_pt[1] - a_seg_p0[1]
        return dx * dx + dy * dy
    t = ((a_pt[0] - a_seg_p0[0]) * vx + (a_pt[1] - a_seg_p0[1]) * vy) / seg_len_sq
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx = a_seg_p0[0] + t * vx
    qy = a_seg_p0[1] + t * vy
    dx = a_pt[0] - qx
    dy = a_pt[1] - qy
    return dx * dx + dy * dy


def convex_polys_overlap(a_poly_0: Sequence[Pt2], a_poly_1: Sequence[Pt2]) -> bool:
    """Separating Axis Theorem (SAT) overlap test for two 2D convex polygons in frame a."""
    for poly in (a_poly_0, a_poly_1):
        n = len(poly)
        for i in range(n):
            p0 = poly[i]
            p1 = poly[(i + 1) % n]
            ax = -(p1[1] - p0[1])
            ay = p1[0] - p0[0]
            if ax * ax + ay * ay <= 1e-24:
                continue
            projs_0 = [ax * p[0] + ay * p[1] for p in a_poly_0]
            projs_1 = [ax * p[0] + ay * p[1] for p in a_poly_1]
            if max(projs_0) < min(projs_1) - 1e-12 or max(projs_1) < min(projs_0) - 1e-12:
                return False
    return True


def _poly_boundary_min_dist_m(a_poly_0: Sequence[Pt2], a_poly_1: Sequence[Pt2]) -> float:
    best_sq = math.inf
    n0, n1 = len(a_poly_0), len(a_poly_1)
    for v in a_poly_0:
        for j in range(n1):
            d2 = point_to_segment_dist_sq(v, a_poly_1[j], a_poly_1[(j + 1) % n1])
            if d2 < best_sq:
                best_sq = d2
    for v in a_poly_1:
        for i in range(n0):
            d2 = point_to_segment_dist_sq(v, a_poly_0[i], a_poly_0[(i + 1) % n0])
            if d2 < best_sq:
                best_sq = d2
    return math.sqrt(max(0.0, best_sq))


def convex_poly_unsigned_distance_m(a_poly_0: Sequence[Pt2], a_poly_1: Sequence[Pt2]) -> float:
    """Exact unsigned surface distance between two 2D convex polygons (0.0 when overlapping)."""
    if convex_polys_overlap(a_poly_0, a_poly_1):
        return 0.0
    return _poly_boundary_min_dist_m(a_poly_0, a_poly_1)


def convex_poly_signed_distance_m(a_poly_0: Sequence[Pt2], a_poly_1: Sequence[Pt2]) -> float:
    """Exact signed minimum distance between two 2D convex polygons (negative when overlapping)."""
    min_pen = math.inf
    separated = False
    for poly in (a_poly_0, a_poly_1):
        n = len(poly)
        for i in range(n):
            p0 = poly[i]
            p1 = poly[(i + 1) % n]
            ex, ey = p1[0] - p0[0], p1[1] - p0[1]
            elen = math.hypot(ex, ey)
            if elen <= 1e-12:
                continue
            nx, ny = -ey / elen, ex / elen
            proj_0 = [v[0] * nx + v[1] * ny for v in a_poly_0]
            proj_1 = [v[0] * nx + v[1] * ny for v in a_poly_1]
            overlap = min(max(proj_0), max(proj_1)) - max(min(proj_0), min(proj_1))
            if overlap <= 0.0:
                separated = True
                break
            if overlap < min_pen:
                min_pen = overlap
        if separated:
            break
    if not separated:
        return -min_pen
    return _poly_boundary_min_dist_m(a_poly_0, a_poly_1)


def point_in_convex_poly(a_pt: Pt2, a_poly: Sequence[Pt2]) -> bool:
    sign = 0
    n = len(a_poly)
    for i in range(n):
        p0, p1 = a_poly[i], a_poly[(i + 1) % n]
        cross = (p1[0] - p0[0]) * (a_pt[1] - p0[1]) - (p1[1] - p0[1]) * (a_pt[0] - p0[0])
        if abs(cross) <= 1e-12:
            continue
        s = 1 if cross > 0 else -1
        if sign == 0:
            sign = s
        elif sign != s:
            return False
    return True


def poly_to_circle_signed_distance_m(
    a_poly: Sequence[Pt2],
    a_center: Pt2,
    radius_m: float,
) -> float:
    best_sq = math.inf
    n = len(a_poly)
    for i in range(n):
        d2 = point_to_segment_dist_sq(a_center, a_poly[i], a_poly[(i + 1) % n])
        if d2 < best_sq:
            best_sq = d2
    dist_edge = math.sqrt(max(0.0, best_sq))
    if point_in_convex_poly(a_center, a_poly):
        return -(dist_edge + radius_m)
    return dist_edge - radius_m


def compute_rolling_1s_rtf_ns(time_pairs_ns: Sequence[tuple[int, int]]) -> tuple[float, float]:
    """Compute (min_1s_window_rtf, overall_rtf) from (sim_time_ns, wall_mono_ns) pairs."""
    if len(time_pairs_ns) < 2:
        return 0.0, 0.0
    total_sim_ns = time_pairs_ns[-1][0] - time_pairs_ns[0][0]
    total_wall_ns = time_pairs_ns[-1][1] - time_pairs_ns[0][1]
    if total_wall_ns <= 0 or total_sim_ns <= 0:
        return 0.0, 0.0
    overall_rtf = total_sim_ns / float(total_wall_ns)

    min_1s = math.inf
    j = 0
    n = len(time_pairs_ns)
    for i in range(n):
        target_wall = time_pairs_ns[i][1] + 1_000_000_000
        while j < n and time_pairs_ns[j][1] < target_wall:
            j += 1
        if j >= n:
            break
        dw = time_pairs_ns[j][1] - time_pairs_ns[i][1]
        ds = time_pairs_ns[j][0] - time_pairs_ns[i][0]
        if dw > 0:
            min_1s = min(min_1s, ds / float(dw))

    if not math.isfinite(min_1s):
        min_1s = overall_rtf
    return min_1s, overall_rtf
