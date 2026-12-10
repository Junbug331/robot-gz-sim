"""Minimal pure-Python watertight binary STL mesh building primitives (stdlib only)."""

from __future__ import annotations

import math
from pathlib import Path
import struct

Vec3 = tuple[float, float, float]
Tri = tuple[Vec3, Vec3, Vec3]


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(v: Vec3) -> Vec3:
    mag = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if mag <= 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def add_quad(tris: list[Tri], a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> None:
    tris.append((a, b, c))
    tris.append((a, c, d))


def box_tris(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float) -> list[Tri]:
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    x0, x1 = cx - hx, cx + hx
    y0, y1 = cy - hy, cy + hy
    z0, z1 = cz - hz, cz + hz
    p000, p100, p110, p010 = (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)
    p001, p101, p111, p011 = (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)
    tris: list[Tri] = []
    add_quad(tris, p001, p101, p111, p011)
    add_quad(tris, p000, p010, p110, p100)
    add_quad(tris, p100, p110, p111, p101)
    add_quad(tris, p000, p001, p011, p010)
    add_quad(tris, p010, p011, p111, p110)
    add_quad(tris, p000, p100, p101, p001)
    return tris


def rounded_rect_ring(
    x0: float, x1: float, y0: float, y1: float,
    r_bl: float, r_br: float, r_tr: float, r_tl: float, segs: int = 8,
) -> list[tuple[float, float]]:
    """Counter-clockwise 2D polygon for a rectangle with per-corner circular fillets."""
    corners = [
        (x1 - r_br, y0 + r_br, r_br, -math.pi * 0.5, 0.0),
        (x1 - r_tr, y1 - r_tr, r_tr, 0.0, math.pi * 0.5),
        (x0 + r_tl, y1 - r_tl, r_tl, math.pi * 0.5, math.pi),
        (x0 + r_bl, y0 + r_bl, r_bl, math.pi, math.pi * 1.5),
    ]
    pts: list[tuple[float, float]] = []
    for cx, cy, r, a0, a1 in corners:
        if r <= 1e-6:
            pts.append((cx, cy))
            continue
        for k in range(segs + 1):
            ang = a0 + (a1 - a0) * (k / segs)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def extrude_polygon_z(ring: list[tuple[float, float]], z0: float, z1: float) -> list[Tri]:
    """Extrude a CCW 2D polygon along Z from z0 to z1 into closed triangles."""
    n = len(ring)
    cx = sum(p[0] for p in ring) / n
    cy = sum(p[1] for p in ring) / n
    tris: list[Tri] = []
    for i in range(n):
        x0, y0 = ring[i]
        x1, y1 = ring[(i + 1) % n]
        add_quad(tris, (x0, y0, z0), (x1, y1, z0), (x1, y1, z1), (x0, y0, z1))
        tris.append(((cx, cy, z1), (x0, y0, z1), (x1, y1, z1)))
        tris.append(((cx, cy, z0), (x1, y1, z0), (x0, y0, z0)))
    return tris


def extrude_polygon_x(ring_yz: list[tuple[float, float]], x0: float, x1: float) -> list[Tri]:
    """Extrude a CCW (y, z) polygon along X from x0 to x1."""
    n = len(ring_yz)
    cy = sum(p[0] for p in ring_yz) / n
    cz = sum(p[1] for p in ring_yz) / n
    tris: list[Tri] = []
    for i in range(n):
        y0, z0 = ring_yz[i]
        y1, z1 = ring_yz[(i + 1) % n]
        add_quad(tris, (x0, y0, z0), (x0, y1, z1), (x1, y1, z1), (x1, y0, z0))
        tris.append(((x1, cy, cz), (x1, y0, z0), (x1, y1, z1)))
        tris.append(((x0, cy, cz), (x0, y1, z1), (x0, y0, z0)))
    return tris


def extrude_polygon_y(ring_xz: list[tuple[float, float]], y0: float, y1: float) -> list[Tri]:
    """Extrude a 2D (x, z) polygon along Y from y0 to y1 with outward normals."""
    area2 = sum(
        ring_xz[i][0] * ring_xz[(i + 1) % len(ring_xz)][1]
        - ring_xz[(i + 1) % len(ring_xz)][0] * ring_xz[i][1]
        for i in range(len(ring_xz))
    )
    pts = list(ring_xz) if area2 > 0.0 else list(reversed(ring_xz))
    n = len(pts)
    cx = sum(p[0] for p in pts) / n
    cz = sum(p[1] for p in pts) / n
    tris: list[Tri] = []
    for i in range(n):
        x0, z0 = pts[i]
        x1, z1 = pts[(i + 1) % n]
        add_quad(tris, (x0, y0, z0), (x0, y1, z0), (x1, y1, z1), (x1, y0, z1))
        tris.append(((cx, y1, cz), (x0, y1, z0), (x1, y1, z1)))
        tris.append(((cx, y0, cz), (x1, y0, z1), (x0, y0, z0)))
    return tris


def cylinder_axis(
    p0: Vec3, p1: Vec3, radius: float, segs: int = 20, cap0: bool = True, cap1: bool = True
) -> list[Tri]:
    """Build a closed cylinder segment between endpoints p0 and p1."""
    axis = _sub(p1, p0)
    length = math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2)
    if length <= 1e-9:
        return []
    ez = (axis[0] / length, axis[1] / length, axis[2] / length)
    ref = (1.0, 0.0, 0.0) if abs(ez[0]) < 0.8 else (0.0, 1.0, 0.0)
    ex = _norm(_cross(ez, ref))
    ey = _cross(ez, ex)

    r0: list[Vec3] = []
    r1: list[Vec3] = []
    for k in range(segs):
        ang = 2.0 * math.pi * k / segs
        ca, sa = math.cos(ang), math.sin(ang)
        dx = radius * (ca * ex[0] + sa * ey[0])
        dy = radius * (ca * ex[1] + sa * ey[1])
        dz = radius * (ca * ex[2] + sa * ey[2])
        r0.append((p0[0] + dx, p0[1] + dy, p0[2] + dz))
        r1.append((p1[0] + dx, p1[1] + dy, p1[2] + dz))

    tris: list[Tri] = []
    for k in range(segs):
        kn = (k + 1) % segs
        add_quad(tris, r0[k], r0[kn], r1[kn], r1[k])
        if cap0:
            tris.append((p0, r0[kn], r0[k]))
        if cap1:
            tris.append((p1, r1[k], r1[kn]))
    return tris


def annular_ring_y(
    cy_center: float, length: float, r_inner: float, r_outer: float, bevel: float, segs: int = 32
) -> list[Tri]:
    """Revolved wheel ring along Y axis centered at origin with subtle tread bevel."""
    y0, y1 = cy_center - length * 0.5, cy_center + length * 0.5
    yb0, yb1 = y0 + bevel, y1 - bevel
    profile = [
        (r_inner, y0),
        (r_outer - bevel, y0),
        (r_outer, yb0),
        (r_outer, yb1),
        (r_outer - bevel, y1),
        (r_inner, y1),
    ]
    tris: list[Tri] = []
    m = len(profile)
    for k in range(segs):
        a0 = 2.0 * math.pi * k / segs
        a1 = 2.0 * math.pi * ((k + 1) % segs) / segs
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        for j in range(m):
            ra, ya = profile[j]
            rb, yb = profile[(j + 1) % m]
            p00 = (ra * c0, ya, ra * s0)
            p10 = (rb * c0, yb, rb * s0)
            p11 = (rb * c1, yb, rb * s1)
            p01 = (ra * c1, ya, ra * s1)
            add_quad(tris, p00, p10, p11, p01)
    return tris


def tube_path(points: list[Vec3], radius: float, segs: int = 12) -> list[Tri]:
    """Chain cylinder segments along polyline points for curved tubular handles."""
    tris: list[Tri] = []
    for i in range(len(points) - 1):
        tris.extend(cylinder_axis(points[i], points[i + 1], radius, segs=segs, cap0=True, cap1=True))
    return tris


def transform_tris(tris: list[Tri], xyz: Vec3, rpy: Vec3 = (0.0, 0.0, 0.0)) -> list[Tri]:
    """Rigidly transform triangles by URDF Z-Y-X RPY rotation then translation xyz."""
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    r20 = -sp
    r21 = cp * sr
    r22 = cp * cr
    tx, ty, tz = xyz

    def xform(v: Vec3) -> Vec3:
        x, y, z = v
        return (
            r00 * x + r01 * y + r02 * z + tx,
            r10 * x + r11 * y + r12 * z + ty,
            r20 * x + r21 * y + r22 * z + tz,
        )

    return [(xform(a), xform(b), xform(c)) for a, b, c in tris]


def write_binary_stl(path: Path, tris: list[Tri], label: str) -> int:
    if not tris:
        raise ValueError(f"cannot write empty mesh to {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    header = f"gazebo_sim procedural mesh: {label}".encode("ascii", errors="replace")[:80].ljust(80, b"\x00")
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", len(tris)))
        for v0, v1, v2 in tris:
            n = _norm(_cross(_sub(v1, v0), _sub(v2, v0)))
            fh.write(struct.pack(
                "<12fH",
                n[0], n[1], n[2],
                v0[0], v0[1], v0[2],
                v1[0], v1[1], v1[2],
                v2[0], v2[1], v2[2],
                0,
            ))
    return path.stat().st_size
