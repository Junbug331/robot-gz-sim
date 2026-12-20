#pragma once

// Exact analytic ray-primitive raycaster (Box, Cylinder, Sphere) with conservative world-space
// AABB culling and an exact 2D uniform-grid (Amanatides-Woo DDA) accelerator for SweptLidarPlugin.
// Header-only, ROS/Gazebo-free.
//
// Invariant: castRayCulled(), filterCollidersByZBand(), and RayGrid2D::castRay() MUST produce
// bit-identical double/float ranges to castRayBruteForce() for every finite ray and collider pose.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace gazebo_sim
{

enum class RayPrimitiveKind : uint8_t
{
    Box      = 0,
    Cylinder = 1,
    Sphere   = 2,
};

struct RayVec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct RayQuat
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct RayCollider
{
    RayPrimitiveKind kind = RayPrimitiveKind::Box;
    RayVec3          inv_pos{};
    RayQuat          inv_rot{};
    // Box: half-extents (hx, hy, hz); Cylinder: (radius, half_len, 0); Sphere: (radius, 0, 0).
    RayVec3          dims{};
    double           min_x = 0.0;
    double           max_x = 0.0;
    double           min_y = 0.0;
    double           max_y = 0.0;
    double           min_z = 0.0;
    double           max_z = 0.0;
    uint64_t         owner_id = 0;
};

inline constexpr double kRayAabbPaddingM = 1e-4;

inline RayVec3 rayRotateVec(const RayQuat &q, const RayVec3 &v)
{
    // Exact unit-quaternion vector rotation v' = v + 2*w*(q_xyz x v) + 2*(q_xyz x (q_xyz x v)).
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);
    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
}

inline RayQuat rayQuatConjugate(const RayQuat &q)
{
    return {-q.x, -q.y, -q.z, q.w};
}

inline RayCollider makeRayColliderFromWorldAndInverse(RayPrimitiveKind kind,
                                                      const RayVec3 &world_pos,
                                                      const RayQuat &world_rot,
                                                      const RayVec3 &inv_pos,
                                                      const RayQuat &inv_rot,
                                                      const RayVec3 &dims)
{
    RayCollider col{};
    col.kind    = kind;
    col.inv_pos = inv_pos;
    col.inv_rot = inv_rot;
    col.dims    = dims;

    double ex = 0.0;
    double ey = 0.0;
    double ez = 0.0;
    switch (kind)
    {
        case RayPrimitiveKind::Box:
        {
            const RayVec3 c0 = rayRotateVec(world_rot, {1.0, 0.0, 0.0});
            const RayVec3 c1 = rayRotateVec(world_rot, {0.0, 1.0, 0.0});
            const RayVec3 c2 = rayRotateVec(world_rot, {0.0, 0.0, 1.0});
            ex               = std::abs(c0.x) * dims.x + std::abs(c1.x) * dims.y + std::abs(c2.x) * dims.z;
            ey               = std::abs(c0.y) * dims.x + std::abs(c1.y) * dims.y + std::abs(c2.y) * dims.z;
            ez               = std::abs(c0.z) * dims.x + std::abs(c1.z) * dims.y + std::abs(c2.z) * dims.z;
            break;
        }
        case RayPrimitiveKind::Cylinder:
        {
            const double  r  = dims.x;
            const double  hl = dims.y;
            const RayVec3 u  = rayRotateVec(world_rot, {0.0, 0.0, 1.0});
            ex               = std::abs(u.x) * hl + r * std::sqrt(std::max(0.0, 1.0 - u.x * u.x));
            ey               = std::abs(u.y) * hl + r * std::sqrt(std::max(0.0, 1.0 - u.y * u.y));
            ez               = std::abs(u.z) * hl + r * std::sqrt(std::max(0.0, 1.0 - u.z * u.z));
            break;
        }
        case RayPrimitiveKind::Sphere:
        {
            ex = dims.x;
            ey = dims.x;
            ez = dims.x;
            break;
        }
    }
    ex += kRayAabbPaddingM;
    ey += kRayAabbPaddingM;
    ez += kRayAabbPaddingM;

    col.min_x = world_pos.x - ex;
    col.max_x = world_pos.x + ex;
    col.min_y = world_pos.y - ey;
    col.max_y = world_pos.y + ey;
    col.min_z = world_pos.z - ez;
    col.max_z = world_pos.z + ez;
    return col;
}

inline RayCollider makeRayCollider(RayPrimitiveKind kind,
                                   const RayVec3 &world_pos,
                                   const RayQuat &world_rot,
                                   const RayVec3 &dims)
{
    const RayQuat inv_rot = rayQuatConjugate(world_rot);
    const RayVec3 rpos    = rayRotateVec(inv_rot, world_pos);
    const RayVec3 inv_pos = {-rpos.x, -rpos.y, -rpos.z};
    return makeRayColliderFromWorldAndInverse(kind, world_pos, world_rot, inv_pos, inv_rot, dims);
}

struct RayHitInfo
{
    double  range_m          = 0.0;
    RayVec3 world_normal_vec{0.0, 0.0, 0.0};
    double  cos_incidence    = 1.0;
    bool    has_normal       = false;
};

inline RayHitInfo makeWorldRayHitInfo(double range_m, const RayQuat &prim_q_world, const RayVec3 &prim_normal_vec,
                                      const RayVec3 &world_ray_dir)
{
    RayHitInfo out{};
    out.range_m = range_m;
    const RayQuat world_q_prim     = rayQuatConjugate(prim_q_world);
    const RayVec3 world_normal_vec = rayRotateVec(world_q_prim, prim_normal_vec);
    const double  n_len = std::sqrt(world_normal_vec.x * world_normal_vec.x +
                                    world_normal_vec.y * world_normal_vec.y +
                                    world_normal_vec.z * world_normal_vec.z);
    const double  d_len = std::sqrt(world_ray_dir.x * world_ray_dir.x +
                                    world_ray_dir.y * world_ray_dir.y +
                                    world_ray_dir.z * world_ray_dir.z);
    if (n_len > 1e-12 && d_len > 1e-12)
    {
        const RayVec3 world_unit_n{world_normal_vec.x / n_len, world_normal_vec.y / n_len, world_normal_vec.z / n_len};
        const double  dot = world_unit_n.x * world_ray_dir.x + world_unit_n.y * world_ray_dir.y +
                            world_unit_n.z * world_ray_dir.z;
        out.world_normal_vec = world_unit_n;
        out.cos_incidence    = std::clamp(std::abs(dot) / d_len, 0.0, 1.0);
        out.has_normal       = true;
    }
    return out;
}

inline bool rayIntersectBoxLocal(const RayVec3 &prim_origin_pt, const RayVec3 &prim_ray_dir, const RayVec3 &h,
                                 double t_min, double t_max, double &t_hit, RayVec3 *prim_normal_vec_out = nullptr)
{
    double       t0       = t_min;
    double       t1       = t_max;
    int          hit_axis = -1;
    double       hit_sign = 0.0;
    const double oc[3]    = {prim_origin_pt.x, prim_origin_pt.y, prim_origin_pt.z};
    const double dc[3]    = {prim_ray_dir.x, prim_ray_dir.y, prim_ray_dir.z};
    const double hc[3]    = {h.x, h.y, h.z};
    for (int axis = 0; axis < 3; ++axis)
    {
        if (std::abs(dc[axis]) < 1e-12)
        {
            if (oc[axis] < -hc[axis] || oc[axis] > hc[axis]) return false;
            continue;
        }
        const double inv = 1.0 / dc[axis];
        double       ta  = (-hc[axis] - oc[axis]) * inv;
        double       tb  = (hc[axis] - oc[axis]) * inv;
        double       sgn = -1.0;
        if (ta > tb)
        {
            std::swap(ta, tb);
            sgn = 1.0;
        }
        if (ta > t0)
        {
            t0       = ta;
            hit_axis = axis;
            hit_sign = sgn;
        }
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    t_hit = t0;
    if (t0 < t_min || t0 > t_max) return false;
    if (prim_normal_vec_out)
    {
        if (hit_axis == 0) *prim_normal_vec_out = {hit_sign, 0.0, 0.0};
        else if (hit_axis == 1) *prim_normal_vec_out = {0.0, hit_sign, 0.0};
        else if (hit_axis == 2) *prim_normal_vec_out = {0.0, 0.0, hit_sign};
        else
        {
            const double hx = prim_origin_pt.x + t_hit * prim_ray_dir.x;
            const double hy = prim_origin_pt.y + t_hit * prim_ray_dir.y;
            const double hz = prim_origin_pt.z + t_hit * prim_ray_dir.z;
            const double dx = std::abs(hc[0] - std::abs(hx));
            const double dy = std::abs(hc[1] - std::abs(hy));
            const double dz = std::abs(hc[2] - std::abs(hz));
            if (dx <= dy && dx <= dz) *prim_normal_vec_out = {hx >= 0.0 ? 1.0 : -1.0, 0.0, 0.0};
            else if (dy <= dz) *prim_normal_vec_out = {0.0, hy >= 0.0 ? 1.0 : -1.0, 0.0};
            else *prim_normal_vec_out = {0.0, 0.0, hz >= 0.0 ? 1.0 : -1.0};
        }
    }
    return true;
}

inline bool rayIntersectCylinderLocal(const RayVec3 &prim_origin_pt, const RayVec3 &prim_ray_dir, double r,
                                      double half_len, double t_min, double t_max, double &t_hit,
                                      RayVec3 *prim_normal_vec_out = nullptr)
{
    double       best     = t_max + 1.0;
    int          hit_kind = 0;  // 1 = curved wall, 2 = bottom cap, 3 = top cap
    const double a        = prim_ray_dir.x * prim_ray_dir.x + prim_ray_dir.y * prim_ray_dir.y;
    const double b        = 2.0 * (prim_origin_pt.x * prim_ray_dir.x + prim_origin_pt.y * prim_ray_dir.y);
    const double c        = prim_origin_pt.x * prim_origin_pt.x + prim_origin_pt.y * prim_origin_pt.y - r * r;
    if (a > 1e-12)
    {
        const double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0)
        {
            const double root = std::sqrt(disc);
            for (double t : {(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)})
            {
                if (t >= t_min && t < best)
                {
                    const double z = prim_origin_pt.z + t * prim_ray_dir.z;
                    if (z >= -half_len && z <= half_len)
                    {
                        best     = t;
                        hit_kind = 1;
                    }
                }
            }
        }
    }
    if (std::abs(prim_ray_dir.z) > 1e-12)
    {
        for (double z_cap : {-half_len, half_len})
        {
            const double t = (z_cap - prim_origin_pt.z) / prim_ray_dir.z;
            if (t >= t_min && t < best)
            {
                const double x = prim_origin_pt.x + t * prim_ray_dir.x;
                const double y = prim_origin_pt.y + t * prim_ray_dir.y;
                if (x * x + y * y <= r * r)
                {
                    best     = t;
                    hit_kind = (z_cap < 0.0) ? 2 : 3;
                }
            }
        }
    }
    if (best <= t_max)
    {
        t_hit = best;
        if (prim_normal_vec_out)
        {
            if (hit_kind == 1)
            {
                const double hx = prim_origin_pt.x + best * prim_ray_dir.x;
                const double hy = prim_origin_pt.y + best * prim_ray_dir.y;
                const double rn = std::hypot(hx, hy);
                if (rn > 1e-12) *prim_normal_vec_out = {hx / rn, hy / rn, 0.0};
                else *prim_normal_vec_out = {1.0, 0.0, 0.0};
            }
            else
            {
                *prim_normal_vec_out = {0.0, 0.0, hit_kind == 2 ? -1.0 : 1.0};
            }
        }
        return true;
    }
    return false;
}

inline bool rayIntersectSphereLocal(const RayVec3 &prim_origin_pt, const RayVec3 &prim_ray_dir, double r,
                                    double t_min, double t_max, double &t_hit, RayVec3 *prim_normal_vec_out = nullptr)
{
    const double a    = prim_ray_dir.x * prim_ray_dir.x + prim_ray_dir.y * prim_ray_dir.y + prim_ray_dir.z * prim_ray_dir.z;
    const double b    = 2.0 * (prim_origin_pt.x * prim_ray_dir.x + prim_origin_pt.y * prim_ray_dir.y +
                               prim_origin_pt.z * prim_ray_dir.z);
    const double c    = (prim_origin_pt.x * prim_origin_pt.x + prim_origin_pt.y * prim_origin_pt.y +
                         prim_origin_pt.z * prim_origin_pt.z) - r * r;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0 || a <= 1e-12) return false;
    const double root = std::sqrt(disc);
    const double t0   = (-b - root) / (2.0 * a);
    const double t1   = (-b + root) / (2.0 * a);
    double       sel  = -1.0;
    if (t0 >= t_min && t0 <= t_max) sel = t0;
    else if (t1 >= t_min && t1 <= t_max) sel = t1;
    else return false;

    t_hit = sel;
    if (prim_normal_vec_out)
    {
        const double hx  = prim_origin_pt.x + sel * prim_ray_dir.x;
        const double hy  = prim_origin_pt.y + sel * prim_ray_dir.y;
        const double hz  = prim_origin_pt.z + sel * prim_ray_dir.z;
        const double len = std::sqrt(hx * hx + hy * hy + hz * hz);
        *prim_normal_vec_out = (len > 1e-12) ? RayVec3{hx / len, hy / len, hz / len} : RayVec3{1.0, 0.0, 0.0};
    }
    return true;
}

inline bool rayIntersectColliderExactWithOrigin(const RayCollider &col, const RayVec3 &col_origin_pt,
                                                const RayVec3 &world_dir_vec, double min_range_m, double cur_max_m,
                                                double &hit, RayVec3 *prim_normal_vec_out = nullptr)
{
    const RayVec3 col_dir_vec = rayRotateVec(col.inv_rot, world_dir_vec);
    switch (col.kind)
    {
        case RayPrimitiveKind::Box:
            return rayIntersectBoxLocal(col_origin_pt, col_dir_vec, col.dims, min_range_m, cur_max_m, hit,
                                        prim_normal_vec_out);
        case RayPrimitiveKind::Cylinder:
            return rayIntersectCylinderLocal(col_origin_pt, col_dir_vec, col.dims.x, col.dims.y, min_range_m,
                                             cur_max_m, hit, prim_normal_vec_out);
        case RayPrimitiveKind::Sphere:
            return rayIntersectSphereLocal(col_origin_pt, col_dir_vec, col.dims.x, min_range_m, cur_max_m, hit,
                                           prim_normal_vec_out);
    }
    return false;
}

inline bool rayIntersectColliderExact(const RayCollider &col, const RayVec3 &origin_w, const RayVec3 &dir_w,
                                      double min_range_m, double cur_max_m, double &hit,
                                      RayVec3 *prim_normal_vec_out = nullptr)
{
    const RayVec3 ro  = rayRotateVec(col.inv_rot, origin_w);
    const RayVec3 o_c = {col.inv_pos.x + ro.x, col.inv_pos.y + ro.y, col.inv_pos.z + ro.z};
    return rayIntersectColliderExactWithOrigin(col, o_c, dir_w, min_range_m, cur_max_m, hit, prim_normal_vec_out);
}

inline double castRayBruteForce(const RayVec3 &origin_w, const RayVec3 &dir_w,
                                double min_range_m, double max_range_m,
                                const std::vector<RayCollider> &colliders,
                                RayHitInfo *hit_out = nullptr)
{
    double  best = max_range_m + 1.0;
    RayVec3 best_prim_normal{};
    RayQuat best_inv_rot{};
    bool    has_hit = false;
    for (const RayCollider &col : colliders)
    {
        double  hit = best;
        RayVec3 prim_n{};
        if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, std::min(best, max_range_m), hit,
                                      hit_out ? &prim_n : nullptr) &&
            hit < best)
        {
            best    = hit;
            has_hit = true;
            if (hit_out)
            {
                best_prim_normal = prim_n;
                best_inv_rot     = col.inv_rot;
            }
        }
    }
    const double out_r = (best <= max_range_m) ? best : 0.0;
    if (hit_out)
    {
        *hit_out = (has_hit && out_r > 0.0) ? makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, dir_w)
                                            : RayHitInfo{};
    }
    return out_r;
}

inline bool rayIntersectsWorldAabb(const RayCollider &col,
                                   const RayVec3 &origin_w,
                                   bool has_dx, double inv_dx,
                                   bool has_dy, double inv_dy,
                                   bool has_dz, double inv_dz,
                                   double t_min, double t_max)
{
    double t0 = t_min;
    double t1 = t_max;

    if (!has_dz)
    {
        if (origin_w.z < col.min_z || origin_w.z > col.max_z) return false;
    }
    else
    {
        double tz0 = (col.min_z - origin_w.z) * inv_dz;
        double tz1 = (col.max_z - origin_w.z) * inv_dz;
        if (tz0 > tz1) std::swap(tz0, tz1);
        t0 = std::max(t0, tz0);
        t1 = std::min(t1, tz1);
        if (t0 > t1) return false;
    }

    if (!has_dx)
    {
        if (origin_w.x < col.min_x || origin_w.x > col.max_x) return false;
    }
    else
    {
        double tx0 = (col.min_x - origin_w.x) * inv_dx;
        double tx1 = (col.max_x - origin_w.x) * inv_dx;
        if (tx0 > tx1) std::swap(tx0, tx1);
        t0 = std::max(t0, tx0);
        t1 = std::min(t1, tx1);
        if (t0 > t1) return false;
    }

    if (!has_dy)
    {
        if (origin_w.y < col.min_y || origin_w.y > col.max_y) return false;
    }
    else
    {
        double ty0 = (col.min_y - origin_w.y) * inv_dy;
        double ty1 = (col.max_y - origin_w.y) * inv_dy;
        if (ty0 > ty1) std::swap(ty0, ty1);
        t0 = std::max(t0, ty0);
        t1 = std::min(t1, ty1);
        if (t0 > t1) return false;
    }

    return t1 >= t_min && t0 <= t_max;
}

inline double castRayCulled(const RayVec3 &origin_w, const RayVec3 &dir_w,
                            double min_range_m, double max_range_m,
                            const std::vector<RayCollider> &colliders,
                            RayHitInfo *hit_out = nullptr)
{
    const bool   has_dx = std::abs(dir_w.x) >= 1e-12;
    const bool   has_dy = std::abs(dir_w.y) >= 1e-12;
    const bool   has_dz = std::abs(dir_w.z) >= 1e-12;
    const double inv_dx = has_dx ? (1.0 / dir_w.x) : 0.0;
    const double inv_dy = has_dy ? (1.0 / dir_w.y) : 0.0;
    const double inv_dz = has_dz ? (1.0 / dir_w.z) : 0.0;

    double  best = max_range_m + 1.0;
    RayVec3 best_prim_normal{};
    RayQuat best_inv_rot{};
    bool    has_hit = false;
    for (const RayCollider &col : colliders)
    {
        const double cur_max = std::min(best, max_range_m);
        if (!rayIntersectsWorldAabb(col, origin_w, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                    min_range_m, cur_max))
        {
            continue;
        }
        double  hit = best;
        RayVec3 prim_n{};
        if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, cur_max, hit, hit_out ? &prim_n : nullptr) &&
            hit < best)
        {
            best    = hit;
            has_hit = true;
            if (hit_out)
            {
                best_prim_normal = prim_n;
                best_inv_rot     = col.inv_rot;
            }
        }
    }
    const double out_r = (best <= max_range_m) ? best : 0.0;
    if (hit_out)
    {
        *hit_out = (has_hit && out_r > 0.0) ? makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, dir_w)
                                            : RayHitInfo{};
    }
    return out_r;
}

// Conservative slice-level Z-band filter for 2D planar scans whose beam directions lie in the
// sensor XY plane: |dir_w.z| <= hypot(R_20, R_21) over all 360 deg bearings.
inline void filterCollidersByZBand(const std::vector<RayCollider> &in,
                                   double origin_z, double max_abs_dir_z, double max_range_m,
                                   std::vector<RayCollider> &out)
{
    const double z_tol = max_range_m * std::max(0.0, max_abs_dir_z) + 0.01;
    const double z_lo  = origin_z - z_tol;
    const double z_hi  = origin_z + z_tol;
    for (const RayCollider &col : in)
    {
        if (col.max_z < z_lo || col.min_z > z_hi) continue;
        out.push_back(col);
    }
}

// Compact L1-friendly world-space AABB entry for slice-compacted grid cells and active collider lists.
struct RaySliceEntry
{
    double   min_x    = 0.0;
    double   max_x    = 0.0;
    double   min_y    = 0.0;
    double   max_y    = 0.0;
    double   min_z    = 0.0;
    double   max_z    = 0.0;
    uint32_t idx      = 0u;
    uint8_t  is_multi = 0u;
};

inline bool rayIntersectsSliceAabb(const RaySliceEntry &e,
                                   const RayVec3 &world_origin_pt,
                                   bool has_dx, double inv_dx,
                                   bool has_dy, double inv_dy,
                                   bool has_dz, double inv_dz,
                                   double t_min, double t_max)
{
    double t0 = t_min;
    double t1 = t_max;

    if (!has_dz)
    {
        if (world_origin_pt.z < e.min_z || world_origin_pt.z > e.max_z) return false;
    }
    else
    {
        double tz0 = (e.min_z - world_origin_pt.z) * inv_dz;
        double tz1 = (e.max_z - world_origin_pt.z) * inv_dz;
        if (tz0 > tz1) std::swap(tz0, tz1);
        t0 = std::max(t0, tz0);
        t1 = std::min(t1, tz1);
        if (t0 > t1) return false;
    }

    if (!has_dx)
    {
        if (world_origin_pt.x < e.min_x || world_origin_pt.x > e.max_x) return false;
    }
    else
    {
        double tx0 = (e.min_x - world_origin_pt.x) * inv_dx;
        double tx1 = (e.max_x - world_origin_pt.x) * inv_dx;
        if (tx0 > tx1) std::swap(tx0, tx1);
        t0 = std::max(t0, tx0);
        t1 = std::min(t1, tx1);
        if (t0 > t1) return false;
    }

    if (!has_dy)
    {
        if (world_origin_pt.y < e.min_y || world_origin_pt.y > e.max_y) return false;
    }
    else
    {
        double ty0 = (e.min_y - world_origin_pt.y) * inv_dy;
        double ty1 = (e.max_y - world_origin_pt.y) * inv_dy;
        if (ty0 > ty1) std::swap(ty0, ty1);
        t0 = std::max(t0, ty0);
        t1 = std::min(t1, ty1);
        if (t0 > t1) return false;
    }

    return t1 >= t_min && t0 <= t_max;
}

// Reusable per-caller raycast scratch buffer enabling bit-identical slice-level Z-band grid
// compaction, compact L1-friendly AABB lists, and multi-cell deduplication.
struct RayGrid2DScratch
{
    std::vector<uint32_t>      visit_stamp;
    uint32_t                   current_visit_stamp = 0u;
    bool                       has_z_band          = false;
    bool                       has_multi_cell      = false;
    double                     slice_z_lo          = 0.0;
    double                     slice_z_hi          = 0.0;
    uint64_t                   slice_ignore_owner  = 0u;
    std::vector<RaySliceEntry> active_large_entries;
    std::vector<uint32_t>      slice_cell_offsets;
    std::vector<RaySliceEntry> slice_cell_entries;
    std::vector<RaySliceEntry> active_dyn_entries;
    bool                       has_dyn_prepared    = false;
    double                     dyn_min_x           = 0.0;
    double                     dyn_max_x           = 0.0;
    double                     dyn_min_y           = 0.0;
    double                     dyn_max_y           = 0.0;
    const void                *bound_grid          = nullptr;
    uint64_t                   z_band_rebuilds     = 0u;

    void reset()
    {
        visit_stamp.clear();
        current_visit_stamp = 0u;
        has_z_band          = false;
        has_multi_cell      = false;
        slice_ignore_owner  = 0u;
        z_band_rebuilds     = 0u;
        active_large_entries.clear();
        slice_cell_offsets.clear();
        slice_cell_entries.clear();
        active_dyn_entries.clear();
        has_dyn_prepared    = false;
        bound_grid          = nullptr;
    }
};

// Exact 2D uniform-grid DDA raycast accelerator for static world colliders paired with a dynamic
// collider list. Because DDA visits every cell along the ray in strictly non-decreasing entry
// distance order and stops only once cell entry exceeds the current best hit, results are
// bit-identical to castRayBruteForce().
class RayGrid2D
{
public:
    void clear()
    {
        items_.clear();
        large_indices_.clear();
        cell_offsets_.clear();
        cell_items_.clear();
        is_multi_cell_.clear();
        nx_ = 0;
        ny_ = 0;
    }

    void build(const std::vector<RayCollider> &colliders, double cell_size_m = 2.0)
    {
        clear();
        items_ = colliders;
        if (items_.empty()) return;

        cell_size_     = std::max(0.25, cell_size_m);
        inv_cell_size_ = 1.0 / cell_size_;

        double gx0 = std::numeric_limits<double>::infinity();
        double gy0 = std::numeric_limits<double>::infinity();
        double gx1 = -std::numeric_limits<double>::infinity();
        double gy1 = -std::numeric_limits<double>::infinity();
        for (const RayCollider &c : items_)
        {
            const double span_x = c.max_x - c.min_x;
            const double span_y = c.max_y - c.min_y;
            if (span_x > 16.0 || span_y > 16.0) continue;  // Long perimeter walls go to large_indices_.
            gx0 = std::min(gx0, c.min_x);
            gy0 = std::min(gy0, c.min_y);
            gx1 = std::max(gx1, c.max_x);
            gy1 = std::max(gy1, c.max_y);
        }
        if (!std::isfinite(gx0))
        {
            large_indices_.resize(items_.size());
            for (uint32_t i = 0; i < items_.size(); ++i) large_indices_[i] = i;
            return;
        }

        min_x_ = gx0 - 0.1;
        min_y_ = gy0 - 0.1;
        max_x_ = gx1 + 0.1;
        max_y_ = gy1 + 0.1;
        nx_    = std::clamp(static_cast<int>(std::ceil((max_x_ - min_x_) * inv_cell_size_)), 1, 64);
        ny_    = std::clamp(static_cast<int>(std::ceil((max_y_ - min_y_) * inv_cell_size_)), 1, 64);
        // Recompute exact cell_size if clamped at 64.
        cell_size_x_     = (max_x_ - min_x_) / static_cast<double>(nx_);
        cell_size_y_     = (max_y_ - min_y_) / static_cast<double>(ny_);
        inv_cell_size_x_ = 1.0 / cell_size_x_;
        inv_cell_size_y_ = 1.0 / cell_size_y_;
        const std::size_t n_cells = static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_);
        std::vector<uint32_t> counts(n_cells, 0u);
        struct Span
        {
            int ix0;
            int ix1;
            int iy0;
            int iy1;
            bool in_grid;
        };
        std::vector<Span> spans(items_.size());

        for (uint32_t idx = 0; idx < items_.size(); ++idx)
        {
            const RayCollider &c = items_[idx];
            if (c.max_x < min_x_ || c.min_x > max_x_ || c.max_y < min_y_ || c.min_y > max_y_)
            {
                large_indices_.push_back(idx);
                spans[idx] = {0, 0, 0, 0, false};
                continue;
            }
            const int ix0 = std::clamp(static_cast<int>(std::floor((c.min_x - min_x_) * inv_cell_size_x_)), 0, nx_ - 1);
            const int ix1 = std::clamp(static_cast<int>(std::floor((c.max_x - min_x_) * inv_cell_size_x_)), 0, nx_ - 1);
            const int iy0 = std::clamp(static_cast<int>(std::floor((c.min_y - min_y_) * inv_cell_size_y_)), 0, ny_ - 1);
            const int iy1 = std::clamp(static_cast<int>(std::floor((c.max_y - min_y_) * inv_cell_size_y_)), 0, ny_ - 1);
            if ((ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 24 || (c.min_x < min_x_ || c.max_x > max_x_ || c.min_y < min_y_ || c.max_y > max_y_))
            {
                large_indices_.push_back(idx);
                spans[idx] = {0, 0, 0, 0, false};
                continue;
            }
            spans[idx] = {ix0, ix1, iy0, iy1, true};
            for (int iy = iy0; iy <= iy1; ++iy)
            {
                for (int ix = ix0; ix <= ix1; ++ix)
                {
                    ++counts[static_cast<std::size_t>(iy * nx_ + ix)];
                }
            }
        }

        cell_offsets_.assign(n_cells + 1u, 0u);
        for (std::size_t c = 0; c < n_cells; ++c)
        {
            cell_offsets_[c + 1u] = cell_offsets_[c] + counts[c];
        }
        cell_items_.assign(cell_offsets_.back(), 0u);
        is_multi_cell_.assign(items_.size(), 0u);
        std::vector<uint32_t> write_pos = cell_offsets_;
        for (uint32_t idx = 0; idx < items_.size(); ++idx)
        {
            if (!spans[idx].in_grid) continue;
            if (spans[idx].ix1 > spans[idx].ix0 || spans[idx].iy1 > spans[idx].iy0)
            {
                is_multi_cell_[idx] = 1u;
            }
            for (int iy = spans[idx].iy0; iy <= spans[idx].iy1; ++iy)
            {
                for (int ix = spans[idx].ix0; ix <= spans[idx].ix1; ++ix)
                {
                    const std::size_t cell = static_cast<std::size_t>(iy * nx_ + ix);
                    cell_items_[write_pos[cell]++] = idx;
                }
            }
        }
    }

    void prepareSliceScratch(double z_lo, double z_hi, RayGrid2DScratch &scratch,
                             uint64_t ignore_owner_id = 0u) const
    {
        const bool grid_changed = (scratch.bound_grid != this || scratch.visit_stamp.size() != items_.size());
        if (grid_changed)
        {
            scratch.visit_stamp.assign(items_.size(), 0u);
            scratch.current_visit_stamp = 0u;
            scratch.has_z_band          = false;
            scratch.has_multi_cell      = false;
            scratch.bound_grid          = this;
        }
        scratch.has_dyn_prepared = false;

        // Reuse the Z-compacted grid slice whenever the requested Z-band lies within the cached
        // padded band [slice_z_lo, slice_z_hi] and the owner filter is unchanged. Per-collider
        // exact min_z/max_z bounds are still tested inside rayIntersectsSliceAabb, preserving
        // bit-identical ray intersections across sub-decimeter Z suspension/pitch jitter.
        if (!grid_changed && scratch.has_z_band && z_lo >= scratch.slice_z_lo && z_hi <= scratch.slice_z_hi &&
            scratch.slice_ignore_owner == ignore_owner_id)
        {
            return;
        }
        constexpr double kZBandPadM = 0.05;
        const double     pad_z_lo   = z_lo - kZBandPadM;
        const double     pad_z_hi   = z_hi + kZBandPadM;
        scratch.has_z_band         = true;
        scratch.slice_z_lo         = pad_z_lo;
        scratch.slice_z_hi         = pad_z_hi;
        scratch.slice_ignore_owner = ignore_owner_id;
        ++scratch.z_band_rebuilds;

        scratch.active_large_entries.clear();
        scratch.active_large_entries.reserve(large_indices_.size());
        for (uint32_t idx : large_indices_)
        {
            const RayCollider &col = items_[idx];
            if (ignore_owner_id != 0u && col.owner_id == ignore_owner_id) continue;
            if (col.max_z < pad_z_lo || col.min_z > pad_z_hi) continue;
            scratch.active_large_entries.push_back(
                {col.min_x, col.max_x, col.min_y, col.max_y, col.min_z, col.max_z, idx, 0u});
        }

        const std::size_t n_cells = cell_offsets_.empty() ? 0u : (cell_offsets_.size() - 1u);
        scratch.slice_cell_offsets.resize(n_cells + 1u);
        scratch.slice_cell_entries.clear();
        scratch.slice_cell_entries.reserve(cell_items_.size());
        scratch.slice_cell_offsets[0] = 0u;
        bool any_multi_cell           = false;
        for (std::size_t c = 0u; c < n_cells; ++c)
        {
            const uint32_t begin = cell_offsets_[c];
            const uint32_t end   = cell_offsets_[c + 1u];
            for (uint32_t k = begin; k < end; ++k)
            {
                const uint32_t     idx = cell_items_[k];
                const RayCollider &col = items_[idx];
                if (ignore_owner_id != 0u && col.owner_id == ignore_owner_id) continue;
                if (col.max_z < pad_z_lo || col.min_z > pad_z_hi) continue;
                const uint8_t multi = is_multi_cell_[idx];
                if (multi != 0u) any_multi_cell = true;
                scratch.slice_cell_entries.push_back(
                    {col.min_x, col.max_x, col.min_y, col.max_y, col.min_z, col.max_z, idx, multi});
            }
            scratch.slice_cell_offsets[c + 1u] = static_cast<uint32_t>(scratch.slice_cell_entries.size());
        }
        scratch.has_multi_cell = any_multi_cell;
    }

    void prepareDynamicScratch(const std::vector<RayCollider> &dynamic_colliders, uint64_t ignore_owner_id,
                               RayGrid2DScratch &scratch) const
    {
        scratch.active_dyn_entries.clear();
        scratch.has_dyn_prepared = true;
        if (dynamic_colliders.empty()) return;

        scratch.active_dyn_entries.reserve(dynamic_colliders.size());
        double dmin_x = std::numeric_limits<double>::infinity();
        double dmax_x = -std::numeric_limits<double>::infinity();
        double dmin_y = std::numeric_limits<double>::infinity();
        double dmax_y = -std::numeric_limits<double>::infinity();
        for (uint32_t d = 0u; d < static_cast<uint32_t>(dynamic_colliders.size()); ++d)
        {
            const RayCollider &col = dynamic_colliders[d];
            if (ignore_owner_id != 0u && col.owner_id == ignore_owner_id) continue;
            if (scratch.has_z_band && (col.max_z < scratch.slice_z_lo || col.min_z > scratch.slice_z_hi)) continue;
            scratch.active_dyn_entries.push_back(
                {col.min_x, col.max_x, col.min_y, col.max_y, col.min_z, col.max_z, d, 0u});
            dmin_x = std::min(dmin_x, col.min_x);
            dmax_x = std::max(dmax_x, col.max_x);
            dmin_y = std::min(dmin_y, col.min_y);
            dmax_y = std::max(dmax_y, col.max_y);
        }
        scratch.dyn_min_x = dmin_x;
        scratch.dyn_max_x = dmax_x;
        scratch.dyn_min_y = dmin_y;
        scratch.dyn_max_y = dmax_y;
    }

    // Bit-identical accelerated raycast using Z-compacted L1-friendly AABB lists, grid-DDA-first
    // best-hit tightening, enclosing dynamic-cluster AABB culling, and multi-cell deduplication.
    double castRayFast(const RayVec3 &world_origin_pt, const RayVec3 &world_dir_vec,
                       double min_range_m, double max_range_m,
                       const std::vector<RayCollider> &dynamic_colliders,
                       uint64_t ignore_owner_id, bool /*shared_origin*/,
                       RayGrid2DScratch &scratch,
                       RayHitInfo *hit_out = nullptr) const
    {
        const bool use_slice =
            (scratch.bound_grid == this && scratch.has_z_band && scratch.slice_ignore_owner == ignore_owner_id);
        if (!use_slice)
        {
            return castRay(world_origin_pt, world_dir_vec, min_range_m, max_range_m, dynamic_colliders,
                           ignore_owner_id, hit_out);
        }

        uint32_t visit_gen = 0u;
        if (scratch.has_multi_cell)
        {
            if (++scratch.current_visit_stamp == 0u)
            {
                std::fill(scratch.visit_stamp.begin(), scratch.visit_stamp.end(), 0u);
                scratch.current_visit_stamp = 1u;
            }
            visit_gen = scratch.current_visit_stamp;
        }

        const bool   has_dx = std::abs(world_dir_vec.x) >= 1e-12;
        const bool   has_dy = std::abs(world_dir_vec.y) >= 1e-12;
        const bool   has_dz = std::abs(world_dir_vec.z) >= 1e-12;
        const double inv_dx = has_dx ? (1.0 / world_dir_vec.x) : 0.0;
        const double inv_dy = has_dy ? (1.0 / world_dir_vec.y) : 0.0;
        const double inv_dz = has_dz ? (1.0 / world_dir_vec.z) : 0.0;

        double  best = max_range_m + 1.0;
        RayVec3 best_prim_normal{};
        RayQuat best_inv_rot{};
        bool    has_hit = false;

        // 1. Traverse the Z-compacted static grid first so nearby walls/racks tighten `best`
        // before testing distant perimeter walls or dynamic colliders.
        if (nx_ > 0 && ny_ > 0 && !scratch.slice_cell_entries.empty())
        {
            double t_enter = min_range_m;
            double t_exit  = max_range_m;
            bool   in_grid = true;
            if (!has_dx)
            {
                if (world_origin_pt.x < min_x_ || world_origin_pt.x > max_x_) in_grid = false;
            }
            else
            {
                double tx0 = (min_x_ - world_origin_pt.x) * inv_dx;
                double tx1 = (max_x_ - world_origin_pt.x) * inv_dx;
                if (tx0 > tx1) std::swap(tx0, tx1);
                t_enter = std::max(t_enter, tx0);
                t_exit  = std::min(t_exit, tx1);
            }
            if (in_grid)
            {
                if (!has_dy)
                {
                    if (world_origin_pt.y < min_y_ || world_origin_pt.y > max_y_) in_grid = false;
                }
                else
                {
                    double ty0 = (min_y_ - world_origin_pt.y) * inv_dy;
                    double ty1 = (max_y_ - world_origin_pt.y) * inv_dy;
                    if (ty0 > ty1) std::swap(ty0, ty1);
                    t_enter = std::max(t_enter, ty0);
                    t_exit  = std::min(t_exit, ty1);
                }
            }
            if (in_grid && t_enter <= t_exit)
            {
                const auto *offsets_ptr = scratch.slice_cell_offsets.data();
                const auto *entries_ptr = scratch.slice_cell_entries.data();
                const auto  testCell    = [&](int cx, int cy) {
                    const std::size_t cell  = static_cast<std::size_t>(cy * nx_ + cx);
                    const uint32_t    begin = offsets_ptr[cell];
                    const uint32_t    end   = offsets_ptr[cell + 1u];
                    for (uint32_t k = begin; k < end; ++k)
                    {
                        const RaySliceEntry &entry = entries_ptr[k];
                        if (entry.is_multi != 0u)
                        {
                            if (scratch.visit_stamp[entry.idx] == visit_gen) continue;
                            scratch.visit_stamp[entry.idx] = visit_gen;
                        }
                        const double cur_max = std::min(best, max_range_m);
                        if (!rayIntersectsSliceAabb(entry, world_origin_pt, has_dx, inv_dx, has_dy, inv_dy, has_dz,
                                                    inv_dz, min_range_m, cur_max))
                        {
                            continue;
                        }
                        double  hit = best;
                        RayVec3 prim_n{};
                        if (rayIntersectColliderExact(items_[entry.idx], world_origin_pt, world_dir_vec, min_range_m,
                                                      cur_max, hit, hit_out ? &prim_n : nullptr) &&
                            hit < best)
                        {
                            best    = hit;
                            has_hit = true;
                            if (hit_out)
                            {
                                best_prim_normal = prim_n;
                                best_inv_rot     = items_[entry.idx].inv_rot;
                            }
                        }
                    }
                };

                const double t_start = std::max(0.0, t_enter);
                const double sx      = world_origin_pt.x + world_dir_vec.x * t_start;
                const double sy      = world_origin_pt.y + world_dir_vec.y * t_start;
                int ix = std::clamp(static_cast<int>(std::floor((sx - min_x_) * inv_cell_size_x_)), 0, nx_ - 1);
                int iy = std::clamp(static_cast<int>(std::floor((sy - min_y_) * inv_cell_size_y_)), 0, ny_ - 1);

                const int    step_x = has_dx ? (world_dir_vec.x > 0.0 ? 1 : -1) : 0;
                const int    step_y = has_dy ? (world_dir_vec.y > 0.0 ? 1 : -1) : 0;
                const double dt_x   = has_dx ? std::abs(cell_size_x_ * inv_dx) : std::numeric_limits<double>::infinity();
                const double dt_y   = has_dy ? std::abs(cell_size_y_ * inv_dy) : std::numeric_limits<double>::infinity();

                double t_max_x = std::numeric_limits<double>::infinity();
                if (has_dx)
                {
                    const double next_bx = min_x_ + static_cast<double>(step_x > 0 ? (ix + 1) : ix) * cell_size_x_;
                    t_max_x              = (next_bx - world_origin_pt.x) * inv_dx;
                    if (t_max_x < t_start) t_max_x = t_start;
                }
                double t_max_y = std::numeric_limits<double>::infinity();
                if (has_dy)
                {
                    const double next_by = min_y_ + static_cast<double>(step_y > 0 ? (iy + 1) : iy) * cell_size_y_;
                    t_max_y              = (next_by - world_origin_pt.y) * inv_dy;
                    if (t_max_y < t_start) t_max_y = t_start;
                }

                double t_cur = t_start;
                while (ix >= 0 && ix < nx_ && iy >= 0 && iy < ny_)
                {
                    const double stop_t = std::min(best, t_exit) + 1e-6;
                    if (t_cur > stop_t) break;

                    testCell(ix, iy);

                    if (t_max_x < t_max_y)
                    {
                        t_cur = t_max_x;
                        t_max_x += dt_x;
                        ix += step_x;
                    }
                    else if (t_max_y < t_max_x)
                    {
                        t_cur = t_max_y;
                        t_max_y += dt_y;
                        iy += step_y;
                    }
                    else
                    {
                        const double t_corner = t_max_x;
                        const int    nx_c     = ix + step_x;
                        const int    ny_c     = iy + step_y;
                        if (nx_c >= 0 && nx_c < nx_ && iy >= 0 && iy < ny_) testCell(nx_c, iy);
                        if (ix >= 0 && ix < nx_ && ny_c >= 0 && ny_c < ny_) testCell(ix, ny_c);
                        t_cur = t_corner;
                        t_max_x += dt_x;
                        t_max_y += dt_y;
                        ix = nx_c;
                        iy = ny_c;
                    }
                }
            }
        }

        // 2. Test Z-compacted large static colliders (e.g. perimeter walls) against the tightened `best`.
        for (const RaySliceEntry &entry : scratch.active_large_entries)
        {
            const double cur_max = std::min(best, max_range_m);
            if (!rayIntersectsSliceAabb(entry, world_origin_pt, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                        min_range_m, cur_max))
            {
                continue;
            }
            double  hit = best;
            RayVec3 prim_n{};
            if (rayIntersectColliderExact(items_[entry.idx], world_origin_pt, world_dir_vec, min_range_m, cur_max,
                                          hit, hit_out ? &prim_n : nullptr) &&
                hit < best)
            {
                best    = hit;
                has_hit = true;
                if (hit_out)
                {
                    best_prim_normal = prim_n;
                    best_inv_rot     = items_[entry.idx].inv_rot;
                }
            }
        }

        // 3. Test dynamic colliders with enclosing 2D AABB reject and tightened `best`.
        if (scratch.has_dyn_prepared)
        {
            if (!scratch.active_dyn_entries.empty())
            {
                const double cur_dyn_max = std::min(best, max_range_m);
                double       t0          = min_range_m;
                double       t1          = cur_dyn_max;
                bool         hit_cluster = true;
                if (!has_dx)
                {
                    if (world_origin_pt.x < scratch.dyn_min_x || world_origin_pt.x > scratch.dyn_max_x)
                    {
                        hit_cluster = false;
                    }
                }
                else
                {
                    double tx0 = (scratch.dyn_min_x - world_origin_pt.x) * inv_dx;
                    double tx1 = (scratch.dyn_max_x - world_origin_pt.x) * inv_dx;
                    if (tx0 > tx1) std::swap(tx0, tx1);
                    t0 = std::max(t0, tx0);
                    t1 = std::min(t1, tx1);
                    if (t0 > t1) hit_cluster = false;
                }
                if (hit_cluster)
                {
                    if (!has_dy)
                    {
                        if (world_origin_pt.y < scratch.dyn_min_y || world_origin_pt.y > scratch.dyn_max_y)
                        {
                            hit_cluster = false;
                        }
                    }
                    else
                    {
                        double ty0 = (scratch.dyn_min_y - world_origin_pt.y) * inv_dy;
                        double ty1 = (scratch.dyn_max_y - world_origin_pt.y) * inv_dy;
                        if (ty0 > ty1) std::swap(ty0, ty1);
                        t0 = std::max(t0, ty0);
                        t1 = std::min(t1, ty1);
                        if (t0 > t1) hit_cluster = false;
                    }
                }
                if (hit_cluster && t1 >= min_range_m && t0 <= cur_dyn_max)
                {
                    for (const RaySliceEntry &entry : scratch.active_dyn_entries)
                    {
                        const double cur_max = std::min(best, max_range_m);
                        if (!rayIntersectsSliceAabb(entry, world_origin_pt, has_dx, inv_dx, has_dy, inv_dy, has_dz,
                                                    inv_dz, min_range_m, cur_max))
                        {
                            continue;
                        }
                        double  hit = best;
                        RayVec3 prim_n{};
                        if (rayIntersectColliderExact(dynamic_colliders[entry.idx], world_origin_pt, world_dir_vec,
                                                      min_range_m, cur_max, hit, hit_out ? &prim_n : nullptr) &&
                            hit < best)
                        {
                            best    = hit;
                            has_hit = true;
                            if (hit_out)
                            {
                                best_prim_normal = prim_n;
                                best_inv_rot     = dynamic_colliders[entry.idx].inv_rot;
                            }
                        }
                    }
                }
            }
        }
        else if (!dynamic_colliders.empty())
        {
            for (const RayCollider &col : dynamic_colliders)
            {
                if (ignore_owner_id != 0u && col.owner_id == ignore_owner_id) continue;
                const double cur_max = std::min(best, max_range_m);
                if (!rayIntersectsWorldAabb(col, world_origin_pt, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                            min_range_m, cur_max))
                {
                    continue;
                }
                double  hit = best;
                RayVec3 prim_n{};
                if (rayIntersectColliderExact(col, world_origin_pt, world_dir_vec, min_range_m, cur_max, hit,
                                              hit_out ? &prim_n : nullptr) &&
                    hit < best)
                {
                    best    = hit;
                    has_hit = true;
                    if (hit_out)
                    {
                        best_prim_normal = prim_n;
                        best_inv_rot     = col.inv_rot;
                    }
                }
            }
        }

        const double out_r = (best <= max_range_m) ? best : 0.0;
        if (hit_out)
        {
            *hit_out = (has_hit && out_r > 0.0)
                           ? makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, world_dir_vec)
                           : RayHitInfo{};
        }
        return out_r;
    }

    double castRay(const RayVec3 &origin_w, const RayVec3 &dir_w,
                   double min_range_m, double max_range_m,
                   const std::vector<RayCollider> &dynamic_colliders,
                   uint64_t ignore_owner_id = 0,
                   RayHitInfo *hit_out = nullptr) const
    {
        const bool   has_dx = std::abs(dir_w.x) >= 1e-12;
        const bool   has_dy = std::abs(dir_w.y) >= 1e-12;
        const bool   has_dz = std::abs(dir_w.z) >= 1e-12;
        const double inv_dx = has_dx ? (1.0 / dir_w.x) : 0.0;
        const double inv_dy = has_dy ? (1.0 / dir_w.y) : 0.0;
        const double inv_dz = has_dz ? (1.0 / dir_w.z) : 0.0;

        double  best = max_range_m + 1.0;
        RayVec3 best_prim_normal{};
        RayQuat best_inv_rot{};
        bool    has_hit = false;

        const auto finalize = [&]() -> double {
            const double out_r = (best <= max_range_m) ? best : 0.0;
            if (hit_out)
            {
                *hit_out = (has_hit && out_r > 0.0) ? makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, dir_w)
                                                    : RayHitInfo{};
            }
            return out_r;
        };

        const auto testCollider = [&](const RayCollider &col) {
            if (ignore_owner_id != 0 && col.owner_id == ignore_owner_id) return;
            const double cur_max = std::min(best, max_range_m);
            if (!rayIntersectsWorldAabb(col, origin_w, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                        min_range_m, cur_max))
            {
                return;
            }
            double  hit = best;
            RayVec3 prim_n{};
            if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, cur_max, hit,
                                          hit_out ? &prim_n : nullptr) &&
                hit < best)
            {
                best    = hit;
                has_hit = true;
                if (hit_out)
                {
                    best_prim_normal = prim_n;
                    best_inv_rot     = col.inv_rot;
                }
            }
        };

        const auto testCell = [&](int cx, int cy) {
            const std::size_t cell  = static_cast<std::size_t>(cy * nx_ + cx);
            const uint32_t    begin = cell_offsets_[cell];
            const uint32_t    end   = cell_offsets_[cell + 1u];
            for (uint32_t k = begin; k < end; ++k) testCollider(items_[cell_items_[k]]);
        };

        for (uint32_t idx : large_indices_) testCollider(items_[idx]);
        for (const RayCollider &col : dynamic_colliders) testCollider(col);

        if (nx_ <= 0 || ny_ <= 0) return finalize();

        // Clip ray to outer 2D grid bounds [min_x_, max_x_] x [min_y_, max_y_].
        double t_enter = min_range_m;
        double t_exit  = std::min(best, max_range_m);
        if (!has_dx)
        {
            if (origin_w.x < min_x_ || origin_w.x > max_x_) return finalize();
        }
        else
        {
            double tx0 = (min_x_ - origin_w.x) * inv_dx;
            double tx1 = (max_x_ - origin_w.x) * inv_dx;
            if (tx0 > tx1) std::swap(tx0, tx1);
            t_enter = std::max(t_enter, tx0);
            t_exit  = std::min(t_exit, tx1);
        }
        if (!has_dy)
        {
            if (origin_w.y < min_y_ || origin_w.y > max_y_) return finalize();
        }
        else
        {
            double ty0 = (min_y_ - origin_w.y) * inv_dy;
            double ty1 = (max_y_ - origin_w.y) * inv_dy;
            if (ty0 > ty1) std::swap(ty0, ty1);
            t_enter = std::max(t_enter, ty0);
            t_exit  = std::min(t_exit, ty1);
        }
        if (t_enter > t_exit) return finalize();

        // Start slightly inside [t_enter, t_exit] to determine initial cell cleanly.
        const double t_start = std::max(0.0, t_enter);
        const double sx      = origin_w.x + dir_w.x * t_start;
        const double sy      = origin_w.y + dir_w.y * t_start;
        int          ix      = std::clamp(static_cast<int>(std::floor((sx - min_x_) * inv_cell_size_x_)), 0, nx_ - 1);
        int          iy      = std::clamp(static_cast<int>(std::floor((sy - min_y_) * inv_cell_size_y_)), 0, ny_ - 1);

        const int    step_x  = has_dx ? (dir_w.x > 0.0 ? 1 : -1) : 0;
        const int    step_y  = has_dy ? (dir_w.y > 0.0 ? 1 : -1) : 0;
        const double dt_x    = has_dx ? std::abs(cell_size_x_ * inv_dx) : std::numeric_limits<double>::infinity();
        const double dt_y    = has_dy ? std::abs(cell_size_y_ * inv_dy) : std::numeric_limits<double>::infinity();

        double t_max_x = std::numeric_limits<double>::infinity();
        if (has_dx)
        {
            const double next_bx = min_x_ + static_cast<double>(step_x > 0 ? (ix + 1) : ix) * cell_size_x_;
            t_max_x              = (next_bx - origin_w.x) * inv_dx;
            if (t_max_x < t_start) t_max_x = t_start;
        }
        double t_max_y = std::numeric_limits<double>::infinity();
        if (has_dy)
        {
            const double next_by = min_y_ + static_cast<double>(step_y > 0 ? (iy + 1) : iy) * cell_size_y_;
            t_max_y              = (next_by - origin_w.y) * inv_dy;
            if (t_max_y < t_start) t_max_y = t_start;
        }

        double t_cur = t_start;
        while (ix >= 0 && ix < nx_ && iy >= 0 && iy < ny_)
        {
            const double stop_t = std::min(best, t_exit) + 1e-6;
            if (t_cur > stop_t) break;

            testCell(ix, iy);

            if (t_max_x < t_max_y)
            {
                t_cur = t_max_x;
                t_max_x += dt_x;
                ix += step_x;
            }
            else if (t_max_y < t_max_x)
            {
                t_cur = t_max_y;
                t_max_y += dt_y;
                iy += step_y;
            }
            else
            {
                const double t_corner = t_max_x;
                const int    nx_c     = ix + step_x;
                const int    ny_c     = iy + step_y;
                if (nx_c >= 0 && nx_c < nx_ && iy >= 0 && iy < ny_) testCell(nx_c, iy);
                if (ix >= 0 && ix < nx_ && ny_c >= 0 && ny_c < ny_) testCell(ix, ny_c);
                t_cur = t_corner;
                t_max_x += dt_x;
                t_max_y += dt_y;
                ix = nx_c;
                iy = ny_c;
            }
        }

        return finalize();
    }

private:
    std::vector<RayCollider> items_;
    std::vector<uint32_t>    large_indices_;
    std::vector<uint32_t>    cell_offsets_;
    std::vector<uint32_t>    cell_items_;
    std::vector<uint8_t>     is_multi_cell_;
    int                                nx_              = 0;
    int                                ny_              = 0;
    double                             min_x_           = 0.0;
    double                             max_x_           = 0.0;
    double                             min_y_           = 0.0;
    double                             max_y_           = 0.0;
    double                             cell_size_       = 2.0;
    double                             inv_cell_size_   = 0.5;
    double                             cell_size_x_     = 2.0;
    double                             cell_size_y_     = 2.0;
    double                             inv_cell_size_x_ = 0.5;
    double                             inv_cell_size_y_ = 0.5;
};

}  // namespace gazebo_sim
