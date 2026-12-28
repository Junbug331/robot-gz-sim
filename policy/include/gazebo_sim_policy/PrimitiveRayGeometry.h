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

inline constexpr uint8_t kRayColliderFlagLowRemission = 1u;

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
    uint8_t          flags    = 0u;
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
    double   range_m          = 0.0;
    RayVec3  world_normal_vec{0.0, 0.0, 0.0};
    double   cos_incidence    = 1.0;
    bool     has_normal       = false;
    uint32_t hit_collider_idx = 0u;
    uint8_t  hit_flags        = 0u;
    bool     hit_is_dynamic   = false;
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
    double   best = max_range_m + 1.0;
    RayVec3  best_prim_normal{};
    RayQuat  best_inv_rot{};
    uint32_t best_idx   = 0u;
    uint8_t  best_flags = 0u;
    bool     has_hit    = false;
    for (std::size_t idx = 0u; idx < colliders.size(); ++idx)
    {
        const RayCollider &col = colliders[idx];
        double             hit = best;
        RayVec3            prim_n{};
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
                best_idx         = static_cast<uint32_t>(idx);
                best_flags       = col.flags;
            }
        }
    }
    const double out_r = (best <= max_range_m) ? best : 0.0;
    if (hit_out)
    {
        if (has_hit && out_r > 0.0)
        {
            *hit_out                  = makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, dir_w);
            hit_out->hit_collider_idx = best_idx;
            hit_out->hit_flags        = best_flags;
            hit_out->hit_is_dynamic   = false;
        }
        else
        {
            *hit_out = RayHitInfo{};
        }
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

    double   best = max_range_m + 1.0;
    RayVec3  best_prim_normal{};
    RayQuat  best_inv_rot{};
    uint32_t best_idx   = 0u;
    uint8_t  best_flags = 0u;
    bool     has_hit    = false;
    for (std::size_t idx = 0u; idx < colliders.size(); ++idx)
    {
        const RayCollider &col     = colliders[idx];
        const double       cur_max = std::min(best, max_range_m);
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
                best_idx         = static_cast<uint32_t>(idx);
                best_flags       = col.flags;
            }
        }
    }
    const double out_r = (best <= max_range_m) ? best : 0.0;
    if (hit_out)
    {
        if (has_hit && out_r > 0.0)
        {
            *hit_out                  = makeWorldRayHitInfo(out_r, best_inv_rot, best_prim_normal, dir_w);
            hit_out->hit_collider_idx = best_idx;
            hit_out->hit_flags        = best_flags;
            hit_out->hit_is_dynamic   = false;
        }
        else
        {
            *hit_out = RayHitInfo{};
        }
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


}  // namespace gazebo_sim
