#pragma once

// Analytic ray-primitive intersections in primitive-local coordinates for SweptLidarPlugin,
// with optional outward surface normal and world-frame incidence cosine computation.

#include <algorithm>
#include <cmath>
#include <utility>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gazebo_sim
{

struct PrimitiveRayHit2D
{
    double range_m        = 0.0;
    double world_normal_x = 0.0;
    double world_normal_y = 0.0;
    double cos_incidence  = 1.0;
    bool   has_normal     = false;
};

inline bool intersectBox(const gz::math::Vector3d &prim_origin_pt, const gz::math::Vector3d &prim_ray_dir,
                         const gz::math::Vector3d &half_extents, double t_min, double t_max, double &t_hit,
                         gz::math::Vector3d *prim_normal_vec_out = nullptr)
{
    double       t0       = t_min;
    double       t1       = t_max;
    int          hit_axis = -1;
    double       hit_sign = 0.0;
    const double oc[3]    = {prim_origin_pt.X(), prim_origin_pt.Y(), prim_origin_pt.Z()};
    const double dc[3]    = {prim_ray_dir.X(), prim_ray_dir.Y(), prim_ray_dir.Z()};
    const double hc[3]    = {half_extents.X(), half_extents.Y(), half_extents.Z()};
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
    if (t0 < t_min || t0 > t_max) return false;
    t_hit = t0;
    if (prim_normal_vec_out)
    {
        if (hit_axis == 0) *prim_normal_vec_out = gz::math::Vector3d(hit_sign, 0.0, 0.0);
        else if (hit_axis == 1) *prim_normal_vec_out = gz::math::Vector3d(0.0, hit_sign, 0.0);
        else if (hit_axis == 2) *prim_normal_vec_out = gz::math::Vector3d(0.0, 0.0, hit_sign);
        else
        {
            // Ray entered at t_min inside the box: choose the closest face at the hit point.
            const gz::math::Vector3d prim_hit_pt = prim_origin_pt + prim_ray_dir * t_hit;
            const double dx = std::abs(hc[0] - std::abs(prim_hit_pt.X()));
            const double dy = std::abs(hc[1] - std::abs(prim_hit_pt.Y()));
            const double dz = std::abs(hc[2] - std::abs(prim_hit_pt.Z()));
            if (dx <= dy && dx <= dz)
                *prim_normal_vec_out = gz::math::Vector3d(prim_hit_pt.X() >= 0.0 ? 1.0 : -1.0, 0.0, 0.0);
            else if (dy <= dz)
                *prim_normal_vec_out = gz::math::Vector3d(0.0, prim_hit_pt.Y() >= 0.0 ? 1.0 : -1.0, 0.0);
            else
                *prim_normal_vec_out = gz::math::Vector3d(0.0, 0.0, prim_hit_pt.Z() >= 0.0 ? 1.0 : -1.0);
        }
    }
    return true;
}

inline bool intersectCylinder(const gz::math::Vector3d &prim_origin_pt, const gz::math::Vector3d &prim_ray_dir,
                              double r, double half_len, double t_min, double t_max, double &t_hit,
                              gz::math::Vector3d *prim_normal_vec_out = nullptr)
{
    double             best           = t_max + 1.0;
    int                hit_kind       = 0;  // 1 = side, 2 = bottom cap, 3 = top cap
    const double       a              = prim_ray_dir.X() * prim_ray_dir.X() + prim_ray_dir.Y() * prim_ray_dir.Y();
    const double       b              = 2.0 * (prim_origin_pt.X() * prim_ray_dir.X() + prim_origin_pt.Y() * prim_ray_dir.Y());
    const double       c              = prim_origin_pt.X() * prim_origin_pt.X() + prim_origin_pt.Y() * prim_origin_pt.Y() - r * r;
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
                    const double z = prim_origin_pt.Z() + t * prim_ray_dir.Z();
                    if (z >= -half_len && z <= half_len)
                    {
                        best     = t;
                        hit_kind = 1;
                    }
                }
            }
        }
    }
    if (std::abs(prim_ray_dir.Z()) > 1e-12)
    {
        for (double z_cap : {-half_len, half_len})
        {
            const double t = (z_cap - prim_origin_pt.Z()) / prim_ray_dir.Z();
            if (t >= t_min && t < best)
            {
                const double x = prim_origin_pt.X() + t * prim_ray_dir.X();
                const double y = prim_origin_pt.Y() + t * prim_ray_dir.Y();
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
                const double hx = prim_origin_pt.X() + best * prim_ray_dir.X();
                const double hy = prim_origin_pt.Y() + best * prim_ray_dir.Y();
                const double rn = std::hypot(hx, hy);
                if (rn > 1e-12) *prim_normal_vec_out = gz::math::Vector3d(hx / rn, hy / rn, 0.0);
                else *prim_normal_vec_out = gz::math::Vector3d(1.0, 0.0, 0.0);
            }
            else
            {
                *prim_normal_vec_out = gz::math::Vector3d(0.0, 0.0, hit_kind == 2 ? -1.0 : 1.0);
            }
        }
        return true;
    }
    return false;
}

inline bool intersectSphere(const gz::math::Vector3d &prim_origin_pt, const gz::math::Vector3d &prim_ray_dir,
                            double r, double t_min, double t_max, double &t_hit,
                            gz::math::Vector3d *prim_normal_vec_out = nullptr)
{
    const double a    = prim_ray_dir.SquaredLength();
    const double b    = 2.0 * prim_origin_pt.Dot(prim_ray_dir);
    const double c    = prim_origin_pt.SquaredLength() - r * r;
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
        const gz::math::Vector3d prim_hit_pt = prim_origin_pt + prim_ray_dir * sel;
        const double             len         = prim_hit_pt.Length();
        *prim_normal_vec_out = (len > 1e-12) ? (prim_hit_pt / len) : gz::math::Vector3d(1.0, 0.0, 0.0);
    }
    return true;
}

inline PrimitiveRayHit2D computeWorldNormalAndCosIncidence(const gz::math::Quaterniond &world_q_prim,
                                                           const gz::math::Vector3d &prim_normal_vec,
                                                           const gz::math::Vector3d &world_ray_dir,
                                                           double range_m)
{
    PrimitiveRayHit2D out{};
    out.range_m = range_m;
    const gz::math::Vector3d world_normal_vec = world_q_prim.RotateVector(prim_normal_vec);
    const double             n_len            = world_normal_vec.Length();
    const double             d_len            = world_ray_dir.Length();
    if (n_len > 1e-12 && d_len > 1e-12)
    {
        const gz::math::Vector3d world_unit_n = world_normal_vec / n_len;
        out.world_normal_x                    = world_unit_n.X();
        out.world_normal_y                    = world_unit_n.Y();
        out.cos_incidence                     = std::clamp(std::abs(world_unit_n.Dot(world_ray_dir) / d_len), 0.0, 1.0);
        out.has_normal                        = true;
    }
    return out;
}

}  // namespace gazebo_sim
