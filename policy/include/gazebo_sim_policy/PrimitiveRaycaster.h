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

inline bool rayIntersectBoxLocal(const RayVec3 &o, const RayVec3 &d, const RayVec3 &h,
                                 double t_min, double t_max, double &t_hit)
{
    double       t0    = t_min;
    double       t1    = t_max;
    const double oc[3] = {o.x, o.y, o.z};
    const double dc[3] = {d.x, d.y, d.z};
    const double hc[3] = {h.x, h.y, h.z};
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
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    t_hit = t0;
    return t0 >= t_min && t0 <= t_max;
}

inline bool rayIntersectCylinderLocal(const RayVec3 &o, const RayVec3 &d, double r, double half_len,
                                      double t_min, double t_max, double &t_hit)
{
    double       best = t_max + 1.0;
    const double a    = d.x * d.x + d.y * d.y;
    const double b    = 2.0 * (o.x * d.x + o.y * d.y);
    const double c    = o.x * o.x + o.y * o.y - r * r;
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
                    const double z = o.z + t * d.z;
                    if (z >= -half_len && z <= half_len) best = t;
                }
            }
        }
    }
    if (std::abs(d.z) > 1e-12)
    {
        for (double z_cap : {-half_len, half_len})
        {
            const double t = (z_cap - o.z) / d.z;
            if (t >= t_min && t < best)
            {
                const double x = o.x + t * d.x;
                const double y = o.y + t * d.y;
                if (x * x + y * y <= r * r) best = t;
            }
        }
    }
    if (best <= t_max)
    {
        t_hit = best;
        return true;
    }
    return false;
}

inline bool rayIntersectSphereLocal(const RayVec3 &o, const RayVec3 &d, double r,
                                    double t_min, double t_max, double &t_hit)
{
    const double a    = d.x * d.x + d.y * d.y + d.z * d.z;
    const double b    = 2.0 * (o.x * d.x + o.y * d.y + o.z * d.z);
    const double c    = (o.x * o.x + o.y * o.y + o.z * o.z) - r * r;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0 || a <= 1e-12) return false;
    const double root = std::sqrt(disc);
    const double t0   = (-b - root) / (2.0 * a);
    const double t1   = (-b + root) / (2.0 * a);
    if (t0 >= t_min && t0 <= t_max)
    {
        t_hit = t0;
        return true;
    }
    if (t1 >= t_min && t1 <= t_max)
    {
        t_hit = t1;
        return true;
    }
    return false;
}

inline bool rayIntersectColliderExact(const RayCollider &col, const RayVec3 &origin_w, const RayVec3 &dir_w,
                                      double min_range_m, double cur_max_m, double &hit)
{
    const RayVec3 ro  = rayRotateVec(col.inv_rot, origin_w);
    const RayVec3 o_c = {col.inv_pos.x + ro.x, col.inv_pos.y + ro.y, col.inv_pos.z + ro.z};
    const RayVec3 d_c = rayRotateVec(col.inv_rot, dir_w);
    switch (col.kind)
    {
        case RayPrimitiveKind::Box:
            return rayIntersectBoxLocal(o_c, d_c, col.dims, min_range_m, cur_max_m, hit);
        case RayPrimitiveKind::Cylinder:
            return rayIntersectCylinderLocal(o_c, d_c, col.dims.x, col.dims.y, min_range_m, cur_max_m, hit);
        case RayPrimitiveKind::Sphere:
            return rayIntersectSphereLocal(o_c, d_c, col.dims.x, min_range_m, cur_max_m, hit);
    }
    return false;
}

inline double castRayBruteForce(const RayVec3 &origin_w, const RayVec3 &dir_w,
                                double min_range_m, double max_range_m,
                                const std::vector<RayCollider> &colliders)
{
    double best = max_range_m + 1.0;
    for (const RayCollider &col : colliders)
    {
        double hit = best;
        if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, std::min(best, max_range_m), hit) &&
            hit < best)
        {
            best = hit;
        }
    }
    return best <= max_range_m ? best : 0.0;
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
                            const std::vector<RayCollider> &colliders)
{
    const bool   has_dx = std::abs(dir_w.x) >= 1e-12;
    const bool   has_dy = std::abs(dir_w.y) >= 1e-12;
    const bool   has_dz = std::abs(dir_w.z) >= 1e-12;
    const double inv_dx = has_dx ? (1.0 / dir_w.x) : 0.0;
    const double inv_dy = has_dy ? (1.0 / dir_w.y) : 0.0;
    const double inv_dz = has_dz ? (1.0 / dir_w.z) : 0.0;

    double best = max_range_m + 1.0;
    for (const RayCollider &col : colliders)
    {
        const double cur_max = std::min(best, max_range_m);
        if (!rayIntersectsWorldAabb(col, origin_w, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                    min_range_m, cur_max))
        {
            continue;
        }
        double hit = best;
        if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, cur_max, hit) && hit < best)
        {
            best = hit;
        }
    }
    return best <= max_range_m ? best : 0.0;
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
        std::vector<uint32_t> write_pos = cell_offsets_;
        for (uint32_t idx = 0; idx < items_.size(); ++idx)
        {
            if (!spans[idx].in_grid) continue;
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

    double castRay(const RayVec3 &origin_w, const RayVec3 &dir_w,
                   double min_range_m, double max_range_m,
                   const std::vector<RayCollider> &dynamic_colliders,
                   uint64_t ignore_owner_id = 0) const
    {
        const bool   has_dx = std::abs(dir_w.x) >= 1e-12;
        const bool   has_dy = std::abs(dir_w.y) >= 1e-12;
        const bool   has_dz = std::abs(dir_w.z) >= 1e-12;
        const double inv_dx = has_dx ? (1.0 / dir_w.x) : 0.0;
        const double inv_dy = has_dy ? (1.0 / dir_w.y) : 0.0;
        const double inv_dz = has_dz ? (1.0 / dir_w.z) : 0.0;

        double best = max_range_m + 1.0;

        const auto testCollider = [&](const RayCollider &col) {
            if (ignore_owner_id != 0 && col.owner_id == ignore_owner_id) return;
            const double cur_max = std::min(best, max_range_m);
            if (!rayIntersectsWorldAabb(col, origin_w, has_dx, inv_dx, has_dy, inv_dy, has_dz, inv_dz,
                                        min_range_m, cur_max))
            {
                return;
            }
            double hit = best;
            if (rayIntersectColliderExact(col, origin_w, dir_w, min_range_m, cur_max, hit) && hit < best)
            {
                best = hit;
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

        if (nx_ <= 0 || ny_ <= 0) return best <= max_range_m ? best : 0.0;

        // Clip ray to outer 2D grid bounds [min_x_, max_x_] x [min_y_, max_y_].
        double t_enter = min_range_m;
        double t_exit  = std::min(best, max_range_m);
        if (!has_dx)
        {
            if (origin_w.x < min_x_ || origin_w.x > max_x_) return best <= max_range_m ? best : 0.0;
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
            if (origin_w.y < min_y_ || origin_w.y > max_y_) return best <= max_range_m ? best : 0.0;
        }
        else
        {
            double ty0 = (min_y_ - origin_w.y) * inv_dy;
            double ty1 = (max_y_ - origin_w.y) * inv_dy;
            if (ty0 > ty1) std::swap(ty0, ty1);
            t_enter = std::max(t_enter, ty0);
            t_exit  = std::min(t_exit, ty1);
        }
        if (t_enter > t_exit) return best <= max_range_m ? best : 0.0;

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

        return best <= max_range_m ? best : 0.0;
    }

private:
    std::vector<RayCollider> items_;
    std::vector<uint32_t>    large_indices_;
    std::vector<uint32_t>    cell_offsets_;
    std::vector<uint32_t>    cell_items_;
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
