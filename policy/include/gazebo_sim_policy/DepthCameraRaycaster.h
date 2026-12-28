#pragma once

// Pure C++17 headless analytic pinhole depth-camera raycaster over primitive
// colliders (Box, Cylinder, Sphere, horizontal Plane) for DepthCameraPlugin.
// ROS-free and Gazebo-free so host and simulator ctest share one implementation.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "gazebo_sim_policy/CameraLensDistortion.h"

namespace gazebo_sim
{

struct DepthVec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline DepthVec3 operator+(const DepthVec3 &a, const DepthVec3 &b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline DepthVec3 operator-(const DepthVec3 &a, const DepthVec3 &b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline DepthVec3 operator*(const DepthVec3 &a, double s)
{
    return {a.x * s, a.y * s, a.z * s};
}

inline double dot3(const DepthVec3 &a, const DepthVec3 &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline DepthVec3 normalize3(const DepthVec3 &v)
{
    const double len = std::sqrt(dot3(v, v));
    if (len <= 1e-12) return {1.0, 0.0, 0.0};
    return {v.x / len, v.y / len, v.z / len};
}

struct DepthMat3
{
    double m[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

    static DepthMat3 fromRpy(double roll_rad, double pitch_rad, double yaw_rad)
    {
        const double cr = std::cos(roll_rad), sr = std::sin(roll_rad);
        const double cp = std::cos(pitch_rad), sp = std::sin(pitch_rad);
        const double cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);
        DepthMat3 r{};
        r.m[0][0] = cy * cp;
        r.m[0][1] = cy * sp * sr - sy * cr;
        r.m[0][2] = cy * sp * cr + sy * sr;
        r.m[1][0] = sy * cp;
        r.m[1][1] = sy * sp * sr + cy * cr;
        r.m[1][2] = sy * sp * cr - cy * sr;
        r.m[2][0] = -sp;
        r.m[2][1] = cp * sr;
        r.m[2][2] = cp * cr;
        return r;
    }

    DepthVec3 rotate(const DepthVec3 &v) const
    {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        };
    }

    DepthVec3 rotateTranspose(const DepthVec3 &v) const
    {
        return {
            m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
            m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
            m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z,
        };
    }
};

struct DepthPose3
{
    DepthVec3 pos{};
    DepthMat3 rot{};

    DepthVec3 toWorldPoint(const DepthVec3 &local_pt) const
    {
        return pos + rot.rotate(local_pt);
    }

    DepthVec3 toLocalPoint(const DepthVec3 &world_pt) const
    {
        return rot.rotateTranspose(world_pt - pos);
    }

    DepthVec3 toLocalDir(const DepthVec3 &world_dir) const
    {
        return rot.rotateTranspose(world_dir);
    }
};

enum class DepthPrimitiveKind
{
    Box,
    Cylinder,
    Sphere,
    Plane,
};

struct DepthPrimitive
{
    DepthPrimitiveKind kind = DepthPrimitiveKind::Box;
    DepthPose3 pose{};
    // Box: half-extents (hx, hy, hz).
    // Cylinder: (radius, half_length, 0).
    // Sphere: (radius, 0, 0).
    // Plane: (half_sx, half_sy, 0) in local z=0 with normal +Z.
    DepthVec3 dims{};
};

struct DepthCameraConfig
{
    uint32_t cols = 64u;
    uint32_t rows = 48u;
    double fov_h_rad = 75.0 * 3.14159265358979323846 / 180.0;
    double fov_v_rad = 62.0 * 3.14159265358979323846 / 180.0;
    double min_depth_m = 0.32;
    double max_depth_m = 6.0;
    double noise_std_m = 0.0;
    bool use_lens_model = false;
    CameraLensConfig lens{};

    bool validate(std::string &error) const
    {
        if (cols == 0u || rows == 0u || cols > 640u || rows > 480u)
        {
            error = "cols/rows out of [1..640] x [1..480]";
            return false;
        }
        constexpr double kPi = 3.14159265358979323846;
        if (!use_lens_model &&
            (!std::isfinite(fov_h_rad) || fov_h_rad <= 0.0 || fov_h_rad >= kPi ||
             !std::isfinite(fov_v_rad) || fov_v_rad <= 0.0 || fov_v_rad >= kPi))
        {
            error = "fov_h_rad and fov_v_rad must be in (0, pi)";
            return false;
        }
        if (use_lens_model)
        {
            if (lens.width != cols || lens.height != rows)
            {
                error = "lens width/height must match cols/rows";
                return false;
            }
            if (!validateCameraLensConfig(lens, error)) return false;
        }
        if (!std::isfinite(min_depth_m) || !std::isfinite(max_depth_m) ||
            min_depth_m <= 0.0 || max_depth_m <= min_depth_m || max_depth_m > 65.0)
        {
            error = "invalid [min_depth_m, max_depth_m] range";
            return false;
        }
        if (!std::isfinite(noise_std_m) || noise_std_m < 0.0)
        {
            error = "noise_std_m must be finite and >= 0";
            return false;
        }
        return true;
    }
};

namespace depth_detail
{

inline bool intersectBox(const DepthVec3 &o, const DepthVec3 &d, const DepthVec3 &h,
                         double t_min, double t_max, double &t_hit)
{
    double t0 = t_min;
    double t1 = t_max;
    if (std::abs(d.x) < 1e-12)
    {
        if (o.x < -h.x || o.x > h.x) return false;
    }
    else
    {
        const double inv = 1.0 / d.x;
        double ta = (-h.x - o.x) * inv;
        double tb = (h.x - o.x) * inv;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    if (std::abs(d.y) < 1e-12)
    {
        if (o.y < -h.y || o.y > h.y) return false;
    }
    else
    {
        const double inv = 1.0 / d.y;
        double ta = (-h.y - o.y) * inv;
        double tb = (h.y - o.y) * inv;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    if (std::abs(d.z) < 1e-12)
    {
        if (o.z < -h.z || o.z > h.z) return false;
    }
    else
    {
        const double inv = 1.0 / d.z;
        double ta = (-h.z - o.z) * inv;
        double tb = (h.z - o.z) * inv;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    t_hit = t0;
    return t0 >= t_min && t0 <= t_max;
}

inline bool intersectCylinder(const DepthVec3 &o, const DepthVec3 &d,
                              double r, double half_len, double t_min, double t_max, double &t_hit)
{
    double best = t_max + 1.0;
    const double a = d.x * d.x + d.y * d.y;
    const double b = 2.0 * (o.x * d.x + o.y * d.y);
    const double c = o.x * o.x + o.y * o.y - r * r;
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

inline bool intersectSphere(const DepthVec3 &o, const DepthVec3 &d,
                            double r, double t_min, double t_max, double &t_hit)
{
    const double a = dot3(d, d);
    const double b = 2.0 * dot3(o, d);
    const double c = dot3(o, o) - r * r;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0 || a <= 1e-12) return false;
    const double root = std::sqrt(disc);
    const double t0 = (-b - root) / (2.0 * a);
    const double t1 = (-b + root) / (2.0 * a);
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

inline bool intersectPlane(const DepthVec3 &o, const DepthVec3 &d,
                           double half_sx, double half_sy, double t_min, double t_max, double &t_hit)
{
    if (std::abs(d.z) < 1e-12) return false;
    const double t = -o.z / d.z;
    if (t < t_min || t > t_max) return false;
    const double x = o.x + t * d.x;
    const double y = o.y + t * d.y;
    if (half_sx > 0.0 && std::abs(x) > half_sx) return false;
    if (half_sy > 0.0 && std::abs(y) > half_sy) return false;
    t_hit = t;
    return true;
}

inline bool projectObbToPixelRect(const DepthVec3 &c_s, const DepthVec3 &ax0_s, const DepthVec3 &ax1_s,
                                  const DepthVec3 &ax2_s, uint32_t cols, uint32_t rows,
                                  double tan_half_h, double tan_half_v,
                                  uint32_t &r_begin, uint32_t &r_end,
                                  uint32_t &c_begin, uint32_t &c_end)
{
    const double min_x = c_s.x - (std::abs(ax0_s.x) + std::abs(ax1_s.x) + std::abs(ax2_s.x));
    if (min_x <= 1e-3)
    {
        r_begin = 0u;
        r_end   = rows;
        c_begin = 0u;
        c_end   = cols;
        return true;
    }

    double min_ty = std::numeric_limits<double>::infinity();
    double max_ty = -std::numeric_limits<double>::infinity();
    double min_tz = std::numeric_limits<double>::infinity();
    double max_tz = -std::numeric_limits<double>::infinity();
    for (int s0 = -1; s0 <= 1; s0 += 2)
    {
        const DepthVec3 v0 = c_s + ax0_s * static_cast<double>(s0);
        for (int s1 = -1; s1 <= 1; s1 += 2)
        {
            const DepthVec3 v1 = v0 + ax1_s * static_cast<double>(s1);
            for (int s2 = -1; s2 <= 1; s2 += 2)
            {
                const DepthVec3 v = v1 + ax2_s * static_cast<double>(s2);
                const double inv_x = 1.0 / v.x;
                const double ty = v.y * inv_x;
                const double tz = v.z * inv_x;
                if (ty < min_ty) min_ty = ty;
                if (ty > max_ty) max_ty = ty;
                if (tz < min_tz) min_tz = tz;
                if (tz > max_tz) max_tz = tz;
            }
        }
    }

    const double cols_d = static_cast<double>(cols);
    const double rows_d = static_cast<double>(rows);
    const double c_lo_d = std::floor(0.5 * cols_d * (1.0 - max_ty / tan_half_h) - 0.5) - 1.0;
    const double c_hi_d = std::ceil(0.5 * cols_d * (1.0 - min_ty / tan_half_h) - 0.5) + 1.0;
    const double r_lo_d = std::floor(0.5 * rows_d * (1.0 - max_tz / tan_half_v) - 0.5) - 1.0;
    const double r_hi_d = std::ceil(0.5 * rows_d * (1.0 - min_tz / tan_half_v) - 0.5) + 1.0;
    if (c_hi_d < 0.0 || c_lo_d >= cols_d || r_hi_d < 0.0 || r_lo_d >= rows_d) return false;

    c_begin = static_cast<uint32_t>(std::max(0.0, c_lo_d));
    c_end   = static_cast<uint32_t>(std::min(cols_d - 1.0, c_hi_d)) + 1u;
    r_begin = static_cast<uint32_t>(std::max(0.0, r_lo_d));
    r_end   = static_cast<uint32_t>(std::min(rows_d - 1.0, r_hi_d)) + 1u;
    return true;
}

inline bool finiteVec3(const DepthVec3 &v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool finitePose3(const DepthPose3 &p)
{
    if (!finiteVec3(p.pos)) return false;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            if (!std::isfinite(p.rot.m[r][c])) return false;
        }
    }
    return true;
}

}  // namespace depth_detail

struct DepthRaycasterScratch
{
    std::vector<DepthVec3> dirs_w;
    std::vector<double> best_t;
    std::vector<uint8_t> hit;
};

class DepthCameraRaycaster
{
public:
    DepthCameraRaycaster() = default;

    bool configure(const DepthCameraConfig &cfg, std::string &error)
    {
        if (!cfg.validate(error))
        {
            configured_ = false;
            return false;
        }
        cfg_ = cfg;
        const std::size_t n_px = static_cast<std::size_t>(cfg_.cols) * cfg_.rows;
        rays_local_.assign(n_px, {1.0, 0.0, 0.0});
        ray_valid_.assign(n_px, 1u);
        if (cfg_.use_lens_model)
        {
            CameraLensModel lens_model;
            if (!lens_model.configure(cfg_.lens, error))
            {
                configured_ = false;
                return false;
            }
            for (uint32_t r = 0; r < cfg_.rows; ++r)
            {
                const double v_px = static_cast<double>(r) + 0.5;
                for (uint32_t c = 0; c < cfg_.cols; ++c)
                {
                    const double u_px = static_cast<double>(c) + 0.5;
                    const std::size_t idx = static_cast<std::size_t>(r) * cfg_.cols + c;
                    double rx = 0.0, ry = 0.0, rz = 1.0;
                    if (lens_model.pixelToOpticalRay(u_px, v_px, rx, ry, rz))
                    {
                        // Optical (+X right, +Y down, +Z forward) -> robot link (+X forward, +Y left, +Z up).
                        rays_local_[idx] = {rz, -rx, -ry};
                    }
                    else
                    {
                        ray_valid_[idx] = 0u;
                    }
                }
            }
        }
        else
        {
            tan_half_h_ = std::tan(0.5 * cfg_.fov_h_rad);
            tan_half_v_ = std::tan(0.5 * cfg_.fov_v_rad);
            for (uint32_t r = 0; r < cfg_.rows; ++r)
            {
                const double ny = (static_cast<double>(r) + 0.5) / static_cast<double>(cfg_.rows) - 0.5;
                const double tan_el = -2.0 * ny * tan_half_v_;
                for (uint32_t c = 0; c < cfg_.cols; ++c)
                {
                    const double nx = (static_cast<double>(c) + 0.5) / static_cast<double>(cfg_.cols) - 0.5;
                    const double tan_az = -2.0 * nx * tan_half_h_;
                    rays_local_[static_cast<std::size_t>(r) * cfg_.cols + c] =
                        normalize3({1.0, tan_az, tan_el});
                }
            }
        }
        rays_init_t_.assign(n_px, 0.0);
        all_rays_forward_ = true;
        any_valid_ray_    = false;
        max_ray_len_      = 0.0;
        double min_tan_y  = std::numeric_limits<double>::infinity();
        double max_tan_y  = -std::numeric_limits<double>::infinity();
        double min_tan_z  = std::numeric_limits<double>::infinity();
        double max_tan_z  = -std::numeric_limits<double>::infinity();
        for (std::size_t idx = 0; idx < n_px; ++idx)
        {
            if (!ray_valid_[idx]) continue;
            any_valid_ray_ = true;
            const DepthVec3 &d = rays_local_[idx];
            const double inv_cos = 1.0 / std::max(d.x, 1e-6);
            const double t_max = cfg_.max_depth_m * inv_cos;
            rays_init_t_[idx] = t_max;
            const double d_norm = std::sqrt(dot3(d, d));
            max_ray_len_ = std::max(max_ray_len_, t_max * d_norm);
            if (d.x <= 1e-5)
            {
                all_rays_forward_ = false;
            }
            else
            {
                const double ty = d.y / d.x;
                const double tz = d.z / d.x;
                if (ty < min_tan_y) min_tan_y = ty;
                if (ty > max_tan_y) max_tan_y = ty;
                if (tz < min_tan_z) min_tan_z = tz;
                if (tz > max_tan_z) max_tan_z = tz;
            }
        }
        if (any_valid_ray_ && all_rays_forward_)
        {
            // Inward unit normals in sensor local frame (+X forward, +Y left, +Z up).
            frustum_normals_s_[0] = normalize3({max_tan_y, -1.0, 0.0});
            frustum_normals_s_[1] = normalize3({-min_tan_y, 1.0, 0.0});
            frustum_normals_s_[2] = normalize3({max_tan_z, 0.0, -1.0});
            frustum_normals_s_[3] = normalize3({-min_tan_z, 0.0, 1.0});
        }
        configured_ = true;
        return true;
    }

    const DepthCameraConfig &config() const { return cfg_; }
    bool configured() const { return configured_; }

    void renderDepthMm(const DepthPose3 &sensor_world_pose,
                       const std::vector<DepthPrimitive> &primitives,
                       std::vector<uint16_t> &out_depth_mm,
                       std::mt19937 *rng = nullptr,
                       DepthRaycasterScratch *scratch = nullptr) const
    {
        const std::size_t n_px = rays_local_.size();
        out_depth_mm.assign(n_px, 0u);
        if (!configured_ || !any_valid_ray_ || primitives.empty()) return;

        DepthRaycasterScratch local_scratch;
        DepthRaycasterScratch &ws = scratch ? *scratch : local_scratch;
        ws.dirs_w.resize(n_px);
        ws.best_t.resize(n_px);
        ws.hit.assign(n_px, 0u);

        for (std::size_t idx = 0; idx < n_px; ++idx)
        {
            if (!ray_valid_[idx]) continue;
            ws.dirs_w[idx] = sensor_world_pose.rot.rotate(rays_local_[idx]);
            ws.best_t[idx] = rays_init_t_[idx];
        }

        const DepthVec3 origin_w = sensor_world_pose.pos;
        const bool can_cull_sensor = all_rays_forward_ && depth_detail::finitePose3(sensor_world_pose);
        const bool use_pinhole_rect = !cfg_.use_lens_model && tan_half_h_ > 0.0 && tan_half_v_ > 0.0;
        const uint32_t cols = cfg_.cols;
        const uint32_t rows = cfg_.rows;
        constexpr double kTMinRay = 1e-4;

        for (const auto &prim : primitives)
        {
            const DepthVec3 o_p = prim.pose.toLocalPoint(origin_w);
            uint32_t r_begin = 0u;
            uint32_t r_end   = rows;
            uint32_t c_begin = 0u;
            uint32_t c_end   = cols;

            if (can_cull_sensor && prim.kind != DepthPrimitiveKind::Plane && depth_detail::finitePose3(prim.pose))
            {
                if (prim.kind == DepthPrimitiveKind::Box)
                {
                    const double hx = prim.dims.x;
                    const double hy = prim.dims.y;
                    const double hz = prim.dims.z;
                    if (std::isfinite(hx) && std::isfinite(hy) && std::isfinite(hz) &&
                        hx >= 0.0 && hy >= 0.0 && hz >= 0.0)
                    {
                        const double r_bound = std::sqrt(hx * hx + hy * hy + hz * hz);
                        const double eps = 1e-3 + 1e-6 * r_bound;
                        const double dx = std::max(0.0, std::abs(o_p.x) - hx);
                        const double dy = std::max(0.0, std::abs(o_p.y) - hy);
                        const double dz = std::max(0.0, std::abs(o_p.z) - hz);
                        const double max_d = max_ray_len_ + eps;
                        if (dx * dx + dy * dy + dz * dz > max_d * max_d) continue;

                        const DepthVec3 c_s = sensor_world_pose.rot.rotateTranspose(prim.pose.pos - origin_w);
                        const auto &pm = prim.pose.rot.m;
                        const DepthVec3 ax0_s =
                            sensor_world_pose.rot.rotateTranspose({pm[0][0], pm[1][0], pm[2][0]}) * hx;
                        const DepthVec3 ax1_s =
                            sensor_world_pose.rot.rotateTranspose({pm[0][1], pm[1][1], pm[2][1]}) * hy;
                        const DepthVec3 ax2_s =
                            sensor_world_pose.rot.rotateTranspose({pm[0][2], pm[1][2], pm[2][2]}) * hz;
                        const double ext_x = std::abs(ax0_s.x) + std::abs(ax1_s.x) + std::abs(ax2_s.x) + eps;
                        if (c_s.x + ext_x < 0.0 || c_s.x - ext_x > cfg_.max_depth_m) continue;

                        bool outside = false;
                        for (const DepthVec3 &n : frustum_normals_s_)
                        {
                            const double ext = std::abs(dot3(n, ax0_s)) + std::abs(dot3(n, ax1_s)) +
                                               std::abs(dot3(n, ax2_s)) + eps;
                            if (dot3(n, c_s) + ext < 0.0)
                            {
                                outside = true;
                                break;
                            }
                        }
                        if (outside) continue;

                        if (use_pinhole_rect &&
                            !depth_detail::projectObbToPixelRect(c_s, ax0_s, ax1_s, ax2_s, cols, rows,
                                                                 tan_half_h_, tan_half_v_,
                                                                 r_begin, r_end, c_begin, c_end))
                        {
                            continue;
                        }
                    }
                }
                else if (prim.kind == DepthPrimitiveKind::Cylinder)
                {
                    const double rad = prim.dims.x;
                    const double hl  = prim.dims.y;
                    if (std::isfinite(rad) && std::isfinite(hl) && rad >= 0.0 && hl >= 0.0)
                    {
                        const double r_bound = std::hypot(rad, hl);
                        const double eps = 1e-3 + 1e-6 * r_bound;
                        const double dr = std::max(0.0, std::hypot(o_p.x, o_p.y) - rad);
                        const double dz = std::max(0.0, std::abs(o_p.z) - hl);
                        const double max_d = max_ray_len_ + eps;
                        if (dr * dr + dz * dz > max_d * max_d) continue;

                        const DepthVec3 c_s = sensor_world_pose.rot.rotateTranspose(prim.pose.pos - origin_w);
                        const auto &pm = prim.pose.rot.m;
                        const DepthVec3 a_s =
                            sensor_world_pose.rot.rotateTranspose({pm[0][2], pm[1][2], pm[2][2]});
                        const double ca_x = std::min(1.0, std::abs(a_s.x));
                        const double sa_x = std::sqrt(std::max(0.0, 1.0 - ca_x * ca_x));
                        const double ext_x = ca_x * hl + sa_x * rad + eps;
                        if (c_s.x + ext_x < 0.0 || c_s.x - ext_x > cfg_.max_depth_m) continue;

                        bool outside = false;
                        for (const DepthVec3 &n : frustum_normals_s_)
                        {
                            const double ca = std::min(1.0, std::abs(dot3(n, a_s)));
                            const double sa = std::sqrt(std::max(0.0, 1.0 - ca * ca));
                            const double ext = ca * hl + sa * rad + eps;
                            if (dot3(n, c_s) + ext < 0.0)
                            {
                                outside = true;
                                break;
                            }
                        }
                        if (outside) continue;

                        if (use_pinhole_rect)
                        {
                            const DepthVec3 ax0_s =
                                sensor_world_pose.rot.rotateTranspose({pm[0][0], pm[1][0], pm[2][0]}) * rad;
                            const DepthVec3 ax1_s =
                                sensor_world_pose.rot.rotateTranspose({pm[0][1], pm[1][1], pm[2][1]}) * rad;
                            const DepthVec3 ax2_s = a_s * hl;
                            if (!depth_detail::projectObbToPixelRect(c_s, ax0_s, ax1_s, ax2_s, cols, rows,
                                                                     tan_half_h_, tan_half_v_,
                                                                     r_begin, r_end, c_begin, c_end))
                            {
                                continue;
                            }
                        }
                    }
                }
                else if (prim.kind == DepthPrimitiveKind::Sphere)
                {
                    const double rad = prim.dims.x;
                    if (std::isfinite(rad) && rad >= 0.0)
                    {
                        const double eps = 1e-3 + 1e-6 * rad;
                        const double dist_c = std::sqrt(dot3(o_p, o_p));
                        if (dist_c - rad > max_ray_len_ + eps) continue;

                        const DepthVec3 c_s = sensor_world_pose.rot.rotateTranspose(prim.pose.pos - origin_w);
                        const double ext = rad + eps;
                        if (c_s.x + ext < 0.0 || c_s.x - ext > cfg_.max_depth_m) continue;

                        bool outside = false;
                        for (const DepthVec3 &n : frustum_normals_s_)
                        {
                            if (dot3(n, c_s) + ext < 0.0)
                            {
                                outside = true;
                                break;
                            }
                        }
                        if (outside) continue;

                        if (use_pinhole_rect &&
                            !depth_detail::projectObbToPixelRect(c_s, {rad, 0.0, 0.0}, {0.0, rad, 0.0},
                                                                 {0.0, 0.0, rad}, cols, rows,
                                                                 tan_half_h_, tan_half_v_,
                                                                 r_begin, r_end, c_begin, c_end))
                        {
                            continue;
                        }
                    }
                }
            }

            switch (prim.kind)
            {
                case DepthPrimitiveKind::Box:
                    for (uint32_t r = r_begin; r < r_end; ++r)
                    {
                        const std::size_t row_off = static_cast<std::size_t>(r) * cols;
                        for (uint32_t c = c_begin; c < c_end; ++c)
                        {
                            const std::size_t idx = row_off + c;
                            if (!ray_valid_[idx]) continue;
                            const DepthVec3 d_p = prim.pose.toLocalDir(ws.dirs_w[idx]);
                            double t_cand = 0.0;
                            if (depth_detail::intersectBox(o_p, d_p, prim.dims, kTMinRay, ws.best_t[idx], t_cand) &&
                                t_cand < ws.best_t[idx])
                            {
                                ws.best_t[idx] = t_cand;
                                ws.hit[idx] = 1u;
                            }
                        }
                    }
                    break;
                case DepthPrimitiveKind::Cylinder:
                    for (uint32_t r = r_begin; r < r_end; ++r)
                    {
                        const std::size_t row_off = static_cast<std::size_t>(r) * cols;
                        for (uint32_t c = c_begin; c < c_end; ++c)
                        {
                            const std::size_t idx = row_off + c;
                            if (!ray_valid_[idx]) continue;
                            const DepthVec3 d_p = prim.pose.toLocalDir(ws.dirs_w[idx]);
                            double t_cand = 0.0;
                            if (depth_detail::intersectCylinder(o_p, d_p, prim.dims.x, prim.dims.y,
                                                                kTMinRay, ws.best_t[idx], t_cand) &&
                                t_cand < ws.best_t[idx])
                            {
                                ws.best_t[idx] = t_cand;
                                ws.hit[idx] = 1u;
                            }
                        }
                    }
                    break;
                case DepthPrimitiveKind::Sphere:
                    for (uint32_t r = r_begin; r < r_end; ++r)
                    {
                        const std::size_t row_off = static_cast<std::size_t>(r) * cols;
                        for (uint32_t c = c_begin; c < c_end; ++c)
                        {
                            const std::size_t idx = row_off + c;
                            if (!ray_valid_[idx]) continue;
                            const DepthVec3 d_p = prim.pose.toLocalDir(ws.dirs_w[idx]);
                            double t_cand = 0.0;
                            if (depth_detail::intersectSphere(o_p, d_p, prim.dims.x,
                                                              kTMinRay, ws.best_t[idx], t_cand) &&
                                t_cand < ws.best_t[idx])
                            {
                                ws.best_t[idx] = t_cand;
                                ws.hit[idx] = 1u;
                            }
                        }
                    }
                    break;
                case DepthPrimitiveKind::Plane:
                    for (uint32_t r = r_begin; r < r_end; ++r)
                    {
                        const std::size_t row_off = static_cast<std::size_t>(r) * cols;
                        for (uint32_t c = c_begin; c < c_end; ++c)
                        {
                            const std::size_t idx = row_off + c;
                            if (!ray_valid_[idx]) continue;
                            const DepthVec3 d_p = prim.pose.toLocalDir(ws.dirs_w[idx]);
                            double t_cand = 0.0;
                            if (depth_detail::intersectPlane(o_p, d_p, prim.dims.x, prim.dims.y,
                                                             kTMinRay, ws.best_t[idx], t_cand) &&
                                t_cand < ws.best_t[idx])
                            {
                                ws.best_t[idx] = t_cand;
                                ws.hit[idx] = 1u;
                            }
                        }
                    }
                    break;
            }
        }

        std::normal_distribution<double> noise_dist(0.0, cfg_.noise_std_m);
        for (std::size_t idx = 0; idx < n_px; ++idx)
        {
            if (!ws.hit[idx]) continue;
            double depth_m = ws.best_t[idx] * rays_local_[idx].x;
            if (rng && cfg_.noise_std_m > 0.0)
            {
                depth_m += noise_dist(*rng);
            }
            if (depth_m < cfg_.min_depth_m || depth_m > cfg_.max_depth_m) continue;
            const double mm = std::round(depth_m * 1000.0);
            const uint32_t clamped = static_cast<uint32_t>(std::clamp(mm, 1.0, 65535.0));
            out_depth_mm[idx] = static_cast<uint16_t>(clamped);
        }
    }

    std::vector<DepthVec3> projectToFrame(const DepthPose3 &sensor_in_target_frame,
                                          const std::vector<uint16_t> &depth_mm) const
    {
        std::vector<DepthVec3> pts;
        if (!configured_ || depth_mm.size() != rays_local_.size()) return pts;
        pts.reserve(depth_mm.size());
        for (std::size_t idx = 0; idx < depth_mm.size(); ++idx)
        {
            if (!ray_valid_[idx]) continue;
            const uint16_t mm = depth_mm[idx];
            if (mm == 0u) continue;
            const double z_m = static_cast<double>(mm) * 0.001;
            const DepthVec3 &dir_l = rays_local_[idx];
            const double t = z_m / std::max(dir_l.x, 1e-6);
            pts.push_back(sensor_in_target_frame.toWorldPoint(dir_l * t));
        }
        return pts;
    }

private:
    DepthCameraConfig cfg_{};
    double tan_half_h_ = 0.0;
    double tan_half_v_ = 0.0;
    double max_ray_len_ = 0.0;
    std::array<DepthVec3, 4> frustum_normals_s_{};
    std::vector<DepthVec3> rays_local_;
    std::vector<double> rays_init_t_;
    std::vector<uint8_t> ray_valid_;
    bool all_rays_forward_ = false;
    bool any_valid_ray_ = false;
    bool configured_ = false;
};

}  // namespace gazebo_sim
