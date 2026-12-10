#pragma once

// Pure C++17 headless analytic pinhole depth-camera raycaster over primitive
// colliders (Box, Cylinder, Sphere, horizontal Plane) for DepthCameraPlugin.
// ROS-free and Gazebo-free so host and simulator ctest share one implementation.

#include <algorithm>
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
        double ta = (-hc[axis] - oc[axis]) * inv;
        double tb = (hc[axis] - oc[axis]) * inv;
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

}  // namespace depth_detail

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
        configured_ = true;
        return true;
    }

    const DepthCameraConfig &config() const { return cfg_; }
    bool configured() const { return configured_; }

    void renderDepthMm(const DepthPose3 &sensor_world_pose,
                       const std::vector<DepthPrimitive> &primitives,
                       std::vector<uint16_t> &out_depth_mm,
                       std::mt19937 *rng = nullptr) const
    {
        out_depth_mm.assign(rays_local_.size(), 0u);
        if (!configured_) return;

        std::normal_distribution<double> noise_dist(0.0, cfg_.noise_std_m);
        const DepthVec3 origin_w = sensor_world_pose.pos;

        for (std::size_t idx = 0; idx < rays_local_.size(); ++idx)
        {
            if (!ray_valid_[idx]) continue;
            const DepthVec3 &dir_l = rays_local_[idx];
            const DepthVec3 dir_w = sensor_world_pose.rot.rotate(dir_l);
            // Ray parameter t bounds corresponding to axial depth [min_depth_m, max_depth_m].
            const double inv_cos = 1.0 / std::max(dir_l.x, 1e-6);
            const double t_min_ray = 1e-4;
            double best_t = cfg_.max_depth_m * inv_cos;
            bool hit = false;

            for (const auto &prim : primitives)
            {
                const DepthVec3 o_p = prim.pose.toLocalPoint(origin_w);
                const DepthVec3 d_p = prim.pose.toLocalDir(dir_w);
                double t_cand = 0.0;
                bool ok = false;
                switch (prim.kind)
                {
                    case DepthPrimitiveKind::Box:
                        ok = depth_detail::intersectBox(o_p, d_p, prim.dims, t_min_ray, best_t, t_cand);
                        break;
                    case DepthPrimitiveKind::Cylinder:
                        ok = depth_detail::intersectCylinder(
                            o_p, d_p, prim.dims.x, prim.dims.y, t_min_ray, best_t, t_cand);
                        break;
                    case DepthPrimitiveKind::Sphere:
                        ok = depth_detail::intersectSphere(o_p, d_p, prim.dims.x, t_min_ray, best_t, t_cand);
                        break;
                    case DepthPrimitiveKind::Plane:
                        ok = depth_detail::intersectPlane(
                            o_p, d_p, prim.dims.x, prim.dims.y, t_min_ray, best_t, t_cand);
                        break;
                }
                if (ok && t_cand < best_t)
                {
                    best_t = t_cand;
                    hit = true;
                }
            }

            if (!hit) continue;
            double depth_m = best_t * dir_l.x;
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
    std::vector<DepthVec3> rays_local_;
    std::vector<uint8_t> ray_valid_;
    bool configured_ = false;
};

}  // namespace gazebo_sim
