#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace gazebo_sim
{

struct CableVec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline CableVec3 operator+(const CableVec3 &a, const CableVec3 &b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline CableVec3 operator-(const CableVec3 &a, const CableVec3 &b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline CableVec3 operator*(const CableVec3 &a, double s)
{
    return {a.x * s, a.y * s, a.z * s};
}

inline double cableDot(const CableVec3 &a, const CableVec3 &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline double cableNormSq(const CableVec3 &a)
{
    return cableDot(a, a);
}

inline double cableNorm(const CableVec3 &a)
{
    return std::sqrt(cableNormSq(a));
}

inline bool cableIsFinite(const CableVec3 &a)
{
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}

inline CableVec3 cableNormalized(const CableVec3 &a, const CableVec3 &fallback = {1.0, 0.0, 0.0})
{
    const double n = cableNorm(a);
    if (!std::isfinite(n) || n < 1e-9) return fallback;
    return {a.x / n, a.y / n, a.z / n};
}

struct CableChassisBox
{
    double min_x = -0.205;
    double max_x = 0.085;
    double min_y = -0.148;
    double max_y = 0.148;
    double min_z = 0.0;
    double max_z = 0.125;
};

struct LooseCableParams
{
    int             num_segments      = 8;
    double          seg_length_m      = 0.115;
    double          floor_clearance_m = 0.004;
    double          gravity_sag_m     = 0.006;
    double          lateral_bias_y_m  = 0.0022;
    double          exit_bias_m       = 0.006;
    int             relax_iters       = 24;
    int             init_iters        = 64;
    double          reinit_jump_m     = 0.30;
    CableChassisBox chassis{};
};

struct GimbalAngle
{
    double yaw_rad   = 0.0;
    double pitch_rad = 0.0;
};

struct CableTetherParams
{
    double          rest_slack_m       = 0.28;
    double          stiffness_n_per_m  = 3.5;
    double          damping_n_s_per_m  = 0.25;
    double          max_force_n        = 0.35;
    double          keepout_force_n    = 0.25;
    CableChassisBox chassis{};
};

inline bool pointInsideChassisBox(const CableVec3 &p, const CableChassisBox &box)
{
    return p.x > box.min_x && p.x < box.max_x && p.y > box.min_y && p.y < box.max_y &&
           p.z > box.min_z && p.z < box.max_z;
}

inline void pushOutsideChassisLeft(CableVec3 &p, const CableChassisBox &box)
{
    if (!pointInsideChassisBox(p, box)) return;
    // The camera USB-C cable runs down the left (+Y) side of the robot to the rear-left SBC port.
    const double d_left = box.max_y - p.y;
    const double d_rear = p.x - box.min_x;
    const double d_top  = box.max_z - p.z;
    if (d_left <= d_rear + 0.04 && d_left <= d_top + 0.04)
    {
        p.y = box.max_y;
    }
    else if (d_rear <= d_top)
    {
        p.x = box.min_x;
    }
    else
    {
        p.z = box.max_z;
    }
}

/// Deterministic position-based inextensible hanging cable solver in base_link frame.
/// nodes[0] is pinned at p_anchor_base (rear-left SBC USB port);
/// nodes[N] is pinned at p_cam_port_base (live camera USB-C exit point).
inline void solveLooseCableNodes(const CableVec3 &p_anchor_base,
                                 const CableVec3 &p_cam_port_base,
                                 const CableVec3 &v_cam_exit_dir_base,
                                 double floor_z_base,
                                 const CableVec3 &gravity_dir_base,
                                 const LooseCableParams &params,
                                 std::vector<CableVec3> &nodes)
{
    const int n = std::max(2, params.num_segments);
    const std::size_t count = static_cast<std::size_t>(n + 1);
    if (!cableIsFinite(p_anchor_base) || !cableIsFinite(p_cam_port_base)) return;

    const CableVec3 g_dir = cableNormalized(gravity_dir_base, {0.0, 0.0, -1.0});
    const CableVec3 e_dir = cableNormalized(v_cam_exit_dir_base, {0.0, 1.0, 0.0});
    const double z_min = std::isfinite(floor_z_base) ? (floor_z_base + params.floor_clearance_m) : params.floor_clearance_m;

    bool need_init = (nodes.size() != count);
    if (!need_init)
    {
        for (const auto &pt : nodes)
        {
            if (!cableIsFinite(pt))
            {
                need_init = true;
                break;
            }
        }
    }
    if (!need_init)
    {
        if (cableNorm(nodes[0] - p_anchor_base) > params.reinit_jump_m ||
            cableNorm(nodes[count - 1] - p_cam_port_base) > params.reinit_jump_m)
        {
            need_init = true;
        }
    }

    if (need_init)
    {
        nodes.resize(count);
        // Initialize with a natural vertical drop from the camera USB-C port to the floor
        // beside the left wheel, then a floor run back to the rear-left SBC USB port.
        const double drop_h = std::max(0.0, p_cam_port_base.z - z_min);
        const double total_len = std::max(1e-3, static_cast<double>(n) * params.seg_length_m);
        const double t_knee = std::clamp(1.0 - (drop_h + 0.04) / total_len, 0.35, 0.80);
        CableVec3 p_knee{
            p_cam_port_base.x,
            std::max(p_cam_port_base.y + 0.04, params.chassis.max_y + 0.05),
            z_min,
        };
        for (int i = 0; i <= n; ++i)
        {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            CableVec3 pt{};
            if (t <= t_knee)
            {
                const double u = t / std::max(1e-6, t_knee);
                const double bow = std::sin(3.14159265358979323846 * u);
                pt = {
                    p_anchor_base.x + (p_knee.x - p_anchor_base.x) * u,
                    p_anchor_base.y + (p_knee.y - p_anchor_base.y) * u + 0.06 * bow,
                    std::max(z_min, p_anchor_base.z * (1.0 - u) + z_min * u),
                };
            }
            else
            {
                const double u = (t - t_knee) / std::max(1e-6, 1.0 - t_knee);
                pt = {
                    p_knee.x + (p_cam_port_base.x - p_knee.x) * u,
                    p_knee.y + (p_cam_port_base.y - p_knee.y) * u,
                    z_min + (p_cam_port_base.z - z_min) * u,
                };
            }
            if (i > 0 && i < n) pushOutsideChassisLeft(pt, params.chassis);
            nodes[static_cast<std::size_t>(i)] = pt;
        }
    }

    nodes[0] = p_anchor_base;
    nodes[count - 1] = p_cam_port_base;

    const int iters = need_init ? std::max(1, params.init_iters) : std::max(1, params.relax_iters);
    const double seg_len = std::max(1e-3, params.seg_length_m);
    const double per_iter_sag = params.gravity_sag_m / static_cast<double>(std::max(1, params.relax_iters));
    const double per_iter_lat = params.lateral_bias_y_m / static_cast<double>(std::max(1, params.relax_iters));

    if (n >= 2)
    {
        nodes[static_cast<std::size_t>(n - 1)] = nodes[static_cast<std::size_t>(n - 1)] + e_dir * params.exit_bias_m;
    }

    for (int it = 0; it < iters; ++it)
    {
        nodes[0] = p_anchor_base;
        nodes[count - 1] = p_cam_port_base;

        for (int i = 1; i < n; ++i)
        {
            auto &pt = nodes[static_cast<std::size_t>(i)];
            pt = pt + g_dir * per_iter_sag;
            pt.y += per_iter_lat;
        }

        // Alternate sweep direction to avoid directional bias in Gauss-Seidel relaxation.
        const bool forward = (it % 2) == 0;
        for (int step = 0; step < n; ++step)
        {
            const int i = forward ? step : (n - 1 - step);
            auto &a = nodes[static_cast<std::size_t>(i)];
            auto &b = nodes[static_cast<std::size_t>(i + 1)];
            const CableVec3 diff = b - a;
            const double d = cableNorm(diff);
            const CableVec3 dir = (d > 1e-9) ? (diff * (1.0 / d)) : CableVec3{0.0, 1.0, 0.0};
            const double err = d - seg_len;
            const bool a_fixed = (i == 0);
            const bool b_fixed = (i + 1 == n);
            if (a_fixed && !b_fixed)
            {
                b = b - dir * err;
            }
            else if (!a_fixed && b_fixed)
            {
                a = a + dir * err;
            }
            else if (!a_fixed && !b_fixed)
            {
                a = a + dir * (0.5 * err);
                b = b - dir * (0.5 * err);
            }
        }

        for (int i = 1; i < n; ++i)
        {
            auto &pt = nodes[static_cast<std::size_t>(i)];
            if (pt.z < z_min) pt.z = z_min;
            pushOutsideChassisLeft(pt, params.chassis);
        }
    }

    // Final exact length projection from pinned base anchor so serial-chain segments never stretch.
    nodes[0] = p_anchor_base;
    for (int i = 0; i < n; ++i)
    {
        const auto &a = nodes[static_cast<std::size_t>(i)];
        auto &b = nodes[static_cast<std::size_t>(i + 1)];
        const CableVec3 dir = cableNormalized(b - a, {0.0, 1.0, 0.0});
        b = a + dir * seg_len;
    }
}

using Mat3 = std::array<double, 9>;

inline Mat3 mat3Identity()
{
    return {1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0};
}

inline Mat3 mat3Mul(const Mat3 &a, const Mat3 &b)
{
    Mat3 r{};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            r[static_cast<std::size_t>(row * 3 + col)] =
                a[static_cast<std::size_t>(row * 3 + 0)] * b[static_cast<std::size_t>(0 * 3 + col)] +
                a[static_cast<std::size_t>(row * 3 + 1)] * b[static_cast<std::size_t>(1 * 3 + col)] +
                a[static_cast<std::size_t>(row * 3 + 2)] * b[static_cast<std::size_t>(2 * 3 + col)];
        }
    }
    return r;
}

inline CableVec3 mat3MulVec(const Mat3 &m, const CableVec3 &v)
{
    return {
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z,
    };
}

inline CableVec3 mat3TransposeMulVec(const Mat3 &m, const CableVec3 &v)
{
    return {
        m[0] * v.x + m[3] * v.y + m[6] * v.z,
        m[1] * v.x + m[4] * v.y + m[7] * v.z,
        m[2] * v.x + m[5] * v.y + m[8] * v.z,
    };
}

inline Mat3 mat3RotZ(double a)
{
    const double c = std::cos(a);
    const double s = std::sin(a);
    return {c, -s, 0.0,
            s,  c, 0.0,
            0.0, 0.0, 1.0};
}

inline Mat3 mat3RotY(double a)
{
    const double c = std::cos(a);
    const double s = std::sin(a);
    return { c, 0.0, s,
             0.0, 1.0, 0.0,
            -s, 0.0, c};
}

/// Exact inverse kinematics for a serial chain of N 2-DOF (Rz(yaw) * Ry(pitch)) joints whose
/// link k extends by +seg_length along its local +X axis.
inline void solveChainGimbalAngles(const std::vector<CableVec3> &nodes,
                                   std::vector<GimbalAngle> &out_angles)
{
    if (nodes.size() < 2u)
    {
        out_angles.clear();
        return;
    }
    const std::size_t n = nodes.size() - 1u;
    out_angles.resize(n);
    Mat3 r_parent = mat3Identity();

    for (std::size_t k = 0; k < n; ++k)
    {
        const CableVec3 d_base = cableNormalized(nodes[k + 1] - nodes[k], {1.0, 0.0, 0.0});
        const CableVec3 u = mat3TransposeMulVec(r_parent, d_base);
        const double horiz = std::hypot(u.x, u.y);
        const double yaw = (horiz > 1e-6) ? std::atan2(u.y, u.x) : 0.0;
        const double pitch = std::atan2(-u.z, horiz);
        out_angles[k] = {std::isfinite(yaw) ? yaw : 0.0, std::isfinite(pitch) ? pitch : 0.0};
        r_parent = mat3Mul(r_parent, mat3Mul(mat3RotZ(out_angles[k].yaw_rad), mat3RotY(out_angles[k].pitch_rad)));
    }
}

/// Forward kinematics helper for unit-test verification of solveChainGimbalAngles().
inline std::vector<CableVec3> forwardChainNodes(const CableVec3 &p_anchor,
                                                double seg_length_m,
                                                const std::vector<GimbalAngle> &angles)
{
    std::vector<CableVec3> out;
    out.reserve(angles.size() + 1u);
    out.push_back(p_anchor);
    Mat3 r = mat3Identity();
    CableVec3 cur = p_anchor;
    for (const auto &g : angles)
    {
        r = mat3Mul(r, mat3Mul(mat3RotZ(g.yaw_rad), mat3RotY(g.pitch_rad)));
        cur = cur + mat3MulVec(r, {seg_length_m, 0.0, 0.0});
        out.push_back(cur);
    }
    return out;
}

/// Bounded soft tether + chassis left-side keep-out force (world frame) for passive loose_contact cable.
inline CableVec3 computeCableTetherForce(const CableVec3 &p_tail_world,
                                         const CableVec3 &v_tail_world,
                                         const CableVec3 &p_anchor_world,
                                         const CableVec3 &p_tail_in_base,
                                         const CableVec3 &base_y_axis_world,
                                         const CableTetherParams &params)
{
    if (!cableIsFinite(p_tail_world) || !cableIsFinite(v_tail_world) ||
        !cableIsFinite(p_anchor_world) || !cableIsFinite(p_tail_in_base) ||
        !cableIsFinite(base_y_axis_world))
    {
        return {};
    }

    CableVec3 f_world{};
    const CableVec3 to_anchor = p_anchor_world - p_tail_world;
    const double dist = cableNorm(to_anchor);
    if (dist > params.rest_slack_m && dist > 1e-6)
    {
        const CableVec3 dir = to_anchor * (1.0 / dist);
        const double stretch = dist - params.rest_slack_m;
        const double v_along = cableDot(v_tail_world, dir);
        const double mag = std::clamp(
            params.stiffness_n_per_m * stretch - params.damping_n_s_per_m * v_along,
            0.0,
            std::max(0.0, params.max_force_n));
        f_world = f_world + dir * mag;
    }

    if (pointInsideChassisBox(p_tail_in_base, params.chassis))
    {
        const CableVec3 y_w = cableNormalized(base_y_axis_world, {0.0, 1.0, 0.0});
        const double pen = std::clamp((params.chassis.max_y - p_tail_in_base.y) / 0.05, 0.2, 1.0);
        f_world = f_world + y_w * (std::max(0.0, params.keepout_force_n) * pen);
    }

    const double total_mag = cableNorm(f_world);
    const double cap = std::max(0.0, params.max_force_n) + std::max(0.0, params.keepout_force_n);
    if (total_mag > cap && total_mag > 1e-9)
    {
        f_world = f_world * (cap / total_mag);
    }
    return cableIsFinite(f_world) ? f_world : CableVec3{};
}

}  // namespace gazebo_sim
