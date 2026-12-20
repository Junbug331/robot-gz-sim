#pragma once

// Pure C++17, ROS-free and Gazebo-free policy helpers for conventional ROS 2 depth
// CameraInfo metadata (REP-104) and MoveIt 2 JointTrajectory -> PluginArmCmdPacket mapping.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "gazebo_sim_policy/ArmKinematicsAndEncoderModel.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/CameraLensDistortion.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

namespace gazebo_sim
{

struct Ros2CameraInfoData
{
    std::string            frame_id;
    uint32_t               width  = 0u;
    uint32_t               height = 0u;
    std::string            distortion_model;
    std::vector<double>    d;
    std::array<double, 9>  k{};
    std::array<double, 9>  r{};
    std::array<double, 12> p{};
};

// Build an analytic pinhole CameraLensConfig whose integer-indexed principal point
// (cx = 0.5 * cols - 0.5, cy = 0.5 * rows - 0.5) matches DepthCameraRaycaster pixel centers
// (c + 0.5, r + 0.5) and DepthCameraPlugin's emitted pinhole_cx/pinhole_cy metadata.
inline CameraLensConfig makeAnalyticDepthPinholeLens(uint32_t cols, uint32_t rows, double fov_h_rad, double fov_v_rad)
{
    CameraLensConfig cfg = CameraLensConfig::fromPinholeFov(cols, rows, fov_h_rad, fov_v_rad);
    cfg.cx               = 0.5 * static_cast<double>(cols) - 0.5;
    cfg.cy               = 0.5 * static_cast<double>(rows) - 0.5;
    return cfg;
}

// Build REP-104 sensor_msgs/CameraInfo arrays from a validated CameraLensConfig.
//   - Standard lens with k4=k5=k6=0 -> "plumb_bob" (5 coeffs: k1, k2, p1, p2, k3)
//   - Standard lens with non-zero k4..k6 -> "rational_polynomial" (8 coeffs)
//   - Fisheye lens (Kannala-Brandt) -> "equidistant" (4 coeffs: k1, k2, k3, k4)
inline bool buildRos2CameraInfoFromLens(const CameraLensConfig &cfg, const std::string &frame_id,
                                        Ros2CameraInfoData &out, std::string &why)
{
    if (frame_id.empty())
    {
        why = "camera frame_id must be non-empty";
        return false;
    }
    if (!validateCameraLensConfig(cfg, why)) return false;

    out          = Ros2CameraInfoData{};
    out.frame_id = frame_id;
    out.width    = cfg.width;
    out.height   = cfg.height;

    if (cfg.kind == CameraLensKind::Standard)
    {
        const bool has_rational =
            (cfg.standard_dist[5] != 0.0) || (cfg.standard_dist[6] != 0.0) || (cfg.standard_dist[7] != 0.0);
        if (has_rational)
        {
            out.distortion_model = "rational_polynomial";
            out.d.assign(cfg.standard_dist.begin(), cfg.standard_dist.end());
        }
        else
        {
            out.distortion_model = "plumb_bob";
            out.d.assign(cfg.standard_dist.begin(), cfg.standard_dist.begin() + 5);
        }
    }
    else
    {
        out.distortion_model = "equidistant";
        out.d.assign(cfg.fisheye_k.begin(), cfg.fisheye_k.end());
    }

    out.k = {cfg.fx, 0.0, cfg.cx, 0.0, cfg.fy, cfg.cy, 0.0, 0.0, 1.0};
    out.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    out.p = {cfg.fx, 0.0, cfg.cx, 0.0, 0.0, cfg.fy, cfg.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    return true;
}

struct Ros2ArmTrajectoryConfig
{
    std::vector<std::string> expected_joint_names{
        "arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"};
    double max_joint_vel_rad_s    = 1.5;
    double default_speed_fraction = 0.35;
    double min_speed_fraction     = 0.05;
    bool   check_arm_clearance    = true;
    double min_flange_z_m         = 0.30;
    double max_reach_m            = 1.05;
};

// Map the final waypoint of a ROS 2 JointTrajectory message into a validated PluginArmCmdPacket
// (kPluginArmCmdMoveJoints) in canonical joint order. Accepts arbitrary joint-name permutations
// from MoveIt 2, rejects duplicate/unknown/missing joints or non-finite angles, optionally enforces
// 6-DOF workspace deck clearance, and clamps the speed fraction strictly inside (0, 1].
inline bool buildArmMoveFromJointTrajectory(const Ros2ArmTrajectoryConfig &cfg,
                                            const std::vector<std::string> &msg_joint_names,
                                            const std::vector<double>      &target_positions_rad,
                                            const std::vector<double>      &current_positions_rad,
                                            double time_from_start_s, int64_t stamp_mono_ns,
                                            PluginArmCmdPacket &out, std::string &why)
{
    const std::size_t n = cfg.expected_joint_names.size();
    if (n == 0u || n > kMaxPluginArmJoints)
    {
        why = "invalid expected_joint_names count";
        return false;
    }
    if (!std::isfinite(cfg.max_joint_vel_rad_s) || cfg.max_joint_vel_rad_s <= 0.0)
    {
        why = "max_joint_vel_rad_s must be finite and > 0";
        return false;
    }
    if (msg_joint_names.size() != n || target_positions_rad.size() != n)
    {
        why = "JointTrajectory joint_names/positions size mismatch with arm DOF";
        return false;
    }
    if (!std::isfinite(time_from_start_s) || time_from_start_s < 0.0)
    {
        why = "time_from_start_s must be finite and >= 0";
        return false;
    }
    if (stamp_mono_ns <= 0)
    {
        why = "stamp_mono_ns must be > 0";
        return false;
    }

    std::unordered_map<std::string, std::size_t> name_to_index;
    name_to_index.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        name_to_index.emplace(cfg.expected_joint_names[i], i);
    }

    std::vector<bool>   seen(n, false);
    std::vector<double> canonical_target(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
    {
        const auto it = name_to_index.find(msg_joint_names[i]);
        if (it == name_to_index.end())
        {
            why = "unknown arm joint name: " + msg_joint_names[i];
            return false;
        }
        if (seen[it->second])
        {
            why = "duplicate arm joint name: " + msg_joint_names[i];
            return false;
        }
        if (!std::isfinite(target_positions_rad[i]))
        {
            why = "non-finite target position for joint " + msg_joint_names[i];
            return false;
        }
        seen[it->second]             = true;
        canonical_target[it->second] = target_positions_rad[i];
    }

    if (cfg.check_arm_clearance && n == 6u)
    {
        std::array<double, 6> q_arr{};
        for (std::size_t i = 0; i < 6u; ++i) q_arr[i] = canonical_target[i];
        if (!checkArmWorkspaceClearance(q_arr, cfg.min_flange_z_m, cfg.max_reach_m, why))
        {
            return false;
        }
    }

    const double min_frac = std::clamp(cfg.min_speed_fraction, 1e-3, 1.0);
    double       frac     = std::clamp(cfg.default_speed_fraction, min_frac, 1.0);
    if (time_from_start_s > 1e-6 && current_positions_rad.size() == n)
    {
        double max_dq = 0.0;
        bool   cur_ok = true;
        for (std::size_t i = 0; i < n; ++i)
        {
            if (!std::isfinite(current_positions_rad[i]))
            {
                cur_ok = false;
                break;
            }
            max_dq = std::max(max_dq, std::abs(canonical_target[i] - current_positions_rad[i]));
        }
        if (cur_ok && max_dq > 1e-6)
        {
            const double req_vel = max_dq / time_from_start_s;
            frac                 = std::clamp(req_vel / cfg.max_joint_vel_rad_s, min_frac, 1.0);
        }
    }

    out               = PluginArmCmdPacket{};
    out.kind          = kPluginArmCmdMoveJoints;
    out.scalar        = std::clamp(frac, min_frac, 1.0);
    out.stamp_mono_ns = stamp_mono_ns;
    out.target_rad    = std::move(canonical_target);
    return true;
}

}  // namespace gazebo_sim
