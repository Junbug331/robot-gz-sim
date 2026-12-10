#pragma once

// Pure C++17, ROS-free and Gazebo-free differential-drive kinematics and wheel-odometry
// adapter policy for conventional ROS 2 users (/cmd_vel Twist <-> wheel commands;
// wheel encoder state -> REP-103 Odometry pose, twist, quaternion, and covariance).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

#include "gazebo_sim_policy/DiffDriveOdomNoiseModel.h"

namespace gazebo_sim
{

struct Ros2DiffDriveKinematics
{
    double wheel_radius_m        = 0.08;
    double wheel_separation_m    = 0.50;
    double max_wheel_speed_rad_s = 25.0;
};

struct Ros2WheelSpeedCmd
{
    double left_vel_rad_s  = 0.0;
    double right_vel_rad_s = 0.0;
    bool   saturated       = false;
};

struct Ros2OdomEstimate
{
    int64_t                sim_ns  = 0;
    double                 x_m     = 0.0;
    double                 y_m     = 0.0;
    double                 yaw_rad = 0.0;
    double                 qz      = 0.0;
    double                 qw      = 1.0;
    double                 vx_mps  = 0.0;
    double                 wz_rps  = 0.0;
    std::array<double, 36> pose_cov{};
    std::array<double, 36> twist_cov{};
};

inline bool validateRos2DiffDriveKinematics(const Ros2DiffDriveKinematics &kin, std::string &why)
{
    if (!std::isfinite(kin.wheel_radius_m) || kin.wheel_radius_m <= 0.0)
    {
        why = "wheel_radius_m must be finite and > 0";
        return false;
    }
    if (!std::isfinite(kin.wheel_separation_m) || kin.wheel_separation_m <= 0.0)
    {
        why = "wheel_separation_m must be finite and > 0";
        return false;
    }
    if (!std::isfinite(kin.max_wheel_speed_rad_s) || kin.max_wheel_speed_rad_s <= 0.0)
    {
        why = "max_wheel_speed_rad_s must be finite and > 0";
        return false;
    }
    return true;
}

// Convert REP-103 planar Twist (vx_mps, wz_rad_s) to left/right wheel angular speeds [rad/s].
// When either wheel exceeds max_wheel_speed_rad_s, both wheels are scaled uniformly by
// max_wheel_speed_rad_s / max(|wL|, |wR|) so the commanded turning curvature (wz / vx) is preserved.
inline bool twistToWheelSpeeds(const Ros2DiffDriveKinematics &kin, double vx_mps, double wz_rad_s,
                               Ros2WheelSpeedCmd &out, std::string &why)
{
    if (!validateRos2DiffDriveKinematics(kin, why)) return false;
    if (!std::isfinite(vx_mps) || !std::isfinite(wz_rad_s))
    {
        why = "Twist linear.x and angular.z must be finite";
        return false;
    }
    const double half_sep = 0.5 * kin.wheel_separation_m;
    double       w_left   = (vx_mps - half_sep * wz_rad_s) / kin.wheel_radius_m;
    double       w_right  = (vx_mps + half_sep * wz_rad_s) / kin.wheel_radius_m;
    const double peak     = std::max(std::abs(w_left), std::abs(w_right));
    out.saturated         = false;
    if (peak > kin.max_wheel_speed_rad_s)
    {
        const double scale = kin.max_wheel_speed_rad_s / peak;
        w_left             = std::clamp(w_left * scale, -kin.max_wheel_speed_rad_s, kin.max_wheel_speed_rad_s);
        w_right            = std::clamp(w_right * scale, -kin.max_wheel_speed_rad_s, kin.max_wheel_speed_rad_s);
        out.saturated      = true;
    }
    out.left_vel_rad_s  = w_left;
    out.right_vel_rad_s = w_right;
    return true;
}

inline double wrapPiAngle(double angle_rad)
{
    constexpr double kPi    = 3.14159265358979323846;
    constexpr double kTwoPi = 6.28318530717958647692;
    double           w      = std::fmod(angle_rad + kPi, kTwoPi);
    if (w < 0.0) w += kTwoPi;
    return w - kPi;
}

class Ros2WheelOdomIntegrator
{
public:
    bool configure(const Ros2DiffDriveKinematics &kin, std::string &why)
    {
        if (!validateRos2DiffDriveKinematics(kin, why)) return false;
        kin_ = kin;
        reset();
        return true;
    }

    void reset()
    {
        have_prev_      = false;
        prev_sim_ns_    = 0;
        prev_left_rad_  = 0.0;
        prev_right_rad_ = 0.0;
        pose_           = DiffDriveOdomPose2D{};
    }

    // Integrate one wheel encoder sample into REP-103 planar odometry.
    // On sim-time rewind (sim_ns < prev_sim_ns_), resets pose and encoder baseline cleanly.
    Ros2OdomEstimate update(int64_t sim_ns, double enc_left_rad, double enc_right_rad, double enc_left_vel,
                            double enc_right_vel)
    {
        if (!have_prev_ || sim_ns < prev_sim_ns_)
        {
            pose_           = DiffDriveOdomPose2D{};
            prev_sim_ns_    = sim_ns;
            prev_left_rad_  = enc_left_rad;
            prev_right_rad_ = enc_right_rad;
            have_prev_      = true;
        }
        else
        {
            const double d_l = enc_left_rad - prev_left_rad_;
            const double d_r = enc_right_rad - prev_right_rad_;
            prev_sim_ns_     = sim_ns;
            prev_left_rad_   = enc_left_rad;
            prev_right_rad_  = enc_right_rad;
            integrateDiffDriveOdom2D(pose_, d_l, d_r, kin_.wheel_radius_m, kin_.wheel_separation_m);
            pose_.yaw_rad = wrapPiAngle(pose_.yaw_rad);
        }

        Ros2OdomEstimate est{};
        est.sim_ns  = sim_ns;
        est.x_m     = pose_.x_m;
        est.y_m     = pose_.y_m;
        est.yaw_rad = pose_.yaw_rad;
        est.qz      = std::sin(0.5 * pose_.yaw_rad);
        est.qw      = std::cos(0.5 * pose_.yaw_rad);

        const double v_l = kin_.wheel_radius_m * enc_left_vel;
        const double v_r = kin_.wheel_radius_m * enc_right_vel;
        est.vx_mps       = 0.5 * (v_l + v_r);
        est.wz_rps       = (v_r - v_l) / kin_.wheel_separation_m;

        // Conservative REP-103 diagonal covariances for planar diff-drive wheel odometry
        // (large z/roll/pitch variances signal 2D-only estimator to Nav2 / robot_localization).
        est.pose_cov[0]   = 1e-3;   // x
        est.pose_cov[7]   = 1e-3;   // y
        est.pose_cov[14]  = 1e6;    // z (unobserved)
        est.pose_cov[21]  = 1e6;    // roll
        est.pose_cov[28]  = 1e6;    // pitch
        est.pose_cov[35]  = 3e-3;   // yaw
        est.twist_cov[0]  = 1e-3;   // vx
        est.twist_cov[7]  = 1e-3;   // vy
        est.twist_cov[14] = 1e6;    // vz
        est.twist_cov[21] = 1e6;    // wx
        est.twist_cov[28] = 1e6;    // wy
        est.twist_cov[35] = 3e-3;   // wz
        return est;
    }

private:
    Ros2DiffDriveKinematics kin_{};
    bool                    have_prev_      = false;
    int64_t                 prev_sim_ns_    = 0;
    double                  prev_left_rad_  = 0.0;
    double                  prev_right_rad_ = 0.0;
    DiffDriveOdomPose2D     pose_{};
};

}  // namespace gazebo_sim
