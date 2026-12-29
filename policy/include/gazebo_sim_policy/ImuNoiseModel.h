#pragma once

// Pure-math, ROS-free and Gazebo-free 6-axis IMU noise, bias random walk, turn-on bias,
// scale factor, b_T_imu mount rotation, and fault-step model.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

namespace gazebo_sim
{

struct ImuNoiseConfig
{
    double                accel_noise_std_mps2      = 0.02;
    double                gyro_noise_std_rad_s      = 0.002;
    double                accel_bias_rw_std         = 0.001;   // m/s^2 / sqrt(s)
    double                gyro_bias_rw_std          = 0.0002;  // rad/s / sqrt(s)
    double                accel_bias_rw_bound_mps2  = 0.0;     // 0 = unbounded; >0 = max |drift| around initial bias [m/s^2]
    double                gyro_bias_rw_bound_rad_s  = 0.0;     // 0 = unbounded; >0 = max |drift| around initial bias [rad/s]
    double                accel_scale               = 1.0;
    double                gyro_scale                = 1.0;
    std::array<double, 3> accel_bias_init_mps2{0.0, 0.0, 0.0};
    std::array<double, 3> gyro_bias_init_rad_s{0.0, 0.0, 0.0};
    double                accel_bias_init_std_mps2  = 0.0;     // Per-axis turn-on draw std at configure()
    double                gyro_bias_init_std_rad_s  = 0.0;     // Per-axis turn-on draw std at configure()
    double                orient_rp_noise_std_rad   = 0.0;     // Built-in AHRS roll/pitch white noise [rad]
    double                orient_yaw_noise_std_rad  = 0.0;     // Built-in AHRS yaw white noise [rad]
    bool                  orient_yaw_bias_drift     = false;   // 6-axis AHRS cumulative yaw drift from gyro Z bias
    double                accel_quant_mps2          = 0.0;     // 0 = disabled; >0 = ADC LSB step [m/s^2]
    double                gyro_quant_rad_s          = 0.0;     // 0 = disabled; >0 = ADC LSB step [rad/s]
    bool                  reports_orientation       = true;    // false = output zero quaternion (6-axis raw IMU)
    std::array<double, 3> mount_rpy_rad{0.0, 0.0, 0.0};        // Z-Y-X RPY rotation from imu to body
    double                vib_accel_per_mps         = 0.0;     // Motion-induced accel noise std [m/s^2 per m/s] (0 = off)
    double                vib_gyro_per_mps          = 0.0;     // Motion-induced gyro noise std [rad/s per m/s] (0 = off)
    std::array<double, 3> vib_accel_axis_scale{1.0, 1.0, 1.0}; // Per-axis multipliers on motion accel vibration (default isotropic)
    std::array<double, 3> vib_gyro_axis_scale{1.0, 1.0, 1.0};  // Per-axis multipliers on motion gyro vibration (default isotropic)
    double                vib_accel_ar1_rho         = 0.0;     // AR(1) temporal correlation for motion accel vib in [-0.95, 0.95] (0 = white)
    double                vib_gyro_ar1_rho          = 0.0;     // AR(1) temporal correlation for motion gyro vib in [-0.95, 0.95] (0 = white)
    double                vib_lift_accel_mps2       = 0.0;     // Lift-induced accel noise std [m/s^2] while moving (0 = off)
    std::array<double, 3> vib_lift_accel_axis_scale{1.0, 1.0, 1.0}; // Per-axis multipliers on lift accel vibration (default isotropic)
    double                vib_lift_accel_ar1_rho    = 0.0;     // AR(1) temporal correlation for lift accel vib in [-0.95, 0.95] (0 = white)
    double                gyro_bias_zupt_tau_s      = 0.0;     // Stationary gyro bias auto-zero (ZUPT) relaxation tau [s] (0 = disabled)
};

struct ImuSampleInput
{
    std::array<double, 3> accel_mps2{0.0, 0.0, 9.80665};
    std::array<double, 3> gyro_rad_s{0.0, 0.0, 0.0};
    std::array<double, 4> orientation_xyzw{0.0, 0.0, 0.0, 1.0};
    double                dt_s                = 0.01;
    double                fault_gyro_z_step   = 0.0;
    double                fault_accel_x_step  = 0.0;
    double                linear_speed_mps    = 0.0;
    double                angular_speed_rad_s = 0.0;
    bool                  lift_moving         = false;
};

struct ImuSampleOutput
{
    std::array<double, 3> accel_mps2{0.0, 0.0, 0.0};
    std::array<double, 3> gyro_rad_s{0.0, 0.0, 0.0};
    std::array<double, 4> orientation_xyzw{0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> accel_bias_mps2{0.0, 0.0, 0.0};
    std::array<double, 3> gyro_bias_rad_s{0.0, 0.0, 0.0};
};

inline bool validateImuNoiseConfig(const ImuNoiseConfig &cfg, std::string &why)
{
    auto finite3 = [](const std::array<double, 3> &v) {
        return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
    };
    if (!std::isfinite(cfg.accel_scale) || cfg.accel_scale <= 0.0)
    {
        why = "accel_scale must be finite and > 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_scale) || cfg.gyro_scale <= 0.0)
    {
        why = "gyro_scale must be finite and > 0";
        return false;
    }
    if (!std::isfinite(cfg.accel_noise_std_mps2) || cfg.accel_noise_std_mps2 < 0.0)
    {
        why = "accel_noise_std_mps2 must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_noise_std_rad_s) || cfg.gyro_noise_std_rad_s < 0.0)
    {
        why = "gyro_noise_std_rad_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.accel_bias_rw_std) || cfg.accel_bias_rw_std < 0.0)
    {
        why = "accel_bias_rw_std must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_bias_rw_std) || cfg.gyro_bias_rw_std < 0.0)
    {
        why = "gyro_bias_rw_std must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.accel_bias_rw_bound_mps2) || cfg.accel_bias_rw_bound_mps2 < 0.0)
    {
        why = "accel_bias_rw_bound_mps2 must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_bias_rw_bound_rad_s) || cfg.gyro_bias_rw_bound_rad_s < 0.0)
    {
        why = "gyro_bias_rw_bound_rad_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.accel_bias_init_std_mps2) || cfg.accel_bias_init_std_mps2 < 0.0)
    {
        why = "accel_bias_init_std_mps2 must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_bias_init_std_rad_s) || cfg.gyro_bias_init_std_rad_s < 0.0)
    {
        why = "gyro_bias_init_std_rad_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.orient_rp_noise_std_rad) || cfg.orient_rp_noise_std_rad < 0.0)
    {
        why = "orient_rp_noise_std_rad must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.orient_yaw_noise_std_rad) || cfg.orient_yaw_noise_std_rad < 0.0)
    {
        why = "orient_yaw_noise_std_rad must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.accel_quant_mps2) || cfg.accel_quant_mps2 < 0.0)
    {
        why = "accel_quant_mps2 must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.gyro_quant_rad_s) || cfg.gyro_quant_rad_s < 0.0)
    {
        why = "gyro_quant_rad_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vib_accel_per_mps) || cfg.vib_accel_per_mps < 0.0)
    {
        why = "vib_accel_per_mps must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vib_gyro_per_mps) || cfg.vib_gyro_per_mps < 0.0)
    {
        why = "vib_gyro_per_mps must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vib_lift_accel_mps2) || cfg.vib_lift_accel_mps2 < 0.0)
    {
        why = "vib_lift_accel_mps2 must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vib_lift_accel_ar1_rho) || std::abs(cfg.vib_lift_accel_ar1_rho) > 0.95)
    {
        why = "vib_lift_accel_ar1_rho must be finite in [-0.95, 0.95]";
        return false;
    }
    if (!std::isfinite(cfg.gyro_bias_zupt_tau_s) || cfg.gyro_bias_zupt_tau_s < 0.0)
    {
        why = "gyro_bias_zupt_tau_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vib_accel_ar1_rho) || std::abs(cfg.vib_accel_ar1_rho) > 0.95)
    {
        why = "vib_accel_ar1_rho must be finite in [-0.95, 0.95]";
        return false;
    }
    if (!std::isfinite(cfg.vib_gyro_ar1_rho) || std::abs(cfg.vib_gyro_ar1_rho) > 0.95)
    {
        why = "vib_gyro_ar1_rho must be finite in [-0.95, 0.95]";
        return false;
    }
    for (std::size_t k = 0u; k < 3u; ++k)
    {
        if (!std::isfinite(cfg.vib_accel_axis_scale[k]) || cfg.vib_accel_axis_scale[k] < 0.0)
        {
            why = "vib_accel_axis_scale entries must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(cfg.vib_gyro_axis_scale[k]) || cfg.vib_gyro_axis_scale[k] < 0.0)
        {
            why = "vib_gyro_axis_scale entries must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(cfg.vib_lift_accel_axis_scale[k]) || cfg.vib_lift_accel_axis_scale[k] < 0.0)
        {
            why = "vib_lift_accel_axis_scale entries must be finite and >= 0";
            return false;
        }
    }
    if (!finite3(cfg.accel_bias_init_mps2) || !finite3(cfg.gyro_bias_init_rad_s) || !finite3(cfg.mount_rpy_rad))
    {
        why = "bias_init and mount_rpy_rad entries must all be finite";
        return false;
    }
    return true;
}

inline std::array<double, 9> imuRotFromRpy(double r, double p, double y)
{
    const double cr = std::cos(r);
    const double sr = std::sin(r);
    const double cp = std::cos(p);
    const double sp = std::sin(p);
    const double cy = std::cos(y);
    const double sy = std::sin(y);
    return {
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp,     cp * sr,                cp * cr,
    };
}

inline std::array<double, 4> imuQuatFromRpy(double r, double p, double y)
{
    const double cr = std::cos(0.5 * r);
    const double sr = std::sin(0.5 * r);
    const double cp = std::cos(0.5 * p);
    const double sp = std::sin(0.5 * p);
    const double cy = std::cos(0.5 * y);
    const double sy = std::sin(0.5 * y);
    return {
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    };
}

inline std::array<double, 3> imuRotateVec(const std::array<double, 9> &R, const std::array<double, 3> &v)
{
    return {
        R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
        R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
        R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
    };
}

inline std::array<double, 4> imuQuatMul(const std::array<double, 4> &a, const std::array<double, 4> &b)
{
    return {
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    };
}

inline std::array<double, 4> imuQuatConj(const std::array<double, 4> &a_q_b)
{
    return {-a_q_b[0], -a_q_b[1], -a_q_b[2], a_q_b[3]};
}

class ImuNoiseModel
{
public:
    explicit ImuNoiseModel(uint32_t seed = 0x494D5531u) : rng_(seed) {}

    bool configure(const ImuNoiseConfig &cfg, std::string &why, uint32_t seed = 0x494D5531u)
    {
        if (!validateImuNoiseConfig(cfg, why)) return false;
        cfg_     = cfg;
        b_R_imu_ = imuRotFromRpy(cfg_.mount_rpy_rad[0], cfg_.mount_rpy_rad[1], cfg_.mount_rpy_rad[2]);
        b_q_imu_ = imuQuatFromRpy(cfg_.mount_rpy_rad[0], cfg_.mount_rpy_rad[1], cfg_.mount_rpy_rad[2]);
        rng_.seed(seed);
        normal_.reset();
        accel_bias_    = cfg_.accel_bias_init_mps2;
        gyro_bias_     = cfg_.gyro_bias_init_rad_s;
        yaw_drift_rad_ = 0.0;
        vib_accel_ar1_state_      = {0.0, 0.0, 0.0};
        vib_gyro_ar1_state_       = {0.0, 0.0, 0.0};
        vib_lift_accel_ar1_state_ = {0.0, 0.0, 0.0};
        if (cfg_.accel_bias_init_std_mps2 > 0.0)
        {
            for (std::size_t k = 0; k < 3u; ++k)
                accel_bias_[k] += cfg_.accel_bias_init_std_mps2 * normal_(rng_);
        }
        if (cfg_.gyro_bias_init_std_rad_s > 0.0)
        {
            for (std::size_t k = 0; k < 3u; ++k)
                gyro_bias_[k] += cfg_.gyro_bias_init_std_rad_s * normal_(rng_);
        }
        accel_bias_origin_ = accel_bias_;
        gyro_bias_origin_  = gyro_bias_;
        return true;
    }

    // Advance one IMU sample:
    //   1. Bias random walk over clamped dt_s in [1e-4, 0.1] s:
    //        b_{k+1} = b_k + sigma_rw * sqrt(dt_s) * z_k
    //   2. Rotate raw accel, gyro, and orientation into body frame via b_T_imu.
    //   3. Apply scale factor, bias, fault step, and white Gaussian measurement noise.
    ImuSampleOutput step(const ImuSampleInput &in)
    {
        const double dt_s    = (in.dt_s > 0.0 && std::isfinite(in.dt_s)) ? std::clamp(in.dt_s, 1e-4, 0.1) : 0.01;
        const double root_dt = std::sqrt(dt_s);
        const double v_abs   = std::isfinite(in.linear_speed_mps) ? std::abs(in.linear_speed_mps) : 0.0;
        const double w_abs   = std::isfinite(in.angular_speed_rad_s) ? std::abs(in.angular_speed_rad_s) : 0.0;
        const bool   gyro_zupt_active = (cfg_.gyro_bias_zupt_tau_s > 0.0 && v_abs < 0.01 && w_abs < 0.01);
        const double gyro_zupt_decay =
            gyro_zupt_active ? std::exp(-dt_s / cfg_.gyro_bias_zupt_tau_s) : 1.0;

        for (std::size_t k = 0; k < 3u; ++k)
        {
            accel_bias_[k] += cfg_.accel_bias_rw_std * root_dt * normal_(rng_);
            if (gyro_zupt_active)
            {
                gyro_bias_[k] = gyro_bias_origin_[k] + (gyro_bias_[k] - gyro_bias_origin_[k]) * gyro_zupt_decay;
            }
            else
            {
                gyro_bias_[k] += cfg_.gyro_bias_rw_std * root_dt * normal_(rng_);
            }
            if (cfg_.accel_bias_rw_bound_mps2 > 0.0)
            {
                accel_bias_[k] = std::clamp(accel_bias_[k],
                                            accel_bias_origin_[k] - cfg_.accel_bias_rw_bound_mps2,
                                            accel_bias_origin_[k] + cfg_.accel_bias_rw_bound_mps2);
            }
            if (cfg_.gyro_bias_rw_bound_rad_s > 0.0)
            {
                gyro_bias_[k] = std::clamp(gyro_bias_[k],
                                           gyro_bias_origin_[k] - cfg_.gyro_bias_rw_bound_rad_s,
                                           gyro_bias_origin_[k] + cfg_.gyro_bias_rw_bound_rad_s);
            }
        }

        const auto  b_accel_vec = imuRotateVec(b_R_imu_, in.accel_mps2);
        const auto  b_gyro_vec  = imuRotateVec(b_R_imu_, in.gyro_rad_s);
        const auto &world_q_imu = in.orientation_xyzw;
        const auto  imu_q_b     = imuQuatConj(b_q_imu_);
        const auto  world_q_b   = imuQuatMul(world_q_imu, imu_q_b);

        std::array<double, 3> eff_accel_std{
            cfg_.accel_noise_std_mps2, cfg_.accel_noise_std_mps2, cfg_.accel_noise_std_mps2};
        std::array<double, 3> eff_gyro_std{
            cfg_.gyro_noise_std_rad_s, cfg_.gyro_noise_std_rad_s, cfg_.gyro_noise_std_rad_s};
        std::array<double, 3> motion_accel_std{0.0, 0.0, 0.0};
        std::array<double, 3> motion_gyro_std{0.0, 0.0, 0.0};
        std::array<double, 3> lift_accel_std{0.0, 0.0, 0.0};
        const bool use_accel_ar1 = (cfg_.vib_accel_ar1_rho != 0.0);
        const bool use_gyro_ar1  = (cfg_.vib_gyro_ar1_rho != 0.0);
        const bool use_lift_ar1  = (cfg_.vib_lift_accel_ar1_rho != 0.0);
        if (cfg_.vib_accel_per_mps > 0.0 || cfg_.vib_gyro_per_mps > 0.0 || cfg_.vib_lift_accel_mps2 > 0.0)
        {
            const double motion_speed_mps = std::hypot(v_abs, 0.30 * w_abs);
            const double vib_a_motion     = cfg_.vib_accel_per_mps * motion_speed_mps;
            const double vib_a_lift       = in.lift_moving ? cfg_.vib_lift_accel_mps2 : 0.0;
            const double vib_g_motion     = cfg_.vib_gyro_per_mps * motion_speed_mps;
            if (vib_a_motion > 0.0 || vib_a_lift > 0.0)
            {
                for (std::size_t k = 0u; k < 3u; ++k)
                {
                    const double axis_a    = vib_a_motion * cfg_.vib_accel_axis_scale[k];
                    const double axis_lift = vib_a_lift * cfg_.vib_lift_accel_axis_scale[k];
                    if (use_accel_ar1)
                    {
                        motion_accel_std[k] = axis_a;
                        if (axis_lift > 0.0)
                        {
                            if (use_lift_ar1) lift_accel_std[k] = axis_lift;
                            else eff_accel_std[k] = std::hypot(eff_accel_std[k], axis_lift);
                        }
                    }
                    else if (use_lift_ar1)
                    {
                        if (axis_a > 0.0) eff_accel_std[k] = std::hypot(eff_accel_std[k], axis_a);
                        lift_accel_std[k] = axis_lift;
                    }
                    else
                    {
                        eff_accel_std[k] = std::hypot(eff_accel_std[k], std::hypot(axis_a, axis_lift));
                    }
                }
            }
            if (vib_g_motion > 0.0)
            {
                for (std::size_t k = 0u; k < 3u; ++k)
                {
                    const double axis_g = vib_g_motion * cfg_.vib_gyro_axis_scale[k];
                    if (use_gyro_ar1)
                    {
                        motion_gyro_std[k] = axis_g;
                    }
                    else
                    {
                        eff_gyro_std[k] = std::hypot(eff_gyro_std[k], axis_g);
                    }
                }
            }
        }

        std::array<double, 3> vib_accel_sample{0.0, 0.0, 0.0};
        if (use_accel_ar1)
        {
            const double rho   = cfg_.vib_accel_ar1_rho;
            const double innov = std::sqrt(std::max(0.0, 1.0 - rho * rho));
            for (std::size_t k = 0u; k < 3u; ++k)
            {
                if (motion_accel_std[k] > 0.0)
                {
                    vib_accel_ar1_state_[k] = rho * vib_accel_ar1_state_[k] + innov * normal_(rng_);
                    vib_accel_sample[k]     = motion_accel_std[k] * vib_accel_ar1_state_[k];
                }
                else
                {
                    vib_accel_ar1_state_[k] = 0.0;
                }
            }
        }
        if (use_lift_ar1)
        {
            const double rho   = cfg_.vib_lift_accel_ar1_rho;
            const double innov = std::sqrt(std::max(0.0, 1.0 - rho * rho));
            for (std::size_t k = 0u; k < 3u; ++k)
            {
                if (lift_accel_std[k] > 0.0)
                {
                    vib_lift_accel_ar1_state_[k] = rho * vib_lift_accel_ar1_state_[k] + innov * normal_(rng_);
                    vib_accel_sample[k] += lift_accel_std[k] * vib_lift_accel_ar1_state_[k];
                }
                else
                {
                    vib_lift_accel_ar1_state_[k] = 0.0;
                }
            }
        }
        std::array<double, 3> vib_gyro_sample{0.0, 0.0, 0.0};
        if (use_gyro_ar1)
        {
            const double rho   = cfg_.vib_gyro_ar1_rho;
            const double innov = std::sqrt(std::max(0.0, 1.0 - rho * rho));
            for (std::size_t k = 0u; k < 3u; ++k)
            {
                if (motion_gyro_std[k] > 0.0)
                {
                    vib_gyro_ar1_state_[k] = rho * vib_gyro_ar1_state_[k] + innov * normal_(rng_);
                    vib_gyro_sample[k]     = motion_gyro_std[k] * vib_gyro_ar1_state_[k];
                }
                else
                {
                    vib_gyro_ar1_state_[k] = 0.0;
                }
            }
        }

        ImuSampleOutput out;
        out.accel_mps2 = {
            cfg_.accel_scale * b_accel_vec[0] + accel_bias_[0] + in.fault_accel_x_step +
                eff_accel_std[0] * normal_(rng_) + vib_accel_sample[0],
            cfg_.accel_scale * b_accel_vec[1] + accel_bias_[1] + eff_accel_std[1] * normal_(rng_) + vib_accel_sample[1],
            cfg_.accel_scale * b_accel_vec[2] + accel_bias_[2] + eff_accel_std[2] * normal_(rng_) + vib_accel_sample[2],
        };
        out.gyro_rad_s = {
            cfg_.gyro_scale * b_gyro_vec[0] + gyro_bias_[0] + eff_gyro_std[0] * normal_(rng_) + vib_gyro_sample[0],
            cfg_.gyro_scale * b_gyro_vec[1] + gyro_bias_[1] + eff_gyro_std[1] * normal_(rng_) + vib_gyro_sample[1],
            cfg_.gyro_scale * b_gyro_vec[2] + gyro_bias_[2] + in.fault_gyro_z_step +
                eff_gyro_std[2] * normal_(rng_) + vib_gyro_sample[2],
        };
        if (cfg_.accel_quant_mps2 > 0.0)
        {
            for (double &v : out.accel_mps2) v = std::round(v / cfg_.accel_quant_mps2) * cfg_.accel_quant_mps2;
        }
        if (cfg_.gyro_quant_rad_s > 0.0)
        {
            for (double &v : out.gyro_rad_s) v = std::round(v / cfg_.gyro_quant_rad_s) * cfg_.gyro_quant_rad_s;
        }
        if (!cfg_.reports_orientation)
        {
            out.orientation_xyzw = {0.0, 0.0, 0.0, 0.0};
        }
        else
        {
            if (cfg_.orient_yaw_bias_drift)
            {
                yaw_drift_rad_ += (gyro_bias_[2] + in.fault_gyro_z_step) * dt_s;
            }
            auto world_q_b_out = world_q_b;
            if (cfg_.orient_rp_noise_std_rad > 0.0 || cfg_.orient_yaw_noise_std_rad > 0.0 || cfg_.orient_yaw_bias_drift)
            {
                const double d_roll  = cfg_.orient_rp_noise_std_rad > 0.0 ? cfg_.orient_rp_noise_std_rad * normal_(rng_) : 0.0;
                const double d_pitch = cfg_.orient_rp_noise_std_rad > 0.0 ? cfg_.orient_rp_noise_std_rad * normal_(rng_) : 0.0;
                const double d_yaw   = yaw_drift_rad_ +
                    (cfg_.orient_yaw_noise_std_rad > 0.0 ? cfg_.orient_yaw_noise_std_rad * normal_(rng_) : 0.0);
                world_q_b_out = imuQuatMul(imuQuatFromRpy(0.0, 0.0, d_yaw),
                                           imuQuatMul(world_q_b, imuQuatFromRpy(d_roll, d_pitch, 0.0)));
                const double n = std::sqrt(world_q_b_out[0] * world_q_b_out[0] + world_q_b_out[1] * world_q_b_out[1] +
                                           world_q_b_out[2] * world_q_b_out[2] + world_q_b_out[3] * world_q_b_out[3]);
                if (n > 1e-12 && std::isfinite(n))
                {
                    world_q_b_out = {world_q_b_out[0] / n, world_q_b_out[1] / n, world_q_b_out[2] / n,
                                     world_q_b_out[3] / n};
                }
            }
            out.orientation_xyzw = world_q_b_out;
        }
        out.accel_bias_mps2  = accel_bias_;
        out.gyro_bias_rad_s  = gyro_bias_;
        return out;
    }

    const ImuNoiseConfig        &config() const { return cfg_; }
    const std::array<double, 3> &accelBias() const { return accel_bias_; }
    const std::array<double, 3> &gyroBias() const { return gyro_bias_; }
    double                       yawDriftRad() const { return yaw_drift_rad_; }

private:
    ImuNoiseConfig                   cfg_{};
    std::array<double, 9>            b_R_imu_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::array<double, 4>            b_q_imu_{0.0, 0.0, 0.0, 1.0};
    std::array<double, 3>            accel_bias_{0.0, 0.0, 0.0};
    std::array<double, 3>            gyro_bias_{0.0, 0.0, 0.0};
    std::array<double, 3>            accel_bias_origin_{0.0, 0.0, 0.0};
    std::array<double, 3>            gyro_bias_origin_{0.0, 0.0, 0.0};
    std::array<double, 3>            vib_accel_ar1_state_{0.0, 0.0, 0.0};
    std::array<double, 3>            vib_gyro_ar1_state_{0.0, 0.0, 0.0};
    std::array<double, 3>            vib_lift_accel_ar1_state_{0.0, 0.0, 0.0};
    double                           yaw_drift_rad_{0.0};
    std::mt19937                     rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

struct ImuDeliveryTimingConfig
{
    double  base_latency_s        = 0.0;
    double  delivery_jitter_std_s = 0.0;   // Gaussian delivery timing jitter std [s] (0 = deterministic)
    double  max_jitter_abs_s      = 0.0;   // Optional clamp [s]; 0 = 3 * delivery_jitter_std_s
    double  max_total_delay_s     = 10.0;  // Upper bound on total scheduled delay [s]
    int64_t min_fifo_gap_ns       = 1000LL;
};

inline bool validateImuDeliveryTimingConfig(const ImuDeliveryTimingConfig &cfg, std::string &why)
{
    if (!std::isfinite(cfg.base_latency_s) || cfg.base_latency_s < 0.0 || cfg.base_latency_s > 10.0)
    {
        why = "base_latency_s must be finite in [0.0, 10.0]";
        return false;
    }
    if (!std::isfinite(cfg.delivery_jitter_std_s) || cfg.delivery_jitter_std_s < 0.0 || cfg.delivery_jitter_std_s > 10.0)
    {
        why = "delivery_jitter_std_s must be finite in [0.0, 10.0]";
        return false;
    }
    if (!std::isfinite(cfg.max_jitter_abs_s) || cfg.max_jitter_abs_s < 0.0 || cfg.max_jitter_abs_s > 10.0)
    {
        why = "max_jitter_abs_s must be finite in [0.0, 10.0]";
        return false;
    }
    if (!std::isfinite(cfg.max_total_delay_s) || cfg.max_total_delay_s <= 0.0 || cfg.max_total_delay_s > 10.0)
    {
        why = "max_total_delay_s must be finite in (0.0, 10.0]";
        return false;
    }
    if (cfg.min_fifo_gap_ns < 1LL)
    {
        why = "min_fifo_gap_ns must be >= 1";
        return false;
    }
    return true;
}

// Bounded Gaussian IMU delivery delay generator enforcing strict FIFO monotonic release timestamps.
class ImuDeliveryTimingModel
{
public:
    explicit ImuDeliveryTimingModel(uint32_t seed = 0x494D5532u) : seed_(seed), rng_(seed) {}

    bool configure(const ImuDeliveryTimingConfig &cfg, std::string &why, uint32_t seed = 0x494D5532u)
    {
        if (!validateImuDeliveryTimingConfig(cfg, why)) return false;
        cfg_  = cfg;
        seed_ = seed;
        reset();
        return true;
    }

    void reset()
    {
        rng_.seed(seed_);
        normal_.reset();
        last_release_ns_  = 0;
        has_last_release_ = false;
    }

    int64_t computeReleaseNs(int64_t arrival_ns)
    {
        double jitter_s = 0.0;
        if (cfg_.delivery_jitter_std_s > 0.0)
        {
            const double bound_s =
                cfg_.max_jitter_abs_s > 0.0 ? cfg_.max_jitter_abs_s : (3.0 * cfg_.delivery_jitter_std_s);
            jitter_s = std::clamp(cfg_.delivery_jitter_std_s * normal_(rng_), -bound_s, bound_s);
        }
        const double  delay_s  = std::clamp(cfg_.base_latency_s + jitter_s, 0.0, cfg_.max_total_delay_s);
        const int64_t delay_ns = static_cast<int64_t>(std::llround(delay_s * 1e9));
        int64_t       rel_ns   = arrival_ns + delay_ns;
        if (has_last_release_)
        {
            const int64_t min_rel_ns = last_release_ns_ + cfg_.min_fifo_gap_ns;
            if (rel_ns < min_rel_ns) rel_ns = min_rel_ns;
        }
        last_release_ns_  = rel_ns;
        has_last_release_ = true;
        return rel_ns;
    }

    const ImuDeliveryTimingConfig &config() const { return cfg_; }

private:
    ImuDeliveryTimingConfig          cfg_{};
    uint32_t                         seed_            = 0x494D5532u;
    int64_t                          last_release_ns_ = 0;
    bool                             has_last_release_{false};
    std::mt19937                     rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gazebo_sim
