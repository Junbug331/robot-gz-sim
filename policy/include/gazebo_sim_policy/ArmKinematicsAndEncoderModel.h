#pragma once

// Pure C++17, ROS-free and Gazebo-free 6-DOF manipulator forward kinematics,
// chassis-clearance workspace check, and joint encoder noise / quantization / gear-backlash model.
// Joint geometry matches models/arm_amr/arm_amr.urdf.xacro (arm_base_joint + arm_j1..arm_j6).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct ArmMat4
{
    double m[4][4] = {
        {1.0, 0.0, 0.0, 0.0},
        {0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0},
    };

    static ArmMat4 fromXyzRpy(double x, double y, double z, double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        ArmMat4 t{};
        t.m[0][0] = cy * cp;
        t.m[0][1] = cy * sp * sr - sy * cr;
        t.m[0][2] = cy * sp * cr + sy * sr;
        t.m[0][3] = x;
        t.m[1][0] = sy * cp;
        t.m[1][1] = sy * sp * sr + cy * cr;
        t.m[1][2] = sy * sp * cr - cy * sr;
        t.m[1][3] = y;
        t.m[2][0] = -sp;
        t.m[2][1] = cp * sr;
        t.m[2][2] = cp * cr;
        t.m[2][3] = z;
        return t;
    }

    static ArmMat4 rotZ(double angle_rad)
    {
        const double c = std::cos(angle_rad);
        const double s = std::sin(angle_rad);
        ArmMat4      t{};
        t.m[0][0] = c;
        t.m[0][1] = -s;
        t.m[1][0] = s;
        t.m[1][1] = c;
        return t;
    }

    static ArmMat4 rotY(double angle_rad)
    {
        const double c = std::cos(angle_rad);
        const double s = std::sin(angle_rad);
        ArmMat4      t{};
        t.m[0][0] = c;
        t.m[0][2] = s;
        t.m[2][0] = -s;
        t.m[2][2] = c;
        return t;
    }

    ArmMat4 operator*(const ArmMat4 &rhs) const
    {
        ArmMat4 out{};
        for (int i = 0; i < 4; ++i)
        {
            for (int j = 0; j < 4; ++j)
            {
                double acc = 0.0;
                for (int k = 0; k < 4; ++k) acc += m[i][k] * rhs.m[k][j];
                out.m[i][j] = acc;
            }
        }
        return out;
    }

    std::array<double, 3> translation() const { return {m[0][3], m[1][3], m[2][3]}; }
};

// Forward kinematics for the 6-DOF manipulator in arm_base_link frame.
// Joint origins match sim/robot-gz-sim/models/arm_amr/arm_amr.urdf.xacro (arm_j1..arm_j6).
inline ArmMat4 computeArmFkInArmBase(const std::array<double, 6> &q_rad)
{
    constexpr double kHalfPi = 1.570796326795;
    const ArmMat4    fixed[6] = {
        ArmMat4::fromXyzRpy(0.0, 0.0, 0.152, 0.0, 0.0, 0.0),          // arm_j1
        ArmMat4::fromXyzRpy(0.0, 0.0, 0.0, kHalfPi, 0.0, 0.0),        // arm_j2
        ArmMat4::fromXyzRpy(-0.425, 0.0, 0.0, 0.0, 0.0, 0.0),         // arm_j3
        ArmMat4::fromXyzRpy(-0.395, 0.0, 0.102, 0.0, 0.0, 0.0),       // arm_j4
        ArmMat4::fromXyzRpy(0.0, -0.102, 0.0, kHalfPi, 0.0, 0.0),     // arm_j5
        ArmMat4::fromXyzRpy(0.0, 0.100, 0.0, -kHalfPi, 0.0, 0.0),     // arm_j6
    };
    ArmMat4 T{};
    for (int i = 0; i < 6; ++i)
    {
        T = T * fixed[i] * ArmMat4::rotZ(q_rad[static_cast<std::size_t>(i)]);
    }
    return T;
}

// Forward kinematics for the 6-DOF flange in arm_amr base_link frame (arm_base_joint: xyz=-0.260, 0, 0.5245 yaw=pi).
inline ArmMat4 computeArmFkInRobotBase(const std::array<double, 6> &q_rad)
{
    constexpr double kPi     = 3.141592653590;
    const ArmMat4    T_mount = ArmMat4::fromXyzRpy(-0.260, 0.0, 0.5245, 0.0, 0.0, kPi);
    return T_mount * computeArmFkInArmBase(q_rad);
}

// Forward kinematics for OpenMANIPULATOR-X (4-DOF) end_effector_link in link1 frame.
// Matches ROBOTIS open_manipulator_x.urdf.xacro (joint1=+Z, joint2..4=+Y, end_effector=(0.126,0,0)).
inline ArmMat4 computeOmxFkInArmBase(const std::array<double, 4> &q_rad)
{
    const ArmMat4 T1  = ArmMat4::fromXyzRpy(0.012, 0.0, 0.017, 0.0, 0.0, 0.0) * ArmMat4::rotZ(q_rad[0]);
    const ArmMat4 T2  = ArmMat4::fromXyzRpy(0.0, 0.0, 0.0595, 0.0, 0.0, 0.0) * ArmMat4::rotY(q_rad[1]);
    const ArmMat4 T3  = ArmMat4::fromXyzRpy(0.024, 0.0, 0.128, 0.0, 0.0, 0.0) * ArmMat4::rotY(q_rad[2]);
    const ArmMat4 T4  = ArmMat4::fromXyzRpy(0.124, 0.0, 0.0, 0.0, 0.0, 0.0) * ArmMat4::rotY(q_rad[3]);
    const ArmMat4 Tee = ArmMat4::fromXyzRpy(0.126, 0.0, 0.0, 0.0, 0.0, 0.0);
    return T1 * T2 * T3 * T4 * Tee;
}

// Forward kinematics for SO-ARM101 (5-DOF) gripper_frame_link in arm_base_link frame.
// Matches TheRobotStudio/SO-ARM100 Simulation/SO101/so101_new_calib.urdf (all 5 arm joints +Z).
inline ArmMat4 computeSoArm101FkInArmBase(const std::array<double, 5> &q_rad)
{
    constexpr double kPi     = 3.14159265358979323846;
    constexpr double kHalfPi = 1.57079632679489661923;
    const ArmMat4    fixed[5] = {
        ArmMat4::fromXyzRpy(0.0388353, -8.97657e-9, 0.0624, kPi, 0.0, -kPi),
        ArmMat4::fromXyzRpy(-0.0303992, -0.0182778, -0.0542, -kHalfPi, -kHalfPi, 0.0),
        ArmMat4::fromXyzRpy(-0.11257, -0.028, 0.0, 0.0, 0.0, kHalfPi),
        ArmMat4::fromXyzRpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -kHalfPi),
        ArmMat4::fromXyzRpy(0.0, -0.0611, 0.0181, kHalfPi, 0.0486795, kPi),
    };
    ArmMat4 T{};
    for (int i = 0; i < 5; ++i)
    {
        T = T * fixed[i] * ArmMat4::rotZ(q_rad[static_cast<std::size_t>(i)]);
    }
    const ArmMat4 T_ee = ArmMat4::fromXyzRpy(-0.0079, -0.000218121, -0.0981274, 0.0, kPi, 0.0);
    return T * T_ee;
}

// Workspace safety guard: ensures 6-DOF flange stays above robot chassis deck top and within kinematic reach.
inline bool checkArmWorkspaceClearance(const std::array<double, 6> &q_rad, double min_flange_z_m,
                                       double max_reach_m, std::string &why)
{
    for (double q : q_rad)
    {
        if (!std::isfinite(q))
        {
            why = "non-finite joint angle";
            return false;
        }
    }
    const auto p_arm  = computeArmFkInArmBase(q_rad).translation();
    const auto p_base = computeArmFkInRobotBase(q_rad).translation();
    const double reach = std::sqrt(p_arm[0] * p_arm[0] + p_arm[1] * p_arm[1] + (p_arm[2] - 0.152) * (p_arm[2] - 0.152));
    if (p_base[2] < min_flange_z_m)
    {
        why = "flange z=" + std::to_string(p_base[2]) + " m below chassis clearance " + std::to_string(min_flange_z_m);
        return false;
    }
    if (reach > max_reach_m)
    {
        why = "flange reach=" + std::to_string(reach) + " m exceeds max_reach_m=" + std::to_string(max_reach_m);
        return false;
    }
    return true;
}

struct ArmJointSensorConfig
{
    double   pos_noise_std_rad        = 0.0;  // Gaussian joint angle noise [rad]
    double   vel_noise_std_rad_s      = 0.0;  // Gaussian joint velocity noise [rad/s]
    double   backlash_half_rad        = 0.0;  // Half-width of directional gear play deadzone [rad]
    uint32_t encoder_ticks_per_rev    = 0u;   // 0 disables encoder tick quantization
    double   stationary_vel_eps_rad_s = 0.0;  // Optional rest speed band [rad/s] holding latched encoder step (0 = off)
};

inline bool validateArmJointSensorConfig(const ArmJointSensorConfig &cfg, std::string &why)
{
    if (!std::isfinite(cfg.pos_noise_std_rad) || cfg.pos_noise_std_rad < 0.0)
    {
        why = "pos_noise_std_rad must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vel_noise_std_rad_s) || cfg.vel_noise_std_rad_s < 0.0)
    {
        why = "vel_noise_std_rad_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.backlash_half_rad) || cfg.backlash_half_rad < 0.0)
    {
        why = "backlash_half_rad must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.stationary_vel_eps_rad_s) || cfg.stationary_vel_eps_rad_s < 0.0)
    {
        why = "stationary_vel_eps_rad_s must be finite and >= 0";
        return false;
    }
    return true;
}

// Per-joint gear-backlash deadzone + encoder quantization + measurement noise model.
// When all parameters are 0 (default), pass-through is exact and consumes zero RNG draws.
class ArmJointSensorModel
{
public:
    explicit ArmJointSensorModel(uint32_t seed = 0x46523530u) : rng_(seed) {}

    bool configure(std::size_t num_joints, const ArmJointSensorConfig &cfg, std::string &why,
                   uint32_t seed = 0x46523530u)
    {
        if (!validateArmJointSensorConfig(cfg, why)) return false;
        cfg_ = cfg;
        rng_.seed(seed);
        normal_.reset();
        have_init_.assign(num_joints, false);
        backlash_out_.assign(num_joints, 0.0);
        have_quant_hold_.assign(num_joints, false);
        quant_hold_out_.assign(num_joints, 0.0);
        return true;
    }

    void reset(uint32_t seed = 0x46523530u)
    {
        rng_.seed(seed);
        normal_.reset();
        std::fill(have_init_.begin(), have_init_.end(), false);
        std::fill(backlash_out_.begin(), backlash_out_.end(), 0.0);
        std::fill(have_quant_hold_.begin(), have_quant_hold_.end(), false);
        std::fill(quant_hold_out_.begin(), quant_hold_out_.end(), 0.0);
    }

    // Apply gear-play hysteresis, tick quantization, and white Gaussian noise to raw joint state.
    // Backlash operator: output y follows input x with deadzone [-b, +b]:
    //   if x > y + b => y = x - b;  else if x < y - b => y = x + b;  else y unchanged.
    void measure(const std::vector<double> &phys_pos_rad, const std::vector<double> &phys_vel_rad_s,
                 std::vector<double> &meas_pos_rad, std::vector<double> &meas_vel_rad_s)
    {
        constexpr double  kTwoPi = 6.28318530717958647692;
        const std::size_t n      = phys_pos_rad.size();
        if (have_init_.size() != n)
        {
            have_init_.assign(n, false);
            backlash_out_.assign(n, 0.0);
            have_quant_hold_.assign(n, false);
            quant_hold_out_.assign(n, 0.0);
        }
        meas_pos_rad.resize(n);
        meas_vel_rad_s.resize(n);

        for (std::size_t i = 0; i < n; ++i)
        {
            double q = phys_pos_rad[i];
            if (cfg_.backlash_half_rad > 0.0)
            {
                if (!have_init_[i])
                {
                    backlash_out_[i] = q;
                    have_init_[i]    = true;
                }
                else
                {
                    const double b = cfg_.backlash_half_rad;
                    if (q > backlash_out_[i] + b)
                        backlash_out_[i] = q - b;
                    else if (q < backlash_out_[i] - b)
                        backlash_out_[i] = q + b;
                }
                q = backlash_out_[i];
            }
            const double v_raw = (i < phys_vel_rad_s.size()) ? phys_vel_rad_s[i] : 0.0;
            const bool   is_stationary =
                (cfg_.stationary_vel_eps_rad_s > 0.0) && std::isfinite(q) && std::isfinite(v_raw) &&
                (std::abs(v_raw) <= cfg_.stationary_vel_eps_rad_s);
            if (is_stationary && cfg_.encoder_ticks_per_rev > 0u)
            {
                const double step = kTwoPi / static_cast<double>(cfg_.encoder_ticks_per_rev);
                if (!have_quant_hold_[i] || std::abs(q - quant_hold_out_[i]) >= 0.5 * step)
                {
                    quant_hold_out_[i]  = std::round(q / step) * step;
                    have_quant_hold_[i] = true;
                }
                q = quant_hold_out_[i];
            }
            else if (is_stationary)
            {
                if (!have_quant_hold_[i])
                {
                    quant_hold_out_[i]  = q;
                    have_quant_hold_[i] = true;
                }
                q = quant_hold_out_[i];
            }
            else
            {
                if (cfg_.pos_noise_std_rad > 0.0) q += cfg_.pos_noise_std_rad * normal_(rng_);
                if (cfg_.encoder_ticks_per_rev > 0u)
                {
                    const double step = kTwoPi / static_cast<double>(cfg_.encoder_ticks_per_rev);
                    q                 = std::round(q / step) * step;
                }
                if (std::isfinite(q))
                {
                    quant_hold_out_[i]  = q;
                    have_quant_hold_[i] = true;
                }
            }
            meas_pos_rad[i] = q;

            double v = v_raw;
            if (!is_stationary && cfg_.vel_noise_std_rad_s > 0.0) v += cfg_.vel_noise_std_rad_s * normal_(rng_);
            meas_vel_rad_s[i] = v;
        }
    }

private:
    ArmJointSensorConfig             cfg_{};
    std::vector<bool>                have_init_;
    std::vector<double>              backlash_out_;
    std::vector<bool>                have_quant_hold_;
    std::vector<double>              quant_hold_out_;
    std::mt19937                     rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gazebo_sim
