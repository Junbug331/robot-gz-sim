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
    double   pos_noise_std_rad     = 0.0;  // Gaussian joint angle noise [rad]
    double   vel_noise_std_rad_s   = 0.0;  // Gaussian joint velocity noise [rad/s]
    double   backlash_half_rad     = 0.0;  // Half-width of directional gear play deadzone [rad]
    uint32_t encoder_ticks_per_rev = 0u;   // 0 disables encoder tick quantization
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
        return true;
    }

    void reset(uint32_t seed = 0x46523530u)
    {
        rng_.seed(seed);
        normal_.reset();
        std::fill(have_init_.begin(), have_init_.end(), false);
        std::fill(backlash_out_.begin(), backlash_out_.end(), 0.0);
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
            if (cfg_.pos_noise_std_rad > 0.0) q += cfg_.pos_noise_std_rad * normal_(rng_);
            if (cfg_.encoder_ticks_per_rev > 0u)
            {
                const double step = kTwoPi / static_cast<double>(cfg_.encoder_ticks_per_rev);
                q                 = std::round(q / step) * step;
            }
            meas_pos_rad[i] = q;

            double v = (i < phys_vel_rad_s.size()) ? phys_vel_rad_s[i] : 0.0;
            if (cfg_.vel_noise_std_rad_s > 0.0) v += cfg_.vel_noise_std_rad_s * normal_(rng_);
            meas_vel_rad_s[i] = v;
        }
    }

private:
    ArmJointSensorConfig             cfg_{};
    std::vector<bool>                have_init_;
    std::vector<double>              backlash_out_;
    std::mt19937                     rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gazebo_sim
