#pragma once

#include <cmath>

namespace gazebo_sim::policy
{

struct CasterCantSpec
{
    double ml_kgm{0.03375};           // m_sw*(L/2) + m_wh*L about kingpin [kg*m]
    double tilt_rad{0.0};             // Small kingpin/plate cant magnitude [rad]
    double dir_rad{0.0};              // Downhill direction in parent rack frame [rad]
    double initial_trail_rad{M_PI};   // Trailing arm direction in parent rack frame at q=0 [rad]
};

// Pure gravity restoring torque about a vertical swivel kingpin axis equivalent to a
// small kingpin cant (tilt_rad toward dir_rad), without tilting rigid wheel geometry
// on a flat floor (avoiding DART rigid-LCP tripod liftoff).
inline double computeCasterCantTorqueNm(const CasterCantSpec &spec, double joint_pos_rad, double g_mps2 = 9.81) noexcept
{
    if (!std::isfinite(spec.ml_kgm) || !std::isfinite(spec.tilt_rad) || !std::isfinite(spec.dir_rad) ||
        !std::isfinite(spec.initial_trail_rad) || !std::isfinite(joint_pos_rad) || spec.ml_kgm <= 0.0 ||
        spec.tilt_rad == 0.0)
    {
        return 0.0;
    }
    const double theta_trail = spec.initial_trail_rad + joint_pos_rad;
    return spec.ml_kgm * g_mps2 * std::sin(spec.tilt_rad) * std::sin(spec.dir_rad - theta_trail);
}

}  // namespace gazebo_sim::policy
