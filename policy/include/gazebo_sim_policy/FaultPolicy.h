#pragma once

// Shared simulator fault-injection duration policy used by DiffDriveFidelityPlugin,
// SweptLidarPlugin, ImuNoiseDelayNode, and GazeboSimLinkBridge.

#include <cmath>
#include <sstream>
#include <string>

namespace gazebo_sim
{

inline constexpr double kMaxFaultDurationS = 86400.0;

inline bool validateFaultDurationS(double duration_s, std::string &why)
{
    auto fmt = [](double value) {
        std::ostringstream oss;
        oss << value;
        return oss.str();
    };
    if (!std::isfinite(duration_s))
    {
        why = "duration_s=" + fmt(duration_s) + " (non-finite)";
        return false;
    }
    if (duration_s < 0.0)
    {
        why = "duration_s=" + fmt(duration_s) + " (negative)";
        return false;
    }
    if (duration_s > kMaxFaultDurationS)
    {
        why = "duration_s=" + fmt(duration_s) + " exceeds max_fault_duration_s=" + fmt(kMaxFaultDurationS);
        return false;
    }
    return true;
}

}  // namespace gazebo_sim
