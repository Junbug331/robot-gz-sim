// Standalone zero-ROS CLI oracle exposing WheelCommandPolicy::computePostWatchdogStopBoundS.
// Reads five packed IEEE-754 little-endian doubles (max_speed, decel, tau, dt, zero_thresh)
// from stdin and prints the computed stop bound in simulation seconds.

#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <cstdio>

int main()
{
    static_assert(sizeof(double) == 8, "IEEE-754 64-bit double required");
    double inputs[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
    if (std::fread(inputs, sizeof(double), 5, stdin) != 5)
    {
        std::fprintf(stderr, "gazebo_stop_bound_oracle: expected 5 packed doubles on stdin\n");
        return 2;
    }
    const double bound_s = gazebo_sim::computePostWatchdogStopBoundS(
        inputs[0], inputs[1], inputs[2], inputs[3], inputs[4]);
    std::printf("%.12f\n", bound_s);
    return 0;
}
