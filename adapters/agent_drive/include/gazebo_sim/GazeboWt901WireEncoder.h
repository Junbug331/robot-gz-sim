#pragma once

// Independent WT901 wire encoder for GZS1 GZ_IMU_SAMPLE frames.
// Produces 11-byte 0x51 (accel), 0x52 (gyro), and optional 0x53 (Euler) packets matching
// drivers/imu_driver/wt901/wt901_driver.cpp so the real Wt901ImuSource reads simulated samples unchanged.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace agent_drive::gazebo_sim
{

struct GazeboWt901EulerDeg
{
    double roll  = 0.0;
    double pitch = 0.0;
    double yaw   = 0.0;
};

/// Intrinsic Z-Y-X Euler angles [deg] from a [qx, qy, qz, qw] quaternion.
GazeboWt901EulerDeg wt901EulerOfQuatXyzw(const std::array<double, 4> &q_xyzw);

struct GazeboWt901WireCounts
{
    std::size_t packets        = 0;
    std::size_t clamped_values = 0;
};

/// Encodes one GZ_IMU_SAMPLE into WT901 11-byte wire packets (0x51, 0x52, and 0x53 when orientation valid).
std::vector<uint8_t> encodeWt901Sample(const gazebo_sim_link::ImuSampleMsg &sample, GazeboWt901WireCounts &counts);

}  // namespace agent_drive::gazebo_sim
