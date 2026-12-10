#pragma once

// Independent LDROBOT STL-27L wire encoder for GZS1 GZ_LIDAR_SCAN frames.
// Produces 47-byte packets matching drivers/lidar_driver/stl27l/stl27l_parse.h so the real
// STL27LDriver reads simulated scans over a PTY without modification.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{

struct GazeboStl27lTurnReport
{
    std::size_t frames                = 0;
    std::size_t beams_sent            = 0;
    std::size_t placeholders_sent     = 0;
    std::size_t placeholder_returns   = 0;
    bool        grid_changed          = false;
    std::size_t ranges_out_of_wire    = 0;
    std::size_t frames_with_wrap_moved = 0;
};

class GazeboStl27lWireEncoder
{
public:
    static constexpr std::size_t kPointsPerFrame  = 12;
    static constexpr std::size_t kFrameBytes      = 47;
    static constexpr uint16_t    kTimestampWrapMs = 30000;

    /// Encodes one 360-degree turn into 47-byte STL-27L frames; returns nullopt with `refusal` on invalid scan geometry.
    std::optional<std::vector<uint8_t>> encodeTurn(const gazebo_sim_link::LidarScanMsg &scan, int64_t last_beam_mono_ns,
                                                   GazeboStl27lTurnReport &report, std::string &refusal);

    /// CRC8 poly 0x4D, init 0x00, MSB-first over the first 46 bytes of an STL-27L frame.
    static uint8_t crc8(const uint8_t *bytes, std::size_t count);

private:
    struct Point
    {
        double   device_deg  = 0.0;  ///< clockwise in [0, 360)
        uint16_t distance_mm = 0;
        uint8_t  intensity   = 0;
        int64_t  mono_ns     = 0;
    };

    bool appendFrame(const Point *points, uint16_t speed_deg_s, std::vector<uint8_t> &out) const;

    bool                opened_          = false;
    bool                prev_fixed_grid_ = false;
    double              prev_step_deg_   = 0.0;
    std::vector<double> placeholder_deg_;
};

}  // namespace agent_drive::gazebo_sim
