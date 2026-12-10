#pragma once

// Bridges one GZS1 ZeroMQ stream (GZ_LIDAR_SCAN or GZ_IMU_SAMPLE) into a real device wire protocol
// (LDROBOT STL-27L or WT901) written to a PTY symlink so agent_drive's real drivers read it unchanged.
// Logs under device-class tags [LiDAR-GazeboSerial] / [IMU-GazeboSerial] matching keyword log sinks.

#include "gazebo_sim/GazeboSerialPtyEndpoint.h"
#include "gazebo_sim/GazeboSimLinkReceiver.h"
#include "gazebo_sim/GazeboStl27lWireEncoder.h"

#include <spdlog/spdlog.h>

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{

enum class GazeboSerialProtocol
{
    Stl27l,  ///< LDROBOT STL-27L LiDAR fed by GZ_LIDAR_SCAN
    Wt901,   ///< WT901 IMU fed by GZ_IMU_SAMPLE
};

const char *serialProtocolName(GazeboSerialProtocol protocol);

/// Emits one log line under [LiDAR-GazeboSerial] (stl27l) or [IMU-GazeboSerial] (wt901).
void saySerial(GazeboSerialProtocol protocol, spdlog::level::level_enum level, const std::string &text);

struct GazeboSerialDeviceSpec
{
    GazeboSerialProtocol protocol = GazeboSerialProtocol::Stl27l;
    std::string          feed_endpoint;  ///< GZS1 PUB stream, tcp://host:port
    std::string          link_path;      ///< Symlink directly under link_root
    std::string          link_root;      ///< Per-run folder ending in '/'
    std::string          name;           ///< Basename of link_path for log messages
};

/// Parses "<stl27l|wt901>,<tcp://...>,<link path>"; returns nullopt with `refusal` on error.
std::optional<GazeboSerialDeviceSpec> parseSerialDeviceSpec(const std::string &text, std::string &refusal);

class GazeboSerialDeviceBridge
{
public:
    static constexpr std::chrono::seconds kHealthPeriod{10};

    explicit GazeboSerialDeviceBridge(GazeboSerialDeviceSpec spec);
    ~GazeboSerialDeviceBridge();

    bool start(std::string &reason);
    void stop();
    void serviceReader();
    void logHealthIfDue(std::chrono::steady_clock::time_point now);
    void say(spdlog::level::level_enum level, const std::string &text) const;

    const GazeboSerialDeviceSpec &spec() const { return spec_; }
    const std::string            &slavePath() const { return pty_.slavePath(); }

private:
    struct Window
    {
        uint64_t frames              = 0;
        uint64_t bytes_written       = 0;
        uint64_t bytes_dropped       = 0;
        uint64_t refused             = 0;
        uint64_t placeholders        = 0;
        uint64_t placeholder_returns = 0;
        uint64_t late_arrivals       = 0;
        double   arrival_gap_max_ms  = 0.0;
        double   delay_sum_ms        = 0.0;
        double   delay_max_ms        = 0.0;
    };

    void onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival);
    bool encode(const uint8_t *bytes, std::size_t size, std::vector<uint8_t> &out, int64_t &stamp_mono_ns,
                double &period_s);
    void deliver(const std::vector<uint8_t> &out, int64_t stamp_mono_ns, double period_s,
                 std::chrono::steady_clock::time_point arrival);

    const GazeboSerialDeviceSpec                         spec_;
    GazeboSerialPtyEndpoint                              pty_;
    GazeboSimLinkReceiver                                feed_;
    GazeboStl27lWireEncoder                              stl27l_;
    gazebo_sim_link::RefusalCount                        refusals_;
    gazebo_sim_link::RefusalCount                        placeholder_warnings_;
    gazebo_sim_link::RefusalCount                        drop_warnings_;
    std::optional<std::chrono::steady_clock::time_point> last_arrival_;
    uint64_t                                             total_frames_ = 0;
    std::mutex                                           mutex_;
    Window                                               window_;
    std::chrono::steady_clock::time_point                window_start_{};
    uint64_t                                             reader_bytes_ = 0;
};

}  // namespace agent_drive::gazebo_sim
