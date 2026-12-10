#pragma once

// GZS1 wheel link shared by both GazeboActuator wheels: subscribes to GZ_WHEEL_STATE and sends
// GZ_WHEEL_CMD (carrying both wheel velocity targets, enable, ramp limits, and watchdog_ms).

#include "gazebo_sim/GazeboDriveLaw.h"
#include "gazebo_sim/GazeboSimLinkReceiver.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <yaml-cpp/yaml.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace agent_drive::gazebo_sim
{

struct GazeboWheelEndpoints
{
    std::string state_endpoint;
    std::string command_endpoint;
    uint32_t    watchdog_ms = 250;
};

/// Reads the motor file's gazebo: block; throws yaml_read::ConfigError on missing or malformed keys.
GazeboWheelEndpoints wheelEndpointsFromYaml(const YAML::Node &motor_yaml);

struct GazeboWheelStateSample
{
    gazebo_sim_link::WheelStateMsg        state;
    uint32_t                              seq = 0;
    std::chrono::steady_clock::time_point stamp{};
    std::chrono::steady_clock::time_point arrival{};
};

class GazeboWheelLink
{
public:
    GazeboWheelLink(GazeboWheelEndpoints endpoints, std::optional<GazeboDriveRamp> drive_ramp);
    ~GazeboWheelLink();
    GazeboWheelLink(const GazeboWheelLink &)            = delete;
    GazeboWheelLink &operator=(const GazeboWheelLink &) = delete;

    bool connect(std::chrono::milliseconds timeout);
    void close();

    std::optional<GazeboWheelStateSample> newest() const;

    bool commandVelocity(gazebo_sim_link::WheelSide side, double velocity_radps);
    bool requestEnable(gazebo_sim_link::WheelSide side, bool enabled);
    bool awaitDriveEnable(bool enabled, std::chrono::steady_clock::time_point sent_after,
                          std::chrono::milliseconds timeout);
    void sendDisable();

    const GazeboWheelEndpoints &endpoints() const { return endpoints_; }

private:
    bool sendLocked();
    void onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival);

    const GazeboWheelEndpoints           endpoints_;
    const std::optional<GazeboDriveRamp> drive_ramp_;
    GazeboSimLinkReceiver                state_in_;
    gazebo_sim_link::CommandSender       command_out_;
    gazebo_sim_link::RefusalCount        refused_;
    gazebo_sim_link::RefusalCount        clamped_;

    mutable std::mutex                    state_mutex_;
    std::condition_variable               state_arrived_;
    bool                                  closed_ = false;
    std::optional<GazeboWheelStateSample> newest_;

    mutable std::mutex      command_mutex_;
    std::array<double, 2>   target_radps_{0.0, 0.0};
    uint32_t                command_seq_      = 0;
    bool                    wire_enabled_     = false;
    bool                    last_send_failed_ = false;
};

}  // namespace agent_drive::gazebo_sim
