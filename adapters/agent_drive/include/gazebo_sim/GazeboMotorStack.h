#pragma once

// Optional wheel stack selected by the motor file's gazebo: block while motor_type stays the rig's.
// Opens no CAN interface and skips CAN config keys; permitted only for the generic diff-drive rig or
// a physical robot with an explicit INTENDED FIDELITY.md row.

#include "gazebo_sim/GazeboDriveLaw.h"
#include "gazebo_sim/GazeboWheelLink.h"
#include "motor_factory/motor_stack.hpp"

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>

namespace agent_drive::gazebo_sim
{

/// True when `motor_yaml` defines a `gazebo:` key (valid or malformed — never falls through to CAN).
bool motorFileSelectsGazebo(const YAML::Node &motor_yaml);

/// Human-readable refusal when `motor_yaml`'s `gazebo:` block cannot build GazeboMotorStack for `motor_type`
/// (falling back to `motor_yaml`'s own type/vendor block when `motor_type` is empty); empty when valid.
std::string gazeboMotorConfigRefusal(const YAML::Node &motor_yaml, const std::string &motor_type = {});

class GazeboMotorStack final : public ::motor::MotorStack
{
public:
    static constexpr std::chrono::milliseconds kConnectTimeout{2000};

    GazeboMotorStack(GazeboWheelEndpoints endpoints, std::optional<GazeboDriveRamp> drive_ramp, GazeboDriveLaw law,
                     bool invert_right, bool invert_left);
    ~GazeboMotorStack() override;

    bool connect() override;

private:
    GazeboDriveLaw                   law_;
    std::unique_ptr<GazeboWheelLink> link_;
    bool                             connected_ = false;
};

/// StackFactory entry for motor files carrying a gazebo: block.
std::unique_ptr<::motor::MotorStack> buildGazeboMotorStack(const std::string &motor_type, const YAML::Node &motor_yaml,
                                                           double gear_ratio, bool invert_right, bool invert_left);

}  // namespace agent_drive::gazebo_sim
