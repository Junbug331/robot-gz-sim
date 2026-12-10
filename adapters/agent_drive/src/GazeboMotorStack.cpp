#include "gazebo_sim/GazeboMotorStack.h"

#include "gazebo_sim/GazeboActuator.h"

#include <spdlog/spdlog.h>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace agent_drive::gazebo_sim
{

bool motorFileSelectsGazebo(const YAML::Node &motor_yaml)
{
    return motor_yaml.IsMap() && motor_yaml["gazebo"].IsDefined();
}

std::string gazeboMotorConfigRefusal(const YAML::Node &motor_yaml, const std::string &motor_type)
{
    try
    {
        (void)wheelEndpointsFromYaml(motor_yaml);
        double gear_ratio = 1.0;
        if (motor_yaml["gear_ratio"])
        {
            gear_ratio = motor_yaml["gear_ratio"].as<double>();
            if (!std::isfinite(gear_ratio) || !(gear_ratio > 0.0))
                throw std::runtime_error("gear_ratio must be a positive finite number");
        }
        if (!motor_type.empty())
        {
            (void)driveLawFromYaml(motor_type, motor_yaml, gear_ratio);
        }
        else if (motor_yaml["motor_type"] && motor_yaml["motor_type"].IsScalar())
        {
            (void)driveLawFromYaml(motor_yaml["motor_type"].as<std::string>(), motor_yaml, gear_ratio);
        }
        else if (motor_yaml["moons"].IsDefined())
        {
            (void)driveLawFromYaml("moons_can", motor_yaml, gear_ratio);
        }
        else if (motor_yaml["leadshine"].IsDefined())
        {
            (void)driveLawFromYaml("leadshine", motor_yaml, gear_ratio);
        }
        else if (motor_yaml["vesc"].IsDefined())
        {
            (void)driveLawFromYaml("vesc_can", motor_yaml, gear_ratio);
        }
        else
        {
            (void)driveLawFromYaml("", motor_yaml, gear_ratio);
        }
        return {};
    }
    catch (const YAML::Exception &error)
    {
        return std::string("Gazebo Sim motor configuration: ") + error.what();
    }
    catch (const std::runtime_error &error)
    {
        return std::string("Gazebo Sim motor configuration: ") + error.what();
    }
}

GazeboMotorStack::GazeboMotorStack(GazeboWheelEndpoints endpoints, std::optional<GazeboDriveRamp> drive_ramp,
                                   GazeboDriveLaw law, bool invert_right, bool invert_left)
    : law_(std::move(law)), link_(std::make_unique<GazeboWheelLink>(std::move(endpoints), std::move(drive_ramp)))
{
    left  = std::make_unique<GazeboActuator>(*link_, gazebo_sim_link::WheelSide::Left, invert_left, law_);
    right = std::make_unique<GazeboActuator>(*link_, gazebo_sim_link::WheelSide::Right, invert_right, law_);
}

GazeboMotorStack::~GazeboMotorStack()
{
    left.reset();
    right.reset();
    if (connected_)
    {
        link_->sendDisable();
        spdlog::info("[MotorDrive] vendor=gazebo stack released: zero disable sent to {}",
                     link_->endpoints().command_endpoint);
    }
    link_.reset();
}

bool GazeboMotorStack::connect()
{
    if (connected_) return true;
    connected_ = link_->connect(kConnectTimeout);
    return connected_;
}

std::unique_ptr<::motor::MotorStack> buildGazeboMotorStack(const std::string &motor_type, const YAML::Node &motor_yaml,
                                                           double gear_ratio, bool invert_right, bool invert_left)
{
    try
    {
        GazeboWheelEndpoints endpoints = wheelEndpointsFromYaml(motor_yaml);
        GazeboDriveLaw       law       = driveLawFromYaml(motor_type, motor_yaml, gear_ratio);
        spdlog::info(
            "[MotorDrive] vendor=gazebo stack built for motor_type {}: state {} command {} watchdog_ms={} "
            "invert_left={} invert_right={}; CAN keys skipped",
            motor_type, endpoints.state_endpoint, endpoints.command_endpoint, endpoints.watchdog_ms, invert_left,
            invert_right);
        std::string                    why_none;
        std::optional<GazeboDriveRamp> drive_ramp = wheelDriveRampFromYaml(motor_type, motor_yaml, gear_ratio, why_none);
        if (drive_ramp)
            spdlog::info("[MotorDrive] vendor=gazebo drive ramp carried in GZ_WHEEL_CMD: accel={:.4f} decel={:.4f} "
                         "rad/s^2 ({})",
                         drive_ramp->accel_rad_s2, drive_ramp->decel_rad_s2, drive_ramp->source);
        else
            spdlog::warn("[MotorDrive] vendor=gazebo no drive ramp computed ({}): accel/decel sent as 0 (drive default)",
                         why_none);
        spdlog::info("[MotorDrive] vendor=gazebo drive law of {}: {}", motor_type, law.describe());
        return std::make_unique<GazeboMotorStack>(std::move(endpoints), std::move(drive_ramp), std::move(law),
                                                  invert_right, invert_left);
    }
    catch (const std::exception &error)
    {
        spdlog::error("[MotorDrive] vendor=gazebo stack refused for motor_type {}: {}", motor_type, error.what());
        throw;
    }
}

}  // namespace agent_drive::gazebo_sim
