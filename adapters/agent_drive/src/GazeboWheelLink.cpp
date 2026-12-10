#include "gazebo_sim/GazeboWheelLink.h"

#include <spdlog/spdlog.h>
#include <yaml_read/yaml_read.h>

#include <algorithm>
#include <utility>

namespace agent_drive::gazebo_sim
{

namespace
{

std::string endpointFrom(const yaml_read::Section &key)
{
    const std::string endpoint = key.require<std::string>();
    if (endpoint.rfind("tcp://", 0) != 0 && endpoint.rfind("ipc://", 0) != 0)
        key.refuse("is not a ZeroMQ tcp:// or ipc:// endpoint");
    return endpoint;
}

std::size_t indexOf(gazebo_sim_link::WheelSide side) { return static_cast<std::size_t>(side); }

double msBetween(std::chrono::steady_clock::time_point from, std::chrono::steady_clock::time_point to)
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

}  // namespace

GazeboWheelEndpoints wheelEndpointsFromYaml(const YAML::Node &motor_yaml)
{
    const yaml_read::Section gazebo = yaml_read::Section(motor_yaml)["gazebo"];
    if (!gazebo.isMap()) gazebo.refuse("is not a mapping of state_endpoint and command_endpoint");
    GazeboWheelEndpoints endpoints;
    endpoints.state_endpoint   = endpointFrom(gazebo["state_endpoint"]);
    endpoints.command_endpoint = endpointFrom(gazebo["command_endpoint"]);
    const auto watchdog        = gazebo["watchdog_ms"].read<uint32_t>();
    if (watchdog.status == yaml_read::ReadStatus::Malformed)
        gazebo["watchdog_ms"].refuse("must be an unsigned integer number of milliseconds");
    if (watchdog.ok()) endpoints.watchdog_ms = watchdog.value;
    return endpoints;
}

GazeboWheelLink::GazeboWheelLink(GazeboWheelEndpoints endpoints, std::optional<GazeboDriveRamp> drive_ramp)
    : endpoints_(std::move(endpoints)),
      drive_ramp_(std::move(drive_ramp)),
      state_in_(endpoints_.state_endpoint),
      command_out_(endpoints_.command_endpoint)
{}

GazeboWheelLink::~GazeboWheelLink() { close(); }

void GazeboWheelLink::close()
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        closed_ = true;
    }
    state_arrived_.notify_all();
    state_in_.close();
    command_out_.close();
}

bool GazeboWheelLink::connect(std::chrono::milliseconds timeout)
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        closed_ = false;
    }
    std::string reason;
    if (!state_in_.open(reason))
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel state stream {} refused by ZeroMQ: {}",
                      endpoints_.state_endpoint, reason);
        return false;
    }
    if (!command_out_.open(reason))
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel command channel {} refused by ZeroMQ: {}",
                      endpoints_.command_endpoint, reason);
        return false;
    }
    if (!state_in_.isRunning())
        state_in_.start(
            [this](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival) {
                onFrame(bytes, size, arrival);
            },
            gazebo_sim_link::Delivery::NewestPerPass,
            [this](const std::string &failure) {
                spdlog::error("[MotorDrive] vendor=gazebo wheel state reading on {} ended: {}",
                              endpoints_.state_endpoint, failure);
            });
    spdlog::info("[MotorDrive] vendor=gazebo wheel link: state {} command {} watchdog_ms={}; waiting up to {} ms for "
                 "GZ_WHEEL_STATE",
                 endpoints_.state_endpoint, endpoints_.command_endpoint, endpoints_.watchdog_ms, timeout.count());

    const auto                   started = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(state_mutex_);
    if (!state_arrived_.wait_for(lock, timeout, [this] { return closed_ || newest_.has_value(); }) || closed_ ||
        !newest_)
    {
        spdlog::error("[MotorDrive] vendor=gazebo no GZ_WHEEL_STATE on {} within {} ms: simulated drives do not answer",
                      endpoints_.state_endpoint, timeout.count());
        return false;
    }
    const gazebo_sim_link::WheelStateMsg &s = newest_->state;
    spdlog::info(
        "[MotorDrive] vendor=gazebo first GZ_WHEEL_STATE after {:.0f} ms: left pos={:.4f} rad vel={:.4f} rad/s, right "
        "pos={:.4f} rad vel={:.4f} rad/s, enabled={} fault=0x{:X} bus={:.2f} V",
        msBetween(started, newest_->arrival), s.left_pos_rad, s.left_vel_rad_s, s.right_pos_rad, s.right_vel_rad_s,
        s.enabled, s.fault_mask, s.bus_voltage_v);
    lock.unlock();

    const auto remaining =
        std::chrono::duration_cast<std::chrono::milliseconds>(started + timeout - std::chrono::steady_clock::now());
    if (!command_out_.waitConnected(std::max(remaining, std::chrono::milliseconds(0))))
    {
        spdlog::error("[MotorDrive] vendor=gazebo GZ_WHEEL_CMD channel {} not connected within {} ms",
                      endpoints_.command_endpoint, timeout.count());
        return false;
    }
    return true;
}

std::optional<GazeboWheelStateSample> GazeboWheelLink::newest() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return newest_;
}

bool GazeboWheelLink::commandVelocity(gazebo_sim_link::WheelSide side, double velocity_radps)
{
    std::lock_guard<std::mutex> lock(command_mutex_);
    target_radps_[indexOf(side)] = velocity_radps;
    return sendLocked();
}

bool GazeboWheelLink::requestEnable(gazebo_sim_link::WheelSide side, bool enabled)
{
    std::lock_guard<std::mutex> lock(command_mutex_);
    target_radps_[indexOf(side)] = 0.0;
    if (enabled != wire_enabled_)
        spdlog::info("[MotorDrive] vendor=gazebo drive enable={} on wire ({} wheel {})", enabled,
                     side == gazebo_sim_link::WheelSide::Left ? "left" : "right",
                     enabled ? "activate" : "deactivate");
    wire_enabled_ = enabled;
    return sendLocked();
}

bool GazeboWheelLink::awaitDriveEnable(bool enabled, std::chrono::steady_clock::time_point sent_after,
                                       std::chrono::milliseconds timeout)
{
    std::unique_lock<std::mutex> lock(state_mutex_);
    const bool                   confirmed = state_arrived_.wait_for(lock, timeout, [&] {
        return closed_ || (newest_ && newest_->arrival > sent_after && newest_->state.enabled == enabled);
    });
    if (!confirmed || closed_)
    {
        spdlog::error("[MotorDrive] vendor=gazebo drives enable={} not confirmed by GZ_WHEEL_STATE within {} ms "
                      "(newest enabled={}, {:.0f} ms old)",
                      enabled, timeout.count(), newest_ ? newest_->state.enabled : false,
                      newest_ ? msBetween(newest_->arrival, std::chrono::steady_clock::now()) : -1.0);
        return false;
    }
    return true;
}

void GazeboWheelLink::sendDisable()
{
    std::lock_guard<std::mutex> lock(command_mutex_);
    target_radps_ = {0.0, 0.0};
    wire_enabled_ = false;
    sendLocked();
}

bool GazeboWheelLink::sendLocked()
{
    gazebo_sim_link::WheelCmdMsg command;
    command.enable         = wire_enabled_;
    command.left_vel_rad_s = target_radps_[0];
    command.right_vel_rad_s = target_radps_[1];
    if (drive_ramp_)
    {
        command.accel_limit_rad_s2 = drive_ramp_->accel_rad_s2;
        command.decel_limit_rad_s2 = drive_ramp_->decel_rad_s2;
    }
    command.watchdog_ms = endpoints_.watchdog_ms;

    const gazebo_sim_link::FrameOrigin origin{0, ++command_seq_,
                                              gazebo_sim_link::monotonicNsFromSteady(std::chrono::steady_clock::now())};
    const gazebo_sim_link::SendResult  sent   = command_out_.send(gazebo_sim_link::encodeFrame(origin, command));
    const bool                         failed = sent != gazebo_sim_link::SendResult::Sent;
    if (failed && !last_send_failed_)
        spdlog::warn("[MotorDrive] vendor=gazebo GZ_WHEEL_CMD seq={} not delivered: {}", command_seq_,
                     command_out_.lastError());
    else if (!failed && last_send_failed_)
        spdlog::info("[MotorDrive] vendor=gazebo GZ_WHEEL_CMD delivered again from seq={} to {}", command_seq_,
                     endpoints_.command_endpoint);
    last_send_failed_ = failed;
    return !failed;
}

void GazeboWheelLink::onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival)
{
    std::string refusal;
    const auto  decoded = gazebo_sim_link::decodeWheelState(bytes, size, refusal);
    if (!decoded)
    {
        if (refused_.note())
            spdlog::warn("[MotorDrive] vendor=gazebo wheel state frame dropped: {} (dropped so far: {})", refusal,
                         refused_.total());
        return;
    }
    auto stamp = gazebo_sim_link::steadyFromMonotonicNs(decoded->header.stamp_mono_ns);
    if (stamp > arrival)
    {
        if (clamped_.note())
            spdlog::warn("[MotorDrive] vendor=gazebo wheel state seq={} stamp is {} us after arrival; clamped to "
                         "arrival (so far: {})",
                         decoded->header.seq,
                         std::chrono::duration_cast<std::chrono::microseconds>(stamp - arrival).count(),
                         clamped_.total());
        stamp = arrival;
    }
    GazeboWheelStateSample sample;
    sample.state   = decoded->payload;
    sample.seq     = decoded->header.seq;
    sample.stamp   = stamp;
    sample.arrival = arrival;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        newest_ = sample;
    }
    state_arrived_.notify_all();
}

}  // namespace agent_drive::gazebo_sim
