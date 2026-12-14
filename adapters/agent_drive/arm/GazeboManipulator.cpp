#include "gazebo_sim/arm/GazeboManipulator.h"

#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_link/GazeboSimLinkSockets.h"
#include "number_parse/number_parse.h"
#include "robot_manipulator/kinematics.h"

#include <spdlog/spdlog.h>
#include <thread_signal_stack/thread_signal_stack.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string_view>
#include <thread>
#include <utility>

namespace robot_manipulator
{
namespace
{

constexpr int                       kDefaultArmStatePort = 26582;
constexpr std::chrono::milliseconds kStateStaleTimeout{500};
constexpr std::chrono::milliseconds kEnableConfirmTimeout{1000};
constexpr std::chrono::milliseconds kRxPollSlice{20};

bool parsePort(std::string_view text, int &port_out, std::string &why)
{
    // Command port is state_port + 1, so state_port must fit in [1, 65534].
    const auto parsed = agent_drive::parse::parseNumber<int>(text, {1, 65534});
    if (!parsed.ok())
    {
        why = parsed.describe("port", text);
        return false;
    }
    port_out = *parsed.value();
    return true;
}

bool applySoftLimitsOption(const std::string &spec, RobotModel &model, std::string &why)
{
    std::vector<std::pair<double, double>> pairs;
    std::istringstream                     in(spec);
    double                                 lo    = 0.0;
    double                                 hi    = 0.0;
    char                                   colon = 0;
    char                                   comma = 0;
    while (in >> lo >> colon >> hi && colon == ':' && std::isfinite(lo) && std::isfinite(hi) && lo < hi)
    {
        pairs.emplace_back(lo, hi);
        if (!(in >> comma) || comma != ',') break;
    }
    if (pairs.size() != model.dof() || !in.eof())
    {
        why = "soft_limits_deg needs one lo:hi pair (deg) per joint, " + std::to_string(model.dof()) + " in all";
        return false;
    }
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        const double next_lo = std::max(model.joints[i].lower, deg2rad(pairs[i].first));
        const double next_hi = std::min(model.joints[i].upper, deg2rad(pairs[i].second));
        if (!(next_lo < next_hi))
        {
            why = "soft_limits_deg for " + model.joints[i].name + " leaves an empty range inside catalog limits";
            return false;
        }
        model.joints[i].lower = next_lo;
        model.joints[i].upper = next_hi;
    }
    return true;
}

bool parseToolFrameOption(const std::string &spec, Pose &out, std::string &why)
{
    double             vals[6]{};
    std::istringstream in(spec);
    for (int i = 0; i < 6; ++i)
    {
        if (!(in >> vals[i]) || !std::isfinite(vals[i]))
        {
            why = "tool_frame_mm_deg needs 6 finite comma-separated numbers: x,y,z (mm), rx,ry,rz (deg)";
            return false;
        }
        if (i < 5)
        {
            char comma = 0;
            if (!(in >> comma) || comma != ',')
            {
                why = "tool_frame_mm_deg needs 6 finite comma-separated numbers: x,y,z (mm), rx,ry,rz (deg)";
                return false;
            }
        }
    }
    char extra = 0;
    if (in >> extra)
    {
        why = "tool_frame_mm_deg has unexpected trailing tokens";
        return false;
    }
    out.p = {vals[0] / 1000.0, vals[1] / 1000.0, vals[2] / 1000.0};
    out.q = quatFromRpy(deg2rad(vals[3]), deg2rad(vals[4]), deg2rad(vals[5]));
    return true;
}

bool finitePose(const Pose &p)
{
    return std::isfinite(p.p.x) && std::isfinite(p.p.y) && std::isfinite(p.p.z) && std::isfinite(p.q.w) &&
           std::isfinite(p.q.x) && std::isfinite(p.q.y) && std::isfinite(p.q.z);
}

}  // namespace

bool parseGazeboArmEndpoints(const std::string &address, std::string &state_endpoint, std::string &cmd_endpoint,
                             std::string &why)
{
    std::string raw = address.empty() ? ("127.0.0.1:" + std::to_string(kDefaultArmStatePort)) : address;
    if (raw.rfind("tcp://", 0) == 0) raw = raw.substr(6);

    std::string host;
    int         port = kDefaultArmStatePort;

    if (!raw.empty() && raw.front() == '[')
    {
        const std::size_t close = raw.find(']');
        if (close == std::string::npos)
        {
            why = "malformed IPv6 address '" + address + "'";
            return false;
        }
        host = raw.substr(1, close - 1);
        if (close + 1 < raw.size())
        {
            if (raw[close + 1] != ':')
            {
                why = "invalid port in address '" + address + "'";
                return false;
            }
            std::string port_why;
            if (!parsePort(std::string_view(raw).substr(close + 2), port, port_why))
            {
                why = "invalid port in address '" + address + "': " + port_why;
                return false;
            }
        }
    }
    else if (raw == "::1")
    {
        host = "::1";
    }
    else
    {
        const std::size_t colon = raw.rfind(':');
        if (colon != std::string::npos)
        {
            host = raw.substr(0, colon);
            std::string port_why;
            if (!parsePort(std::string_view(raw).substr(colon + 1), port, port_why))
            {
                why = "invalid port in address '" + address + "': " + port_why;
                return false;
            }
        }
        else
        {
            host = raw;
        }
    }

    // Strict loopback-only allowlist: refuses localhost, 0.0.0.0, LAN IPs, and hostnames.
    if (host != "127.0.0.1" && host != "::1")
    {
        why = "Gazebo manipulator driver accepts loopback addresses 127.0.0.1 or ::1 only (refused '" + address + "')";
        return false;
    }

    const std::string formatted = (host == "::1") ? "[::1]" : host;
    state_endpoint              = "tcp://" + formatted + ":" + std::to_string(port);
    cmd_endpoint                = "tcp://" + formatted + ":" + std::to_string(port + 1);
    return true;
}

GazeboManipulator::GazeboManipulator()
{
    if (const RobotModel *m = findModel("fr5")) model_ = *m;
}

GazeboManipulator::~GazeboManipulator() { disconnect(); }

DriverInfo GazeboManipulator::driverInfo() const
{
    DriverInfo info;
    info.id              = "gazebo";
    info.vendor          = "Gazebo Harmonic";
    info.description     = "Physics manipulator in Gazebo Harmonic over GZS1 loopback ZMQ";
    info.transport       = "ZMQ GZS1 loopback (state 26582, cmd 26583)";
    info.default_address = "127.0.0.1:26582";
    info.default_model   = "fr5";
    info.models          = {"fr5"};
    info.maturity =
        "Gazebo physics simulation (move_joints, stop, enable, set_mode, clear_fault, speed_scale, digital_io, "
        "live_tool_frame, soft_limits_deg, protective/e-stop status)";
    info.motion_proof = MotionProof::Simulation;
    return info;
}

Capabilities GazeboManipulator::capabilities() const
{
    Capabilities c;
    c.move_joints     = true;
    c.stop            = true;
    c.enable          = true;
    c.set_mode        = true;
    c.clear_fault     = true;
    c.speed_scale     = true;
    c.controller_fk   = true;
    c.controller_ik   = true;
    c.digital_io      = true;
    c.live_tool_frame = true;
    c.simulated       = true;
    return c;
}

RobotModel GazeboManipulator::model() const
{
    std::lock_guard<std::mutex> lk(mtx_);
    return model_;
}

ControllerInfo GazeboManipulator::controllerInfo() const
{
    std::lock_guard<std::mutex> lk(mtx_);
    ControllerInfo              info;
    info.model    = model_.id;
    info.software = "Gazebo Harmonic Gzs1ArmPlugin (GZS1 v1)";
    return info;
}

void GazeboManipulator::waitSlice(std::chrono::milliseconds d) const
{
    std::function<void(std::chrono::nanoseconds)> wait;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        wait = wait_;
    }
    if (wait)
        wait(d);
    else
        wallWait(d);
}

Result GazeboManipulator::connect(const ConnectParams &p)
{
    disconnect();

    std::string state_ep;
    std::string cmd_ep;
    std::string why;
    if (!parseGazeboArmEndpoints(p.address, state_ep, cmd_ep, why))
    {
        spdlog::warn("[Tools/robot_manipulator] driver=gazebo connect refused: {}", why);
        return Result::error(ErrorCode::InvalidArgument, why);
    }

    const std::string want_model = p.model.empty() ? "fr5" : p.model;
    const RobotModel *found      = findModel(want_model);
    if (!found)
    {
        return Result::error(ErrorCode::InvalidArgument, "unknown manipulator model '" + want_model + "'");
    }
    RobotModel configured_model = *found;
    if (const auto it = p.options.find("soft_limits_deg"); it != p.options.end() && !it->second.empty())
    {
        if (!applySoftLimitsOption(it->second, configured_model, why))
            return Result::error(ErrorCode::InvalidArgument, why);
    }
    Pose tool_frame{};
    if (const auto it = p.options.find("tool_frame_mm_deg"); it != p.options.end() && !it->second.empty())
    {
        if (!parseToolFrameOption(it->second, tool_frame, why))
            return Result::error(ErrorCode::InvalidArgument, why);
        configured_model.flange = mat4Mul(configured_model.flange, poseToMat4(tool_frame));
    }

    auto sub = std::make_unique<gazebo_sim_link::FrameSubscriber>(state_ep);
    auto cmd = std::make_unique<gazebo_sim_link::CommandSender>(cmd_ep);
    if (!sub->open(why))
    {
        return Result::error(ErrorCode::CommError, "failed to open Gazebo arm state socket: " + why);
    }
    if (!cmd->open(why))
    {
        sub->close();
        return Result::error(ErrorCode::CommError, "failed to open Gazebo arm command socket: " + why);
    }

    {
        std::lock_guard<std::mutex> lk(mtx_);
        model_       = configured_model;
        tool_frame_  = tool_frame;
        wait_        = p.wait;
        sub_         = std::move(sub);
        cmd_         = std::move(cmd);
        speed_scale_ = 1.0;
        connected_   = false;
    }
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        has_state_             = false;
        last_status_bits_      = 0;
        last_digital_in_bits_  = 0;
        last_digital_out_bits_ = 0;
        last_model_id_.clear();
        last_q_.clear();
        last_qd_.clear();
    }

    stop_rx_.store(false);
    rx_thread_ = std::thread([this] {
        const agent_drive::ThreadSignalStack signal_stack;
        rxLoop();
    });

    const double clamped_s = std::clamp(std::isfinite(p.timeout_s) ? p.timeout_s : 3.0, 0.1, 10.0);
    const auto   deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(std::llround(clamped_s * 1000.0)));
    const auto wait_fn = p.wait ? p.wait : wallWait;

    bool got_first = false;
    while (std::chrono::steady_clock::now() < deadline)
    {
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            if (has_state_ && last_q_.size() == configured_model.dof())
            {
                got_first = true;
                break;
            }
        }
        wait_fn(std::chrono::milliseconds(10));
    }

    if (!got_first)
    {
        disconnect();
        return Result::error(ErrorCode::Timeout,
                             "no GZ_ARM_STATE received from Gazebo on " + state_ep + " within timeout");
    }

    {
        std::lock_guard<std::mutex> lk(mtx_);
        connected_ = true;
    }
    spdlog::info("[Tools/robot_manipulator] driver=gazebo connected model={} state={} cmd={}", configured_model.id,
                 state_ep, cmd_ep);
    return Result::success();
}

void GazeboManipulator::disconnect()
{
    bool should_stop = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (connected_ && cmd_)
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            should_stop = has_state_ && (last_status_bits_ & gazebo_sim_link::kArmStatusMoving) != 0u;
        }
    }
    if (should_stop)
    {
        (void)sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::Stop), 0.0, {});
    }

    stop_rx_.store(true);
    if (rx_thread_.joinable()) rx_thread_.join();

    std::lock_guard<std::mutex> lk(mtx_);
    connected_ = false;
    if (cmd_)
    {
        cmd_->close();
        cmd_.reset();
    }
    if (sub_)
    {
        sub_->close();
        sub_.reset();
    }
}

bool GazeboManipulator::connected() const
{
    std::lock_guard<std::mutex> lk(mtx_);
    return connected_;
}

void GazeboManipulator::rxLoop()
{
    gazebo_sim_link::RefusalCount decode_refusals;
    while (!stop_rx_.load())
    {
        std::string failure;
        if (!sub_) break;
        sub_->receivePass(
            kRxPollSlice, gazebo_sim_link::Delivery::NewestPerPass,
            [this, &decode_refusals](const uint8_t *bytes, std::size_t size,
                                     std::chrono::steady_clock::time_point arrival) {
                std::string refusal;
                const auto  decoded = gazebo_sim_link::decodeArmState(bytes, size, refusal);
                if (!decoded)
                {
                    if (decode_refusals.note())
                        spdlog::warn("[Tools/robot_manipulator] driver=gazebo refused GZ_ARM_STATE: {} (total={})",
                                     refusal, decode_refusals.total());
                    return;
                }
                std::lock_guard<std::mutex> slk(state_mtx_);
                has_state_             = true;
                last_state_arrival_    = arrival;
                last_status_bits_      = decoded->payload.status_bits;
                last_digital_in_bits_  = decoded->payload.digital_in_bits;
                last_digital_out_bits_ = decoded->payload.digital_out_bits;
                last_model_id_         = decoded->payload.model_id;
                last_q_                = decoded->payload.pos_rad;
                last_qd_               = decoded->payload.vel_rad_s;
            },
            stop_rx_, failure);
    }
}

Result GazeboManipulator::readState(State &out)
{
    RobotModel m;
    Pose       tool_frame{};
    double     scale = 1.0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        m          = model_;
        tool_frame = tool_frame_;
        scale      = speed_scale_;
    }

    uint32_t                              bits       = 0;
    uint32_t                              di_bits    = 0;
    uint32_t                              do_bits    = 0;
    std::string                           ctrl_model;
    std::chrono::steady_clock::time_point arrival{};
    JointVector                           q;
    JointVector                           qd;
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (!has_state_) return Result::error(ErrorCode::CommError, "no Gazebo arm state received yet");
        arrival    = last_state_arrival_;
        bits       = last_status_bits_;
        di_bits    = last_digital_in_bits_;
        do_bits    = last_digital_out_bits_;
        ctrl_model = last_model_id_;
        q          = last_q_;
        qd         = last_qd_;
    }

    const auto age = std::chrono::steady_clock::now() - arrival;
    if (age > kStateStaleTimeout)
    {
        return Result::error(ErrorCode::CommError, "Gazebo arm state stream timed out (> 500 ms)");
    }
    if (q.size() != m.dof())
    {
        return Result::error(ErrorCode::CommError, "Gazebo arm joint count does not match model DOF");
    }

    const bool enabled         = (bits & gazebo_sim_link::kArmStatusEnabled) != 0u;
    const bool moving          = (bits & gazebo_sim_link::kArmStatusMoving) != 0u;
    const bool fault           = (bits & gazebo_sim_link::kArmStatusFault) != 0u;
    const bool manual          = (bits & gazebo_sim_link::kArmStatusManualMode) != 0u;
    const bool e_stop          = (bits & gazebo_sim_link::kArmStatusEStop) != 0u;
    const bool protective_stop = (bits & gazebo_sim_link::kArmStatusProtectiveStop) != 0u;

    out                           = State{};
    out.stamp                     = arrival;
    out.q                         = std::move(q);
    out.qd                        = std::move(qd);
    // Gazebo's JointVelocityCmd arm plugin does not report joint constraint torque; leave out.effort empty per manipulator.h.
    out.tcp                       = robot_manipulator::forwardKinematics(m, out.q);
    out.tcp_valid                 = true;
    out.tool_frame                = tool_frame;
    out.tool_frame_valid          = true;
    out.status.mode               = manual ? OperatingMode::Manual : OperatingMode::Automatic;
    out.status.e_stopped          = tri(e_stop);
    out.status.protective_stopped = tri(protective_stop);
    out.status.drives_powered     = tri(enabled);
    out.status.in_motion          = tri(moving);
    out.status.in_error           = tri(fault);
    out.status.motion_possible    = tri(enabled && !e_stop && !protective_stop && !fault);
    out.status.speed_scale        = scale;
    if (fault)
    {
        out.status.error_code = 1;
        out.status.error_text = "Gazebo arm fault latched (clear fault to recover)";
    }

    out.digital_in.reserve(16);
    out.digital_out.reserve(16);
    for (int i = 0; i < 16; ++i) out.digital_in.push_back(((di_bits >> i) & 1u) != 0u);
    for (int i = 0; i < 16; ++i) out.digital_out.push_back(((do_bits >> i) & 1u) != 0u);

    out.vendor.emplace_back("motion state", moving ? "running" : "stopped");
    out.vendor.emplace_back("mode", manual ? "manual" : "automatic");
    out.vendor.emplace_back("collision detected", protective_stop ? "yes" : "no");
    out.vendor.emplace_back("simulated", "yes");
    if (!ctrl_model.empty()) out.vendor.emplace_back("controller model", ctrl_model);
    return Result::success();
}

Result GazeboManipulator::sendArmCommand(uint32_t kind, double scalar, const JointVector &target_rad)
{
    std::lock_guard<std::mutex> lk(mtx_);
    if (!connected_ || !cmd_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");

    gazebo_sim_link::ArmCmdMsg msg;
    msg.kind       = static_cast<gazebo_sim_link::ArmCmdKind>(kind);
    msg.scalar     = scalar;
    msg.target_rad = target_rad;

    const int64_t now_ns = gazebo_sim_link::monotonicNsFromSteady(std::chrono::steady_clock::now());
    const auto    frame  = gazebo_sim_link::encodeFrame({0u, ++cmd_seq_, now_ns}, msg);

    cmd_->waitConnected(std::chrono::milliseconds(100));
    const auto rc = cmd_->send(frame);
    if (rc == gazebo_sim_link::SendResult::Sent) return Result::success();
    if (rc == gazebo_sim_link::SendResult::NotDelivered)
        return Result::error(ErrorCode::CommError, "Gazebo arm command peer not connected");
    return Result::error(ErrorCode::CommError, "Gazebo arm command send failed: " + cmd_->lastError());
}

Result GazeboManipulator::enable(bool on)
{
    if (!connected()) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");

    if (on)
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (has_state_ && (std::chrono::steady_clock::now() - last_state_arrival_) <= kStateStaleTimeout)
        {
            if ((last_status_bits_ & gazebo_sim_link::kArmStatusEStop) != 0u)
                return Result::error(ErrorCode::Rejected, "emergency stop is active — release it first");
            if ((last_status_bits_ & gazebo_sim_link::kArmStatusProtectiveStop) != 0u)
                return Result::error(ErrorCode::Rejected, "protective stop is active — clear fault first");
            if ((last_status_bits_ & gazebo_sim_link::kArmStatusFault) != 0u)
                return Result::error(ErrorCode::Rejected, "a fault is active — reset it first");
        }
    }

    const Result sent = sendArmCommand(
        static_cast<uint32_t>(on ? gazebo_sim_link::ArmCmdKind::Enable : gazebo_sim_link::ArmCmdKind::Disable), 0.0,
        {});
    if (!sent) return sent;

    const auto deadline = std::chrono::steady_clock::now() + kEnableConfirmTimeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            if (has_state_)
            {
                const bool is_on = (last_status_bits_ & gazebo_sim_link::kArmStatusEnabled) != 0u;
                if (is_on == on) return Result::success();
                if (on)
                {
                    if ((last_status_bits_ & gazebo_sim_link::kArmStatusEStop) != 0u)
                        return Result::error(ErrorCode::Rejected, "emergency stop is active — release it first");
                    if ((last_status_bits_ & gazebo_sim_link::kArmStatusProtectiveStop) != 0u)
                        return Result::error(ErrorCode::Rejected, "protective stop is active — clear fault first");
                    if ((last_status_bits_ & gazebo_sim_link::kArmStatusFault) != 0u)
                        return Result::error(ErrorCode::Rejected, "a fault is active — reset it first");
                }
            }
        }
        waitSlice(std::chrono::milliseconds(10));
    }
    return Result::error(ErrorCode::Timeout,
                         on ? "timed out waiting for Gazebo arm to enable" : "timed out waiting for Gazebo arm to disable");
}

Result GazeboManipulator::setMode(OperatingMode mode)
{
    if (!connected()) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
    if (mode == OperatingMode::Unknown)
        return Result::error(ErrorCode::InvalidArgument, "mode must be manual or automatic");

    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (has_state_ && (std::chrono::steady_clock::now() - last_state_arrival_) <= kStateStaleTimeout &&
            (last_status_bits_ & gazebo_sim_link::kArmStatusMoving) != 0u)
        {
            return Result::error(ErrorCode::Rejected, "cannot switch operating mode while arm is moving");
        }
    }

    const bool   want_manual = (mode == OperatingMode::Manual);
    const Result sent        = sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::SetMode),
                                              want_manual ? 1.0 : 0.0, {});
    if (!sent) return sent;

    const auto deadline = std::chrono::steady_clock::now() + kEnableConfirmTimeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            if (has_state_)
            {
                const bool is_manual = (last_status_bits_ & gazebo_sim_link::kArmStatusManualMode) != 0u;
                if (is_manual == want_manual) return Result::success();
            }
        }
        waitSlice(std::chrono::milliseconds(10));
    }
    return Result::error(ErrorCode::Timeout, "timed out waiting for Gazebo arm operating mode change");
}

Result GazeboManipulator::clearFault()
{
    if (!connected()) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");

    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (has_state_ && (std::chrono::steady_clock::now() - last_state_arrival_) <= kStateStaleTimeout &&
            (last_status_bits_ & gazebo_sim_link::kArmStatusEStop) != 0u)
        {
            return Result::error(ErrorCode::Rejected, "cannot clear fault while emergency stop is active");
        }
    }

    const Result sent = sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::ClearFault), 0.0, {});
    if (!sent) return sent;

    constexpr uint32_t kClearableMask =
        gazebo_sim_link::kArmStatusFault | gazebo_sim_link::kArmStatusProtectiveStop;
    const auto deadline = std::chrono::steady_clock::now() + kEnableConfirmTimeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            if (has_state_)
            {
                if ((last_status_bits_ & gazebo_sim_link::kArmStatusEStop) != 0u)
                    return Result::error(ErrorCode::Rejected, "cannot clear fault while emergency stop is active");
                if ((last_status_bits_ & kClearableMask) == 0u) return Result::success();
            }
        }
        waitSlice(std::chrono::milliseconds(10));
    }
    return Result::error(ErrorCode::Timeout, "timed out waiting for Gazebo arm fault to clear");
}

Result GazeboManipulator::setSpeedScale(double fraction)
{
    if (!connected()) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
    const long pct = std::isfinite(fraction) ? std::lround(fraction * 100.0) : -1;
    if (!std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0 || pct < 1 || pct > 100)
        return Result::error(ErrorCode::OutOfRange, "speed override must be between 1 and 100 %");
    const Result r = sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::SpeedOverride), fraction, {});
    if (r)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        speed_scale_ = fraction;
    }
    return r;
}

Result GazeboManipulator::stop()
{
    return sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::Stop), 0.0, {});
}

Result GazeboManipulator::moveJoints(const JointVector &q, const MotionParams &mp)
{
    RobotModel m;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        m = model_;
    }
    if (q.size() != m.dof())
        return Result::error(ErrorCode::InvalidArgument, "joint target length does not match model DOF");
    for (double v : q)
    {
        if (!std::isfinite(v)) return Result::error(ErrorCode::InvalidArgument, "joint target contains non-finite value");
    }
    const double vel_pct = mp.speed * 100.0;
    if (!std::isfinite(mp.speed) || vel_pct < 1.0 - 1e-9 || vel_pct > 100.0 + 1e-9)
        return Result::error(ErrorCode::OutOfRange, "speed must be between 1 and 100 %");

    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (!has_state_ || (std::chrono::steady_clock::now() - last_state_arrival_) > kStateStaleTimeout)
            return Result::error(ErrorCode::CommError, "Gazebo arm state stream unavailable or stale");
        if ((last_status_bits_ & gazebo_sim_link::kArmStatusEStop) != 0u)
            return Result::error(ErrorCode::Rejected, "emergency stop is active");
        if ((last_status_bits_ & gazebo_sim_link::kArmStatusProtectiveStop) != 0u)
            return Result::error(ErrorCode::Rejected, "protective stop is active — clear fault first");
        if ((last_status_bits_ & gazebo_sim_link::kArmStatusFault) != 0u)
            return Result::error(ErrorCode::Rejected, "a fault is active — reset it first");
        if ((last_status_bits_ & gazebo_sim_link::kArmStatusEnabled) == 0u)
            return Result::error(ErrorCode::Rejected, "robot is not enabled");
    }

    for (std::size_t i = 0; i < q.size(); ++i)
    {
        if (q[i] < m.joints[i].lower - 1e-9 || q[i] > m.joints[i].upper + 1e-9)
            return Result::error(ErrorCode::Rejected, m.joints[i].name + " target is outside its limits");
    }

    return sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::MoveJoints),
                          std::clamp(mp.speed, 0.01, 1.0), q);
}

Result GazeboManipulator::forwardKinematics(const JointVector &q, Pose &out)
{
    RobotModel m;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        m = model_;
    }
    if (q.size() != m.dof())
        return Result::error(ErrorCode::InvalidArgument, "joint vector length does not match model DOF");
    for (double v : q)
    {
        if (!std::isfinite(v)) return Result::error(ErrorCode::InvalidArgument, "joint vector contains non-finite value");
    }
    out = robot_manipulator::forwardKinematics(m, q);
    return Result::success();
}

Result GazeboManipulator::inverseKinematics(const Pose &target, const JointVector &seed, JointVector &out)
{
    RobotModel m;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        m = model_;
    }
    if (seed.size() != m.dof())
        return Result::error(ErrorCode::InvalidArgument, "IK seed length does not match model DOF");
    if (!finitePose(target))
        return Result::error(ErrorCode::InvalidArgument, "IK target pose contains non-finite value");
    for (double v : seed)
    {
        if (!std::isfinite(v)) return Result::error(ErrorCode::InvalidArgument, "IK seed contains non-finite value");
    }
    const IkResult res = robot_manipulator::inverseKinematics(m, target, seed);
    if (!res.ok) return Result::error(ErrorCode::OutOfRange, res.reason.empty() ? "pose is out of reach" : res.reason);
    out = res.q;
    return Result::success();
}

}  // namespace robot_manipulator
