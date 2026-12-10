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
#include <string_view>
#include <thread>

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
    info.maturity        = "Gazebo Harmonic physics simulation (Round 1: move_joints, stop, enable, clear_fault, speed_scale)";
    info.motion_proof    = MotionProof::Simulation;
    return info;
}

Capabilities GazeboManipulator::capabilities() const
{
    Capabilities c;
    c.move_joints   = true;
    c.stop          = true;
    c.enable        = true;
    c.clear_fault   = true;
    c.speed_scale   = true;
    c.controller_fk = true;
    c.controller_ik = true;
    c.simulated     = true;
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
        model_       = *found;
        sub_         = std::move(sub);
        cmd_         = std::move(cmd);
        speed_scale_ = 1.0;
        connected_   = false;
    }
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        has_state_ = false;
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
            if (has_state_ && last_q_.size() == found->dof())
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
    spdlog::info("[Tools/robot_manipulator] driver=gazebo connected model={} state={} cmd={}", found->id, state_ep,
                 cmd_ep);
    return Result::success();
}

void GazeboManipulator::disconnect()
{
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
                has_state_          = true;
                last_state_arrival_ = arrival;
                last_status_bits_   = decoded->payload.status_bits;
                last_model_id_      = decoded->payload.model_id;
                last_q_             = decoded->payload.pos_rad;
                last_qd_            = decoded->payload.vel_rad_s;
            },
            stop_rx_, failure);
    }
}

Result GazeboManipulator::readState(State &out)
{
    RobotModel m;
    double     scale = 1.0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        m     = model_;
        scale = speed_scale_;
    }

    uint32_t                              bits = 0;
    std::chrono::steady_clock::time_point arrival{};
    JointVector                           q;
    JointVector                           qd;
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        if (!has_state_) return Result::error(ErrorCode::CommError, "no Gazebo arm state received yet");
        arrival = last_state_arrival_;
        bits    = last_status_bits_;
        q       = last_q_;
        qd      = last_qd_;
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

    const bool enabled = (bits & gazebo_sim_link::kArmStatusEnabled) != 0u;
    const bool moving  = (bits & gazebo_sim_link::kArmStatusMoving) != 0u;
    const bool fault   = (bits & gazebo_sim_link::kArmStatusFault) != 0u;

    out                      = State{};
    out.stamp                = arrival;
    out.q                    = std::move(q);
    out.qd                   = std::move(qd);
    // Gazebo's JointVelocityCmd arm plugin does not report joint constraint torque; leave out.effort empty per manipulator.h.
    out.tcp                  = robot_manipulator::forwardKinematics(m, out.q);
    out.tcp_valid            = true;
    out.status.mode          = OperatingMode::Automatic;
    out.status.e_stopped     = Tri::No;
    out.status.protective_stopped = Tri::No;
    out.status.drives_powered  = tri(enabled);
    out.status.in_motion       = tri(moving);
    out.status.in_error        = tri(fault);
    out.status.motion_possible = tri(enabled && !fault);
    out.status.speed_scale     = scale;
    if (fault)
    {
        out.status.error_code = 1;
        out.status.error_text = "Gazebo arm fault latched (clear fault to recover)";
    }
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
    const Result sent = sendArmCommand(
        static_cast<uint32_t>(on ? gazebo_sim_link::ArmCmdKind::Enable : gazebo_sim_link::ArmCmdKind::Disable), 0.0,
        {});
    if (!sent) return sent;

    const auto deadline = std::chrono::steady_clock::now() + kEnableConfirmTimeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            const bool is_on = (last_status_bits_ & gazebo_sim_link::kArmStatusEnabled) != 0u;
            if (has_state_ && is_on == on) return Result::success();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return Result::error(ErrorCode::Timeout,
                         on ? "timed out waiting for Gazebo arm to enable" : "timed out waiting for Gazebo arm to disable");
}

Result GazeboManipulator::clearFault()
{
    return sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::ClearFault), 0.0, {});
}

Result GazeboManipulator::setSpeedScale(double fraction)
{
    if (!std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0)
        return Result::error(ErrorCode::OutOfRange, "speed scale must be in (0, 1]");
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
    std::size_t dof = 0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!connected_) return Result::error(ErrorCode::NotConnected, "not connected to Gazebo arm");
        dof = model_.dof();
    }
    if (q.size() != dof)
        return Result::error(ErrorCode::InvalidArgument, "joint target length does not match model DOF");
    if (!std::isfinite(mp.speed) || mp.speed <= 0.0 || mp.speed > 1.0)
        return Result::error(ErrorCode::OutOfRange, "motion speed fraction must be in (0, 1]");
    for (double v : q)
    {
        if (!std::isfinite(v)) return Result::error(ErrorCode::InvalidArgument, "joint target contains non-finite value");
    }
    return sendArmCommand(static_cast<uint32_t>(gazebo_sim_link::ArmCmdKind::MoveJoints), mp.speed, q);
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
    const IkResult res = robot_manipulator::inverseKinematics(m, target, seed);
    if (!res.ok) return Result::error(ErrorCode::Rejected, res.reason.empty() ? "IK did not converge" : res.reason);
    out = res.q;
    return Result::success();
}

}  // namespace robot_manipulator
