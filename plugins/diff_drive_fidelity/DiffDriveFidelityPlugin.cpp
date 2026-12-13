#include "DiffDriveFidelityPlugin.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ostream>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

namespace gazebo_sim
{
namespace
{

constexpr uint32_t kFaultSlipBit = 1u << 0;
constexpr uint32_t kFaultEncBit  = 1u << 1;

}  // namespace

int64_t DiffDriveFidelityPlugin::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void DiffDriveFidelityPlugin::Configure(const gz::sim::Entity &entity,
                                        const std::shared_ptr<const sdf::Element> &sdf,
                                        gz::sim::EntityComponentManager &ecm,
                                        gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        gzerr << "[DiffDriveFidelityPlugin] must be attached to a valid model entity" << std::endl;
        return;
    }

    loadDiffDriveFidelityConfig(sdf, cfg_);

    left_joint_  = model_.JointByName(ecm, cfg_.left_joint_name);
    right_joint_ = model_.JointByName(ecm, cfg_.right_joint_name);
    base_link_   = model_.LinkByName(ecm, cfg_.base_link_name);
    if (left_joint_ == gz::sim::kNullEntity || right_joint_ == gz::sim::kNullEntity ||
        base_link_ == gz::sim::kNullEntity)
    {
        gzerr << "[DiffDriveFidelityPlugin] missing joint/link: left=" << cfg_.left_joint_name
              << " right=" << cfg_.right_joint_name << " base=" << cfg_.base_link_name << std::endl;
        return;
    }

    if (!ecm.EntityHasComponentType(left_joint_, gz::sim::components::JointPosition::typeId))
        ecm.CreateComponent(left_joint_, gz::sim::components::JointPosition({0.0}));
    if (!ecm.EntityHasComponentType(right_joint_, gz::sim::components::JointPosition::typeId))
        ecm.CreateComponent(right_joint_, gz::sim::components::JointPosition({0.0}));
    if (!ecm.EntityHasComponentType(left_joint_, gz::sim::components::JointVelocity::typeId))
        ecm.CreateComponent(left_joint_, gz::sim::components::JointVelocity({0.0}));
    if (!ecm.EntityHasComponentType(right_joint_, gz::sim::components::JointVelocity::typeId))
        ecm.CreateComponent(right_joint_, gz::sim::components::JointVelocity({0.0}));

    const char *seed_source = "explicit";
    if (cfg_.noise_seed == 0u)
    {
        uint32_t env_seed = 0u;
        if (parseEnvSeed32("GAZEBO_SIM_SEED_WHEEL", env_seed))
        {
            cfg_.noise_seed = env_seed;
            seed_source     = "launch";
        }
        else
        {
            bool from_entropy = false;
            cfg_.noise_seed   = resolveSeed32(0u, &from_entropy);
            seed_source       = from_entropy ? "entropy" : "explicit";
        }
    }

    encoder_model_.reset(cfg_.noise_seed);
    state_period_ns_ = static_cast<int64_t>(std::llround(1e9 / cfg_.state_rate_hz));
    state_pub_       = node_.Advertise<gz::msgs::Bytes>(cfg_.state_topic);
    gt_pub_          = node_.Advertise<gz::msgs::StringMsg>(cfg_.gt_topic);
    node_.Subscribe(cfg_.cmd_topic, &DiffDriveFidelityPlugin::onWheelCmd, this);
    node_.Subscribe(cfg_.fault_topic, &DiffDriveFidelityPlugin::onWheelFault, this);
    if (!cfg_.reset_topic.empty()) node_.Subscribe(cfg_.reset_topic, &DiffDriveFidelityPlugin::onResetMsg, this);

    gzmsg << "[DiffDriveFidelityPlugin] configured model=" << model_.Name(ecm)
          << " r=" << cfg_.wheel_radius_m << " sep=" << cfg_.wheel_separation_m
          << " dr_L=" << cfg_.delta_r_left << " dr_R=" << cfg_.delta_r_right
          << " wb_scale=" << cfg_.effective_wheelbase_scale
          << " ticks=" << cfg_.encoder_ticks_per_rev
          << " noise_seed=" << cfg_.noise_seed << "(" << seed_source << ")" << std::endl;
}

void DiffDriveFidelityPlugin::warnWheelCmdRefused(const std::string &detail)
{
    bool     should_log = false;
    uint64_t suppressed = 0u;
    {
        std::lock_guard<std::mutex> lock(refusal_log_mutex_);
        should_log = cmd_refusal_limiter_.admit();
        if (should_log) suppressed = cmd_refusal_limiter_.takeSuppressedCount();
    }
    if (!should_log) return;
    ++refusal_log_count_;
    if (suppressed > 0u)
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel_cmd: " << detail
               << " (suppressed " << suppressed << " earlier refusals in last 2 s)" << std::endl;
    }
    else
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel_cmd: " << detail << std::endl;
    }
}

void DiffDriveFidelityPlugin::handleWheelCmd(const gz::msgs::Bytes &msg)
{
    onWheelCmd(msg);
}

void DiffDriveFidelityPlugin::handleWheelFault(const gz::msgs::StringMsg &msg)
{
    onWheelFault(msg);
}

void DiffDriveFidelityPlugin::onWheelCmd(const gz::msgs::Bytes &msg)
{
    PluginWheelCmdPacket pkt;
    std::string          why;
    if (!decodePluginWheelCmd(msg.data(), pkt, why))
    {
        warnWheelCmdRefused(why);
        return;
    }

    const uint8_t  enable_byte        = pkt.enable_byte;
    const uint32_t watchdog_ms        = pkt.watchdog_ms;
    const double   left_vel_rad_s     = pkt.left_vel_rad_s;
    const double   right_vel_rad_s    = pkt.right_vel_rad_s;
    const double   accel_limit_rad_s2 = pkt.accel_limit_rad_s2;
    const double   decel_limit_rad_s2 = pkt.decel_limit_rad_s2;
    const int64_t  stamp_mono_ns      = pkt.stamp_mono_ns;

    if (!validateWheelCmdValues(enable_byte, left_vel_rad_s, right_vel_rad_s, accel_limit_rad_s2,
                                decel_limit_rad_s2, cfg_.max_wheel_speed_rad_s, why))
    {
        warnWheelCmdRefused(why);
        return;
    }

    const WatchdogClampResult wd        = clampWatchdogMs(watchdog_ms, cfg_.default_watchdog_ms);
    const WireFreshnessResult freshness = checkWireCommandFreshness(stamp_mono_ns, steadyNowNs(), wd.effective_ms, why);
    if (!freshness.fresh)
    {
        warnWheelCmdRefused(why);
        return;
    }

    bool rejected_paused = false;
    bool rejected_older  = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (sim_paused_)
        {
            rejected_paused = true;
        }
        else if (pending_cmd_.received && stamp_mono_ns < pending_cmd_.stamp_mono_ns)
        {
            rejected_older = true;
        }
        else
        {
            pending_cmd_.enable             = enable_byte == 1u;
            pending_cmd_.watchdog_ms        = watchdog_ms;
            pending_cmd_.left_vel_rad_s     = left_vel_rad_s;
            pending_cmd_.right_vel_rad_s    = right_vel_rad_s;
            pending_cmd_.accel_limit_rad_s2 = accel_limit_rad_s2;
            pending_cmd_.decel_limit_rad_s2 = decel_limit_rad_s2;
            pending_cmd_.stamp_mono_ns      = stamp_mono_ns;
            pending_cmd_.received           = true;
            cmd_arrived_flag_               = true;
        }
    }
    if (rejected_paused)
    {
        warnWheelCmdRefused("simulation is paused; command discarded");
    }
    else if (rejected_older)
    {
        warnWheelCmdRefused("out-of-order older stamp_mono_ns=" + std::to_string(stamp_mono_ns));
    }
}

void DiffDriveFidelityPlugin::onWheelFault(const gz::msgs::StringMsg &msg)
{
    // Text protocol: "<slip_mult> <encoder_dropout_0_1> <stream_silence_0_1> <duration_s>"
    std::istringstream iss(msg.data());
    double             slip_mult  = 1.0;
    int                enc_drop   = 0;
    int                silence    = 0;
    double             duration_s = 0.0;
    if (!(iss >> slip_mult >> enc_drop >> silence >> duration_s))
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel fault message payload='" << msg.data()
               << "' (expected '<slip_mult> <enc_drop> <silence> <duration_s>')" << std::endl;
        return;
    }
    if (!std::isfinite(slip_mult) || slip_mult <= 0.0)
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel fault: slip_mult=" << slip_mult << std::endl;
        return;
    }
    std::string dur_why;
    if (!validateFaultDurationS(duration_s, dur_why))
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel fault: " << dur_why << std::endl;
        return;
    }

    std::lock_guard<std::mutex> lock(fault_mutex_);
    fault_.slip_multiplier  = std::max(0.1, slip_mult);
    fault_.encoder_dropout  = enc_drop != 0;
    fault_.stream_silence   = silence != 0;
    pending_fault_duration_ = duration_s > 0.0;
    pending_fault_dur_s_    = duration_s;
    if (duration_s <= 0.0) fault_.expire_sim_ns = 0;
    gzmsg << "[DiffDriveFidelityPlugin] fault update slip_mult=" << fault_.slip_multiplier
          << " enc_drop=" << enc_drop << " silence=" << silence << " duration_s=" << duration_s << std::endl;
}

void DiffDriveFidelityPlugin::onResetMsg(const gz::msgs::Empty &)
{
    pending_reset_.store(true, std::memory_order_release);
}

double DiffDriveFidelityPlugin::stepAxisVelocity(double current, double target,
                                                 double accel_lim, double decel_lim, double dt_s) const
{
    if (std::abs(target) < cfg_.deadband_rad_s) target = 0.0;
    const bool   accelerating = std::abs(target) > std::abs(current) && (target * current >= 0.0);
    const double lim          = accelerating ? accel_lim : decel_lim;
    const double max_delta    = lim * dt_s;
    const double diff         = target - current;
    if (std::abs(diff) <= max_delta) return target;
    return current + (diff > 0.0 ? max_delta : -max_delta);
}

void DiffDriveFidelityPlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                                        gz::sim::EntityComponentManager &ecm)
{
    if (left_joint_ == gz::sim::kNullEntity || right_joint_ == gz::sim::kNullEntity) return;
    if (pending_reset_.exchange(false, std::memory_order_acq_rel))
    {
        resetState(&ecm);
    }
    if (info.paused)
    {
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            sim_paused_       = true;
            cmd_arrived_flag_ = false;
            pending_cmd_      = CommandState{};
        }
        active_cmd_           = CommandState{};
        was_active_           = false;
        last_applied_enabled_ = false;
        return;
    }

    const double  dt_s   = std::chrono::duration<double>(info.dt).count();
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (dt_s <= 0.0) return;

    if (isStepDtOversized(dt_s))
    {
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            sim_paused_       = false;
            cmd_arrived_flag_ = false;
            pending_cmd_      = CommandState{};
        }
        if (!oversized_step_active_)
        {
            gzwarn << "[DiffDriveFidelityPlugin] oversized physics step dt_s=" << dt_s
                   << " exceeds max_step_s=" << kMaxPhysicsStepS
                   << "; treating command as stale and commanding zero wheel velocity" << std::endl;
            oversized_step_active_ = true;
        }
        active_cmd_           = CommandState{};
        was_active_           = false;
        last_applied_enabled_ = false;
        ramped_left_rad_s_    = 0.0;
        ramped_right_rad_s_   = 0.0;
        applied_left_rad_s_   = 0.0;
        applied_right_rad_s_  = 0.0;
        ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {0.0});
        ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {0.0});
        return;
    }
    oversized_step_active_ = false;

    CommandState pending_snap;
    bool         has_pending = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (sim_paused_)
        {
            sim_paused_       = false;
            cmd_arrived_flag_ = false;
            pending_cmd_      = CommandState{};
            active_cmd_       = CommandState{};
        }
        else if (cmd_arrived_flag_)
        {
            pending_snap      = pending_cmd_;
            has_pending       = true;
            cmd_arrived_flag_ = false;
        }
    }

    if (has_pending)
    {
        const WatchdogClampResult pending_wd = clampWatchdogMs(pending_snap.watchdog_ms, cfg_.default_watchdog_ms);
        std::string               stale_why;
        const WireFreshnessResult freshness =
            checkWireCommandFreshness(pending_snap.stamp_mono_ns, steadyNowNs(), pending_wd.effective_ms, stale_why);
        if (freshness.fresh)
        {
            active_cmd_      = pending_snap;
            last_cmd_sim_ns_ = sim_ns - freshness.age_ns;
        }
        else
        {
            warnWheelCmdRefused(stale_why);
        }
    }

    const WatchdogClampResult wd = clampWatchdogMs(active_cmd_.watchdog_ms, cfg_.default_watchdog_ms);
    if (wd.clamped)
    {
        if (wd.requested_ms != last_clamped_req_ms_)
        {
            gzwarn << "[DiffDriveFidelityPlugin] wire watchdog_ms=" << wd.requested_ms
                   << " clamped to " << wd.effective_ms << " ms (bounds ["
                   << kMinWatchdogMs << ", " << kMaxWatchdogMs << "])" << std::endl;
            last_clamped_req_ms_ = wd.requested_ms;
        }
    }
    else
    {
        last_clamped_req_ms_ = 0u;
    }

    const int64_t age_ns  = sim_ns - last_cmd_sim_ns_;
    const bool    wd_live = cfg_.unsafe_disable_watchdog_for_red
                                ? (active_cmd_.received && age_ns >= 0)
                                : isWatchdogLive(active_cmd_.received, sim_ns, last_cmd_sim_ns_, wd.effective_ms);
    const bool    active  = active_cmd_.enable && wd_live;
    if (was_active_ && !active && active_cmd_.enable && !wd_live)
    {
        gzwarn << "[DiffDriveFidelityPlugin] wheel command watchdog expired (age_ms=" << (age_ns / 1000000LL)
               << " limit_ms=" << wd.effective_ms << "); braking wheels to zero" << std::endl;
    }
    was_active_           = active;
    last_applied_enabled_ = active;

    const double tgt_l = active ? active_cmd_.left_vel_rad_s : 0.0;
    const double tgt_r = active ? active_cmd_.right_vel_rad_s : 0.0;
    const double acc =
        active_cmd_.accel_limit_rad_s2 > 0.0 ? active_cmd_.accel_limit_rad_s2 : cfg_.default_accel_rad_s2;
    double dec =
        active_cmd_.decel_limit_rad_s2 > 0.0 ? active_cmd_.decel_limit_rad_s2 : cfg_.default_decel_rad_s2;
    if (!wd_live) dec = std::max(dec, cfg_.default_decel_rad_s2);

    ramped_left_rad_s_  = stepAxisVelocity(ramped_left_rad_s_, tgt_l, acc, dec, dt_s);
    ramped_right_rad_s_ = stepAxisVelocity(ramped_right_rad_s_, tgt_r, acc, dec, dt_s);

    // Exact zero-order-hold discretization of first-order motor lag (tau * dv/dt + v = v_cmd).
    const double alpha = cfg_.tau_motor_s > 1e-6 ? (1.0 - std::exp(-dt_s / cfg_.tau_motor_s)) : 1.0;
    applied_left_rad_s_ += alpha * (ramped_left_rad_s_ - applied_left_rad_s_);
    applied_right_rad_s_ += alpha * (ramped_right_rad_s_ - applied_right_rad_s_);
    if (!active)
    {
        if (ramped_left_rad_s_ == 0.0 && std::abs(applied_left_rad_s_) < kDefaultStopZeroThresh)
            applied_left_rad_s_ = 0.0;
        if (ramped_right_rad_s_ == 0.0 && std::abs(applied_right_rad_s_) < kDefaultStopZeroThresh)
            applied_right_rad_s_ = 0.0;
    }

    ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {applied_left_rad_s_});
    ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {applied_right_rad_s_});
}

void DiffDriveFidelityPlugin::resetState(gz::sim::EntityComponentManager *ecm)
{
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        sim_paused_       = false;
        cmd_arrived_flag_ = false;
        pending_cmd_      = CommandState{};
    }
    active_cmd_                = CommandState{};
    last_state_ns_             = 0;
    last_cmd_sim_ns_           = 0;
    last_clamped_req_ms_       = 0u;
    last_applied_enabled_      = false;
    was_active_                = false;
    oversized_step_active_     = false;
    last_published_fault_mask_ = 0u;
    ramped_left_rad_s_ = ramped_right_rad_s_ = applied_left_rad_s_ = applied_right_rad_s_ = 0.0;
    encoder_model_.reset(cfg_.noise_seed);
    gt_formatter_.reset();
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_                  = WheelFaultState{};
        pending_fault_duration_ = false;
        pending_fault_dur_s_    = 0.0;
    }
    if (ecm != nullptr)
    {
        if (left_joint_ != gz::sim::kNullEntity)
            ecm->SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {0.0});
        if (right_joint_ != gz::sim::kNullEntity)
            ecm->SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {0.0});
    }
}

void DiffDriveFidelityPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm)
{
    resetState(&ecm);
}

void DiffDriveFidelityPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                         const gz::sim::EntityComponentManager &ecm)
{
    if (info.paused || left_joint_ == gz::sim::kNullEntity || right_joint_ == gz::sim::kNullEntity) return;
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const double  dt_s   = std::chrono::duration<double>(info.dt).count();
    if (sim_ns <= 0 || dt_s <= 0.0) return;

    if (sim_ns < last_state_ns_)
    {
        resetState(nullptr);
    }

    WheelFaultState f_snap;
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (pending_fault_duration_)
        {
            fault_.expire_sim_ns    = sim_ns + static_cast<int64_t>(std::llround(pending_fault_dur_s_ * 1e9));
            pending_fault_duration_ = false;
        }
        if (fault_.expire_sim_ns > 0 && sim_ns >= fault_.expire_sim_ns)
        {
            gzmsg << "[DiffDriveFidelityPlugin] wheel fault timer expired at sim_ns=" << sim_ns
                  << " (cleared slip_mult=" << fault_.slip_multiplier
                  << " enc_drop=" << (fault_.encoder_dropout ? 1 : 0)
                  << " silence=" << (fault_.stream_silence ? 1 : 0) << ")" << std::endl;
            fault_ = WheelFaultState{};
        }
        f_snap = fault_;
    }

    const auto *lp = ecm.Component<gz::sim::components::JointPosition>(left_joint_);
    const auto *rp = ecm.Component<gz::sim::components::JointPosition>(right_joint_);
    if (!lp || lp->Data().empty() || !rp || rp->Data().empty()) return;

    encoder_model_.step(cfg_, lp->Data()[0], rp->Data()[0], dt_s, f_snap.slip_multiplier, f_snap.encoder_dropout);

    if (sim_ns - last_state_ns_ < state_period_ns_) return;
    const double pub_dt_s = last_state_ns_ > 0 ? static_cast<double>(sim_ns - last_state_ns_) * 1e-9 : dt_s;
    last_state_ns_        = sim_ns;

    uint32_t fault_mask = 0u;
    if (f_snap.slip_multiplier > 1.01) fault_mask |= kFaultSlipBit;
    if (f_snap.encoder_dropout) fault_mask |= kFaultEncBit;

    if (!f_snap.stream_silence) publishWheelState(sim_ns, last_applied_enabled_, fault_mask);
    publishGroundTruth(sim_ns, gz::sim::worldPose(base_link_, ecm), pub_dt_s);
}

void DiffDriveFidelityPlugin::publishWheelState(int64_t sim_ns, bool enabled, uint32_t fault_mask)
{
    const WheelEncoderOutput &enc = encoder_model_.output();
    PluginWheelStatePacket    pkt;
    pkt.sim_ns          = sim_ns;
    pkt.left_pos_rad    = encoder_model_.quantize(cfg_.encoder_ticks_per_rev, enc.enc_left_rad);
    pkt.right_pos_rad   = encoder_model_.quantize(cfg_.encoder_ticks_per_rev, enc.enc_right_rad);
    pkt.left_vel_rad_s  = enc.enc_left_vel;
    pkt.right_vel_rad_s = enc.enc_right_vel;
    pkt.left_effort_nm  = 0.25 * (ramped_left_rad_s_ - applied_left_rad_s_);
    pkt.right_effort_nm = 0.25 * (ramped_right_rad_s_ - applied_right_rad_s_);
    pkt.bus_voltage_v   = cfg_.bus_voltage_v;
    pkt.enabled_byte    = static_cast<uint8_t>(enabled ? 1u : 0u);
    pkt.fault_mask      = fault_mask;

    gz::msgs::Bytes out;
    out.set_data(encodePluginWheelState(pkt));
    state_pub_.Publish(out);
    ++published_state_count_;
    last_published_fault_mask_ = fault_mask;
}

void DiffDriveFidelityPlugin::publishGroundTruth(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s)
{
    gz::msgs::StringMsg out;
    out.set_data(gt_formatter_.format(sim_ns, pose, dt_s));
    gt_pub_.Publish(out);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::DiffDriveFidelityPlugin,
              gz::sim::System,
              gazebo_sim::DiffDriveFidelityPlugin::ISystemConfigure,
              gazebo_sim::DiffDriveFidelityPlugin::ISystemPreUpdate,
              gazebo_sim::DiffDriveFidelityPlugin::ISystemPostUpdate,
              gazebo_sim::DiffDriveFidelityPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::DiffDriveFidelityPlugin, "gazebo_sim::DiffDriveFidelityPlugin")
