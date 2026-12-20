#include "DiffDriveFidelityPlugin.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <ostream>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

namespace gazebo_sim
{
namespace
{

std::string toLowerAscii(const std::string &raw)
{
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) out.push_back(static_cast<char>(std::tolower(c)));
    return out;
}

}  // namespace

BatteryDischargeConfig DiffDriveFidelityPlugin::buildBatteryConfig() const
{
    BatteryDischargeConfig b;
    b.enabled                  = cfg_.enable_battery_discharge;
    b.nominal_voltage_v        = cfg_.bus_voltage_v;
    b.min_voltage_v            = cfg_.battery_min_voltage_v;
    b.capacity_ah              = cfg_.battery_capacity_ah;
    b.initial_soc              = cfg_.battery_initial_soc;
    b.idle_current_a           = cfg_.battery_idle_current_a;
    b.load_current_per_rad_s   = cfg_.battery_load_current_per_rad_s;
    b.accel_current_per_rad_s2 = cfg_.battery_accel_current_per_rad_s2;
    b.hold_current_a           = cfg_.hold_current_a;
    b.internal_resistance_ohm  = cfg_.battery_internal_resistance_ohm;
    b.undervoltage_cutoff_v    = cfg_.battery_undervoltage_cutoff_v;
    return b;
}

StandstillHoldConfig DiffDriveFidelityPlugin::buildHoldConfig() const
{
    StandstillHoldConfig h;
    h.hold_torque_nm         = cfg_.hold_at_dock_torque_nm;
    h.engage_max_speed_rad_s = cfg_.hold_engage_max_speed_rad_s;
    h.hold_kp_nm_per_rad     = cfg_.hold_kp_nm_per_rad;
    h.hold_kd_nm_s_per_rad   = cfg_.hold_kd_nm_s_per_rad;
    h.hold_current_a         = cfg_.hold_current_a;
    return h;
}

WheelTorqueControlConfig DiffDriveFidelityPlugin::buildTorqueControlConfig() const
{
    WheelTorqueControlConfig tc;
    tc.enabled             = cfg_.use_torque_control;
    tc.kp_nm_per_rad_s     = cfg_.wheel_kp;
    tc.ki_nm_per_rad       = cfg_.wheel_ki;
    tc.max_wheel_torque_nm = cfg_.max_wheel_torque_nm;
    tc.drag_bias_left_nm   = cfg_.wheel_drag_bias_left_nm;
    tc.drag_bias_right_nm  = cfg_.wheel_drag_bias_right_nm;
    return tc;
}

AsyncWheelClockConfig DiffDriveFidelityPlugin::buildAsyncClockConfig() const
{
    AsyncWheelClockConfig ac;
    ac.dual_clock_hz   = cfg_.wheel_async_dual_clock_hz;
    ac.right_phase_s   = cfg_.wheel_async_right_phase_s;
    ac.clock_drift_ppm = cfg_.wheel_async_clock_drift_ppm;
    return ac;
}

void DiffDriveFidelityPlugin::clearHoldForceCmds(gz::sim::EntityComponentManager &ecm)
{
    if (left_joint_ != gz::sim::kNullEntity &&
        ecm.EntityHasComponentType(left_joint_, gz::sim::components::JointForceCmd::typeId))
    {
        ecm.RemoveComponent<gz::sim::components::JointForceCmd>(left_joint_);
    }
    if (right_joint_ != gz::sim::kNullEntity &&
        ecm.EntityHasComponentType(right_joint_, gz::sim::components::JointForceCmd::typeId))
    {
        ecm.RemoveComponent<gz::sim::components::JointForceCmd>(right_joint_);
    }
}

void DiffDriveFidelityPlugin::clearVelocityCmds(gz::sim::EntityComponentManager &ecm)
{
    if (left_joint_ != gz::sim::kNullEntity &&
        ecm.EntityHasComponentType(left_joint_, gz::sim::components::JointVelocityCmd::typeId))
    {
        ecm.RemoveComponent<gz::sim::components::JointVelocityCmd>(left_joint_);
    }
    if (right_joint_ != gz::sim::kNullEntity &&
        ecm.EntityHasComponentType(right_joint_, gz::sim::components::JointVelocityCmd::typeId))
    {
        ecm.RemoveComponent<gz::sim::components::JointVelocityCmd>(right_joint_);
    }
}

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

    encoder_model_.reset(cfg_.noise_seed, buildAsyncClockConfig());
    battery_model_.reset(buildBatteryConfig());
    standstill_hold_.reset(buildHoldConfig());
    wheel_torque_ctrl_.reset(buildTorqueControlConfig());
    fault_voltage_sag_v_.store(cfg_.fault_voltage_sag_v, std::memory_order_release);
    fault_encoder_dropout_.store(cfg_.fault_encoder_dropout, std::memory_order_release);
    fault_overtemp_stop_.store(cfg_.fault_overtemp_stop, std::memory_order_release);
    last_torque_left_nm_  = 0.0;
    last_torque_right_nm_ = 0.0;
    last_published_bus_voltage_v_ =
        (cfg_.fault_voltage_sag_v > 0.0) ? cfg_.fault_voltage_sag_v : battery_model_.state().bus_voltage_v;
    battery_undervoltage_ = battery_model_.state().undervoltage;
    state_period_ns_      = static_cast<int64_t>(std::llround(1e9 / cfg_.state_rate_hz));
    state_pub_            = node_.Advertise<gz::msgs::Bytes>(cfg_.state_topic);
    gt_pub_               = node_.Advertise<gz::msgs::StringMsg>(cfg_.gt_topic);
    node_.Subscribe(cfg_.cmd_topic, &DiffDriveFidelityPlugin::onWheelCmd, this);
    node_.Subscribe(cfg_.fault_topic, &DiffDriveFidelityPlugin::onWheelFault, this);
    const std::string fault_prefix = deriveFaultTopicPrefix(cfg_.fault_topic);
    const std::string sag_topic =
        cfg_.fault_voltage_sag_topic.empty() ? (fault_prefix + "/voltage_sag_v") : cfg_.fault_voltage_sag_topic;
    const std::string enc_topic =
        cfg_.fault_encoder_dropout_topic.empty() ? (fault_prefix + "/encoder_dropout") : cfg_.fault_encoder_dropout_topic;
    const std::string ot_topic =
        cfg_.fault_overtemp_stop_topic.empty() ? (fault_prefix + "/overtemp_stop") : cfg_.fault_overtemp_stop_topic;
    node_.Subscribe(sag_topic, &DiffDriveFidelityPlugin::onFaultVoltageSag, this);
    node_.Subscribe(enc_topic, &DiffDriveFidelityPlugin::onFaultEncoderDropout, this);
    node_.Subscribe(ot_topic, &DiffDriveFidelityPlugin::onFaultOvertempStop, this);
    if (!cfg_.hold_cmd_topic.empty())
        node_.Subscribe(cfg_.hold_cmd_topic, &DiffDriveFidelityPlugin::onHoldCmd, this);
    if (!cfg_.reset_topic.empty()) node_.Subscribe(cfg_.reset_topic, &DiffDriveFidelityPlugin::onResetMsg, this);

    gzmsg << "[DiffDriveFidelityPlugin] configured model=" << model_.Name(ecm)
          << " r=" << cfg_.wheel_radius_m << " sep=" << cfg_.wheel_separation_m
          << " dr_L=" << cfg_.delta_r_left << " dr_R=" << cfg_.delta_r_right
          << " wb_scale=" << cfg_.effective_wheelbase_scale
          << " ticks=" << cfg_.encoder_ticks_per_rev
          << " max_wheel_radps=" << cfg_.max_wheel_radps
          << " battery_discharge=" << (cfg_.enable_battery_discharge ? 1 : 0)
          << " hold_torque_nm=" << cfg_.hold_at_dock_torque_nm
          << " torque_ctrl=" << (cfg_.use_torque_control ? 1 : 0)
          << " max_torque_nm=" << cfg_.max_wheel_torque_nm
          << " async_dual_clock_hz=" << cfg_.wheel_async_dual_clock_hz
          << " fault_topics=[" << sag_topic << "," << enc_topic << "," << ot_topic << "]"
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

bool DiffDriveFidelityPlugin::tryHandleLiveDriveFaultPayload(const std::string &payload)
{
    std::istringstream iss(payload);
    std::string        key_raw;
    if (!(iss >> key_raw)) return false;
    const std::string key = toLowerAscii(key_raw);

    if (key == "clear_drive_faults")
    {
        fault_voltage_sag_v_.store(0.0, std::memory_order_release);
        fault_encoder_dropout_.store(false, std::memory_order_release);
        fault_overtemp_stop_.store(false, std::memory_order_release);
        gzmsg << "[DiffDriveFidelityPlugin] live drive faults cleared (nominal)" << std::endl;
        return true;
    }

    if (key == "fault_voltage_sag_v" || key == "voltage_sag_v")
    {
        std::string val_tok;
        double      sag_v = 0.0;
        if (!(iss >> val_tok) || !parseVoltageSagToken(val_tok, sag_v))
        {
            gzwarn << "[DiffDriveFidelityPlugin] refused live fault payload='" << payload
                   << "' (expected finite >= 0.0 V or off/clear)" << std::endl;
            return true;
        }
        fault_voltage_sag_v_.store(sag_v, std::memory_order_release);
        gzmsg << "[DiffDriveFidelityPlugin] live fault_voltage_sag_v=" << sag_v << std::endl;
        return true;
    }

    if (key == "fault_encoder_dropout" || key == "encoder_dropout")
    {
        std::string val_tok;
        bool        enabled = false;
        if (!(iss >> val_tok) || !parseBoolFaultToken(val_tok, enabled))
        {
            gzwarn << "[DiffDriveFidelityPlugin] refused live fault payload='" << payload
                   << "' (expected 0/1/true/false/on/off)" << std::endl;
            return true;
        }
        fault_encoder_dropout_.store(enabled, std::memory_order_release);
        gzmsg << "[DiffDriveFidelityPlugin] live fault_encoder_dropout=" << (enabled ? 1 : 0) << std::endl;
        return true;
    }

    if (key == "fault_overtemp_stop" || key == "overtemp_stop")
    {
        std::string val_tok;
        bool        enabled = false;
        if (!(iss >> val_tok) || !parseBoolFaultToken(val_tok, enabled))
        {
            gzwarn << "[DiffDriveFidelityPlugin] refused live fault payload='" << payload
                   << "' (expected 0/1/true/false/on/off)" << std::endl;
            return true;
        }
        fault_overtemp_stop_.store(enabled, std::memory_order_release);
        gzmsg << "[DiffDriveFidelityPlugin] live fault_overtemp_stop=" << (enabled ? 1 : 0) << std::endl;
        return true;
    }

    return false;
}

void DiffDriveFidelityPlugin::onFaultVoltageSag(const gz::msgs::StringMsg &msg)
{
    std::istringstream iss(msg.data());
    std::string        tok;
    double             sag_v = 0.0;
    if (!(iss >> tok) || !parseVoltageSagToken(tok, sag_v))
    {
        gzwarn << "[DiffDriveFidelityPlugin] ignored invalid fault_voltage_sag_v='" << msg.data() << "'" << std::endl;
        return;
    }
    fault_voltage_sag_v_.store(sag_v, std::memory_order_release);
    gzmsg << "[DiffDriveFidelityPlugin] live fault_voltage_sag_v=" << sag_v << std::endl;
}

void DiffDriveFidelityPlugin::onFaultEncoderDropout(const gz::msgs::StringMsg &msg)
{
    std::istringstream iss(msg.data());
    std::string        tok;
    bool               enabled = false;
    if (!(iss >> tok) || !parseBoolFaultToken(tok, enabled))
    {
        gzwarn << "[DiffDriveFidelityPlugin] ignored invalid fault_encoder_dropout='" << msg.data() << "'"
               << std::endl;
        return;
    }
    fault_encoder_dropout_.store(enabled, std::memory_order_release);
    gzmsg << "[DiffDriveFidelityPlugin] live fault_encoder_dropout=" << (enabled ? 1 : 0) << std::endl;
}

void DiffDriveFidelityPlugin::onFaultOvertempStop(const gz::msgs::StringMsg &msg)
{
    std::istringstream iss(msg.data());
    std::string        tok;
    bool               enabled = false;
    if (!(iss >> tok) || !parseBoolFaultToken(tok, enabled))
    {
        gzwarn << "[DiffDriveFidelityPlugin] ignored invalid fault_overtemp_stop='" << msg.data() << "'" << std::endl;
        return;
    }
    fault_overtemp_stop_.store(enabled, std::memory_order_release);
    gzmsg << "[DiffDriveFidelityPlugin] live fault_overtemp_stop=" << (enabled ? 1 : 0) << std::endl;
}

void DiffDriveFidelityPlugin::onWheelFault(const gz::msgs::StringMsg &msg)
{
    if (tryHandleLiveDriveFaultPayload(msg.data())) return;

    // Text protocol:
    //   "<slip_mult> <encoder_dropout_0_1> <stream_silence_0_1> <duration_s> [native_fault_spec]"
    //   or "native <fault_spec> <duration_s>"
    //   or "fault_voltage_sag_v <V|off>" / "fault_encoder_dropout <0|1>" / "fault_overtemp_stop <0|1>" / "clear_drive_faults"
    WheelFaultCommand parsed;
    std::string       why;
    if (!parseWheelFaultCommand(msg.data(), parsed, why))
    {
        gzwarn << "[DiffDriveFidelityPlugin] refused wheel fault message payload='" << msg.data()
               << "' (" << why << ")" << std::endl;
        return;
    }

    WheelFaultState log_snap{};
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (parsed.native_only)
        {
            fault_.native_fault_mask       = parsed.native_fault_mask;
            pending_native_fault_duration_ = parsed.duration_s > 0.0;
            pending_native_fault_dur_s_    = parsed.duration_s;
            if (parsed.duration_s <= 0.0) fault_.native_expire_sim_ns = 0;
            log_snap = fault_;
        }
        else
        {
            fault_.slip_multiplier         = parsed.slip_multiplier;
            fault_.encoder_dropout         = parsed.encoder_dropout;
            fault_.stream_silence          = parsed.stream_silence;
            fault_.native_fault_mask       = parsed.native_fault_mask;
            pending_fault_duration_        = parsed.duration_s > 0.0;
            pending_fault_dur_s_           = parsed.duration_s;
            pending_native_fault_duration_ = parsed.duration_s > 0.0 && parsed.native_fault_mask != 0u;
            pending_native_fault_dur_s_    = parsed.duration_s;
            if (parsed.duration_s <= 0.0)
            {
                fault_.expire_sim_ns        = 0;
                fault_.native_expire_sim_ns = 0;
            }
            log_snap = fault_;
        }
    }
    if (parsed.native_only)
    {
        gzmsg << "[DiffDriveFidelityPlugin] native fault update mask=0x" << std::hex << log_snap.native_fault_mask
              << std::dec << " duration_s=" << parsed.duration_s << std::endl;
        return;
    }
    gzmsg << "[DiffDriveFidelityPlugin] fault update slip_mult=" << log_snap.slip_multiplier
          << " enc_drop=" << (log_snap.encoder_dropout ? 1 : 0)
          << " silence=" << (log_snap.stream_silence ? 1 : 0)
          << " native_mask=0x" << std::hex << log_snap.native_fault_mask << std::dec
          << " duration_s=" << parsed.duration_s << std::endl;
}

void DiffDriveFidelityPlugin::onHoldCmd(const gz::msgs::StringMsg &msg)
{
    std::string tok;
    std::istringstream iss(msg.data());
    if (!(iss >> tok)) return;
    for (char &c : tok) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (tok == "1" || tok == "true" || tok == "on" || tok == "hold")
    {
        explicit_hold_cmd_.store(true, std::memory_order_release);
    }
    else if (tok == "0" || tok == "false" || tok == "off" || tok == "release")
    {
        explicit_hold_cmd_.store(false, std::memory_order_release);
    }
    else
    {
        gzwarn << "[DiffDriveFidelityPlugin] ignored unrecognized hold_cmd='" << msg.data() << "'" << std::endl;
    }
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
        standstill_hold_.disengage();
        wheel_torque_ctrl_.resetState();
        last_hold_engaged_    = false;
        last_hold_left_nm_    = 0.0;
        last_hold_right_nm_   = 0.0;
        last_torque_left_nm_  = 0.0;
        last_torque_right_nm_ = 0.0;
        clearHoldForceCmds(ecm);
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

    uint32_t active_native_fault = 0u;
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (pending_native_fault_duration_)
        {
            fault_.native_expire_sim_ns    = sim_ns + static_cast<int64_t>(std::llround(pending_native_fault_dur_s_ * 1e9));
            pending_native_fault_duration_ = false;
        }
        if (fault_.native_expire_sim_ns > 0 && sim_ns >= fault_.native_expire_sim_ns)
        {
            fault_.native_fault_mask    = 0u;
            fault_.native_expire_sim_ns = 0;
        }
        active_native_fault = fault_.native_fault_mask & kNativeFaultMask;
    }
    if (battery_undervoltage_) active_native_fault |= kNativeFaultUndervoltBit;
    const bool overtemp_stop = fault_overtemp_stop_.load(std::memory_order_acquire);
    if (overtemp_stop) active_native_fault |= kNativeFaultOvertempBit;

    if (overtemp_stop)
    {
        was_active_           = false;
        last_applied_enabled_ = false;
        ramped_left_rad_s_    = 0.0;
        ramped_right_rad_s_   = 0.0;
        applied_left_rad_s_   = 0.0;
        applied_right_rad_s_  = 0.0;
        standstill_hold_.disengage();
        wheel_torque_ctrl_.resetState();
        last_hold_engaged_    = false;
        last_hold_left_nm_    = 0.0;
        last_hold_right_nm_   = 0.0;
        last_torque_left_nm_  = 0.0;
        last_torque_right_nm_ = 0.0;
        if (cfg_.use_torque_control)
        {
            clearVelocityCmds(ecm);
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(left_joint_, {0.0});
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(right_joint_, {0.0});
        }
        else
        {
            clearHoldForceCmds(ecm);
            ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {0.0});
            ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {0.0});
        }
        return;
    }

    const int64_t age_ns  = sim_ns - last_cmd_sim_ns_;
    const bool    wd_live = cfg_.unsafe_disable_watchdog_for_red
                                ? (active_cmd_.received && age_ns >= 0)
                                : isWatchdogLive(active_cmd_.received, sim_ns, last_cmd_sim_ns_, wd.effective_ms);
    const bool    fault_halted = cfg_.halt_on_native_fault && active_native_fault != 0u;
    const bool    active       = active_cmd_.enable && wd_live && !fault_halted;
    const bool    coast        = !active_cmd_.enable && wd_live && !fault_halted;
    if (was_active_ && !active && active_cmd_.enable && !wd_live)
    {
        gzwarn << "[DiffDriveFidelityPlugin] wheel command watchdog expired (age_ms=" << (age_ns / 1000000LL)
               << " limit_ms=" << wd.effective_ms << "); braking wheels to zero" << std::endl;
    }
    was_active_           = active;
    last_applied_enabled_ = active;

    double tgt_l = active ? active_cmd_.left_vel_rad_s : 0.0;
    double tgt_r = active ? active_cmd_.right_vel_rad_s : 0.0;
    if (cfg_.max_wheel_radps > 0.0)
    {
        tgt_l = std::clamp(tgt_l, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
        tgt_r = std::clamp(tgt_r, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
    }

    if (cfg_.hold_at_dock_torque_nm > 0.0)
    {
        const auto *lp = ecm.Component<gz::sim::components::JointPosition>(left_joint_);
        const auto *rp = ecm.Component<gz::sim::components::JointPosition>(right_joint_);
        const auto *lv = ecm.Component<gz::sim::components::JointVelocity>(left_joint_);
        const auto *rv = ecm.Component<gz::sim::components::JointVelocity>(right_joint_);
        const double pos_l = (lp && !lp->Data().empty()) ? lp->Data()[0] : 0.0;
        const double pos_r = (rp && !rp->Data().empty()) ? rp->Data()[0] : 0.0;
        const double vel_l = (lv && !lv->Data().empty()) ? lv->Data()[0] : applied_left_rad_s_;
        const double vel_r = (rv && !rv->Data().empty()) ? rv->Data()[0] : applied_right_rad_s_;

        const StandstillHoldOutput hold = standstill_hold_.step(
            active, tgt_l, tgt_r, cfg_.deadband_rad_s, pos_l, pos_r, vel_l, vel_r,
            explicit_hold_cmd_.load(std::memory_order_acquire));
        if (hold.engaged)
        {
            ramped_left_rad_s_    = 0.0;
            ramped_right_rad_s_   = 0.0;
            applied_left_rad_s_   = 0.0;
            applied_right_rad_s_  = 0.0;
            wheel_torque_ctrl_.resetState();
            last_torque_left_nm_  = 0.0;
            last_torque_right_nm_ = 0.0;
            last_hold_engaged_    = true;
            last_hold_left_nm_    = hold.left_torque_nm;
            last_hold_right_nm_   = hold.right_torque_nm;
            clearVelocityCmds(ecm);
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(left_joint_, {hold.left_torque_nm});
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(right_joint_, {hold.right_torque_nm});
            return;
        }
        if (last_hold_engaged_)
        {
            clearHoldForceCmds(ecm);
            last_hold_engaged_  = false;
            last_hold_left_nm_  = 0.0;
            last_hold_right_nm_ = 0.0;
        }
    }

    if (cfg_.use_torque_control && coast)
    {
        const auto *lv = ecm.Component<gz::sim::components::JointVelocity>(left_joint_);
        const auto *rv = ecm.Component<gz::sim::components::JointVelocity>(right_joint_);
        const double vel_l = (lv && !lv->Data().empty() && std::isfinite(lv->Data()[0])) ? lv->Data()[0] : 0.0;
        const double vel_r = (rv && !rv->Data().empty() && std::isfinite(rv->Data()[0])) ? rv->Data()[0] : 0.0;
        ramped_left_rad_s_   = (std::abs(vel_l) < kDefaultStopZeroThresh) ? 0.0 : vel_l;
        ramped_right_rad_s_  = (std::abs(vel_r) < kDefaultStopZeroThresh) ? 0.0 : vel_r;
        applied_left_rad_s_  = ramped_left_rad_s_;
        applied_right_rad_s_ = ramped_right_rad_s_;
        const WheelTorqueControlOutput torque =
            wheel_torque_ctrl_.step(WheelDriveMode::Coast, 0.0, 0.0, vel_l, vel_r, dt_s);
        last_torque_left_nm_  = torque.left_torque_nm;
        last_torque_right_nm_ = torque.right_torque_nm;
        clearVelocityCmds(ecm);
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(left_joint_, {torque.left_torque_nm});
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(right_joint_, {torque.right_torque_nm});
        return;
    }

    const double acc =
        active_cmd_.accel_limit_rad_s2 > 0.0 ? active_cmd_.accel_limit_rad_s2 : cfg_.default_accel_rad_s2;
    double dec =
        active_cmd_.decel_limit_rad_s2 > 0.0 ? active_cmd_.decel_limit_rad_s2 : cfg_.default_decel_rad_s2;
    if (!wd_live || fault_halted) dec = std::max(dec, cfg_.default_decel_rad_s2);

    ramped_left_rad_s_  = stepAxisVelocity(ramped_left_rad_s_, tgt_l, acc, dec, dt_s);
    ramped_right_rad_s_ = stepAxisVelocity(ramped_right_rad_s_, tgt_r, acc, dec, dt_s);

    // Exact zero-order-hold discretization of first-order motor lag (tau * dv/dt + v = v_cmd).
    const double alpha = cfg_.tau_motor_s > 1e-6 ? (1.0 - std::exp(-dt_s / cfg_.tau_motor_s)) : 1.0;
    applied_left_rad_s_ += alpha * (ramped_left_rad_s_ - applied_left_rad_s_);
    applied_right_rad_s_ += alpha * (ramped_right_rad_s_ - applied_right_rad_s_);
    if (ramped_left_rad_s_ == 0.0 && std::abs(applied_left_rad_s_) < kDefaultStopZeroThresh)
        applied_left_rad_s_ = 0.0;
    if (ramped_right_rad_s_ == 0.0 && std::abs(applied_right_rad_s_) < kDefaultStopZeroThresh)
        applied_right_rad_s_ = 0.0;
    if (cfg_.max_wheel_radps > 0.0)
    {
        ramped_left_rad_s_   = std::clamp(ramped_left_rad_s_, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
        ramped_right_rad_s_  = std::clamp(ramped_right_rad_s_, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
        applied_left_rad_s_  = std::clamp(applied_left_rad_s_, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
        applied_right_rad_s_ = std::clamp(applied_right_rad_s_, -cfg_.max_wheel_radps, cfg_.max_wheel_radps);
    }

    if (cfg_.use_torque_control)
    {
        const auto *lv = ecm.Component<gz::sim::components::JointVelocity>(left_joint_);
        const auto *rv = ecm.Component<gz::sim::components::JointVelocity>(right_joint_);
        const double vel_l = (lv && !lv->Data().empty() && std::isfinite(lv->Data()[0])) ? lv->Data()[0] : 0.0;
        const double vel_r = (rv && !rv->Data().empty() && std::isfinite(rv->Data()[0])) ? rv->Data()[0] : 0.0;
        const WheelDriveMode mode = active ? WheelDriveMode::Driven : WheelDriveMode::ActiveBrake;
        const WheelTorqueControlOutput torque =
            wheel_torque_ctrl_.step(mode, applied_left_rad_s_, applied_right_rad_s_, vel_l, vel_r, dt_s);
        last_torque_left_nm_  = torque.left_torque_nm;
        last_torque_right_nm_ = torque.right_torque_nm;
        clearVelocityCmds(ecm);
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(left_joint_, {torque.left_torque_nm});
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(right_joint_, {torque.right_torque_nm});
    }
    else
    {
        ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {applied_left_rad_s_});
        ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {applied_right_rad_s_});
    }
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
    prev_bat_left_rad_s_ = prev_bat_right_rad_s_ = 0.0;
    last_hold_engaged_                           = false;
    last_hold_left_nm_                           = 0.0;
    last_hold_right_nm_                          = 0.0;
    last_torque_left_nm_                         = 0.0;
    last_torque_right_nm_                        = 0.0;
    explicit_hold_cmd_.store(false, std::memory_order_release);
    fault_voltage_sag_v_.store(cfg_.fault_voltage_sag_v, std::memory_order_release);
    fault_encoder_dropout_.store(cfg_.fault_encoder_dropout, std::memory_order_release);
    fault_overtemp_stop_.store(cfg_.fault_overtemp_stop, std::memory_order_release);
    encoder_model_.reset(cfg_.noise_seed, buildAsyncClockConfig());
    battery_model_.reset(buildBatteryConfig());
    standstill_hold_.reset(buildHoldConfig());
    wheel_torque_ctrl_.reset(buildTorqueControlConfig());
    last_published_bus_voltage_v_ =
        (cfg_.fault_voltage_sag_v > 0.0) ? cfg_.fault_voltage_sag_v : battery_model_.state().bus_voltage_v;
    battery_undervoltage_         = battery_model_.state().undervoltage;
    gt_formatter_.reset();
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_                         = WheelFaultState{};
        pending_fault_duration_        = false;
        pending_fault_dur_s_           = 0.0;
        pending_native_fault_duration_ = false;
        pending_native_fault_dur_s_    = 0.0;
    }
    if (ecm != nullptr)
    {
        if (cfg_.use_torque_control)
        {
            clearVelocityCmds(*ecm);
            if (left_joint_ != gz::sim::kNullEntity)
                ecm->SetComponentData<gz::sim::components::JointForceCmd>(left_joint_, {0.0});
            if (right_joint_ != gz::sim::kNullEntity)
                ecm->SetComponentData<gz::sim::components::JointForceCmd>(right_joint_, {0.0});
        }
        else
        {
            clearHoldForceCmds(*ecm);
            if (left_joint_ != gz::sim::kNullEntity)
                ecm->SetComponentData<gz::sim::components::JointVelocityCmd>(left_joint_, {0.0});
            if (right_joint_ != gz::sim::kNullEntity)
                ecm->SetComponentData<gz::sim::components::JointVelocityCmd>(right_joint_, {0.0});
        }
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
    bool            fault_expired        = false;
    WheelFaultState expired_fault_snap{};
    bool            native_fault_expired = false;
    uint32_t        expired_native_mask  = 0u;
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (pending_fault_duration_)
        {
            fault_.expire_sim_ns    = sim_ns + static_cast<int64_t>(std::llround(pending_fault_dur_s_ * 1e9));
            pending_fault_duration_ = false;
        }
        if (pending_native_fault_duration_)
        {
            fault_.native_expire_sim_ns =
                sim_ns + static_cast<int64_t>(std::llround(pending_native_fault_dur_s_ * 1e9));
            pending_native_fault_duration_ = false;
        }
        if (fault_.expire_sim_ns > 0 && sim_ns >= fault_.expire_sim_ns)
        {
            fault_expired          = true;
            expired_fault_snap     = fault_;
            fault_.slip_multiplier = 1.0;
            fault_.encoder_dropout = false;
            fault_.stream_silence  = false;
            fault_.expire_sim_ns   = 0;
        }
        if (fault_.native_expire_sim_ns > 0 && sim_ns >= fault_.native_expire_sim_ns)
        {
            native_fault_expired        = true;
            expired_native_mask         = fault_.native_fault_mask;
            fault_.native_fault_mask    = 0u;
            fault_.native_expire_sim_ns = 0;
        }
        f_snap = fault_;
    }
    if (fault_expired)
    {
        gzmsg << "[DiffDriveFidelityPlugin] wheel fault timer expired at sim_ns=" << sim_ns
              << " (cleared slip_mult=" << expired_fault_snap.slip_multiplier
              << " enc_drop=" << (expired_fault_snap.encoder_dropout ? 1 : 0)
              << " silence=" << (expired_fault_snap.stream_silence ? 1 : 0) << ")" << std::endl;
    }
    if (native_fault_expired)
    {
        gzmsg << "[DiffDriveFidelityPlugin] native drive fault timer expired at sim_ns=" << sim_ns
              << " (cleared native_mask=0x" << std::hex << expired_native_mask << std::dec << ")" << std::endl;
    }

    const auto *lp = ecm.Component<gz::sim::components::JointPosition>(left_joint_);
    const auto *rp = ecm.Component<gz::sim::components::JointPosition>(right_joint_);
    if (!lp || lp->Data().empty() || !rp || rp->Data().empty()) return;

    const bool effective_enc_dropout =
        f_snap.encoder_dropout || fault_encoder_dropout_.load(std::memory_order_acquire);
    const bool overtemp_stop = fault_overtemp_stop_.load(std::memory_order_acquire);

    encoder_model_.step(cfg_, lp->Data()[0], rp->Data()[0], dt_s, f_snap.slip_multiplier, effective_enc_dropout, sim_ns);

    if (cfg_.enable_battery_discharge)
    {
        const double acc_l = (applied_left_rad_s_ - prev_bat_left_rad_s_) / dt_s;
        const double acc_r = (applied_right_rad_s_ - prev_bat_right_rad_s_) / dt_s;
        prev_bat_left_rad_s_  = applied_left_rad_s_;
        prev_bat_right_rad_s_ = applied_right_rad_s_;
        const BatteryDischargeState &bat =
            battery_model_.step(dt_s, applied_left_rad_s_, applied_right_rad_s_, acc_l, acc_r, last_hold_engaged_);
        battery_undervoltage_ = bat.undervoltage;
    }

    if (sim_ns - last_state_ns_ < state_period_ns_) return;
    const bool   has_prev_state = last_state_ns_ > 0;
    const double pub_dt_s       = has_prev_state ? static_cast<double>(sim_ns - last_state_ns_) * 1e-9 : dt_s;
    last_state_ns_              = sim_ns;

    double pub_left_vel_rad_s  = 0.0;
    double pub_right_vel_rad_s = 0.0;
    encoder_model_.consumePublishWindow(has_prev_state ? pub_dt_s : 0.0, pub_left_vel_rad_s, pub_right_vel_rad_s);

    uint32_t fault_mask = 0u;
    if (f_snap.slip_multiplier > 1.01) fault_mask |= kSimDiagFaultSlipBit;
    if (effective_enc_dropout) fault_mask |= kSimDiagFaultEncDropoutBit;
    fault_mask |= (f_snap.native_fault_mask & kNativeFaultMask);
    if (battery_undervoltage_) fault_mask |= kNativeFaultUndervoltBit;
    if (overtemp_stop) fault_mask |= kNativeFaultOvertempBit;

    if (!f_snap.stream_silence)
        publishWheelState(sim_ns, last_applied_enabled_, fault_mask, pub_left_vel_rad_s, pub_right_vel_rad_s);
    publishGroundTruth(sim_ns, gz::sim::worldPose(base_link_, ecm), pub_dt_s);
}

void DiffDriveFidelityPlugin::publishWheelState(int64_t sim_ns, bool enabled, uint32_t fault_mask,
                                                double left_vel_rad_s, double right_vel_rad_s)
{
    double raw_left_pos_rad  = 0.0;
    double raw_right_pos_rad = 0.0;
    double left_vel          = left_vel_rad_s;
    double right_vel         = right_vel_rad_s;
    encoder_model_.resolvePublishedSample(raw_left_pos_rad, raw_right_pos_rad, left_vel, right_vel);
    PluginWheelStatePacket pkt;
    pkt.sim_ns          = sim_ns;
    pkt.left_pos_rad    = encoder_model_.quantize(cfg_.encoder_ticks_per_rev, raw_left_pos_rad);
    pkt.right_pos_rad   = encoder_model_.quantize(cfg_.encoder_ticks_per_rev, raw_right_pos_rad);
    if (cfg_.encoder_ticks_per_rev > 0u)
    {
        const double standstill_zero_rad_s = std::max(kDefaultStopZeroThresh, 0.5 * cfg_.deadband_rad_s);
        if (ramped_left_rad_s_ == 0.0 && applied_left_rad_s_ == 0.0 && std::abs(left_vel) < standstill_zero_rad_s)
            left_vel = 0.0;
        if (ramped_right_rad_s_ == 0.0 && applied_right_rad_s_ == 0.0 && std::abs(right_vel) < standstill_zero_rad_s)
            right_vel = 0.0;
    }
    pkt.left_vel_rad_s  = left_vel;
    pkt.right_vel_rad_s = right_vel;
    if (last_hold_engaged_)
    {
        pkt.left_effort_nm  = last_hold_left_nm_;
        pkt.right_effort_nm = last_hold_right_nm_;
    }
    else if (cfg_.use_torque_control)
    {
        pkt.left_effort_nm  = last_torque_left_nm_;
        pkt.right_effort_nm = last_torque_right_nm_;
    }
    else
    {
        pkt.left_effort_nm  = 0.25 * (ramped_left_rad_s_ - applied_left_rad_s_);
        pkt.right_effort_nm = 0.25 * (ramped_right_rad_s_ - applied_right_rad_s_);
    }
    double       bus_v = cfg_.enable_battery_discharge ? battery_model_.state().bus_voltage_v : cfg_.bus_voltage_v;
    const double sag_v = fault_voltage_sag_v_.load(std::memory_order_acquire);
    if (std::isfinite(sag_v) && sag_v > 0.0) bus_v = sag_v;
    pkt.bus_voltage_v = bus_v;
    pkt.enabled_byte    = static_cast<uint8_t>(enabled ? 1u : 0u);
    pkt.fault_mask      = fault_mask;

    gz::msgs::Bytes out;
    out.set_data(encodePluginWheelState(pkt));
    state_pub_.Publish(out);
    ++published_state_count_;
    last_published_fault_mask_    = fault_mask;
    last_published_bus_voltage_v_ = pkt.bus_voltage_v;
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
