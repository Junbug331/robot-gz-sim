#include "DiffDriveFidelityPlugin.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <cctype>
#include <cmath>
#include <sstream>
#include <string>

#include <gz/common/Console.hh>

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

    const WatchdogClampResult wd = clampWatchdogMs(watchdog_ms, cfg_.default_watchdog_ms);
    int64_t fresh_now_ns         = steadyNowNs();
    if (cfg_.use_sim_time_clock)
    {
        const int64_t s_ns = last_sim_ns_atomic_.load(std::memory_order_acquire);
        fresh_now_ns       = s_ns > 0 ? s_ns : stamp_mono_ns;
    }
    const WireFreshnessResult freshness = checkWireCommandFreshness(stamp_mono_ns, fresh_now_ns, wd.effective_ms, why);
    if (!freshness.fresh)
    {
        warnWheelCmdRefused(why);
        return;
    }

    bool rejected_paused = false;
    bool rejected_older  = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (sim_paused_ && !cfg_.lockstep_preserve_cmd_on_pause)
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


}  // namespace gazebo_sim
