#include "DiffDriveFidelityConfig.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <ostream>

#include <gz/common/Console.hh>

namespace gazebo_sim
{

void loadDiffDriveFidelityConfig(const std::shared_ptr<const sdf::Element> &sdf, DiffDriveFidelityConfig &cfg)
{
    if (!sdf) return;

    if (sdf->HasElement("left_joint")) cfg.left_joint_name = sdf->Get<std::string>("left_joint");
    if (sdf->HasElement("right_joint")) cfg.right_joint_name = sdf->Get<std::string>("right_joint");
    if (sdf->HasElement("base_link")) cfg.base_link_name = sdf->Get<std::string>("base_link");
    if (sdf->HasElement("cmd_topic")) cfg.cmd_topic = sdf->Get<std::string>("cmd_topic");
    if (sdf->HasElement("state_topic")) cfg.state_topic = sdf->Get<std::string>("state_topic");
    if (sdf->HasElement("ground_truth_topic")) cfg.gt_topic = sdf->Get<std::string>("ground_truth_topic");
    if (sdf->HasElement("fault_topic")) cfg.fault_topic = sdf->Get<std::string>("fault_topic");
    if (sdf->HasElement("fault_voltage_sag_topic"))
        cfg.fault_voltage_sag_topic = sdf->Get<std::string>("fault_voltage_sag_topic");
    if (sdf->HasElement("fault_encoder_dropout_topic"))
        cfg.fault_encoder_dropout_topic = sdf->Get<std::string>("fault_encoder_dropout_topic");
    if (sdf->HasElement("fault_overtemp_stop_topic"))
        cfg.fault_overtemp_stop_topic = sdf->Get<std::string>("fault_overtemp_stop_topic");
    if (sdf->HasElement("hold_cmd_topic")) cfg.hold_cmd_topic = sdf->Get<std::string>("hold_cmd_topic");
    if (sdf->HasElement("reset_topic")) cfg.reset_topic = sdf->Get<std::string>("reset_topic");
    if (sdf->HasElement("noise_seed")) cfg.noise_seed = sdf->Get<unsigned int>("noise_seed");

    if (sdf->HasElement("wheel_radius_m"))
        cfg.wheel_radius_m = std::max(0.01, sdf->Get<double>("wheel_radius_m"));
    if (sdf->HasElement("wheel_separation_m"))
        cfg.wheel_separation_m = std::max(0.05, sdf->Get<double>("wheel_separation_m"));
    if (sdf->HasElement("delta_r_left")) cfg.delta_r_left = sdf->Get<double>("delta_r_left");
    if (sdf->HasElement("delta_r_right")) cfg.delta_r_right = sdf->Get<double>("delta_r_right");
    if (sdf->HasElement("effective_wheelbase_scale"))
        cfg.effective_wheelbase_scale = std::max(0.5, sdf->Get<double>("effective_wheelbase_scale"));
    if (sdf->HasElement("accel_limit_rad_s2"))
        cfg.default_accel_rad_s2 = std::max(0.1, sdf->Get<double>("accel_limit_rad_s2"));
    if (sdf->HasElement("decel_limit_rad_s2"))
        cfg.default_decel_rad_s2 = std::max(0.1, sdf->Get<double>("decel_limit_rad_s2"));

    if (sdf->HasElement("max_wheel_speed_rad_s"))
    {
        const double raw_max = sdf->Get<double>("max_wheel_speed_rad_s");
        if (!std::isfinite(raw_max) || raw_max <= 0.0 || raw_max > kMaxWheelSpeedRadS)
        {
            cfg.max_wheel_speed_rad_s = kMaxWheelSpeedRadS;
            gzwarn << "[DiffDriveFidelityPlugin] SDF max_wheel_speed_rad_s=" << raw_max
                   << " clamped to " << cfg.max_wheel_speed_rad_s << " rad/s" << std::endl;
        }
        else
        {
            cfg.max_wheel_speed_rad_s = raw_max;
        }
    }

    if (sdf->HasElement("max_wheel_radps"))
    {
        const double raw_elec = sdf->Get<double>("max_wheel_radps");
        if (std::isfinite(raw_elec) && raw_elec >= 0.0)
        {
            cfg.max_wheel_radps = raw_elec;
        }
        else
        {
            gzwarn << "[DiffDriveFidelityPlugin] ignored invalid SDF max_wheel_radps=" << raw_elec
                   << " (expected finite >= 0.0; keeping " << cfg.max_wheel_radps << " rad/s)" << std::endl;
        }
    }

    if (sdf->HasElement("tau_motor_s")) cfg.tau_motor_s = std::max(0.0, sdf->Get<double>("tau_motor_s"));
    if (sdf->HasElement("cmd_delay_s"))
    {
        const double raw = sdf->Get<double>("cmd_delay_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.cmd_delay_s = std::clamp(raw, 0.0, 0.25);
    }
    if (sdf->HasElement("deadband_rad_s")) cfg.deadband_rad_s = std::max(0.0, sdf->Get<double>("deadband_rad_s"));

    if (sdf->HasElement("default_watchdog_ms"))
    {
        const uint32_t raw_default_ms = sdf->Get<unsigned int>("default_watchdog_ms");
        cfg.default_watchdog_ms       = std::clamp(raw_default_ms, kMinWatchdogMs, kMaxWatchdogMs);
        if (raw_default_ms != cfg.default_watchdog_ms)
        {
            gzwarn << "[DiffDriveFidelityPlugin] SDF default_watchdog_ms=" << raw_default_ms
                   << " clamped to " << cfg.default_watchdog_ms << " ms (bounds ["
                   << kMinWatchdogMs << ", " << kMaxWatchdogMs << "])" << std::endl;
        }
    }

    if (sdf->HasElement("unsafe_disable_watchdog_for_red_test"))
    {
        cfg.unsafe_disable_watchdog_for_red = sdf->Get<bool>("unsafe_disable_watchdog_for_red_test");
        if (cfg.unsafe_disable_watchdog_for_red)
        {
            gzwarn << "[DiffDriveFidelityPlugin] UNSAFE TEST MODE: watchdog disabled for RED verification"
                   << std::endl;
        }
    }

    if (sdf->HasElement("encoder_ticks_per_rev"))
        cfg.encoder_ticks_per_rev = sdf->Get<unsigned int>("encoder_ticks_per_rev");
    if (sdf->HasElement("vel_quant_rad_s"))
    {
        const double raw = sdf->Get<double>("vel_quant_rad_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.vel_quant_rad_s = raw;
    }
    if (sdf->HasElement("vel_filter_tau_s"))
    {
        const double raw = sdf->Get<double>("vel_filter_tau_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.vel_filter_tau_s = std::clamp(raw, 0.0, 0.5);
    }
    if (sdf->HasElement("slip_noise_lon_std"))
        cfg.slip_noise_lon_std = std::max(0.0, sdf->Get<double>("slip_noise_lon_std"));
    if (sdf->HasElement("slip_noise_yaw_std"))
        cfg.slip_noise_yaw_std = std::max(0.0, sdf->Get<double>("slip_noise_yaw_std"));
    if (sdf->HasElement("slip_bias_lon_rw_std"))
        cfg.slip_bias_lon_rw_std = std::max(0.0, sdf->Get<double>("slip_bias_lon_rw_std"));
    if (sdf->HasElement("slip_bias_yaw_rw_std"))
        cfg.slip_bias_yaw_rw_std = std::max(0.0, sdf->Get<double>("slip_bias_yaw_rw_std"));
    if (sdf->HasElement("slip_bias_corr_len_rad"))
    {
        const double raw_len = sdf->Get<double>("slip_bias_corr_len_rad");
        if (std::isfinite(raw_len) && raw_len > 0.0) cfg.slip_bias_corr_len_rad = raw_len;
    }
    if (sdf->HasElement("start_stop_lurch_bias_rad"))
    {
        const double raw_lurch = sdf->Get<double>("start_stop_lurch_bias_rad");
        if (std::isfinite(raw_lurch)) cfg.start_stop_lurch_bias_rad = raw_lurch;
    }
    if (sdf->HasElement("yaw_rate_slip_onset_rad_s"))
    {
        const double raw_onset = sdf->Get<double>("yaw_rate_slip_onset_rad_s");
        if (std::isfinite(raw_onset) && raw_onset >= 0.0) cfg.yaw_rate_slip_onset_rad_s = raw_onset;
    }
    if (sdf->HasElement("yaw_rate_slip_quad"))
    {
        const double raw_quad = sdf->Get<double>("yaw_rate_slip_quad");
        if (std::isfinite(raw_quad) && raw_quad >= 0.0) cfg.yaw_rate_slip_quad = raw_quad;
    }
    if (sdf->HasElement("turn_slip_drift_m_per_rev"))
    {
        const double raw_drift = sdf->Get<double>("turn_slip_drift_m_per_rev");
        if (std::isfinite(raw_drift) && raw_drift >= 0.0)
            cfg.turn_slip_drift_m_per_rev = std::clamp(raw_drift, 0.0, 0.10);
    }
    if (sdf->HasElement("bus_voltage_v")) cfg.bus_voltage_v = sdf->Get<double>("bus_voltage_v");
    if (sdf->HasElement("state_rate_hz"))
        cfg.state_rate_hz = std::clamp(sdf->Get<double>("state_rate_hz"), 10.0, 250.0);
    if (sdf->HasElement("wheel_async_dual_clock_hz"))
    {
        const double raw = sdf->Get<double>("wheel_async_dual_clock_hz");
        if (std::isfinite(raw) && raw >= 0.0)
            cfg.wheel_async_dual_clock_hz = (raw > 0.0) ? std::clamp(raw, 5.0, 250.0) : 0.0;
    }
    if (sdf->HasElement("wheel_async_right_phase_s"))
    {
        const double raw = sdf->Get<double>("wheel_async_right_phase_s");
        if (std::isfinite(raw)) cfg.wheel_async_right_phase_s = raw;
    }
    if (sdf->HasElement("wheel_async_clock_drift_ppm"))
    {
        const double raw = sdf->Get<double>("wheel_async_clock_drift_ppm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_async_clock_drift_ppm = std::clamp(raw, 0.0, 2000.0);
    }
    if (sdf->HasElement("wheel_dropout_rate_hz"))
    {
        const double raw = sdf->Get<double>("wheel_dropout_rate_hz");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_dropout_rate_hz = std::clamp(raw, 0.0, 100.0);
    }
    if (sdf->HasElement("wheel_dropout_min_s"))
    {
        const double raw = sdf->Get<double>("wheel_dropout_min_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_dropout_min_s = std::clamp(raw, 0.0, 60.0);
    }
    if (sdf->HasElement("wheel_dropout_max_s"))
    {
        const double raw = sdf->Get<double>("wheel_dropout_max_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_dropout_max_s = std::clamp(raw, 0.0, 60.0);
    }

    if (sdf->HasElement("enable_battery_discharge"))
        cfg.enable_battery_discharge = sdf->Get<bool>("enable_battery_discharge");
    if (sdf->HasElement("battery_capacity_ah"))
    {
        const double raw = sdf->Get<double>("battery_capacity_ah");
        if (std::isfinite(raw) && raw > 0.0) cfg.battery_capacity_ah = raw;
    }
    if (sdf->HasElement("battery_initial_soc"))
    {
        const double raw = sdf->Get<double>("battery_initial_soc");
        if (std::isfinite(raw)) cfg.battery_initial_soc = std::clamp(raw, 0.0, 1.0);
    }
    if (sdf->HasElement("battery_min_voltage_v"))
    {
        const double raw = sdf->Get<double>("battery_min_voltage_v");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_min_voltage_v = raw;
    }
    if (sdf->HasElement("battery_idle_current_a"))
    {
        const double raw = sdf->Get<double>("battery_idle_current_a");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_idle_current_a = raw;
    }
    if (sdf->HasElement("battery_load_current_per_rad_s"))
    {
        const double raw = sdf->Get<double>("battery_load_current_per_rad_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_load_current_per_rad_s = raw;
    }
    if (sdf->HasElement("battery_accel_current_per_rad_s2"))
    {
        const double raw = sdf->Get<double>("battery_accel_current_per_rad_s2");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_accel_current_per_rad_s2 = raw;
    }
    if (sdf->HasElement("battery_internal_resistance_ohm"))
    {
        const double raw = sdf->Get<double>("battery_internal_resistance_ohm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_internal_resistance_ohm = raw;
    }
    if (sdf->HasElement("battery_undervoltage_cutoff_v"))
    {
        const double raw = sdf->Get<double>("battery_undervoltage_cutoff_v");
        if (std::isfinite(raw) && raw >= 0.0) cfg.battery_undervoltage_cutoff_v = raw;
    }

    if (sdf->HasElement("hold_at_dock_torque_nm"))
    {
        const double raw = sdf->Get<double>("hold_at_dock_torque_nm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.hold_at_dock_torque_nm = raw;
    }
    if (sdf->HasElement("dock_hold_torque_nm"))
    {
        const double raw = sdf->Get<double>("dock_hold_torque_nm");
        if (std::isfinite(raw) && raw >= 0.0)
        {
            cfg.hold_at_dock_torque_nm = raw;
        }
        else
        {
            gzwarn << "[DiffDriveFidelityPlugin] ignored invalid SDF dock_hold_torque_nm=" << raw
                   << " (expected finite >= 0.0; keeping " << cfg.hold_at_dock_torque_nm << " N*m)" << std::endl;
        }
    }
    if (sdf->HasElement("hold_engage_max_speed_rad_s"))
    {
        const double raw = sdf->Get<double>("hold_engage_max_speed_rad_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.hold_engage_max_speed_rad_s = raw;
    }
    if (sdf->HasElement("hold_kp_nm_per_rad"))
    {
        const double raw = sdf->Get<double>("hold_kp_nm_per_rad");
        if (std::isfinite(raw) && raw >= 0.0) cfg.hold_kp_nm_per_rad = raw;
    }
    if (sdf->HasElement("hold_kd_nm_s_per_rad"))
    {
        const double raw = sdf->Get<double>("hold_kd_nm_s_per_rad");
        if (std::isfinite(raw) && raw >= 0.0) cfg.hold_kd_nm_s_per_rad = raw;
    }
    if (sdf->HasElement("hold_current_a"))
    {
        const double raw = sdf->Get<double>("hold_current_a");
        if (std::isfinite(raw) && raw >= 0.0) cfg.hold_current_a = raw;
    }
    if (sdf->HasElement("halt_on_native_fault"))
        cfg.halt_on_native_fault = sdf->Get<bool>("halt_on_native_fault");

    if (sdf->HasElement("fault_voltage_sag_v"))
    {
        const double raw = sdf->Get<double>("fault_voltage_sag_v");
        if (std::isfinite(raw) && raw >= 0.0)
        {
            cfg.fault_voltage_sag_v = raw;
        }
        else
        {
            gzwarn << "[DiffDriveFidelityPlugin] ignored invalid SDF fault_voltage_sag_v=" << raw
                   << " (expected finite >= 0.0; keeping " << cfg.fault_voltage_sag_v << " V)" << std::endl;
        }
    }
    if (sdf->HasElement("fault_encoder_dropout"))
        cfg.fault_encoder_dropout = sdf->Get<bool>("fault_encoder_dropout");
    if (sdf->HasElement("fault_overtemp_stop"))
        cfg.fault_overtemp_stop = sdf->Get<bool>("fault_overtemp_stop");

    if (sdf->HasElement("use_torque_control"))
        cfg.use_torque_control = sdf->Get<bool>("use_torque_control");
    if (sdf->HasElement("wheel_kp"))
    {
        const double raw = sdf->Get<double>("wheel_kp");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_kp = raw;
    }
    if (sdf->HasElement("wheel_ki"))
    {
        const double raw = sdf->Get<double>("wheel_ki");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_ki = raw;
    }
    if (sdf->HasElement("max_wheel_torque_nm"))
    {
        const double raw = sdf->Get<double>("max_wheel_torque_nm");
        if (std::isfinite(raw) && raw > 0.0) cfg.max_wheel_torque_nm = raw;
    }
    if (sdf->HasElement("max_brake_torque_nm"))
    {
        const double raw = sdf->Get<double>("max_brake_torque_nm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.max_brake_torque_nm = raw;
    }
    if (sdf->HasElement("no_load_wheel_rad_s"))
    {
        const double raw = sdf->Get<double>("no_load_wheel_rad_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.no_load_wheel_rad_s = raw;
    }
    if (sdf->HasElement("tau_current_s"))
    {
        const double raw = sdf->Get<double>("tau_current_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.tau_current_s = std::clamp(raw, 0.0, 0.25);
    }
    if (sdf->HasElement("integrator_limit_nm"))
    {
        const double raw = sdf->Get<double>("integrator_limit_nm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.integrator_limit_nm = raw;
    }
    if (sdf->HasElement("standstill_integrator_tau_s"))
    {
        const double raw = sdf->Get<double>("standstill_integrator_tau_s");
        if (std::isfinite(raw) && raw >= 0.0) cfg.standstill_integrator_tau_s = raw;
    }
    if (sdf->HasElement("wheel_drag_bias_left_nm"))
    {
        const double raw = sdf->Get<double>("wheel_drag_bias_left_nm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_drag_bias_left_nm = raw;
    }
    if (sdf->HasElement("wheel_drag_bias_right_nm"))
    {
        const double raw = sdf->Get<double>("wheel_drag_bias_right_nm");
        if (std::isfinite(raw) && raw >= 0.0) cfg.wheel_drag_bias_right_nm = raw;
    }
    if (sdf->HasElement("use_sim_time_clock"))
    {
        cfg.use_sim_time_clock = sdf->Get<bool>("use_sim_time_clock");
    }
    else if (const char *env = std::getenv("GAZEBO_SIM_USE_SIM_TIME_CLOCK"))
    {
        bool parsed = false;
        if (parseBoolFaultToken(env, parsed)) cfg.use_sim_time_clock = parsed;
    }
    if (sdf->HasElement("lockstep_preserve_cmd_on_pause"))
    {
        cfg.lockstep_preserve_cmd_on_pause = sdf->Get<bool>("lockstep_preserve_cmd_on_pause");
    }
    else if (const char *env = std::getenv("GAZEBO_SIM_LOCKSTEP"))
    {
        bool parsed = false;
        if (parseBoolFaultToken(env, parsed)) cfg.lockstep_preserve_cmd_on_pause = parsed;
    }
}

namespace
{

std::string toLowerAsciiConfig(const std::string &raw)
{
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) out.push_back(static_cast<char>(std::tolower(c)));
    return out;
}

}  // namespace

std::string deriveFaultTopicPrefix(const std::string &fault_topic)
{
    const std::size_t slash = fault_topic.rfind('/');
    if (slash == std::string::npos || slash == 0u) return "/gazebo_sim/fault";
    return fault_topic.substr(0u, slash);
}

bool parseBoolFaultToken(const std::string &raw, bool &out_value)
{
    const std::string tok = toLowerAsciiConfig(raw);
    if (tok == "1" || tok == "true" || tok == "on")
    {
        out_value = true;
        return true;
    }
    if (tok == "0" || tok == "false" || tok == "off" || tok == "clear" || tok == "none")
    {
        out_value = false;
        return true;
    }
    return false;
}

bool parseVoltageSagToken(const std::string &raw, double &out_v)
{
    const std::string tok = toLowerAsciiConfig(raw);
    if (tok == "0" || tok == "off" || tok == "clear" || tok == "none" || tok == "nominal")
    {
        out_v = 0.0;
        return true;
    }
    try
    {
        std::size_t  pos = 0u;
        const double val = std::stod(tok, &pos);
        if (pos != tok.size() || !std::isfinite(val) || val < 0.0) return false;
        out_v = val;
        return true;
    }
    catch (...)
    {
        return false;
    }
}

}  // namespace gazebo_sim
