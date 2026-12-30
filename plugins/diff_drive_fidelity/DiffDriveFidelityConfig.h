#pragma once

// Configuration parameters for DiffDriveFidelityPlugin parsed from SDF with policy clamps applied.

#include <cstdint>
#include <memory>
#include <string>

#include <sdf/Element.hh>

namespace gazebo_sim
{

struct DiffDriveFidelityConfig
{
    std::string left_joint_name{"left_wheel_joint"};
    std::string right_joint_name{"right_wheel_joint"};
    std::string base_link_name{"base_link"};
    std::string cmd_topic{"/gazebo_sim/wheel_cmd"};
    std::string state_topic{"/gazebo_sim/wheel_state"};
    std::string gt_topic{"/gazebo_sim/ground_truth"};
    std::string fault_topic{"/gazebo_sim/fault/wheel"};
    std::string fault_voltage_sag_topic;
    std::string fault_encoder_dropout_topic;
    std::string fault_overtemp_stop_topic;
    std::string hold_cmd_topic;
    std::string reset_topic;
    uint32_t    noise_seed = 0u;

    double   wheel_radius_m                   = 0.08;
    double   wheel_separation_m               = 0.50;
    double   delta_r_left                     = 0.005;
    double   delta_r_right                    = -0.004;
    double   effective_wheelbase_scale        = 1.04;
    double   default_accel_rad_s2             = 12.0;
    double   default_decel_rad_s2             = 16.0;
    double   max_wheel_speed_rad_s            = 25.0;
    // Optional motor-drive electrical speed ceiling [rad/s] (<= 0 disables; e.g. VESC max_erpm ceiling).
    double   max_wheel_radps                  = 0.0;
    double   tau_motor_s                      = 0.04;
    // Opt-in pure fieldbus/drive command transport delay [s] (<= 0 disables; max 0.25 s).
    double   cmd_delay_s                      = 0.0;
    double   deadband_rad_s                   = 0.05;
    uint32_t default_watchdog_ms              = 400u;
    bool     unsafe_disable_watchdog_for_red  = false;
    uint32_t encoder_ticks_per_rev            = 4096u;
    // Opt-in velocity telemetry quantization [rad/s] and first-order speed-estimator filter [s] (<= 0 disables).
    double   vel_quant_rad_s                  = 0.0;
    double   vel_filter_tau_s                 = 0.0;
    double   slip_noise_lon_std               = 0.008;
    double   slip_noise_yaw_std               = 0.015;
    double   slip_bias_lon_rw_std             = 0.0;
    double   slip_bias_yaw_rw_std             = 0.0;
    double   slip_bias_corr_len_rad           = 20.0;
    double   start_stop_lurch_bias_rad        = 0.0;
    double   yaw_rate_slip_onset_rad_s        = 0.35;
    double   yaw_rate_slip_quad               = 0.0;
    // Opt-in physical rotational floor-scrub drift [m per 360-deg turn] (Rayleigh std ~ 0.54 * mean; 0 = disabled).
    double   turn_slip_drift_m_per_rev        = 0.0;
    double   bus_voltage_v                    = 48.0;
    double   state_rate_hz                    = 100.0;

    // Opt-in independent per-wheel telemetry latch clocks (<= 0 disables; e.g. 50.0 Hz dual VESC CAN).
    double   wheel_async_dual_clock_hz        = 0.0;
    double   wheel_async_right_phase_s        = -1.0;
    double   wheel_async_clock_drift_ppm      = 100.0;

    // Opt-in sporadic brief wheel-readout hiccups (<= 0 disables with zero RNG draws).
    double   wheel_dropout_rate_hz            = 0.0;
    double   wheel_dropout_min_s              = 0.0;
    double   wheel_dropout_max_s              = 0.0;

    // Opt-in battery discharge & internal-resistance voltage sag model (false preserves exact bus_voltage_v).
    bool   enable_battery_discharge         = false;
    double battery_capacity_ah              = 40.0;
    double battery_initial_soc              = 1.0;
    double battery_min_voltage_v            = 0.0;
    double battery_idle_current_a           = 1.5;
    double battery_load_current_per_rad_s   = 0.6;
    double battery_accel_current_per_rad_s2 = 0.15;
    double battery_internal_resistance_ohm  = 0.035;
    double battery_undervoltage_cutoff_v    = 0.0;

    // Opt-in dock standstill electrical rotor-lock holding torque (<= 0 disables).
    double hold_at_dock_torque_nm      = 0.0;
    double hold_engage_max_speed_rad_s = 0.45;
    double hold_kp_nm_per_rad          = 80.0;
    double hold_kd_nm_s_per_rad        = 8.0;
    double hold_current_a              = 5.0;

    // De-energize and brake wheels when a native drive fault bit (bits >= 2) is active.
    bool halt_on_native_fault = true;

    // Opt-in live motor-drive fault hooks (all OFF / nominal by default).
    double fault_voltage_sag_v   = 0.0;
    bool   fault_encoder_dropout = false;
    bool   fault_overtemp_stop   = false;

    // Opt-in PI wheel-speed torque control via JointForceCmd (false preserves kinematic JointVelocityCmd).
    bool   use_torque_control          = false;
    double wheel_kp                    = 4.5;
    double wheel_ki                    = 14.0;
    double max_wheel_torque_nm         = 35.0;
    double max_brake_torque_nm         = 0.0;
    double no_load_wheel_rad_s         = 0.0;
    double tau_current_s               = 0.0;
    double integrator_limit_nm         = 0.0;
    double standstill_integrator_tau_s = 0.20;
    double wheel_drag_bias_left_nm     = 0.0;
    double wheel_drag_bias_right_nm    = 0.0;

    // Opt-in pure simulated-time wire freshness and lockstep pause preservation (default OFF).
    bool   use_sim_time_clock             = false;
    bool   lockstep_preserve_cmd_on_pause = false;
};

void        loadDiffDriveFidelityConfig(const std::shared_ptr<const sdf::Element> &sdf, DiffDriveFidelityConfig &cfg);
std::string deriveFaultTopicPrefix(const std::string &fault_topic);
bool        parseBoolFaultToken(const std::string &raw, bool &out_value);
bool        parseVoltageSagToken(const std::string &raw, double &out_v);

}  // namespace gazebo_sim
