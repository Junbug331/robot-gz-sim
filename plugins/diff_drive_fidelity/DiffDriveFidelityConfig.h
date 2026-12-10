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
    std::string reset_topic;
    uint32_t    noise_seed = 0x44445256u;

    double   wheel_radius_m                   = 0.08;
    double   wheel_separation_m               = 0.50;
    double   delta_r_left                     = 0.005;
    double   delta_r_right                    = -0.004;
    double   effective_wheelbase_scale        = 1.04;
    double   default_accel_rad_s2             = 12.0;
    double   default_decel_rad_s2             = 16.0;
    double   max_wheel_speed_rad_s            = 25.0;
    double   tau_motor_s                      = 0.04;
    double   deadband_rad_s                   = 0.05;
    uint32_t default_watchdog_ms              = 400u;
    bool     unsafe_disable_watchdog_for_red  = false;
    uint32_t encoder_ticks_per_rev            = 4096u;
    double   slip_noise_lon_std               = 0.008;
    double   slip_noise_yaw_std               = 0.015;
    double   slip_bias_lon_rw_std             = 0.0;
    double   slip_bias_yaw_rw_std             = 0.0;
    double   slip_bias_corr_len_rad           = 20.0;
    double   start_stop_lurch_bias_rad        = 0.0;
    double   bus_voltage_v                    = 48.0;
    double   state_rate_hz                    = 100.0;
};

void loadDiffDriveFidelityConfig(const std::shared_ptr<const sdf::Element> &sdf, DiffDriveFidelityConfig &cfg);

}  // namespace gazebo_sim
