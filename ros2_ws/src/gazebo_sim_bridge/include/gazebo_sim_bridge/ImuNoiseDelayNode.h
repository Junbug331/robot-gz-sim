#pragma once

// ROS 2 node modeling IMU white noise, continuous bias random walk, arbitrary b_T_imu mount
// rotation, configurable transport delay + jitter, and runtime bias-step / silence fault injection.

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <random>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "gazebo_sim_policy/ImuNoiseModel.h"
#include "gazebo_sim_policy/TimedReleaseQueue.h"

namespace gazebo_sim_bridge
{

class ImuNoiseDelayNode final : public rclcpp::Node
{
public:
    explicit ImuNoiseDelayNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~ImuNoiseDelayNode() override;

    uint32_t resolvedNoiseSeed() const { return noise_seed_; }
    uint32_t resolvedJitterSeed() const { return jitter_seed_; }

private:
    void           onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void           onFault(const std_msgs::msg::String::SharedPtr msg);
    void           onReset(const std_msgs::msg::Empty::SharedPtr msg);
    static int64_t steadyNowNs();

    gazebo_sim::ImuNoiseConfig cfg_{};
    gazebo_sim::ImuNoiseModel  model_{};
    uint32_t                   noise_seed_          = 0u;
    uint32_t                   jitter_seed_         = 0u;
    double                     stamp_latency_s_     = 0.011;
    double                     latency_jitter_s_    = 0.001;
    bool                       use_sim_time_stamp_  = false;
    int64_t                    last_sample_mono_ns_ = 0;
    int64_t                    last_raw_sim_ns_     = 0;

    std::mutex                            state_mtx_;
    int64_t                               last_out_stamp_ns_      = 0;
    std::chrono::steady_clock::time_point last_release_tp_{};
    bool                                  has_last_release_       = false;
    double                                fault_gyro_z_step_      = 0.0;
    double                                fault_accel_x_step_     = 0.0;
    bool                                  fault_silence_          = false;
    std::chrono::steady_clock::time_point fault_expire_at_{};
    bool                                  fault_has_expiry_       = false;
    bool                                  pending_fault_duration_ = false;
    double                                pending_fault_dur_s_    = 0.0;
    int64_t                               fault_expire_sim_ns_    = 0;

    std::mt19937                                                       rng_{};
    std::normal_distribution<double>                                   normal_{0.0, 1.0};
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                out_pub_;
    std::unique_ptr<gazebo_sim::TimedReleaseQueue<sensor_msgs::msg::Imu>> release_queue_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr             raw_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr             fault_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr              reset_sub_;
};

}  // namespace gazebo_sim_bridge
