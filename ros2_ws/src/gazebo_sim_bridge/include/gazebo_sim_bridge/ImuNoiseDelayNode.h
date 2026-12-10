#pragma once

// ROS 2 node modeling IMU white noise, continuous bias random walk, arbitrary b_T_imu mount
// rotation, configurable transport delay + jitter, and runtime bias-step / silence fault injection.

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <random>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "gazebo_sim_policy/ImuNoiseModel.h"

namespace gazebo_sim_bridge
{

class ImuNoiseDelayNode final : public rclcpp::Node
{
public:
    explicit ImuNoiseDelayNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    struct DelayedSample
    {
        std::chrono::steady_clock::time_point release_at;
        sensor_msgs::msg::Imu                 msg;
    };

    void onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void onFault(const std_msgs::msg::String::SharedPtr msg);
    void onReset(const std_msgs::msg::Empty::SharedPtr msg);
    void drainDelayQueue();
    static int64_t steadyNowNs();

    gazebo_sim::ImuNoiseConfig cfg_{};
    gazebo_sim::ImuNoiseModel  model_{0x494D5531u};
    uint32_t                   noise_seed_  = 0x494D5531u;
    uint32_t                   jitter_seed_ = 0x494D5531u;
    double                    stamp_latency_s_  = 0.011;
    double                    latency_jitter_s_ = 0.001;
    int64_t                   last_sample_mono_ns_ = 0;

    double                                fault_gyro_z_step_ = 0.0;
    double                                fault_accel_x_step_ = 0.0;
    bool                                  fault_silence_     = false;
    std::chrono::steady_clock::time_point fault_expire_at_{};
    bool                                  fault_has_expiry_  = false;

    std::mt19937                     rng_{0x494D5531u};
    std::normal_distribution<double> normal_{0.0, 1.0};
    std::deque<DelayedSample>        queue_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr raw_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr  reset_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr    out_pub_;
    rclcpp::TimerBase::SharedPtr                           drain_timer_;
};

}  // namespace gazebo_sim_bridge
