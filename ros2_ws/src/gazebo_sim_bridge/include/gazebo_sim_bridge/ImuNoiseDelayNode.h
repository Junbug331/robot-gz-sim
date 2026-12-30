#pragma once

// ROS 2 node modeling IMU white noise, continuous bias random walk, arbitrary b_T_imu mount
// rotation, configurable transport delay + jitter, and runtime bias-step / silence fault injection.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <random>
#include <string>

#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "gazebo_sim_policy/ImuNoiseModel.h"
#include "gazebo_sim_policy/SimRateScaler.h"
#include "gazebo_sim_policy/SimTimedReleaseQueue.h"
#include "gazebo_sim_policy/SporadicDropoutModel.h"
#include "gazebo_sim_policy/TimedReleaseQueue.h"

namespace gazebo_sim_bridge
{

class ImuNoiseDelayNode final : public rclcpp::Node
{
public:
    using DirectImuCallback = std::function<void(const sensor_msgs::msg::Imu &)>;

    explicit ImuNoiseDelayNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                               DirectImuCallback direct_imu_cb = {},
                               const std::atomic<double> *external_sim_rate = nullptr);
    ~ImuNoiseDelayNode() override;

    uint32_t resolvedNoiseSeed() const { return noise_seed_; }
    uint32_t resolvedJitterSeed() const { return jitter_seed_; }

    void clearDirectImuCallback();
    void handleFaultPayload(const std::string &payload);
    void advanceSimClock(int64_t sim_ns);
    void injectRawGzImuForTest(const gz::msgs::IMU &msg) { onGzRawImu(msg); }

private:
    void           onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void           onGzRawImu(const gz::msgs::IMU &msg);
    void           processRawImuSample(int64_t raw_sim_ns,
                                       const std::string &frame_id,
                                       const std::array<double, 3> &accel_mps2,
                                       const std::array<double, 3> &gyro_rad_s,
                                       const std::array<double, 4> &orient_xyzw,
                                       const sensor_msgs::msg::Imu *ros_template);
    void           onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void           onGzClock(const gz::msgs::Clock &msg);
    void           onWheelStateGz(const gz::msgs::Bytes &msg);
    void           onLiftStateGz(const gz::msgs::Model &msg);
    void           onFault(const std_msgs::msg::String::SharedPtr msg);
    void           onReset(const std_msgs::msg::Empty::SharedPtr msg);
    static int64_t steadyNowNs();

    gazebo_sim::ImuNoiseConfig          cfg_{};
    gazebo_sim::ImuNoiseModel           model_{};
    gazebo_sim::ImuDeliveryTimingConfig delivery_cfg_{};
    gazebo_sim::ImuDeliveryTimingModel  delivery_timing_{};
    gazebo_sim::SporadicDropoutConfig   dropout_cfg_{};
    gazebo_sim::SporadicDropoutModel    sporadic_dropout_{};
    uint32_t                            noise_seed_          = 0u;
    uint32_t                            jitter_seed_         = 0u;
    double                              stamp_latency_s_     = 0.011;
    double                              latency_jitter_s_    = 0.001;
    double                              delivery_jitter_std_s_     = 0.0;
    double                              delivery_jitter_max_abs_s_ = 0.0;
    bool                                use_sim_time_clock_    = false;
    bool                                use_sim_time_stamp_    = false;
    bool                                host_clock_rate_scale_ = true;
    std::atomic<int64_t>                latest_clock_sim_ns_{0};
    std::string                         clock_gz_topic_        = "/clock";
    std::string                         frame_prefix_;
    std::mutex                          clock_mtx_;
    gazebo_sim::SimRateEstimator        sim_rate_estimator_;
    std::atomic<double>                 current_sim_rate_{1.0};
    const std::atomic<double>          *external_sim_rate_ = nullptr;
    std::mutex                          direct_cb_mtx_;
    DirectImuCallback                   direct_imu_cb_;
    double                     wheel_radius_m_      = 0.08;
    double                     wheel_separation_m_  = 0.50;
    int64_t                    last_sample_mono_ns_ = 0;
    int64_t                    last_raw_sim_ns_     = 0;

    // Lock-free motion & lift vibration feed (updated by gz/ROS callbacks, read in onRawImu).
    std::atomic<double>  motion_linear_speed_mps_{0.0};
    std::atomic<double>  motion_angular_speed_rad_s_{0.0};
    std::atomic<int64_t> motion_stamp_ns_{0};
    std::atomic<bool>    lift_moving_{false};
    std::atomic<int64_t> lift_stamp_ns_{0};
    std::atomic<double>  last_lift_pos_m_{0.0};
    std::atomic<bool>    has_last_lift_pos_{false};

    std::mutex                            state_mtx_;
    int64_t                               last_out_stamp_ns_      = 0;
    double                                fault_gyro_z_step_      = 0.0;
    double                                fault_accel_x_step_     = 0.0;
    bool                                  fault_silence_          = false;
    std::chrono::steady_clock::time_point fault_expire_at_{};
    bool                                  fault_has_expiry_       = false;
    bool                                  pending_fault_duration_ = false;
    double                                pending_fault_dur_s_    = 0.0;
    int64_t                               fault_expire_sim_ns_    = 0;
    gazebo_sim::RefGravityLockState       ref_gravity_state_{};

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                out_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                secondary_out_pub_;
    std::unique_ptr<gazebo_sim::TimedReleaseQueue<sensor_msgs::msg::Imu>>    release_queue_;
    std::unique_ptr<gazebo_sim::SimTimedReleaseQueue<sensor_msgs::msg::Imu>> sim_release_queue_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr             raw_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr           odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr             fault_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr              reset_sub_;
    std::unique_ptr<gz::transport::Node>                               gz_node_;
};

}  // namespace gazebo_sim_bridge
