#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"
#include "gazebo_sim_policy/FaultPolicy.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gazebo_sim_bridge
{

ImuNoiseDelayNode::ImuNoiseDelayNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("imu_noise_delay_node", options)
{
    const std::string raw_topic   = declare_parameter<std::string>("raw_topic", "/gazebo_sim/imu_raw");
    const std::string out_topic   = declare_parameter<std::string>("out_topic", "/gazebo_sim/imu");
    const std::string fault_topic = declare_parameter<std::string>("fault_topic", "/gazebo_sim/fault/imu");
    const std::string reset_topic = declare_parameter<std::string>("reset_topic", "");
    noise_seed_  = static_cast<uint32_t>(declare_parameter<int64_t>("noise_seed", 0x494D5531LL));
    jitter_seed_ = static_cast<uint32_t>(declare_parameter<int64_t>("jitter_seed", static_cast<int64_t>(noise_seed_)));

    gazebo_sim::ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2     = std::max(0.0, declare_parameter<double>("accel_noise_std_mps2", 0.02));
    cfg.gyro_noise_std_rad_s     = std::max(0.0, declare_parameter<double>("gyro_noise_std_rad_s", 0.002));
    cfg.accel_bias_rw_std        = std::max(0.0, declare_parameter<double>("accel_bias_rw_std", 0.001));
    cfg.gyro_bias_rw_std         = std::max(0.0, declare_parameter<double>("gyro_bias_rw_std", 0.0002));
    cfg.accel_scale              = declare_parameter<double>("accel_scale", 1.0);
    cfg.gyro_scale               = declare_parameter<double>("gyro_scale", 1.0);
    cfg.accel_bias_init_std_mps2 = std::max(0.0, declare_parameter<double>("accel_bias_init_std_mps2", 0.0));
    cfg.gyro_bias_init_std_rad_s = std::max(0.0, declare_parameter<double>("gyro_bias_init_std_rad_s", 0.0));

    const auto accel_init = declare_parameter<std::vector<double>>("accel_bias_init_mps2", {0.0, 0.0, 0.0});
    if (accel_init.size() == 3u) cfg.accel_bias_init_mps2 = {accel_init[0], accel_init[1], accel_init[2]};
    const auto gyro_init = declare_parameter<std::vector<double>>("gyro_bias_init_rad_s", {0.0, 0.0, 0.0});
    if (gyro_init.size() == 3u) cfg.gyro_bias_init_rad_s = {gyro_init[0], gyro_init[1], gyro_init[2]};
    const auto rpy = declare_parameter<std::vector<double>>("mount_rpy_rad", {0.0, 0.0, 0.0});
    if (rpy.size() == 3u) cfg.mount_rpy_rad = {rpy[0], rpy[1], rpy[2]};

    cfg_ = cfg;
    std::string cfg_why;
    if (!model_.configure(cfg_, cfg_why, noise_seed_))
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] refused config: %s", cfg_why.c_str());
        throw std::invalid_argument("ImuNoiseDelayNode: " + cfg_why);
    }
    rng_.seed(jitter_seed_);

    stamp_latency_s_  = std::max(0.0, declare_parameter<double>("stamp_latency_s", 0.011));
    latency_jitter_s_ = std::max(0.0, declare_parameter<double>("latency_jitter_s", 0.001));

    raw_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        raw_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onRawImu(msg); });
    fault_sub_ = create_subscription<std_msgs::msg::String>(
        fault_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::String::SharedPtr msg) { onFault(msg); });
    if (!reset_topic.empty())
    {
        reset_sub_ = create_subscription<std_msgs::msg::Empty>(
            reset_topic, rclcpp::QoS(10),
            [this](const std_msgs::msg::Empty::SharedPtr msg) { onReset(msg); });
    }
    // Publish RELIABLE so both BEST_EFFORT (SensorDataQoS: GazeboSimLinkBridge, EKF)
    // and RELIABLE (default ros2 topic echo / Nav2 consumers) match under DDS RxO rules.
    out_pub_     = create_publisher<sensor_msgs::msg::Imu>(out_topic, rclcpp::QoS(20));
    drain_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() { drainDelayQueue(); });

    RCLCPP_INFO(get_logger(),
                "[ImuNoiseDelay] raw=%s out=%s accel_std=%.5f gyro_std=%.6f accel_scale=%.4f gyro_scale=%.4f "
                "bias_rw=(%.5f,%.6f) init_std=(%.5f,%.6f) latency=%.4fs jitter=%.4fs",
                raw_topic.c_str(), out_topic.c_str(), cfg.accel_noise_std_mps2, cfg.gyro_noise_std_rad_s,
                cfg.accel_scale, cfg.gyro_scale, cfg.accel_bias_rw_std, cfg.gyro_bias_rw_std,
                cfg.accel_bias_init_std_mps2, cfg.gyro_bias_init_std_rad_s, stamp_latency_s_, latency_jitter_s_);
}

int64_t ImuNoiseDelayNode::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void ImuNoiseDelayNode::onFault(const std_msgs::msg::String::SharedPtr msg)
{
    // Text protocol: "<gyro_z_step_rad_s> <accel_x_step_mps2> <silence_0_1> <duration_s>"
    std::istringstream iss(msg->data);
    double gz_step = 0.0;
    double ax_step = 0.0;
    int    silence = 0;
    double dur_s   = 0.0;
    if (!(iss >> gz_step >> ax_step >> silence >> dur_s))
    {
        RCLCPP_WARN(get_logger(),
                    "[ImuNoiseDelay] refused imu fault message payload='%s' (expected '<gz_step> <ax_step> <silence> <duration_s>')",
                    msg->data.c_str());
        return;
    }
    if (!std::isfinite(gz_step))
    {
        RCLCPP_WARN(get_logger(), "[ImuNoiseDelay] refused imu fault: gz_step=%g (non-finite)", gz_step);
        return;
    }
    if (!std::isfinite(ax_step))
    {
        RCLCPP_WARN(get_logger(), "[ImuNoiseDelay] refused imu fault: ax_step=%g (non-finite)", ax_step);
        return;
    }
    std::string dur_why;
    if (!gazebo_sim::validateFaultDurationS(dur_s, dur_why))
    {
        RCLCPP_WARN(get_logger(), "[ImuNoiseDelay] refused imu fault: %s", dur_why.c_str());
        return;
    }

    fault_gyro_z_step_  = gz_step;
    fault_accel_x_step_ = ax_step;
    fault_silence_      = silence != 0;
    fault_has_expiry_   = dur_s > 0.0;
    if (fault_has_expiry_)
    {
        fault_expire_at_ = std::chrono::steady_clock::now() +
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<double>(dur_s));
    }
    RCLCPP_INFO(get_logger(), "[ImuNoiseDelay] fault update gz_step=%.4f ax_step=%.4f silence=%d duration_s=%.2f",
                fault_gyro_z_step_, fault_accel_x_step_, silence, dur_s);
}

void ImuNoiseDelayNode::onReset(const std_msgs::msg::Empty::SharedPtr)
{
    std::string cfg_why;
    model_.configure(cfg_, cfg_why, noise_seed_);
    rng_.seed(jitter_seed_);
    normal_.reset();
    queue_.clear();
    last_sample_mono_ns_ = 0;
    fault_gyro_z_step_   = 0.0;
    fault_accel_x_step_  = 0.0;
    fault_silence_       = false;
    fault_has_expiry_    = false;
    RCLCPP_INFO(get_logger(), "[ImuNoiseDelay] reset state noise_seed=%u jitter_seed=%u", noise_seed_, jitter_seed_);
}

void ImuNoiseDelayNode::onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    const auto    now_tp = std::chrono::steady_clock::now();
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now_tp.time_since_epoch()).count();

    if (fault_has_expiry_ && now_tp >= fault_expire_at_)
    {
        RCLCPP_INFO(get_logger(),
                    "[ImuNoiseDelay] imu fault timer expired (cleared gz_step=%.4f ax_step=%.4f silence=%d)",
                    fault_gyro_z_step_, fault_accel_x_step_, fault_silence_ ? 1 : 0);
        fault_gyro_z_step_  = 0.0;
        fault_accel_x_step_ = 0.0;
        fault_silence_      = false;
        fault_has_expiry_   = false;
    }
    if (fault_silence_) return;

    const double dt_s = last_sample_mono_ns_ > 0
                            ? std::clamp(static_cast<double>(now_ns - last_sample_mono_ns_) * 1e-9, 1e-4, 0.1)
                            : 0.01;
    last_sample_mono_ns_ = now_ns;

    gazebo_sim::ImuSampleInput sample_in{};
    sample_in.accel_mps2         = {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
    sample_in.gyro_rad_s         = {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
    sample_in.orientation_xyzw   = {msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w};
    sample_in.dt_s               = dt_s;
    sample_in.fault_gyro_z_step  = fault_gyro_z_step_;
    sample_in.fault_accel_x_step = fault_accel_x_step_;
    const gazebo_sim::ImuSampleOutput sample_out = model_.step(sample_in);

    sensor_msgs::msg::Imu out = *msg;
    // Stamp with exact CLOCK_MONOTONIC capture instant; release after stamp_latency_s_ + jitter.
    out.header.stamp.sec     = static_cast<int32_t>(now_ns / 1000000000LL);
    out.header.stamp.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);

    out.linear_acceleration.x = sample_out.accel_mps2[0];
    out.linear_acceleration.y = sample_out.accel_mps2[1];
    out.linear_acceleration.z = sample_out.accel_mps2[2];

    out.angular_velocity.x = sample_out.gyro_rad_s[0];
    out.angular_velocity.y = sample_out.gyro_rad_s[1];
    out.angular_velocity.z = sample_out.gyro_rad_s[2];

    out.orientation.x = sample_out.orientation_xyzw[0];
    out.orientation.y = sample_out.orientation_xyzw[1];
    out.orientation.z = sample_out.orientation_xyzw[2];
    out.orientation.w = sample_out.orientation_xyzw[3];

    const double jitter_s = latency_jitter_s_ > 0.0 ? latency_jitter_s_ * normal_(rng_) : 0.0;
    const double delay_s  = std::max(0.0, stamp_latency_s_ + jitter_s);
    const auto   release  = now_tp + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                       std::chrono::duration<double>(delay_s));
    queue_.push_back(DelayedSample{release, std::move(out)});
    if (queue_.size() > 512u) queue_.pop_front();
    drainDelayQueue();
}

void ImuNoiseDelayNode::drainDelayQueue()
{
    const auto now_tp = std::chrono::steady_clock::now();
    while (!queue_.empty() && queue_.front().release_at <= now_tp)
    {
        out_pub_->publish(queue_.front().msg);
        queue_.pop_front();
    }
}

}  // namespace gazebo_sim_bridge
