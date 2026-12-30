#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gazebo_sim_bridge
{

ImuNoiseDelayNode::ImuNoiseDelayNode(const rclcpp::NodeOptions &options,
                                     DirectImuCallback direct_imu_cb,
                                     const std::atomic<double> *external_sim_rate)
    : rclcpp::Node("imu_noise_delay_node", options),
      external_sim_rate_(external_sim_rate),
      direct_imu_cb_(std::move(direct_imu_cb))
{
    const std::string raw_topic              = declare_parameter<std::string>("raw_topic", "/gazebo_sim/imu_raw");
    const std::string raw_gz_topic           = declare_parameter<std::string>("raw_gz_topic", "");
    const std::string out_topic              = declare_parameter<std::string>("out_topic", "/gazebo_sim/imu");
    const std::string secondary_output_topic = declare_parameter<std::string>("secondary_output_topic", "");
    frame_prefix_                            = declare_parameter<std::string>("frame_prefix", "");
    const std::string fault_topic            = declare_parameter<std::string>("fault_topic", "/gazebo_sim/fault/imu");
    const std::string reset_topic = declare_parameter<std::string>("reset_topic", "");
    const std::string odom_topic  = declare_parameter<std::string>("odom_topic", "");
    const std::string wheel_state_gz_topic = declare_parameter<std::string>("wheel_state_gz_topic", "");
    const std::string lift_state_gz_topic  = declare_parameter<std::string>("lift_state_gz_topic", "");
    wheel_radius_m_     = declare_parameter<double>("wheel_radius_m", 0.08);
    wheel_separation_m_ = declare_parameter<double>("wheel_separation_m", 0.50);
    if (!std::isfinite(wheel_radius_m_) || wheel_radius_m_ <= 0.0) wheel_radius_m_ = 0.08;
    if (!std::isfinite(wheel_separation_m_) || wheel_separation_m_ <= 0.0) wheel_separation_m_ = 0.50;

    const int64_t raw_noise_seed  = declare_parameter<int64_t>("noise_seed", 0LL);
    const int64_t raw_jitter_seed = declare_parameter<int64_t>("jitter_seed", -1LL);
    if (raw_noise_seed < 0LL || raw_noise_seed > 0xFFFFFFFFLL)
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] invalid noise_seed=%lld (expected 0..4294967295)",
                     static_cast<long long>(raw_noise_seed));
        throw std::invalid_argument("ImuNoiseDelayNode: noise_seed out of uint32 range");
    }
    if (raw_jitter_seed < -1LL || raw_jitter_seed > 0xFFFFFFFFLL)
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] invalid jitter_seed=%lld (expected -1 or 0..4294967295)",
                     static_cast<long long>(raw_jitter_seed));
        throw std::invalid_argument("ImuNoiseDelayNode: jitter_seed out of range");
    }

    bool noise_from_entropy = false;
    noise_seed_ = gazebo_sim::resolveSeed32(static_cast<uint32_t>(raw_noise_seed), &noise_from_entropy);
    const char *jitter_src = "explicit";
    if (raw_jitter_seed == -1LL)
    {
        if (noise_from_entropy)
        {
            jitter_seed_ = gazebo_sim::drawEntropySeed32();
            jitter_src   = "entropy";
        }
        else
        {
            jitter_seed_ = gazebo_sim::deriveSensorSeed(noise_seed_, gazebo_sim::SensorSeedStream::ImuJitter);
            jitter_src   = "derived";
        }
    }
    else
    {
        bool jitter_from_entropy = false;
        jitter_seed_ = gazebo_sim::resolveSeed32(static_cast<uint32_t>(raw_jitter_seed), &jitter_from_entropy);
        jitter_src   = jitter_from_entropy ? "entropy" : "explicit";
    }

    gazebo_sim::ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2     = std::max(0.0, declare_parameter<double>("accel_noise_std_mps2", 0.02));
    cfg.gyro_noise_std_rad_s     = std::max(0.0, declare_parameter<double>("gyro_noise_std_rad_s", 0.002));
    cfg.accel_bias_rw_std        = std::max(0.0, declare_parameter<double>("accel_bias_rw_std", 0.001));
    cfg.gyro_bias_rw_std         = std::max(0.0, declare_parameter<double>("gyro_bias_rw_std", 0.0002));
    cfg.accel_bias_rw_bound_mps2 = std::max(0.0, declare_parameter<double>("accel_bias_rw_bound_mps2", 0.0));
    cfg.gyro_bias_rw_bound_rad_s = std::max(0.0, declare_parameter<double>("gyro_bias_rw_bound_rad_s", 0.0));
    cfg.accel_scale              = declare_parameter<double>("accel_scale", 1.0);
    cfg.gyro_scale               = declare_parameter<double>("gyro_scale", 1.0);
    cfg.accel_bias_init_std_mps2 = std::max(0.0, declare_parameter<double>("accel_bias_init_std_mps2", 0.0));
    cfg.gyro_bias_init_std_rad_s = std::max(0.0, declare_parameter<double>("gyro_bias_init_std_rad_s", 0.0));
    cfg.orient_rp_noise_std_rad  = std::max(0.0, declare_parameter<double>("orient_rp_noise_std_rad", 0.0));
    cfg.orient_yaw_noise_std_rad = std::max(0.0, declare_parameter<double>("orient_yaw_noise_std_rad", 0.0));
    cfg.orient_yaw_bias_drift    = declare_parameter<bool>("orient_yaw_bias_drift", false);
    cfg.accel_quant_mps2         = declare_parameter<double>("accel_quant_mps2", 0.0);
    const double accel_quant_alt = declare_parameter<double>("accel_quant_m_s2", 0.0);
    if (cfg.accel_quant_mps2 == 0.0 && accel_quant_alt > 0.0) cfg.accel_quant_mps2 = accel_quant_alt;
    cfg.gyro_quant_rad_s         = declare_parameter<double>("gyro_quant_rad_s", 0.0);
    cfg.reports_orientation      = declare_parameter<bool>("reports_orientation", true);
    cfg.vib_accel_per_mps        = std::max(0.0, declare_parameter<double>("vib_accel_per_mps", 0.0));
    cfg.vib_gyro_per_mps         = std::max(0.0, declare_parameter<double>("vib_gyro_per_mps", 0.0));
    cfg.vib_lift_accel_mps2      = std::max(0.0, declare_parameter<double>("vib_lift_accel_mps2", 0.0));
    const auto vib_accel_axis    = declare_parameter<std::vector<double>>("vib_accel_axis_scale", {1.0, 1.0, 1.0});
    if (vib_accel_axis.size() == 3u)
    {
        cfg.vib_accel_axis_scale = {vib_accel_axis[0], vib_accel_axis[1], vib_accel_axis[2]};
    }
    const auto vib_gyro_axis = declare_parameter<std::vector<double>>("vib_gyro_axis_scale", {1.0, 1.0, 1.0});
    if (vib_gyro_axis.size() == 3u)
    {
        cfg.vib_gyro_axis_scale = {vib_gyro_axis[0], vib_gyro_axis[1], vib_gyro_axis[2]};
    }
    cfg.vib_accel_ar1_rho = std::clamp(declare_parameter<double>("vib_accel_ar1_rho", 0.0), -0.95, 0.95);
    cfg.vib_gyro_ar1_rho  = std::clamp(declare_parameter<double>("vib_gyro_ar1_rho", 0.0), -0.95, 0.95);
    const auto vib_lift_axis = declare_parameter<std::vector<double>>("vib_lift_accel_axis_scale", {1.0, 1.0, 1.0});
    if (vib_lift_axis.size() == 3u)
    {
        cfg.vib_lift_accel_axis_scale = {vib_lift_axis[0], vib_lift_axis[1], vib_lift_axis[2]};
    }
    cfg.vib_lift_accel_ar1_rho = std::clamp(declare_parameter<double>("vib_lift_accel_ar1_rho", 0.0), -0.95, 0.95);
    cfg.gyro_bias_zupt_tau_s   = std::max(0.0, declare_parameter<double>("gyro_bias_zupt_tau_s", 0.0));

    const auto accel_init = declare_parameter<std::vector<double>>("accel_bias_init_mps2", {0.0, 0.0, 0.0});
    if (accel_init.size() == 3u) cfg.accel_bias_init_mps2 = {accel_init[0], accel_init[1], accel_init[2]};
    const auto accel_bias_add = declare_parameter<std::vector<double>>("accel_bias_m_s2", {0.0, 0.0, 0.0});
    if (accel_bias_add.size() == 3u)
    {
        for (std::size_t k = 0; k < 3u; ++k) cfg.accel_bias_init_mps2[k] += accel_bias_add[k];
    }
    const auto gyro_init = declare_parameter<std::vector<double>>("gyro_bias_init_rad_s", {0.0, 0.0, 0.0});
    if (gyro_init.size() == 3u) cfg.gyro_bias_init_rad_s = {gyro_init[0], gyro_init[1], gyro_init[2]};
    const auto gyro_bias_add = declare_parameter<std::vector<double>>("gyro_bias_rad_s", {0.0, 0.0, 0.0});
    if (gyro_bias_add.size() == 3u)
    {
        for (std::size_t k = 0; k < 3u; ++k) cfg.gyro_bias_init_rad_s[k] += gyro_bias_add[k];
    }
    const auto rpy = declare_parameter<std::vector<double>>("mount_rpy_rad", {0.0, 0.0, 0.0});
    if (rpy.size() == 3u) cfg.mount_rpy_rad = {rpy[0], rpy[1], rpy[2]};

    cfg_ = cfg;
    std::string cfg_why;
    if (!model_.configure(cfg_, cfg_why, noise_seed_))
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] refused config: %s", cfg_why.c_str());
        throw std::invalid_argument("ImuNoiseDelayNode: " + cfg_why);
    }

    stamp_latency_s_           = declare_parameter<double>("stamp_latency_s", 0.011);
    latency_jitter_s_          = declare_parameter<double>("latency_jitter_s", 0.001);
    delivery_jitter_std_s_     = declare_parameter<double>("delivery_jitter_std_s", 0.0);
    delivery_jitter_max_abs_s_ = declare_parameter<double>("delivery_jitter_max_abs_s", 0.0);
    use_sim_time_clock_        = declare_parameter<bool>("use_sim_time_clock", false);
    use_sim_time_stamp_        = declare_parameter<bool>("use_sim_time_stamp", use_sim_time_clock_);
    if (use_sim_time_clock_) use_sim_time_stamp_ = true;
    host_clock_rate_scale_     = declare_parameter<bool>("host_clock_rate_scale", !use_sim_time_stamp_);
    if (use_sim_time_clock_) host_clock_rate_scale_ = false;
    clock_gz_topic_            = declare_parameter<std::string>("clock_gz_topic", "/clock");
    if (!std::isfinite(stamp_latency_s_) || stamp_latency_s_ < 0.0 || stamp_latency_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: stamp_latency_s must be finite in [0.0, 10.0]");
    }
    if (!std::isfinite(latency_jitter_s_) || latency_jitter_s_ < 0.0 || latency_jitter_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: latency_jitter_s must be finite in [0.0, 10.0]");
    }
    if (!std::isfinite(delivery_jitter_std_s_) || delivery_jitter_std_s_ < 0.0 || delivery_jitter_std_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: delivery_jitter_std_s must be finite in [0.0, 10.0]");
    }
    if (!std::isfinite(delivery_jitter_max_abs_s_) || delivery_jitter_max_abs_s_ < 0.0 ||
        delivery_jitter_max_abs_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: delivery_jitter_max_abs_s must be finite in [0.0, 10.0]");
    }
    delivery_cfg_.base_latency_s = stamp_latency_s_;
    delivery_cfg_.delivery_jitter_std_s =
        delivery_jitter_std_s_ > 0.0 ? delivery_jitter_std_s_ : latency_jitter_s_;
    delivery_cfg_.max_jitter_abs_s = delivery_jitter_max_abs_s_;
    std::string timing_why;
    if (!delivery_timing_.configure(delivery_cfg_, timing_why, jitter_seed_))
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] refused timing config: %s", timing_why.c_str());
        throw std::invalid_argument("ImuNoiseDelayNode: " + timing_why);
    }

    const double dropout_rate_hz = declare_parameter<double>("dropout_rate_hz", 0.0);
    const double dropout_min_s   = declare_parameter<double>("dropout_min_s", 0.0);
    const double dropout_max_s   = declare_parameter<double>("dropout_max_s", 0.0);
    dropout_cfg_.rate_hz         = dropout_rate_hz;
    if (dropout_rate_hz > 0.0 && dropout_max_s <= 0.0)
    {
        dropout_cfg_.min_duration_s = 0.15;
        dropout_cfg_.max_duration_s = 0.27;
    }
    else
    {
        dropout_cfg_.min_duration_s = dropout_min_s;
        dropout_cfg_.max_duration_s = dropout_max_s;
    }
    dropout_cfg_.seed = noise_seed_ ^ 0x49445250u;
    std::string dropout_why;
    if (!sporadic_dropout_.configure(dropout_cfg_, dropout_why))
    {
        RCLCPP_FATAL(get_logger(), "[ImuNoiseDelay] refused dropout config: %s", dropout_why.c_str());
        throw std::invalid_argument("ImuNoiseDelayNode: " + dropout_why);
    }

    // Publish RELIABLE so both BEST_EFFORT (SensorDataQoS: GazeboSimLinkBridge, EKF)
    // and RELIABLE (default ros2 topic echo / Nav2 consumers) match under DDS/Zenoh RxO rules.
    out_pub_ = create_publisher<sensor_msgs::msg::Imu>(out_topic, rclcpp::QoS(20));
    if (!secondary_output_topic.empty() && secondary_output_topic != out_topic)
    {
        secondary_out_pub_ = create_publisher<sensor_msgs::msg::Imu>(secondary_output_topic, rclcpp::QoS(20));
    }
    auto publish_imu = [this](sensor_msgs::msg::Imu &&sample) {
        DirectImuCallback direct_cb;
        {
            std::lock_guard<std::mutex> lock(direct_cb_mtx_);
            direct_cb = direct_imu_cb_;
        }
        if (direct_cb)
        {
            direct_cb(sample);
        }
        if (!rclcpp::ok()) return;
        try
        {
            if (!direct_cb || out_pub_->get_subscription_count() > 0u)
            {
                out_pub_->publish(sample);
            }
            if (secondary_out_pub_ && (!direct_cb || secondary_out_pub_->get_subscription_count() > 0u))
            {
                secondary_out_pub_->publish(sample);
            }
        }
        catch (const rclcpp::exceptions::RCLError &)
        {
            // Context shut down concurrently while draining delayed IMU samples.
        }
    };
    if (use_sim_time_clock_)
    {
        sim_release_queue_ = std::make_unique<gazebo_sim::SimTimedReleaseQueue<sensor_msgs::msg::Imu>>(
            std::move(publish_imu), 512u);
    }
    else
    {
        release_queue_ = std::make_unique<gazebo_sim::TimedReleaseQueue<sensor_msgs::msg::Imu>>(
            std::move(publish_imu), 512u);
    }

    const bool use_gz_raw_imu = !raw_gz_topic.empty();
    if (!use_gz_raw_imu)
    {
        raw_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            raw_topic, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onRawImu(msg); });
    }
    fault_sub_ = create_subscription<std_msgs::msg::String>(
        fault_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::String::SharedPtr msg) { onFault(msg); });
    if (!reset_topic.empty())
    {
        reset_sub_ = create_subscription<std_msgs::msg::Empty>(
            reset_topic, rclcpp::QoS(10),
            [this](const std_msgs::msg::Empty::SharedPtr msg) { onReset(msg); });
    }
    const bool vibration_enabled =
        (cfg_.vib_accel_per_mps > 0.0 || cfg_.vib_gyro_per_mps > 0.0 || cfg_.vib_lift_accel_mps2 > 0.0);
    if (vibration_enabled && !odom_topic.empty())
    {
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });
    }
    const bool need_gz_clock =
        (host_clock_rate_scale_ || use_sim_time_clock_) && !clock_gz_topic_.empty() && (external_sim_rate_ == nullptr);
    const bool need_gz_vib   = vibration_enabled && (!wheel_state_gz_topic.empty() || !lift_state_gz_topic.empty());
    if (need_gz_clock || need_gz_vib || use_gz_raw_imu)
    {
        gz_node_ = std::make_unique<gz::transport::Node>();
        if (use_gz_raw_imu)
        {
            gz_node_->Subscribe(raw_gz_topic, &ImuNoiseDelayNode::onGzRawImu, this);
        }
        if (need_gz_clock)
        {
            gz_node_->Subscribe(clock_gz_topic_, &ImuNoiseDelayNode::onGzClock, this);
        }
        if (need_gz_vib && !wheel_state_gz_topic.empty())
        {
            gz_node_->Subscribe(wheel_state_gz_topic, &ImuNoiseDelayNode::onWheelStateGz, this);
        }
        if (need_gz_vib && !lift_state_gz_topic.empty())
        {
            gz_node_->Subscribe(lift_state_gz_topic, &ImuNoiseDelayNode::onLiftStateGz, this);
        }
    }

    RCLCPP_INFO(get_logger(),
                "[ImuNoiseDelay] raw=%s raw_gz=%s out=%s direct=%s accel_std=%.5f gyro_std=%.6f accel_scale=%.4f gyro_scale=%.4f "
                "bias_rw=(%.5f,%.6f) init_std=(%.5f,%.6f) quant=(%.6f,%.7f) reports_orient=%s "
                "vib=(%.4f,%.5f,%.4f) mount_rpy=(%.4f,%.4f,%.4f) "
                "latency=%.4fs jitter=%.5fs dropout=(%.4fHz,%.2f..%.2fs) sim_time_stamp=%s host_clock_rate_scale=%s noise_seed=%u(%s) jitter_seed=%u(%s)",
                raw_topic.c_str(), use_gz_raw_imu ? raw_gz_topic.c_str() : "-", out_topic.c_str(),
                direct_imu_cb_ ? "true" : "false", cfg.accel_noise_std_mps2, cfg.gyro_noise_std_rad_s,
                cfg.accel_scale, cfg.gyro_scale, cfg.accel_bias_rw_std, cfg.gyro_bias_rw_std,
                cfg.accel_bias_init_std_mps2, cfg.gyro_bias_init_std_rad_s, cfg.accel_quant_mps2, cfg.gyro_quant_rad_s,
                cfg.reports_orientation ? "true" : "false", cfg.vib_accel_per_mps, cfg.vib_gyro_per_mps,
                cfg.vib_lift_accel_mps2, cfg.mount_rpy_rad[0], cfg.mount_rpy_rad[1], cfg.mount_rpy_rad[2],
                stamp_latency_s_, latency_jitter_s_, dropout_cfg_.rate_hz, dropout_cfg_.min_duration_s,
                dropout_cfg_.max_duration_s,
                use_sim_time_stamp_ ? "true" : "false",
                host_clock_rate_scale_ ? "true" : "false",
                noise_seed_, noise_from_entropy ? "entropy" : "explicit", jitter_seed_, jitter_src);
}

ImuNoiseDelayNode::~ImuNoiseDelayNode()
{
    clearDirectImuCallback();
    gz_node_.reset();
    odom_sub_.reset();
    raw_sub_.reset();
    fault_sub_.reset();
    reset_sub_.reset();
    if (release_queue_) release_queue_->stop();
    if (sim_release_queue_) sim_release_queue_->stop();
}

void ImuNoiseDelayNode::advanceSimClock(int64_t sim_ns)
{
    if (!use_sim_time_clock_ || sim_ns <= 0) return;
    const int64_t prev = latest_clock_sim_ns_.load(std::memory_order_acquire);
    if (prev > 0 && sim_ns < prev)
    {
        if (sim_release_queue_) sim_release_queue_->clear();
    }
    latest_clock_sim_ns_.store(sim_ns, std::memory_order_release);
    if (sim_release_queue_) sim_release_queue_->drainReady(sim_ns);
}

void ImuNoiseDelayNode::clearDirectImuCallback()
{
    std::lock_guard<std::mutex> lock(direct_cb_mtx_);
    direct_imu_cb_ = {};
}

void ImuNoiseDelayNode::onGzClock(const gz::msgs::Clock &msg)
{
    const int64_t sim_ns =
        static_cast<int64_t>(msg.sim().sec()) * 1000000000LL + static_cast<int64_t>(msg.sim().nsec());
    if (use_sim_time_clock_)
    {
        advanceSimClock(sim_ns);
        return;
    }
    const int64_t now_mono_ns = steadyNowNs();
    gazebo_sim::SimRateUpdate rate_u{};
    {
        std::lock_guard<std::mutex> lock(clock_mtx_);
        rate_u = sim_rate_estimator_.update(sim_ns, now_mono_ns);
    }
    current_sim_rate_.store(rate_u.rate, std::memory_order_release);
}

void ImuNoiseDelayNode::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (!msg) return;
    const double vx = msg->twist.twist.linear.x;
    const double vy = msg->twist.twist.linear.y;
    const double wz = msg->twist.twist.angular.z;
    if (std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz))
    {
        motion_linear_speed_mps_.store(std::hypot(vx, vy), std::memory_order_relaxed);
        motion_angular_speed_rad_s_.store(std::abs(wz), std::memory_order_relaxed);
        const int64_t msg_sim_ns =
            static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
            static_cast<int64_t>(msg->header.stamp.nanosec);
        const int64_t stamp = use_sim_time_clock_
                                  ? (msg_sim_ns > 0 ? msg_sim_ns : latest_clock_sim_ns_.load(std::memory_order_acquire))
                                  : steadyNowNs();
        motion_stamp_ns_.store(stamp, std::memory_order_release);
    }
}

void ImuNoiseDelayNode::onWheelStateGz(const gz::msgs::Bytes &msg)
{
    gazebo_sim::PluginWheelStatePacket pkt{};
    if (!gazebo_sim::decodePluginWheelState(msg.data(), pkt)) return;
    const double vl = pkt.left_vel_rad_s * wheel_radius_m_;
    const double vr = pkt.right_vel_rad_s * wheel_radius_m_;
    if (std::isfinite(vl) && std::isfinite(vr))
    {
        const double lin_mps   = 0.5 * (vl + vr);
        const double ang_rad_s = (vr - vl) / wheel_separation_m_;
        motion_linear_speed_mps_.store(std::abs(lin_mps), std::memory_order_relaxed);
        motion_angular_speed_rad_s_.store(std::abs(ang_rad_s), std::memory_order_relaxed);
        const int64_t stamp = use_sim_time_clock_
                                  ? (pkt.sim_ns > 0 ? pkt.sim_ns : latest_clock_sim_ns_.load(std::memory_order_acquire))
                                  : steadyNowNs();
        motion_stamp_ns_.store(stamp, std::memory_order_release);
    }
}

void ImuNoiseDelayNode::onLiftStateGz(const gz::msgs::Model &msg)
{
    bool   moving  = false;
    bool   has_pos = false;
    double pos_m   = 0.0;
    for (int i = 0; i < msg.joint_size(); ++i)
    {
        const auto &j = msg.joint(i);
        if (!j.has_axis1()) continue;
        const double vel = j.axis1().velocity();
        if (std::isfinite(vel) && std::abs(vel) > 0.002)
        {
            moving = true;
        }
        const double p = j.axis1().position();
        if (std::isfinite(p))
        {
            pos_m   = p;
            has_pos = true;
        }
    }
    const int64_t msg_sim_ns =
        msg.has_header() && msg.header().has_stamp()
            ? static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL +
                  static_cast<int64_t>(msg.header().stamp().nsec())
            : 0;
    const int64_t now_ns = use_sim_time_clock_
                               ? (msg_sim_ns > 0 ? msg_sim_ns : latest_clock_sim_ns_.load(std::memory_order_acquire))
                               : steadyNowNs();
    if (!moving && has_pos)
    {
        const double prev_pos = last_lift_pos_m_.exchange(pos_m, std::memory_order_relaxed);
        const bool   had_prev = has_last_lift_pos_.exchange(true, std::memory_order_relaxed);
        const int64_t prev_ns = lift_stamp_ns_.load(std::memory_order_relaxed);
        if (had_prev && prev_ns > 0 && now_ns > prev_ns)
        {
            const double dt_s = static_cast<double>(now_ns - prev_ns) * 1e-9;
            if (dt_s > 1e-4 && dt_s < 0.5 && std::abs(pos_m - prev_pos) / dt_s > 0.002)
            {
                moving = true;
            }
        }
    }
    else if (has_pos)
    {
        last_lift_pos_m_.store(pos_m, std::memory_order_relaxed);
        has_last_lift_pos_.store(true, std::memory_order_relaxed);
    }
    lift_moving_.store(moving, std::memory_order_relaxed);
    lift_stamp_ns_.store(now_ns, std::memory_order_release);
}

int64_t ImuNoiseDelayNode::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void ImuNoiseDelayNode::onFault(const std_msgs::msg::String::SharedPtr msg)
{
    if (!msg) return;
    handleFaultPayload(msg->data);
}

void ImuNoiseDelayNode::handleFaultPayload(const std::string &payload)
{
    // Text protocol: "<gyro_z_step_rad_s> <accel_x_step_mps2> <silence_0_1> <duration_s>"
    std::istringstream iss(payload);
    double gz_step = 0.0;
    double ax_step = 0.0;
    int    silence = 0;
    double dur_s   = 0.0;
    if (!(iss >> gz_step >> ax_step >> silence >> dur_s))
    {
        RCLCPP_WARN(get_logger(),
                    "[ImuNoiseDelay] refused imu fault message payload='%s' (expected '<gz_step> <ax_step> <silence> <duration_s>')",
                    payload.c_str());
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

    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        fault_gyro_z_step_      = gz_step;
        fault_accel_x_step_     = ax_step;
        fault_silence_          = silence != 0;
        fault_has_expiry_       = dur_s > 0.0;
        pending_fault_duration_ = dur_s > 0.0;
        pending_fault_dur_s_    = dur_s > 0.0 ? dur_s : 0.0;
        fault_expire_sim_ns_    = 0;
        if (fault_has_expiry_)
        {
            fault_expire_at_ = std::chrono::steady_clock::now() +
                               std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                   std::chrono::duration<double>(dur_s));
        }
    }
    RCLCPP_INFO(get_logger(), "[ImuNoiseDelay] fault update gz_step=%.4f ax_step=%.4f silence=%d duration_s=%.2f",
                gz_step, ax_step, silence, dur_s);
}

void ImuNoiseDelayNode::onReset(const std_msgs::msg::Empty::SharedPtr)
{
    {
        std::lock_guard<std::mutex> lock(clock_mtx_);
        sim_rate_estimator_.reset();
    }
    current_sim_rate_.store(1.0, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        std::string cfg_why;
        model_.configure(cfg_, cfg_why, noise_seed_);
        delivery_timing_.reset();
        sporadic_dropout_.reset();
        last_sample_mono_ns_    = 0;
        last_raw_sim_ns_        = 0;
        last_out_stamp_ns_      = 0;
        fault_gyro_z_step_      = 0.0;
        fault_accel_x_step_     = 0.0;
        fault_silence_          = false;
        fault_has_expiry_       = false;
        pending_fault_duration_ = false;
        pending_fault_dur_s_    = 0.0;
        fault_expire_sim_ns_    = 0;
        ref_gravity_state_.reset();
    }
    motion_linear_speed_mps_.store(0.0, std::memory_order_relaxed);
    motion_angular_speed_rad_s_.store(0.0, std::memory_order_relaxed);
    motion_stamp_ns_.store(0, std::memory_order_release);
    lift_moving_.store(false, std::memory_order_relaxed);
    lift_stamp_ns_.store(0, std::memory_order_release);
    last_lift_pos_m_.store(0.0, std::memory_order_relaxed);
    has_last_lift_pos_.store(false, std::memory_order_relaxed);
    if (release_queue_) release_queue_->clear();
    if (sim_release_queue_) sim_release_queue_->clear();
    latest_clock_sim_ns_.store(0, std::memory_order_release);
    RCLCPP_INFO(get_logger(), "[ImuNoiseDelay] reset state noise_seed=%u jitter_seed=%u", noise_seed_, jitter_seed_);
}

void ImuNoiseDelayNode::onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!msg) return;
    const int64_t raw_sim_ns =
        static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        static_cast<int64_t>(msg->header.stamp.nanosec);
    processRawImuSample(
        raw_sim_ns,
        msg->header.frame_id,
        {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z},
        {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z},
        {msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w},
        msg.get());
}

void ImuNoiseDelayNode::onGzRawImu(const gz::msgs::IMU &msg)
{
    const int64_t raw_sim_ns =
        static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL +
        static_cast<int64_t>(msg.header().stamp().nsec());
    std::string frame_id;
    for (const auto &entry : msg.header().data())
    {
        if (entry.key() == "frame_id" && entry.value_size() > 0)
        {
            frame_id = entry.value(0);
            break;
        }
    }
    processRawImuSample(
        raw_sim_ns,
        frame_id,
        {msg.linear_acceleration().x(), msg.linear_acceleration().y(), msg.linear_acceleration().z()},
        {msg.angular_velocity().x(), msg.angular_velocity().y(), msg.angular_velocity().z()},
        {msg.orientation().x(), msg.orientation().y(), msg.orientation().z(), msg.orientation().w()},
        nullptr);
}

void ImuNoiseDelayNode::processRawImuSample(int64_t raw_sim_ns,
                                            const std::string &frame_id,
                                            const std::array<double, 3> &accel_mps2,
                                            const std::array<double, 3> &gyro_rad_s,
                                            const std::array<double, 4> &orient_xyzw,
                                            const sensor_msgs::msg::Imu *ros_template)
{
    gazebo_sim::ImuSampleOutput           sample_out{};
    int64_t                               stamp_ns        = 0;
    int64_t                               release_sim_ns  = 0;
    std::chrono::steady_clock::time_point release{};
    bool                                  expired_fault   = false;
    double                                expired_gz      = 0.0;
    double                                expired_ax      = 0.0;
    bool                                  expired_silent  = false;
    bool                                  silenced        = false;
    bool                                  sim_rewound     = false;
    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        const auto    now_tp = std::chrono::steady_clock::now();
        const int64_t now_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now_tp.time_since_epoch()).count();

        if (raw_sim_ns > 0 && last_raw_sim_ns_ > 0 && raw_sim_ns < last_raw_sim_ns_)
        {
            sim_rewound             = true;
            last_sample_mono_ns_    = 0;
            if (use_sim_time_stamp_) last_out_stamp_ns_ = 0;
            fault_gyro_z_step_      = 0.0;
            fault_accel_x_step_     = 0.0;
            fault_silence_          = false;
            fault_has_expiry_       = false;
            pending_fault_duration_ = false;
            pending_fault_dur_s_    = 0.0;
            fault_expire_sim_ns_    = 0;
            ref_gravity_state_.reset();
            sporadic_dropout_.reset();
        }
        if (raw_sim_ns > 0) last_raw_sim_ns_ = raw_sim_ns;

        if (fault_has_expiry_)
        {
            bool should_expire = false;
            if (raw_sim_ns > 0)
            {
                if (pending_fault_duration_)
                {
                    fault_expire_sim_ns_ =
                        raw_sim_ns + static_cast<int64_t>(std::llround(pending_fault_dur_s_ * 1e9));
                    pending_fault_duration_ = false;
                }
                should_expire = fault_expire_sim_ns_ > 0 && raw_sim_ns >= fault_expire_sim_ns_;
            }
            else
            {
                should_expire = now_tp >= fault_expire_at_;
            }
            if (should_expire)
            {
                expired_fault           = true;
                expired_gz              = fault_gyro_z_step_;
                expired_ax              = fault_accel_x_step_;
                expired_silent          = fault_silence_;
                fault_gyro_z_step_      = 0.0;
                fault_accel_x_step_     = 0.0;
                fault_silence_          = false;
                fault_has_expiry_       = false;
                pending_fault_duration_ = false;
                pending_fault_dur_s_    = 0.0;
                fault_expire_sim_ns_    = 0;
            }
        }
        if (fault_silence_)
        {
            silenced = true;
        }
        else
        {
            const int64_t sample_time_ns = (raw_sim_ns > 0) ? raw_sim_ns : now_ns;
            const double  dt_s =
                (last_sample_mono_ns_ > 0 && sample_time_ns > last_sample_mono_ns_)
                    ? std::clamp(static_cast<double>(sample_time_ns - last_sample_mono_ns_) * 1e-9, 1e-4, 0.1)
                    : 0.01;
            last_sample_mono_ns_ = sample_time_ns;

            std::array<double, 3>       imu_accel_vec = accel_mps2;
            std::array<double, 3>       imu_gyro_vec  = gyro_rad_s;
            const std::array<double, 4> ref_q_imu     = orient_xyzw;
            if (host_clock_rate_scale_)
            {
                // Resolve gravity in the sensor's orientation reference frame (ENU or Gazebo
                // spawn-relative) on every raw noiseless sample, then apply host-clock kinematic
                // scaling BEFORE ImuNoiseModel strips orientation or adds bias/noise/quantization.
                const double qn2 = ref_q_imu[0] * ref_q_imu[0] + ref_q_imu[1] * ref_q_imu[1] +
                                   ref_q_imu[2] * ref_q_imu[2] + ref_q_imu[3] * ref_q_imu[3];
                const bool                  q_ok = std::isfinite(qn2) && qn2 > 0.5;
                const std::array<double, 3> ref_g_vec = gazebo_sim::resolveRefGravityForRateScale(
                    imu_accel_vec, imu_gyro_vec, ref_q_imu, q_ok, sample_time_ns, ref_gravity_state_);
                const double sim_rate = external_sim_rate_ != nullptr
                                            ? external_sim_rate_->load(std::memory_order_acquire)
                                            : current_sim_rate_.load(std::memory_order_acquire);
                if (sim_rate != 1.0)
                {
                    imu_gyro_vec  = gazebo_sim::scaleGyroForHostClock(imu_gyro_vec, sim_rate);
                    imu_accel_vec = gazebo_sim::scaleAccelForHostClockWithRefGravity(
                        imu_accel_vec, ref_q_imu, q_ok, sim_rate, ref_g_vec);
                }
            }

            gazebo_sim::ImuSampleInput sample_in{};
            sample_in.accel_mps2         = imu_accel_vec;
            sample_in.gyro_rad_s         = imu_gyro_vec;
            sample_in.orientation_xyzw   = ref_q_imu;
            sample_in.dt_s               = dt_s;
            sample_in.fault_gyro_z_step  = fault_gyro_z_step_;
            sample_in.fault_accel_x_step = fault_accel_x_step_;
            constexpr int64_t kMotionStaleNs = 500000000LL;  // 500 ms stale expiry back to rest
            const int64_t     ref_now_ns     = (use_sim_time_clock_ && raw_sim_ns > 0) ? raw_sim_ns : now_ns;
            const int64_t     m_ns           = motion_stamp_ns_.load(std::memory_order_acquire);
            if (m_ns > 0 && ref_now_ns >= m_ns && ref_now_ns - m_ns <= kMotionStaleNs)
            {
                sample_in.linear_speed_mps    = motion_linear_speed_mps_.load(std::memory_order_relaxed);
                sample_in.angular_speed_rad_s = motion_angular_speed_rad_s_.load(std::memory_order_relaxed);
            }
            const int64_t l_ns = lift_stamp_ns_.load(std::memory_order_acquire);
            if (l_ns > 0 && ref_now_ns >= l_ns && ref_now_ns - l_ns <= kMotionStaleNs)
            {
                sample_in.lift_moving = lift_moving_.load(std::memory_order_relaxed);
            }
            sample_out                   = model_.step(sample_in);

            if (sporadic_dropout_.stepDt(dt_s))
            {
                silenced = true;
            }
            else
            {
                // Enforce strict monotonic capture timestamp (Gazebo sim time when requested, else CLOCK_MONOTONIC)
                // and FIFO serial wire release order.
                const int64_t base_stamp_ns = (use_sim_time_stamp_ && raw_sim_ns > 0) ? raw_sim_ns : now_ns;
                stamp_ns = (last_out_stamp_ns_ > 0 && base_stamp_ns <= last_out_stamp_ns_) ? (last_out_stamp_ns_ + 1)
                                                                                            : base_stamp_ns;
                last_out_stamp_ns_ = stamp_ns;

                if (use_sim_time_clock_)
                {
                    const int64_t sim_now_ns = raw_sim_ns > 0 ? raw_sim_ns : stamp_ns;
                    release_sim_ns           = delivery_timing_.computeReleaseNs(sim_now_ns);
                }
                else
                {
                    const int64_t release_ns = delivery_timing_.computeReleaseNs(now_ns);
                    release = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(release_ns));
                }
            }
        }
    }

    if (expired_fault)
    {
        RCLCPP_INFO(get_logger(),
                    "[ImuNoiseDelay] imu fault timer expired (cleared gz_step=%.4f ax_step=%.4f silence=%d)",
                    expired_gz, expired_ax, expired_silent ? 1 : 0);
    }
    if (silenced) return;

    sensor_msgs::msg::Imu out = ros_template ? *ros_template : sensor_msgs::msg::Imu{};
    if (!ros_template)
    {
        out.header.frame_id = frame_id;
    }
    if (!frame_prefix_.empty() && !out.header.frame_id.empty() &&
        out.header.frame_id.rfind(frame_prefix_, 0) != 0)
    {
        out.header.frame_id = frame_prefix_ + out.header.frame_id;
    }
    // Stamp with monotonic CLOCK_MONOTONIC capture instant; release after stamp_latency_s_ + jitter.
    out.header.stamp.sec     = static_cast<int32_t>(stamp_ns / 1000000000LL);
    out.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);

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

    if (sim_rewound && sim_release_queue_) sim_release_queue_->clear();
    if (use_sim_time_clock_)
    {
        const int64_t clk_ns = std::max(raw_sim_ns, latest_clock_sim_ns_.load(std::memory_order_acquire));
        if (clk_ns > 0) latest_clock_sim_ns_.store(clk_ns, std::memory_order_release);
        if (sim_release_queue_) sim_release_queue_->pushAndDrain(release_sim_ns, clk_ns, std::move(out));
    }
    else if (release_queue_)
    {
        release_queue_->push(release, std::move(out));
    }
}

}  // namespace gazebo_sim_bridge
