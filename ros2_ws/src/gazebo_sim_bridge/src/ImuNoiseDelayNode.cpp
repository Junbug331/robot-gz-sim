#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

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
    cfg.accel_scale              = declare_parameter<double>("accel_scale", 1.0);
    cfg.gyro_scale               = declare_parameter<double>("gyro_scale", 1.0);
    cfg.accel_bias_init_std_mps2 = std::max(0.0, declare_parameter<double>("accel_bias_init_std_mps2", 0.0));
    cfg.gyro_bias_init_std_rad_s = std::max(0.0, declare_parameter<double>("gyro_bias_init_std_rad_s", 0.0));
    cfg.orient_rp_noise_std_rad  = std::max(0.0, declare_parameter<double>("orient_rp_noise_std_rad", 0.0));
    cfg.orient_yaw_noise_std_rad = std::max(0.0, declare_parameter<double>("orient_yaw_noise_std_rad", 0.0));
    cfg.orient_yaw_bias_drift    = declare_parameter<bool>("orient_yaw_bias_drift", false);
    cfg.accel_quant_mps2         = declare_parameter<double>("accel_quant_mps2", 0.0);
    cfg.gyro_quant_rad_s         = declare_parameter<double>("gyro_quant_rad_s", 0.0);
    cfg.reports_orientation      = declare_parameter<bool>("reports_orientation", true);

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

    stamp_latency_s_    = declare_parameter<double>("stamp_latency_s", 0.011);
    latency_jitter_s_   = declare_parameter<double>("latency_jitter_s", 0.001);
    use_sim_time_stamp_ = declare_parameter<bool>("use_sim_time_stamp", false);
    if (!std::isfinite(stamp_latency_s_) || stamp_latency_s_ < 0.0 || stamp_latency_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: stamp_latency_s must be finite in [0.0, 10.0]");
    }
    if (!std::isfinite(latency_jitter_s_) || latency_jitter_s_ < 0.0 || latency_jitter_s_ > 10.0)
    {
        throw std::invalid_argument("ImuNoiseDelayNode: latency_jitter_s must be finite in [0.0, 10.0]");
    }

    // Publish RELIABLE so both BEST_EFFORT (SensorDataQoS: GazeboSimLinkBridge, EKF)
    // and RELIABLE (default ros2 topic echo / Nav2 consumers) match under DDS/Zenoh RxO rules.
    out_pub_ = create_publisher<sensor_msgs::msg::Imu>(out_topic, rclcpp::QoS(20));
    release_queue_ = std::make_unique<gazebo_sim::TimedReleaseQueue<sensor_msgs::msg::Imu>>(
        [this](sensor_msgs::msg::Imu &&sample) {
            if (!rclcpp::ok()) return;
            try
            {
                out_pub_->publish(sample);
            }
            catch (const rclcpp::exceptions::RCLError &)
            {
                // Context shut down concurrently while draining delayed IMU samples.
            }
        },
        512u);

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

    RCLCPP_INFO(get_logger(),
                "[ImuNoiseDelay] raw=%s out=%s accel_std=%.5f gyro_std=%.6f accel_scale=%.4f gyro_scale=%.4f "
                "bias_rw=(%.5f,%.6f) init_std=(%.5f,%.6f) quant=(%.6f,%.7f) reports_orient=%s "
                "latency=%.4fs jitter=%.5fs sim_time_stamp=%s noise_seed=%u(%s) jitter_seed=%u(%s)",
                raw_topic.c_str(), out_topic.c_str(), cfg.accel_noise_std_mps2, cfg.gyro_noise_std_rad_s,
                cfg.accel_scale, cfg.gyro_scale, cfg.accel_bias_rw_std, cfg.gyro_bias_rw_std,
                cfg.accel_bias_init_std_mps2, cfg.gyro_bias_init_std_rad_s, cfg.accel_quant_mps2, cfg.gyro_quant_rad_s,
                cfg.reports_orientation ? "true" : "false", stamp_latency_s_, latency_jitter_s_,
                use_sim_time_stamp_ ? "true" : "false",
                noise_seed_, noise_from_entropy ? "entropy" : "explicit", jitter_seed_, jitter_src);
}

ImuNoiseDelayNode::~ImuNoiseDelayNode()
{
    raw_sub_.reset();
    fault_sub_.reset();
    reset_sub_.reset();
    if (release_queue_) release_queue_->stop();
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
        std::lock_guard<std::mutex> lock(state_mtx_);
        std::string cfg_why;
        model_.configure(cfg_, cfg_why, noise_seed_);
        rng_.seed(jitter_seed_);
        normal_.reset();
        last_sample_mono_ns_    = 0;
        last_raw_sim_ns_        = 0;
        last_out_stamp_ns_      = 0;
        last_release_tp_        = {};
        has_last_release_       = false;
        fault_gyro_z_step_      = 0.0;
        fault_accel_x_step_     = 0.0;
        fault_silence_          = false;
        fault_has_expiry_       = false;
        pending_fault_duration_ = false;
        pending_fault_dur_s_    = 0.0;
        fault_expire_sim_ns_    = 0;
    }
    if (release_queue_) release_queue_->clear();
    RCLCPP_INFO(get_logger(), "[ImuNoiseDelay] reset state noise_seed=%u jitter_seed=%u", noise_seed_, jitter_seed_);
}

void ImuNoiseDelayNode::onRawImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    gazebo_sim::ImuSampleOutput           sample_out{};
    int64_t                               stamp_ns       = 0;
    std::chrono::steady_clock::time_point release{};
    bool                                  expired_fault  = false;
    double                                expired_gz     = 0.0;
    double                                expired_ax     = 0.0;
    bool                                  expired_silent = false;
    bool                                  silenced       = false;
    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        const auto    now_tp = std::chrono::steady_clock::now();
        const int64_t now_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now_tp.time_since_epoch()).count();
        const int64_t raw_sim_ns =
            static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
            static_cast<int64_t>(msg->header.stamp.nanosec);

        if (raw_sim_ns > 0 && last_raw_sim_ns_ > 0 && raw_sim_ns < last_raw_sim_ns_)
        {
            last_sample_mono_ns_    = 0;
            if (use_sim_time_stamp_) last_out_stamp_ns_ = 0;
            fault_gyro_z_step_      = 0.0;
            fault_accel_x_step_     = 0.0;
            fault_silence_          = false;
            fault_has_expiry_       = false;
            pending_fault_duration_ = false;
            pending_fault_dur_s_    = 0.0;
            fault_expire_sim_ns_    = 0;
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

            gazebo_sim::ImuSampleInput sample_in{};
            sample_in.accel_mps2         = {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
            sample_in.gyro_rad_s         = {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
            sample_in.orientation_xyzw   = {msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w};
            sample_in.dt_s               = dt_s;
            sample_in.fault_gyro_z_step  = fault_gyro_z_step_;
            sample_in.fault_accel_x_step = fault_accel_x_step_;
            sample_out                   = model_.step(sample_in);

            // Enforce strict monotonic capture timestamp (Gazebo sim time when requested, else CLOCK_MONOTONIC)
            // and FIFO serial wire release order.
            const int64_t base_stamp_ns = (use_sim_time_stamp_ && raw_sim_ns > 0) ? raw_sim_ns : now_ns;
            stamp_ns = (last_out_stamp_ns_ > 0 && base_stamp_ns <= last_out_stamp_ns_) ? (last_out_stamp_ns_ + 1)
                                                                                        : base_stamp_ns;
            last_out_stamp_ns_ = stamp_ns;

            const double jitter_s = latency_jitter_s_ > 0.0 ? latency_jitter_s_ * normal_(rng_) : 0.0;
            const double delay_s  = std::clamp(stamp_latency_s_ + jitter_s, 0.0, 10.0);
            release               = now_tp + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                 std::chrono::duration<double>(delay_s));
            if (has_last_release_)
            {
                const auto min_release = last_release_tp_ + std::chrono::microseconds(1);
                if (release < min_release) release = min_release;
            }
            last_release_tp_  = release;
            has_last_release_ = true;
        }
    }

    if (expired_fault)
    {
        RCLCPP_INFO(get_logger(),
                    "[ImuNoiseDelay] imu fault timer expired (cleared gz_step=%.4f ax_step=%.4f silence=%d)",
                    expired_gz, expired_ax, expired_silent ? 1 : 0);
    }
    if (silenced) return;

    sensor_msgs::msg::Imu out = *msg;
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

    if (release_queue_) release_queue_->push(release, std::move(out));
}

}  // namespace gazebo_sim_bridge
