#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1CameraCodec.h"
#include "gazebo_sim_policy/ContactMonitorPolicy.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <zmq.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <vector>

namespace gazebo_sim_bridge
{

GazeboSimLinkBridge::GazeboSimLinkBridge(const rclcpp::NodeOptions &options)
    : rclcpp::Node("gazebo_sim_link_bridge_node", options)
{
    const std::string host = declare_parameter<std::string>("bind_host", "127.0.0.1");
    std::string       bind_why;
    if (!isAllowedBindHost(host, bind_why))
    {
        RCLCPP_FATAL(get_logger(), "[GazeboSimLinkBridge] refused bind_host='%s': %s", host.c_str(), bind_why.c_str());
        throw std::invalid_argument("GazeboSimLinkBridge: " + bind_why);
    }
    const int wheel_state_port     = declare_parameter<int>("wheel_state_port", 26550);
    const int wheel_cmd_port       = declare_parameter<int>("wheel_cmd_port", 26551);
    const int lidar0_port          = declare_parameter<int>("lidar0_port", 26560);
    const int lidar1_port          = declare_parameter<int>("lidar1_port", 26561);
    const int imu_port             = declare_parameter<int>("imu_port", 26570);
    const int arm_state_port       = declare_parameter<int>("arm_state_port", 26582);
    const int arm_cmd_port         = declare_parameter<int>("arm_cmd_port", 26583);
    const int gripper_state_port   = declare_parameter<int>("gripper_state_port", 26584);
    const int gripper_cmd_port     = declare_parameter<int>("gripper_cmd_port", 26585);
    const int gt_port              = declare_parameter<int>("ground_truth_port", 26595);
    const int sim_clock_port       = declare_parameter<int>("sim_clock_port", 26549);
    const int clock_sync_port      = declare_parameter<int>("clock_sync_port", 26594);
    const int depth0_port          = declare_parameter<int>("depth0_port", 26575);
    const int depth1_port          = declare_parameter<int>("depth1_port", 26576);
    const int camera_control_port  = declare_parameter<int>("camera_control_port", 26590);
    const int camera0_port         = declare_parameter<int>("camera0_port", 26586);
    const int camera1_port         = declare_parameter<int>("camera1_port", 26587);
    const int camera0_device_id    = declare_parameter<int>("camera0_device_id", 0);
    const int camera1_device_id    = declare_parameter<int>("camera1_device_id", 4);
    const int camera0_nom_exp      = std::max(1, static_cast<int>(declare_parameter<int>("camera0_nominal_exposure_absolute", 157)));
    const int camera1_nom_exp      = std::max(1, static_cast<int>(declare_parameter<int>("camera1_nominal_exposure_absolute", 157)));
    const double cam0_delay_s      = declare_parameter<double>("camera0_delivery_latency_s", 0.0);
    const double cam1_delay_s      = declare_parameter<double>("camera1_delivery_latency_s", 0.0);
    if (!std::isfinite(cam0_delay_s) || cam0_delay_s < 0.0 || cam0_delay_s > 0.25)
    {
        throw std::invalid_argument("GazeboSimLinkBridge: camera0_delivery_latency_s must be in [0.0, 0.25]");
    }
    if (!std::isfinite(cam1_delay_s) || cam1_delay_s < 0.0 || cam1_delay_s > 0.25)
    {
        throw std::invalid_argument("GazeboSimLinkBridge: camera1_delivery_latency_s must be in [0.0, 0.25]");
    }
    camera_delivery_latency_ns_[0] = static_cast<int64_t>(std::llround(cam0_delay_s * 1e9));
    camera_delivery_latency_ns_[1] = static_cast<int64_t>(std::llround(cam1_delay_s * 1e9));
    const int64_t cam_deliv_seed   = declare_parameter<int64_t>("camera_delivery_seed", 0LL);
    for (uint16_t sid = 0u; sid < 2u; ++sid)
    {
        const std::string pfx = "camera" + std::to_string(sid) + "_";
        gazebo_sim::CameraDeliveryConfig dcfg{};
        dcfg.rate_min_hz         = declare_parameter<double>(pfx + "rate_min_hz", 0.0);
        dcfg.rate_max_hz         = declare_parameter<double>(pfx + "rate_max_hz", 0.0);
        dcfg.extra_latency_min_s = declare_parameter<double>(pfx + "extra_latency_min_s", 0.0);
        dcfg.extra_latency_max_s = declare_parameter<double>(pfx + "extra_latency_max_s", 0.0);
        dcfg.seed                = static_cast<uint32_t>(std::max<int64_t>(0LL, cam_deliv_seed) & 0xFFFFFFFFLL);
        std::string dwhy;
        if (!camera_delivery_policy_[sid].configure(dcfg, sid, dwhy))
        {
            throw std::invalid_argument("GazeboSimLinkBridge camera" + std::to_string(sid) + " delivery policy: " + dwhy);
        }
    }
    const std::string camera0_topic = declare_parameter<std::string>("camera0_topic", "/camera_0/image");
    const std::string camera1_topic = declare_parameter<std::string>("camera1_topic", "/camera_4/image");
    const std::string contacts_topic = declare_parameter<std::string>("contacts_topic", "/gazebo_sim/contacts");
    cached_contacts_gt_suffix_       = gazebo_sim::emptyContactsGtSuffix();
    const int         camera_width_px  = declare_parameter<int>("camera_width_px", 640);
    const int         camera_height_px = declare_parameter<int>("camera_height_px", 360);
    const double      camera_rate_hz   = declare_parameter<double>("camera_rate_hz", 30.0);
    camera_jpeg_quality_ = std::clamp(static_cast<int>(declare_parameter<int>("camera_jpeg_quality", 80)), 10, 95);
    const bool enable_lidar0    = declare_parameter<bool>("enable_lidar_0", true);
    const bool enable_lidar1    = declare_parameter<bool>("enable_lidar_1", false);
    const std::string lidar0_ipc_ep = declare_parameter<std::string>("lidar0_ipc_endpoint", "");
    const std::string lidar1_ipc_ep = declare_parameter<std::string>("lidar1_ipc_endpoint", "");
    std::string lidar0_ipc_path;
    std::string lidar1_ipc_path;
    if (!lidar0_ipc_ep.empty())
    {
        std::string why;
        if (!isAllowedNativeIpcEndpoint(lidar0_ipc_ep, lidar0_ipc_path, why))
            throw std::invalid_argument("GazeboSimLinkBridge lidar0_ipc_endpoint: " + why);
    }
    if (!lidar1_ipc_ep.empty())
    {
        std::string why;
        if (!isAllowedNativeIpcEndpoint(lidar1_ipc_ep, lidar1_ipc_path, why))
            throw std::invalid_argument("GazeboSimLinkBridge lidar1_ipc_endpoint: " + why);
    }
    imu_uses_sim_time_stamp_    = declare_parameter<bool>("imu_uses_sim_time_stamp", false);
    imu_rate_scaled_upstream_   = declare_parameter<bool>("imu_rate_scaled_upstream", false);
    embed_imu_                  = declare_parameter<bool>("embed_imu", false);
    use_sim_time_clock_         = declare_parameter<bool>("use_sim_time_clock", false);
    lockstep_enabled_           = declare_parameter<bool>("lockstep_enabled", false);
    wait_for_unpause_           = declare_parameter<bool>("wait_for_unpause", false);
    world_paused_.store(wait_for_unpause_ || lockstep_enabled_, std::memory_order_release);
    const double target_rtf_p      = declare_parameter<double>("target_real_time_factor", use_sim_time_clock_ ? 0.0 : 1.0);
    const double max_allowed_rtf_p = declare_parameter<double>("max_allowed_rtf", 0.0);
    lidar_nominal_period_s_     = declare_parameter<double>("lidar_nominal_period_s", 0.10);
    world_name_                 = declare_parameter<std::string>("world_name", "default");
    const int64_t raw_step_dt   = declare_parameter<int64_t>("step_dt_ns", 1000000LL);
    step_dt_ns_                 = (raw_step_dt > 0 && raw_step_dt <= 100000000LL) ? raw_step_dt : 1000000LL;
    if (lockstep_enabled_) use_sim_time_clock_ = true;
    if (use_sim_time_clock_)
    {
        imu_uses_sim_time_stamp_  = true;
        imu_rate_scaled_upstream_ = true;  // Never rate-scale IMU under pure simulated time.
    }
    {
        gazebo_sim::SimRunHealthConfig hcfg{};
        hcfg.sim_clock_mode  = use_sim_time_clock_;
        hcfg.target_rtf      = (std::isfinite(target_rtf_p) && target_rtf_p >= 0.0) ? target_rtf_p : (use_sim_time_clock_ ? 0.0 : 1.0);
        hcfg.max_allowed_rtf = (std::isfinite(max_allowed_rtf_p) && max_allowed_rtf_p > 0.0) ? max_allowed_rtf_p : 0.0;
        hcfg.expect_imu      = declare_parameter<bool>("expect_imu", embed_imu_);
        hcfg.expect_wheels   = declare_parameter<bool>("expect_wheels", embed_imu_);
        if (lockstep_enabled_) hcfg.target_rtf = 0.0;
        std::lock_guard<std::mutex> hlock(health_mtx_);
        run_health_.configure(hcfg);
    }
    const bool enable_arm       = declare_parameter<bool>("enable_arm", false);
    const bool enable_gripper   = declare_parameter<bool>("enable_gripper", false);
    const bool enable_sim_clock = declare_parameter<bool>("enable_sim_clock", false) || use_sim_time_clock_ || wait_for_unpause_;
    const bool enable_depth     = declare_parameter<bool>("enable_depth", false);
    enable_depth_               = enable_depth;
    const bool enable_depth_0   = declare_parameter<bool>("enable_depth_0", true);
    const bool enable_depth_1   = declare_parameter<bool>("enable_depth_1", true);
    const bool enable_cameras   = declare_parameter<bool>("enable_cameras", false);
    const bool enable_camera_0  = declare_parameter<bool>("enable_camera_0", true);
    const bool enable_camera_1  = declare_parameter<bool>("enable_camera_1", true);
    expect_lidar0_              = enable_lidar0;
    expect_lidar1_              = enable_lidar1;
    expect_camera0_             = enable_cameras && enable_camera_0;
    expect_camera1_             = enable_cameras && enable_camera_1;
    const double sim_clock_hz   = declare_parameter<double>("sim_clock_rate_hz", 100.0);
    sim_clock_period_ns_ = sim_clock_hz > 0.0
                               ? static_cast<int64_t>(std::llround(1e9 / std::clamp(sim_clock_hz, 1.0, 1000.0)))
                               : 0LL;
    std::string topic_prefix = declare_parameter<std::string>("topic_prefix", "");
    while (!topic_prefix.empty() && topic_prefix.back() == '/') topic_prefix.pop_back();
    if (!topic_prefix.empty() && topic_prefix.front() != '/') topic_prefix.insert(topic_prefix.begin(), '/');
    const auto scoped = [&](const std::string &legacy_root, const std::string &suffix) -> std::string {
        return topic_prefix.empty() ? (legacy_root + suffix) : (topic_prefix + suffix);
    };
    const int raw_default_wd = declare_parameter<int>("default_watchdog_ms", 400);
    default_watchdog_ms_ =
        gazebo_sim::clampWatchdogMs(0u, raw_default_wd > 0 ? static_cast<uint32_t>(raw_default_wd) : 400u).effective_ms;
    sim_slot_             = static_cast<int32_t>(declare_parameter<int>("sim_slot", 0));
    if (sim_slot_ < 0 || sim_slot_ > 380)
    {
        throw std::invalid_argument("GazeboSimLinkBridge: sim_slot must be in [0, 380]");
    }
    const bool camera_advertise_host_slot_ports = declare_parameter<bool>("camera_advertise_host_slot_ports", true);
    const int  slot_port_shift = camera_advertise_host_slot_ports ? (static_cast<int>(sim_slot_) * 100) : 0;
    wheel_cmd_trace_path_ = declare_parameter<std::string>("wheel_cmd_trace_path", "");
    if (!wheel_cmd_trace_path_.empty())
    {
        std::ofstream probe(wheel_cmd_trace_path_, std::ios::out | std::ios::trunc);
        if (!probe.is_open())
        {
            throw std::runtime_error("GazeboSimLinkBridge: cannot open wheel_cmd_trace_path '" +
                                     wheel_cmd_trace_path_ + "'");
        }
        wheel_cmd_trace_enabled_ = true;
    }

    unplug_imu_.store(declare_parameter<bool>("unplug_imu", false), std::memory_order_release);
    unplug_lidar0_.store(declare_parameter<bool>("unplug_lidar_0", false), std::memory_order_release);
    unplug_lidar1_.store(declare_parameter<bool>("unplug_lidar_1", false), std::memory_order_release);
    unplug_depth0_.store(declare_parameter<bool>("unplug_depth_0", false), std::memory_order_release);
    unplug_depth1_.store(declare_parameter<bool>("unplug_depth_1", false), std::memory_order_release);
    unplug_camera0_.store(declare_parameter<bool>("unplug_camera_0", false), std::memory_order_release);
    unplug_camera1_.store(declare_parameter<bool>("unplug_camera_1", false), std::memory_order_release);
    unplug_wheels_.store(declare_parameter<bool>("unplug_wheels", false), std::memory_order_release);
    unplug_arm_.store(declare_parameter<bool>("unplug_arm", false), std::memory_order_release);
    unplug_gripper_.store(declare_parameter<bool>("unplug_gripper", false), std::memory_order_release);

    zmq_ctx_ = zmq_ctx_new();
    if (!zmq_ctx_) throw std::runtime_error("zmq_ctx_new failed");

    try
    {
        const auto ep = [&](int port) { return "tcp://" + host + ":" + std::to_string(port); };
        wheel_pub_     = bindSocket(ZMQ_PUB, ep(wheel_state_port));
        wheel_cmd_sub_ = bindSocket(ZMQ_PULL, ep(wheel_cmd_port));
        // Bind lidar1 native IPC before lidar0 so lidar0_native.ipc serves as an atomic readiness
        // barrier for both sockets on dual-LiDAR robots.
        if (enable_lidar1)
        {
            lidar1_pub_ = bindSocket(ZMQ_PUB, ep(lidar1_port));
            if (!lidar1_ipc_ep.empty())
            {
                ::unlink(lidar1_ipc_path.c_str());
                lidar1_ipc_pub_  = bindSocket(ZMQ_PUB, lidar1_ipc_ep);
                lidar1_ipc_path_ = lidar1_ipc_path;
            }
        }
        if (enable_lidar0)
        {
            lidar0_pub_ = bindSocket(ZMQ_PUB, ep(lidar0_port));
            if (!lidar0_ipc_ep.empty())
            {
                ::unlink(lidar0_ipc_path.c_str());
                lidar0_ipc_pub_  = bindSocket(ZMQ_PUB, lidar0_ipc_ep);
                lidar0_ipc_path_ = lidar0_ipc_path;
            }
        }
        imu_pub_ = bindSocket(ZMQ_PUB, ep(imu_port));
        if (enable_arm)
        {
            arm_pub_     = bindSocket(ZMQ_PUB, ep(arm_state_port));
            arm_cmd_sub_ = bindSocket(ZMQ_PULL, ep(arm_cmd_port));
        }
        if (enable_gripper)
        {
            gripper_pub_     = bindSocket(ZMQ_PUB, ep(gripper_state_port));
            gripper_cmd_sub_ = bindSocket(ZMQ_PULL, ep(gripper_cmd_port));
        }
        gt_pub_ = bindSocket(ZMQ_PUB, ep(gt_port));
        if (enable_sim_clock)
        {
            clock_pub_      = bindSocket(ZMQ_PUB, ep(sim_clock_port));
            clock_sync_rep_ = bindSocket(ZMQ_REP, ep(clock_sync_port));
            clock_pub_enabled_.store(true, std::memory_order_release);
        }
        if (lockstep_enabled_)
        {
            const std::string wake_ep =
                "inproc://gzs1_cmd_wake_" + std::to_string(reinterpret_cast<std::uintptr_t>(this));
            cmd_wake_rx_ = zmq_socket(zmq_ctx_, ZMQ_PAIR);
            cmd_wake_tx_ = zmq_socket(zmq_ctx_, ZMQ_PAIR);
            if (!cmd_wake_rx_ || !cmd_wake_tx_)
                throw std::runtime_error("zmq_socket(ZMQ_PAIR) failed for lockstep cmd wake");
            const int linger = 0;
            zmq_setsockopt(cmd_wake_rx_, ZMQ_LINGER, &linger, sizeof(linger));
            zmq_setsockopt(cmd_wake_tx_, ZMQ_LINGER, &linger, sizeof(linger));
            if (zmq_bind(cmd_wake_rx_, wake_ep.c_str()) != 0 || zmq_connect(cmd_wake_tx_, wake_ep.c_str()) != 0)
            {
                throw std::runtime_error("inproc lockstep cmd wake bind/connect failed");
            }
        }
        if (enable_depth)
        {
            if (!enable_depth_0 && !enable_depth_1)
                throw std::invalid_argument("enable_depth requires enable_depth_0 or enable_depth_1");
            if (enable_depth_0) depth0_pub_ = bindSocket(ZMQ_PUB, ep(depth0_port));
            if (enable_depth_1) depth1_pub_ = bindSocket(ZMQ_PUB, ep(depth1_port));
        }
        if (enable_cameras)
        {
            if (!enable_camera_0 && !enable_camera_1)
                throw std::invalid_argument("enable_cameras requires enable_camera_0 or enable_camera_1");
            if (enable_camera_0)
            {
                if (camera0_device_id < 0) throw std::invalid_argument("camera0_device_id must be >= 0");
                if (!isValidGzTopic(camera0_topic)) throw std::invalid_argument("Invalid camera0_topic parameter");
            }
            if (enable_camera_1)
            {
                if (camera1_device_id < 0) throw std::invalid_argument("camera1_device_id must be >= 0");
                if (!isValidGzTopic(camera1_topic)) throw std::invalid_argument("Invalid camera1_topic parameter");
            }
            if (enable_camera_0 && enable_camera_1)
            {
                if (camera0_device_id == camera1_device_id)
                    throw std::invalid_argument("Duplicate camera device_id parameters");
                if (camera0_topic == camera1_topic)
                    throw std::invalid_argument("Duplicate camera topic parameters");
            }
            const uint32_t w = static_cast<uint32_t>(std::max(1, camera_width_px));
            const uint32_t h = static_cast<uint32_t>(std::max(1, camera_height_px));
            const double   r = camera_rate_hz > 0.0 ? camera_rate_hz : 30.0;
            if (enable_camera_0)
            {
                const int adv_camera0_port = camera0_port + slot_port_shift;
                if (adv_camera0_port < 1 || adv_camera0_port > 65535)
                {
                    throw std::invalid_argument("GazeboSimLinkBridge: advertised camera0_port out of range");
                }
                camera_streams_.push_back(CameraStreamConfig{camera0_device_id, 0u, w, h, r, ep(adv_camera0_port),
                                                             kV4l2ExposureAperturePriority, 157, camera0_nom_exp});
                camera0_pub_ = bindSocket(ZMQ_PUB, ep(camera0_port));
            }
            if (enable_camera_1)
            {
                const int adv_camera1_port = camera1_port + slot_port_shift;
                if (adv_camera1_port < 1 || adv_camera1_port > 65535)
                {
                    throw std::invalid_argument("GazeboSimLinkBridge: advertised camera1_port out of range");
                }
                camera_streams_.push_back(CameraStreamConfig{camera1_device_id, 1u, w, h, r, ep(adv_camera1_port),
                                                             kV4l2ExposureAperturePriority, 157, camera1_nom_exp});
                camera1_pub_ = bindSocket(ZMQ_PUB, ep(camera1_port));
            }
            camera_rep_ = bindSocket(ZMQ_REP, ep(camera_control_port));
        }

        depth0_cb_group_  = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        depth1_cb_group_  = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        imu_cb_group_     = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cmd_cb_group_     = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        gz_node_.emplace();
        gz_wheel_cmd_pub_ = gz_node_->Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/wheel_cmd"));
        if (enable_arm) gz_arm_cmd_pub_ = gz_node_->Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/arm_cmd"));
        if (enable_gripper)
            gz_gripper_cmd_pub_ = gz_node_->Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/gripper_cmd"));
        gz_wheel_fault_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(scoped("/gazebo_sim", "/fault/wheel"));
        gz_lidar_fault_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(scoped("/gazebo_sim", "/fault/lidar"));

        gz_node_->Subscribe(scoped("/gazebo_sim", "/wheel_state"), &GazeboSimLinkBridge::onGzWheelState, this);
        if (enable_arm) gz_node_->Subscribe(scoped("/gazebo_sim", "/arm_state"), &GazeboSimLinkBridge::onGzArmState, this);
        if (enable_gripper)
            gz_node_->Subscribe(scoped("/gazebo_sim", "/gripper_state"), &GazeboSimLinkBridge::onGzGripperState, this);
        gz_node_->Subscribe(scoped("/gazebo_sim", "/ground_truth"), &GazeboSimLinkBridge::onGzGroundTruth, this);
        gz_node_->Subscribe("/gazebo_sim/person_truth", &GazeboSimLinkBridge::onGzPersonTruth, this);
        if (!contacts_topic.empty())
            gz_node_->Subscribe(contacts_topic, &GazeboSimLinkBridge::onGzContacts, this);
        gz_node_->Subscribe("/gazebo_sim/wheel_caster_contacts", &GazeboSimLinkBridge::onGzWheelCasterContacts, this);
        gz_node_->Subscribe("/clock", &GazeboSimLinkBridge::onGzClock, this);
        gz_node_->Subscribe("/stats", &GazeboSimLinkBridge::onGzWorldStats, this);
        if (!world_name_.empty())
            gz_node_->Subscribe("/world/" + world_name_ + "/stats", &GazeboSimLinkBridge::onGzWorldStats, this);
        if (enable_depth) subscribeDepth(topic_prefix, enable_depth_0, enable_depth_1);
        if (enable_cameras)
        {
            if (enable_camera_0)
            {
                const std::function<void(const gz::msgs::Image &)> on_c0 = [this](const gz::msgs::Image &m) {
                    onGzCameraImage(0u, m);
                };
                gz_node_->Subscribe(scoped("", camera0_topic), on_c0);
            }
            if (enable_camera_1)
            {
                const std::function<void(const gz::msgs::Image &)> on_c1 = [this](const gz::msgs::Image &m) {
                    onGzCameraImage(1u, m);
                };
                gz_node_->Subscribe(scoped("", camera1_topic), on_c1);
            }
        }
        if (enable_lidar0)
        {
            const std::function<void(const gz::msgs::Bytes &)> on_lidar0 = [this](const gz::msgs::Bytes &m) {
                onGzSweptLidar(0u, m);
            };
            gz_node_->Subscribe(scoped("", "/lidar_0/swept"), on_lidar0);
        }
        if (enable_lidar1)
        {
            const std::function<void(const gz::msgs::Bytes &)> on_lidar1 = [this](const gz::msgs::Bytes &m) {
                onGzSweptLidar(1u, m);
            };
            gz_node_->Subscribe(scoped("", "/lidar_1/swept"), on_lidar1);
        }

        if (!embed_imu_)
        {
            rclcpp::SubscriptionOptions imu_sub_opts;
            imu_sub_opts.callback_group = imu_cb_group_;
            imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
                scoped("/gazebo_sim", "/imu"), rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Imu::SharedPtr m) { onRosImu(m); }, imu_sub_opts);
        }
        imu_fault_pub_       = create_publisher<std_msgs::msg::String>(scoped("/gazebo_sim", "/fault/imu"), rclcpp::QoS(10));
        ros_lidar_fault_pub_ = create_publisher<std_msgs::msg::String>(scoped("/gazebo_sim", "/fault/lidar"), rclcpp::QoS(10));
        param_cb_handle_     = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &params) { return onParametersSet(params); });
        fault_srv_ = create_service<srv::InjectFault>(
            scoped("/gazebo_sim", "/inject_fault"),
            [this](const std::shared_ptr<srv::InjectFault::Request> req,
                   std::shared_ptr<srv::InjectFault::Response> res) { handleInjectFault(req, res); },
            rclcpp::ServicesQoS(), service_cb_group_);

        if (wheel_cmd_trace_enabled_)
        {
            wheel_cmd_trace_thread_ = std::thread([this]() { runWheelCmdTraceWriterLoop(); });
        }
        cmd_poll_thread_ = std::thread([this]() { runCommandPollLoop(); });
        if (enable_sim_clock) clock_sync_thread_ = std::thread([this]() { runClockSyncLoop(); });
        if (enable_cameras)
        {
            camera_ctrl_thread_ = std::thread([this]() { runCameraControlLoop(); });
            if (enable_camera_0) camera_encode_threads_[0] = std::thread([this]() { runCameraEncodeLoop(0u); });
            if (enable_camera_1) camera_encode_threads_[1] = std::thread([this]() { runCameraEncodeLoop(1u); });
        }
    }
    catch (...)
    {
        shutting_down_.store(true, std::memory_order_release);
        clock_sync_stop_.store(true, std::memory_order_release);
        sim_clock_step_cv_.notify_all();
        cmd_drain_cv_.notify_all();
        if (clock_sync_thread_.joinable()) clock_sync_thread_.join();
        cmd_poll_stop_.store(true, std::memory_order_release);
        if (cmd_wake_tx_)
        {
            const uint8_t b = 1u;
            zmq_send(cmd_wake_tx_, &b, 1u, ZMQ_DONTWAIT);
        }
        if (cmd_poll_thread_.joinable()) cmd_poll_thread_.join();
        if (wheel_cmd_trace_thread_.joinable())
        {
            wheel_cmd_trace_stop_.store(true, std::memory_order_release);
            wheel_cmd_trace_cv_.notify_all();
            wheel_cmd_trace_thread_.join();
        }
        param_cb_handle_.reset();
        gz_node_.reset();
        depth_sub_[0].reset();
        depth_sub_[1].reset();
        depth_info_sub_[0].reset();
        depth_info_sub_[1].reset();
        imu_sub_.reset();
        fault_srv_.reset();
        ros_lidar_fault_pub_.reset();
        camera_ctrl_stop_.store(true, std::memory_order_release);
        if (camera_ctrl_thread_.joinable()) camera_ctrl_thread_.join();
        camera_encode_stop_.store(true, std::memory_order_release);
        sim_clock_step_cv_.notify_all();
        for (std::size_t i = 0u; i < camera_mailboxes_.size(); ++i)
        {
            {
                std::lock_guard<std::mutex> lock(camera_mailboxes_[i].mtx);
            }
            camera_mailboxes_[i].cv.notify_all();
            if (camera_encode_threads_[i].joinable()) camera_encode_threads_[i].join();
        }
        closeZmqSockets();
        throw;
    }

    RCLCPP_INFO(get_logger(),
                "[GazeboSimLinkBridge] bound host=%s prefix='%s' slot=%d wheels=%d/%d lidar0=%d(en=%d) imu=%d arm=%d/%d(en=%d) gripper=%d/%d(en=%d) gt=%d clk=%d/%d(en=%d) depth=%d/%d(en=%d:%d/%d) cam=%d/%d/%d(adv=%d/%d,en=%d:%d/%d) default_wd_ms=%u",
                host.c_str(), topic_prefix.c_str(), sim_slot_, wheel_state_port, wheel_cmd_port, lidar0_port,
                enable_lidar0 ? 1 : 0, imu_port,
                arm_state_port, arm_cmd_port, enable_arm ? 1 : 0, gripper_state_port, gripper_cmd_port,
                enable_gripper ? 1 : 0, gt_port, sim_clock_port, clock_sync_port, enable_sim_clock ? 1 : 0,
                depth0_port, depth1_port, enable_depth ? 1 : 0, (enable_depth && enable_depth_0) ? 1 : 0,
                (enable_depth && enable_depth_1) ? 1 : 0, camera_control_port, camera0_port, camera1_port,
                camera0_port + slot_port_shift, camera1_port + slot_port_shift,
                enable_cameras ? 1 : 0, (enable_cameras && enable_camera_0) ? 1 : 0,
                (enable_cameras && enable_camera_1) ? 1 : 0, default_watchdog_ms_);
}

GazeboSimLinkBridge::~GazeboSimLinkBridge()
{
    // Emit one clean shutdown MSG_SIM_CLOCK frame (kGzs1HeaderFlagSimShutdown) before teardown so
    // clients can distinguish normal simulator stop from a 2 s runtime stall.
    if (clock_pub_enabled_.load(std::memory_order_acquire))
    {
        std::lock_guard<std::mutex> lock(clock_pub_mtx_);
        if (clock_pub_)
        {
            const int64_t  sim_ns = std::max<int64_t>(0LL, last_sim_clock_sim_ns_);
            const uint16_t flags  = static_cast<uint16_t>(
                (use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u) | kGzs1HeaderFlagSimShutdown);
            const int64_t  stamp  = use_sim_time_clock_ ? sim_ns : steadyNowNs();
            if (encodeSimClockExtInto({0u, ++clock_seq_, stamp, flags}, sim_ns, true, clock_send_buf_) &&
                !clock_send_buf_.empty())
            {
                zmq_send(clock_pub_, clock_send_buf_.data(), clock_send_buf_.size(), ZMQ_DONTWAIT);
            }
        }
    }
    shutting_down_.store(true, std::memory_order_release);
    clock_sync_stop_.store(true, std::memory_order_release);
    sim_clock_step_cv_.notify_all();
    cmd_drain_cv_.notify_all();
    if (clock_sync_thread_.joinable()) clock_sync_thread_.join();
    cmd_poll_stop_.store(true, std::memory_order_release);
    if (cmd_wake_tx_)
    {
        const uint8_t b = 1u;
        zmq_send(cmd_wake_tx_, &b, 1u, ZMQ_DONTWAIT);
    }
    if (cmd_poll_thread_.joinable()) cmd_poll_thread_.join();
    if (wheel_cmd_trace_thread_.joinable())
    {
        wheel_cmd_trace_stop_.store(true, std::memory_order_release);
        wheel_cmd_trace_cv_.notify_all();
        wheel_cmd_trace_thread_.join();
    }
    param_cb_handle_.reset();
    gz_node_.reset();
    depth_sub_[0].reset();
    depth_sub_[1].reset();
    depth_info_sub_[0].reset();
    depth_info_sub_[1].reset();
    imu_sub_.reset();
    fault_srv_.reset();
    ros_lidar_fault_pub_.reset();

    camera_ctrl_stop_.store(true, std::memory_order_release);
    if (camera_ctrl_thread_.joinable()) camera_ctrl_thread_.join();
    camera_encode_stop_.store(true, std::memory_order_release);
    sim_clock_step_cv_.notify_all();
    for (std::size_t i = 0u; i < camera_mailboxes_.size(); ++i)
    {
        {
            std::lock_guard<std::mutex> lock(camera_mailboxes_[i].mtx);
        }
        camera_mailboxes_[i].cv.notify_all();
        if (camera_encode_threads_[i].joinable()) camera_encode_threads_[i].join();
    }
    closeZmqSockets();
    gazebo_sim::WallClockPauseSummary pause_sum{};
    {
        std::lock_guard<std::mutex> rlock(sim_rate_mtx_);
        pause_sum = wall_pause_tracker_.summary();
    }
    RCLCPP_INFO(get_logger(),
                "[GazeboSimLinkBridge] wall clock pause summary (>%.2fs): count=%" PRIu64 " max=%.3fs total=%.3fs",
                wall_pause_tracker_.thresholdSec(), pause_sum.count, pause_sum.max_pause_s, pause_sum.total_pause_s);
    gazebo_sim::SimRunHealthReport health_rep{};
    {
        std::lock_guard<std::mutex> hlock(health_mtx_);
        health_rep = run_health_.evaluate();
    }
    RCLCPP_INFO(get_logger(), "%s", health_rep.formatLine().c_str());
}

void GazeboSimLinkBridge::freezeRunHealth()
{
    std::lock_guard<std::mutex> hlock(health_mtx_);
    run_health_.freeze();
}

void GazeboSimLinkBridge::closeZmqSockets()
{
    const auto close_sock_linger = [](void *&s, int linger_ms) {
        if (!s) return;
        zmq_setsockopt(s, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
        zmq_close(s);
        s = nullptr;
    };
    const auto close_sock = [&](void *&s) { close_sock_linger(s, 0); };
    const auto close_locked = [&](void *&s, std::mutex &mtx) {
        std::lock_guard<std::mutex> lock(mtx);
        close_sock(s);
    };
    close_locked(wheel_pub_, wheel_pub_mtx_);
    close_sock(wheel_cmd_sub_);
    close_locked(lidar0_pub_, lidar0_pub_mtx_);
    close_locked(lidar0_ipc_pub_, lidar0_pub_mtx_);
    close_locked(lidar1_pub_, lidar1_pub_mtx_);
    close_locked(lidar1_ipc_pub_, lidar1_pub_mtx_);
    if (!lidar0_ipc_path_.empty())
    {
        ::unlink(lidar0_ipc_path_.c_str());
        lidar0_ipc_path_.clear();
    }
    if (!lidar1_ipc_path_.empty())
    {
        ::unlink(lidar1_ipc_path_.c_str());
        lidar1_ipc_path_.clear();
    }
    close_locked(imu_pub_, imu_pub_mtx_);
    close_locked(arm_pub_, arm_pub_mtx_);
    close_sock(arm_cmd_sub_);
    close_locked(gripper_pub_, gripper_pub_mtx_);
    close_sock(gripper_cmd_sub_);
    close_locked(gt_pub_, gt_pub_mtx_);
    clock_pub_enabled_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(clock_pub_mtx_);
        close_sock_linger(clock_pub_, 50);  // Allow final kGzs1HeaderFlagSimShutdown frame to flush.
    }
    close_sock(clock_sync_rep_);
    close_sock(cmd_wake_tx_);
    close_sock(cmd_wake_rx_);
    close_locked(depth0_pub_, depth0_pub_mtx_);
    close_locked(depth1_pub_, depth1_pub_mtx_);
    close_sock(camera_rep_);
    close_locked(camera0_pub_, camera0_pub_mtx_);
    close_locked(camera1_pub_, camera1_pub_mtx_);
    if (zmq_ctx_)
    {
        zmq_ctx_term(zmq_ctx_);
        zmq_ctx_ = nullptr;
    }
}

void *GazeboSimLinkBridge::bindSocket(int zmq_type, const std::string &endpoint)
{
    void *s = zmq_socket(zmq_ctx_, zmq_type);
    if (!s) throw std::runtime_error("zmq_socket failed for " + endpoint);
    const int     linger        = 0;
    const int     snd_hwm       = 64;
    const int     rcv_hwm       = (zmq_type == ZMQ_PULL) ? 1024 : 64;
    const int64_t max_msg_bytes = 4096;
    zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(s, ZMQ_SNDHWM, &snd_hwm, sizeof(snd_hwm));
    zmq_setsockopt(s, ZMQ_RCVHWM, &rcv_hwm, sizeof(rcv_hwm));
    zmq_setsockopt(s, ZMQ_MAXMSGSIZE, &max_msg_bytes, sizeof(max_msg_bytes));
    if (zmq_bind(s, endpoint.c_str()) != 0)
    {
        const std::string err = zmq_strerror(zmq_errno());
        zmq_close(s);
        throw std::runtime_error("zmq_bind(" + endpoint + ") failed: " + err);
    }
    return s;
}

bool GazeboSimLinkBridge::isAllowedNativeIpcEndpoint(const std::string &endpoint, std::string &path_out, std::string &why)
{
    constexpr const char *kPrefix = "ipc://";
    constexpr std::size_t kPrefixLen = 6u;
    if (endpoint.rfind(kPrefix, 0u) != 0u)
    {
        why = "native LiDAR IPC endpoint must start with 'ipc://'";
        return false;
    }
    const std::string path = endpoint.substr(kPrefixLen);
    if (path.empty() || path.front() != '/' || path.back() == '/')
    {
        why = "native LiDAR IPC endpoint must use a non-empty absolute file path";
        return false;
    }
    if (path.size() >= 104u)
    {
        why = "native LiDAR IPC socket path exceeds AF_UNIX sun_path safety limit (103 chars)";
        return false;
    }
    for (unsigned char ch : path)
    {
        if (ch <= 0x20u || ch == 0x7fu)
        {
            why = "native LiDAR IPC socket path contains whitespace or control character";
            return false;
        }
    }
    std::size_t pos = 0u;
    while (pos < path.size())
    {
        const std::size_t slash = path.find('/', pos);
        const std::size_t end   = (slash == std::string::npos) ? path.size() : slash;
        if (end - pos == 2u && path[pos] == '.' && path[pos + 1u] == '.')
        {
            why = "native LiDAR IPC socket path must not contain '..' segments";
            return false;
        }
        pos = (slash == std::string::npos) ? path.size() : (slash + 1u);
    }
    path_out = path;
    return true;
}

void GazeboSimLinkBridge::setDirectImuClockCallback(std::function<void(int64_t)> cb)
{
    std::lock_guard<std::mutex> lock(direct_imu_clock_mtx_);
    direct_imu_clock_cb_ = std::move(cb);
}

int64_t GazeboSimLinkBridge::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void GazeboSimLinkBridge::sendFrame(void *&sock, std::mutex &mtx, const std::vector<uint8_t> &frame)
{
    if (frame.empty()) return;
    sendBytes(sock, mtx, frame.data(), frame.size());
}

void GazeboSimLinkBridge::sendBytes(void *&sock, std::mutex &mtx, const void *data, std::size_t size)
{
    if (!data || size == 0u || shutting_down_.load(std::memory_order_acquire)) return;
    std::lock_guard<std::mutex> lock(mtx);
    if (!sock || shutting_down_.load(std::memory_order_acquire)) return;
    zmq_send(sock, data, size, ZMQ_DONTWAIT);
}

}  // namespace gazebo_sim_bridge
