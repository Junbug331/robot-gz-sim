#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/BaselineJpegEncoder.h"
#include "gazebo_sim_bridge/Gzs1CameraCodec.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <zmq.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace gazebo_sim_bridge
{
namespace
{

constexpr uint32_t kSweptMagic            = 0x54505753u;  // "SWPT" from SweptLidarPlugin
constexpr uint32_t kClockSyncMagic        = 0x53435A47u;  // "GZCS" Cristian clock-sync probe
constexpr int      kMaxWheelCmdDrainBatch = 4096;

template <typename T>
bool readLe(const std::string &buf, std::size_t &off, T &out)
{
    if (off + sizeof(T) > buf.size()) return false;
    std::memcpy(&out, &buf[off], sizeof(T));
    off += sizeof(T);
    return true;
}

}  // namespace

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
    const int wheel_state_port = declare_parameter<int>("wheel_state_port", 26550);
    const int wheel_cmd_port   = declare_parameter<int>("wheel_cmd_port", 26551);
    const int lidar0_port      = declare_parameter<int>("lidar0_port", 26560);
    const int lidar1_port      = declare_parameter<int>("lidar1_port", 26561);
    const int imu_port         = declare_parameter<int>("imu_port", 26570);
    const int arm_state_port     = declare_parameter<int>("arm_state_port", 26582);
    const int arm_cmd_port       = declare_parameter<int>("arm_cmd_port", 26583);
    const int gripper_state_port = declare_parameter<int>("gripper_state_port", 26584);
    const int gripper_cmd_port   = declare_parameter<int>("gripper_cmd_port", 26585);
    const int gt_port            = declare_parameter<int>("ground_truth_port", 26595);
    const int  sim_clock_port   = declare_parameter<int>("sim_clock_port", 26549);
    const int  clock_sync_port  = declare_parameter<int>("clock_sync_port", 26594);
    const int  depth0_port         = declare_parameter<int>("depth0_port", 26575);
    const int  depth1_port         = declare_parameter<int>("depth1_port", 26576);
    const int  camera_control_port = declare_parameter<int>("camera_control_port", 26590);
    const int  camera0_port        = declare_parameter<int>("camera0_port", 26586);
    const int  camera1_port        = declare_parameter<int>("camera1_port", 26587);
    const int  camera0_device_id   = declare_parameter<int>("camera0_device_id", 0);
    const int  camera1_device_id   = declare_parameter<int>("camera1_device_id", 4);
    const int  camera0_nom_exp     = std::max(1, static_cast<int>(declare_parameter<int>("camera0_nominal_exposure_absolute", 157)));
    const int  camera1_nom_exp     = std::max(1, static_cast<int>(declare_parameter<int>("camera1_nominal_exposure_absolute", 157)));
    const std::string camera0_topic = declare_parameter<std::string>("camera0_topic", "/camera_0/image");
    const std::string camera1_topic = declare_parameter<std::string>("camera1_topic", "/camera_4/image");
    const int  camera_width_px     = declare_parameter<int>("camera_width_px", 640);
    const int  camera_height_px    = declare_parameter<int>("camera_height_px", 360);
    const double camera_rate_hz    = declare_parameter<double>("camera_rate_hz", 30.0);
    camera_jpeg_quality_           = std::clamp(static_cast<int>(declare_parameter<int>("camera_jpeg_quality", 80)), 10, 95);
    const bool enable_lidar1       = declare_parameter<bool>("enable_lidar_1", false);
    const bool enable_arm          = declare_parameter<bool>("enable_arm", false);
    const bool enable_gripper      = declare_parameter<bool>("enable_gripper", false);
    const bool enable_sim_clock    = declare_parameter<bool>("enable_sim_clock", false);
    const bool enable_depth        = declare_parameter<bool>("enable_depth", false);
    const bool enable_depth_0      = declare_parameter<bool>("enable_depth_0", true);
    const bool enable_depth_1      = declare_parameter<bool>("enable_depth_1", true);
    const bool enable_cameras      = declare_parameter<bool>("enable_cameras", false);
    const bool enable_camera_0     = declare_parameter<bool>("enable_camera_0", true);
    const bool enable_camera_1     = declare_parameter<bool>("enable_camera_1", true);
    const double sim_clock_hz   = declare_parameter<double>("sim_clock_rate_hz", 100.0);
    sim_clock_period_ns_        = sim_clock_hz > 0.0
                                      ? static_cast<int64_t>(std::llround(1e9 / std::clamp(sim_clock_hz, 1.0, 1000.0)))
                                      : 0LL;
    std::string topic_prefix    = declare_parameter<std::string>("topic_prefix", "");
    while (!topic_prefix.empty() && topic_prefix.back() == '/') topic_prefix.pop_back();
    if (!topic_prefix.empty() && topic_prefix.front() != '/') topic_prefix.insert(topic_prefix.begin(), '/');
    const auto scoped = [&](const std::string &legacy_root, const std::string &suffix) -> std::string {
        return topic_prefix.empty() ? (legacy_root + suffix) : (topic_prefix + suffix);
    };
    const int raw_default_wd   = declare_parameter<int>("default_watchdog_ms", 400);
    default_watchdog_ms_       = gazebo_sim::clampWatchdogMs(
                               0u, raw_default_wd > 0 ? static_cast<uint32_t>(raw_default_wd) : 400u)
                               .effective_ms;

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
        lidar0_pub_    = bindSocket(ZMQ_PUB, ep(lidar0_port));
        if (enable_lidar1) lidar1_pub_ = bindSocket(ZMQ_PUB, ep(lidar1_port));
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
        gt_pub_  = bindSocket(ZMQ_PUB, ep(gt_port));
        if (enable_sim_clock)
        {
            clock_pub_      = bindSocket(ZMQ_PUB, ep(sim_clock_port));
            clock_sync_rep_ = bindSocket(ZMQ_REP, ep(clock_sync_port));
        }
        if (enable_depth)
        {
            if (!enable_depth_0 && !enable_depth_1)
            {
                throw std::invalid_argument("enable_depth requires enable_depth_0 or enable_depth_1");
            }
            if (enable_depth_0) depth0_pub_ = bindSocket(ZMQ_PUB, ep(depth0_port));
            if (enable_depth_1) depth1_pub_ = bindSocket(ZMQ_PUB, ep(depth1_port));
        }
        if (enable_cameras)
        {
            if (!enable_camera_0 && !enable_camera_1)
            {
                throw std::invalid_argument("enable_cameras requires enable_camera_0 or enable_camera_1");
            }
            if (enable_camera_0)
            {
                if (camera0_device_id < 0)
                {
                    throw std::invalid_argument("camera0_device_id must be >= 0");
                }
                if (!isValidGzTopic(camera0_topic))
                {
                    throw std::invalid_argument("Invalid camera0_topic parameter");
                }
            }
            if (enable_camera_1)
            {
                if (camera1_device_id < 0)
                {
                    throw std::invalid_argument("camera1_device_id must be >= 0");
                }
                if (!isValidGzTopic(camera1_topic))
                {
                    throw std::invalid_argument("Invalid camera1_topic parameter");
                }
            }
            if (enable_camera_0 && enable_camera_1)
            {
                if (camera0_device_id == camera1_device_id)
                {
                    throw std::invalid_argument("Duplicate camera device_id parameters");
                }
                if (camera0_topic == camera1_topic)
                {
                    throw std::invalid_argument("Duplicate camera topic parameters");
                }
            }
            const uint32_t w = static_cast<uint32_t>(std::max(1, camera_width_px));
            const uint32_t h = static_cast<uint32_t>(std::max(1, camera_height_px));
            const double   r = camera_rate_hz > 0.0 ? camera_rate_hz : 30.0;
            if (enable_camera_0)
            {
                camera_streams_.push_back(CameraStreamConfig{camera0_device_id, 0u, w, h, r, ep(camera0_port),
                                                             kV4l2ExposureAperturePriority, 157, camera0_nom_exp});
                camera0_pub_ = bindSocket(ZMQ_PUB, ep(camera0_port));
            }
            if (enable_camera_1)
            {
                camera_streams_.push_back(CameraStreamConfig{camera1_device_id, 1u, w, h, r, ep(camera1_port),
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
        gz_wheel_cmd_pub_   = gz_node_->Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/wheel_cmd"));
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
        if (enable_sim_clock || enable_depth || enable_cameras)
            gz_node_->Subscribe("/clock", &GazeboSimLinkBridge::onGzClock, this);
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
        const std::function<void(const gz::msgs::Bytes &)> on_lidar0 = [this](const gz::msgs::Bytes &m) {
            onGzSweptLidar(0u, m);
        };
        gz_node_->Subscribe(scoped("", "/lidar_0/swept"), on_lidar0);
        if (enable_lidar1)
        {
            const std::function<void(const gz::msgs::Bytes &)> on_lidar1 = [this](const gz::msgs::Bytes &m) {
                onGzSweptLidar(1u, m);
            };
            gz_node_->Subscribe(scoped("", "/lidar_1/swept"), on_lidar1);
        }

        rclcpp::SubscriptionOptions imu_sub_opts;
        imu_sub_opts.callback_group = imu_cb_group_;
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            scoped("/gazebo_sim", "/imu"), rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::SharedPtr m) { onRosImu(m); }, imu_sub_opts);
        imu_fault_pub_       = create_publisher<std_msgs::msg::String>(scoped("/gazebo_sim", "/fault/imu"), rclcpp::QoS(10));
        ros_lidar_fault_pub_ = create_publisher<std_msgs::msg::String>(scoped("/gazebo_sim", "/fault/lidar"), rclcpp::QoS(10));
        param_cb_handle_     = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &params) { return onParametersSet(params); });
        fault_srv_     = create_service<srv::InjectFault>(
            scoped("/gazebo_sim", "/inject_fault"),
            [this](const std::shared_ptr<srv::InjectFault::Request> req,
                   std::shared_ptr<srv::InjectFault::Response> res) { handleInjectFault(req, res); },
            rclcpp::ServicesQoS(), service_cb_group_);
        cmd_poll_timer_ = create_wall_timer(
            std::chrono::milliseconds(5),
            [this]() {
                pollWheelCommands();
                pollArmCommands();
                pollGripperCommands();
            },
            cmd_cb_group_);

        // Spawn worker threads only after all throwing setup completes so partial construction never leaves joinable threads.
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
        param_cb_handle_.reset();
        gz_node_.reset();
        if (cmd_poll_timer_) cmd_poll_timer_->cancel();
        depth_sub_[0].reset();
        depth_sub_[1].reset();
        depth_info_sub_[0].reset();
        depth_info_sub_[1].reset();
        imu_sub_.reset();
        fault_srv_.reset();
        ros_lidar_fault_pub_.reset();
        clock_sync_stop_.store(true, std::memory_order_release);
        if (clock_sync_thread_.joinable()) clock_sync_thread_.join();
        camera_ctrl_stop_.store(true, std::memory_order_release);
        if (camera_ctrl_thread_.joinable()) camera_ctrl_thread_.join();
        camera_encode_stop_.store(true, std::memory_order_release);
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
                "[GazeboSimLinkBridge] bound host=%s prefix='%s' wheels=%d/%d lidar0=%d imu=%d arm=%d/%d(en=%d) gripper=%d/%d(en=%d) gt=%d clk=%d/%d(en=%d) depth=%d/%d(en=%d:%d/%d) cam=%d/%d/%d(en=%d:%d/%d) default_wd_ms=%u",
                host.c_str(), topic_prefix.c_str(), wheel_state_port, wheel_cmd_port, lidar0_port, imu_port,
                arm_state_port, arm_cmd_port, enable_arm ? 1 : 0, gripper_state_port, gripper_cmd_port,
                enable_gripper ? 1 : 0, gt_port, sim_clock_port, clock_sync_port,
                enable_sim_clock ? 1 : 0, depth0_port, depth1_port, enable_depth ? 1 : 0,
                (enable_depth && enable_depth_0) ? 1 : 0, (enable_depth && enable_depth_1) ? 1 : 0,
                camera_control_port, camera0_port, camera1_port, enable_cameras ? 1 : 0,
                (enable_cameras && enable_camera_0) ? 1 : 0, (enable_cameras && enable_camera_1) ? 1 : 0,
                default_watchdog_ms_);
}

GazeboSimLinkBridge::~GazeboSimLinkBridge()
{
    shutting_down_.store(true, std::memory_order_release);
    param_cb_handle_.reset();
    gz_node_.reset();
    if (cmd_poll_timer_) cmd_poll_timer_->cancel();
    depth_sub_[0].reset();
    depth_sub_[1].reset();
    depth_info_sub_[0].reset();
    depth_info_sub_[1].reset();
    imu_sub_.reset();
    fault_srv_.reset();
    ros_lidar_fault_pub_.reset();

    clock_sync_stop_.store(true, std::memory_order_release);
    if (clock_sync_thread_.joinable()) clock_sync_thread_.join();
    camera_ctrl_stop_.store(true, std::memory_order_release);
    if (camera_ctrl_thread_.joinable()) camera_ctrl_thread_.join();
    camera_encode_stop_.store(true, std::memory_order_release);
    for (std::size_t i = 0u; i < camera_mailboxes_.size(); ++i)
    {
        {
            std::lock_guard<std::mutex> lock(camera_mailboxes_[i].mtx);
        }
        camera_mailboxes_[i].cv.notify_all();
        if (camera_encode_threads_[i].joinable()) camera_encode_threads_[i].join();
    }
    closeZmqSockets();
}

void GazeboSimLinkBridge::closeZmqSockets()
{
    const auto close_sock = [](void *&s) {
        if (!s) return;
        const int linger = 0;
        zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_close(s);
        s = nullptr;
    };
    const auto close_locked = [&](void *&s, std::mutex &mtx) {
        std::lock_guard<std::mutex> lock(mtx);
        close_sock(s);
    };
    close_locked(wheel_pub_, wheel_pub_mtx_);
    close_locked(wheel_cmd_sub_, wheel_cmd_poll_mtx_);
    close_locked(lidar0_pub_, lidar0_pub_mtx_);
    close_locked(lidar1_pub_, lidar1_pub_mtx_);
    close_locked(imu_pub_, imu_pub_mtx_);
    close_locked(arm_pub_, arm_pub_mtx_);
    close_locked(arm_cmd_sub_, arm_cmd_poll_mtx_);
    close_locked(gripper_pub_, gripper_pub_mtx_);
    close_locked(gripper_cmd_sub_, gripper_cmd_poll_mtx_);
    close_locked(gt_pub_, gt_pub_mtx_);
    close_locked(clock_pub_, clock_pub_mtx_);
    close_sock(clock_sync_rep_);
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
    // Bounds inbound peer frames on both ZMQ_PULL (commands) and ZMQ_PUB (subscriber prefix frames).
    zmq_setsockopt(s, ZMQ_MAXMSGSIZE, &max_msg_bytes, sizeof(max_msg_bytes));
    if (zmq_bind(s, endpoint.c_str()) != 0)
    {
        const std::string err = zmq_strerror(zmq_errno());
        zmq_close(s);
        throw std::runtime_error("zmq_bind(" + endpoint + ") failed: " + err);
    }
    return s;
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

void GazeboSimLinkBridge::onGzWheelState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_wheels_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginWheelStatePacket raw;
    if (!gazebo_sim::decodePluginWheelState(msg.data(), raw)) return;

    std::lock_guard<std::mutex> lock(wheel_pub_mtx_);
    if (!wheel_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const double sim_rate = current_sim_rate_.load(std::memory_order_acquire);
    const auto   frame    = wheel_forwarder_.forward(raw, steadyNowNs(), sim_rate);
    if (!frame.empty()) zmq_send(wheel_pub_, frame.data(), frame.size(), ZMQ_DONTWAIT);
}

void GazeboSimLinkBridge::onGzArmState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_arm_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginArmStatePacket raw;
    if (!gazebo_sim::decodePluginArmState(msg.data(), raw)) return;
    ArmStatePayload p;
    p.status_bits      = raw.status_bits;
    p.model_id         = raw.model_id;
    p.digital_in_bits  = raw.digital_in_bits;
    p.digital_out_bits = raw.digital_out_bits;
    p.pos_rad          = raw.pos_rad;
    p.vel_rad_s        = raw.vel_rad_s;
    p.effort_nm        = raw.effort_nm;
    sendFrame(arm_pub_, arm_pub_mtx_, encodeArmState({0u, ++arm_seq_, steadyNowNs()}, p));
}

void GazeboSimLinkBridge::onGzGripperState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_gripper_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginGripperStatePacket raw;
    if (!gazebo_sim::decodePluginGripperState(msg.data(), raw)) return;
    GripperStatePayload p;
    p.status_bits   = raw.status_bits;
    p.kind          = (raw.kind == gazebo_sim::kPluginGripperKindRevoluteJaw) ? GripperKind::RevoluteJaw
                                                                              : GripperKind::PrismaticParallel;
    p.position_norm = raw.position_norm;
    p.position_phys = raw.position_phys;
    p.velocity_phys = raw.velocity_phys;
    p.effort_phys   = raw.effort_phys;
    p.min_phys      = raw.min_phys;
    p.max_phys      = raw.max_phys;
    sendFrame(gripper_pub_, gripper_pub_mtx_, encodeGripperState({0u, ++gripper_seq_, steadyNowNs()}, p));
}

void GazeboSimLinkBridge::onGzSweptLidar(uint16_t sensor_id, const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const bool unplugged = sensor_id == 0u ? unplug_lidar0_.load(std::memory_order_acquire)
                                           : unplug_lidar1_.load(std::memory_order_acquire);
    if (unplugged) return;
    const std::string &d            = msg.data();
    std::size_t        off          = 0;
    uint32_t           magic        = 0;
    uint16_t           pkt_id       = 0;
    uint16_t           pad          = 0;
    int64_t            sim_start_ns = 0;
    int64_t            sim_end_ns   = 0;
    LidarScanPayload   p;
    uint32_t           n = 0;
    if (!readLe(d, off, magic) || magic != kSweptMagic || !readLe(d, off, pkt_id) || !readLe(d, off, pad) ||
        !readLe(d, off, sim_start_ns) || !readLe(d, off, sim_end_ns) || !readLe(d, off, p.angle_min_rad) ||
        !readLe(d, off, p.angle_increment_rad) || !readLe(d, off, p.range_min_m) || !readLe(d, off, p.range_max_m) ||
        !readLe(d, off, p.sweep_direction) || !readLe(d, off, n) || n == 0u || n > kGzs1MaxScanBeams)
        return;

    const std::size_t need = n * (2u * sizeof(float) + sizeof(int32_t));
    if (off + need > d.size()) return;
    p.ranges_m.resize(n);
    p.intensities.resize(n);
    p.beam_time_offset_us.resize(n);
    std::memcpy(p.ranges_m.data(), &d[off], n * sizeof(float));
    off += n * sizeof(float);
    std::memcpy(p.intensities.data(), &d[off], n * sizeof(float));
    off += n * sizeof(float);
    std::memcpy(p.beam_time_offset_us.data(), &d[off], n * sizeof(int32_t));

    const double  sim_rate     = current_sim_rate_.load(std::memory_order_acquire);
    const int64_t end_mono_ns  = steadyNowNs();
    const int64_t sim_dur_ns   = sim_end_ns >= sim_start_ns ? (sim_end_ns - sim_start_ns) : 0;
    const int64_t host_dur_ns  = gazebo_sim::scaleScanDurationNsForHostClock(sim_dur_ns, sim_rate);
    gazebo_sim::scaleBeamTimeOffsetsUsForHostClock(p.beam_time_offset_us, sim_rate);
    p.scan_end_ns              = end_mono_ns;
    p.scan_start_ns            = end_mono_ns - host_dur_ns;

    Gzs1Origin origin;
    origin.sensor_id     = sensor_id;
    origin.seq           = sensor_id == 0u ? ++lidar0_seq_ : ++lidar1_seq_;
    origin.stamp_mono_ns = end_mono_ns;
    const auto frame     = encodeLidarScan(origin, p);
    if (sensor_id == 0u) sendFrame(lidar0_pub_, lidar0_pub_mtx_, frame);
    else sendFrame(lidar1_pub_, lidar1_pub_mtx_, frame);
}

void GazeboSimLinkBridge::onGzGroundTruth(const gz::msgs::StringMsg &msg)
{
    const std::string &js = msg.data();
    if (js.empty()) return;
    sendBytes(gt_pub_, gt_pub_mtx_, js.data(), js.size());
}

void GazeboSimLinkBridge::onGzClock(const gz::msgs::Clock &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t sim_ns = static_cast<int64_t>(msg.sim().sec()) * 1000000000LL +
                           static_cast<int64_t>(msg.sim().nsec());
    const int64_t now_mono_ns = steadyNowNs();
    if (sim_ns > 0)
    {
        sim_to_mono_offset_ns_.store(now_mono_ns - sim_ns, std::memory_order_relaxed);
        sim_clock_mono_updated_ns_.store(now_mono_ns, std::memory_order_relaxed);
        has_sim_clock_offset_.store(true, std::memory_order_release);
    }
    gazebo_sim::SimRateUpdate rate_u;
    {
        std::lock_guard<std::mutex> rlock(sim_rate_mtx_);
        rate_u = sim_rate_estimator_.update(sim_ns, now_mono_ns);
    }
    current_sim_rate_.store(rate_u.rate, std::memory_order_release);
    if (rate_u.should_log)
    {
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] sim rate clock notice: %s", rate_u.log_message.c_str());
    }
    std::lock_guard<std::mutex> lock(clock_pub_mtx_);
    if (!clock_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    if (sim_clock_period_ns_ > 0 && last_sim_clock_sim_ns_ >= 0 && sim_ns >= last_sim_clock_sim_ns_ &&
        (sim_ns - last_sim_clock_sim_ns_) < sim_clock_period_ns_)
    {
        return;
    }
    last_sim_clock_sim_ns_ = sim_ns;
    const auto frame       = encodeSimClockExt({0u, ++clock_seq_, now_mono_ns}, sim_ns, false);
    if (!frame.empty()) zmq_send(clock_pub_, frame.data(), frame.size(), ZMQ_DONTWAIT);
}

void GazeboSimLinkBridge::onGzCameraImage(uint16_t sensor_id, const gz::msgs::Image &msg)
{
    if (sensor_id >= camera_mailboxes_.size() || shutting_down_.load(std::memory_order_acquire) ||
        msg.width() == 0u || msg.height() == 0u || msg.data().empty())
        return;
    const bool unplugged = sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                           : unplug_camera1_.load(std::memory_order_acquire);
    if (unplugged) return;
    const int64_t recv_mono_ns = steadyNowNs();

    auto &box = camera_mailboxes_[sensor_id];
    {
        std::lock_guard<std::mutex> lock(box.mtx);
        if (camera_encode_stop_.load(std::memory_order_acquire)) return;
        // Latest-frame overwrite keeps gz-transport's receive thread non-blocking for wheel_state & lidar_0.
        box.recv_mono_ns = recv_mono_ns;
        box.msg          = msg;
        box.has_frame    = true;
    }
    box.cv.notify_one();
}

void GazeboSimLinkBridge::runCameraEncodeLoop(uint16_t sensor_id)
{
    auto &box = camera_mailboxes_[sensor_id];
    while (true)
    {
        gz::msgs::Image msg;
        int64_t         recv_mono_ns = 0;
        {
            std::unique_lock<std::mutex> lock(box.mtx);
            box.cv.wait(lock, [this, &box]() {
                return camera_encode_stop_.load(std::memory_order_acquire) || box.has_frame;
            });
            if (camera_encode_stop_.load(std::memory_order_acquire)) break;
            msg           = std::move(box.msg);
            recv_mono_ns  = box.recv_mono_ns;
            box.has_frame = false;
        }
        if (shutting_down_.load(std::memory_order_acquire)) break;
        const bool unplugged = sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                               : unplug_camera1_.load(std::memory_order_acquire);
        if (unplugged) continue;

        BaselineJpegEncoder::PixelLayout layout = BaselineJpegEncoder::PixelLayout::Rgb8;
        std::size_t                      bpp    = 3u;
        switch (msg.pixel_format_type())
        {
        case gz::msgs::PixelFormatType::RGB_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Rgb8;
            bpp    = 3u;
            break;
        case gz::msgs::PixelFormatType::BGR_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Bgr8;
            bpp    = 3u;
            break;
        case gz::msgs::PixelFormatType::RGBA_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Rgba8;
            bpp    = 4u;
            break;
        case gz::msgs::PixelFormatType::L_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Gray8;
            bpp    = 1u;
            break;
        default: continue;
        }
        const std::size_t need = static_cast<std::size_t>(msg.width()) * static_cast<std::size_t>(msg.height()) * bpp;
        if (msg.data().size() < need) continue;

        double gain = 1.0;
        {
            std::lock_guard<std::mutex> lock(camera_ctrl_mtx_);
            for (auto &cfg : camera_streams_)
            {
                if (cfg.sensor_id == sensor_id)
                {
                    cfg.width_px  = msg.width();
                    cfg.height_px = msg.height();
                    if (cfg.exposure_auto == kV4l2ExposureManual)
                    {
                        const double nom = static_cast<double>(std::max<int32_t>(1, cfg.nominal_exposure_absolute));
                        gain             = std::clamp(static_cast<double>(cfg.exposure_absolute) / nom, 0.1, 4.0);
                    }
                    break;
                }
            }
        }

        const auto jpeg = BaselineJpegEncoder::encode(
            reinterpret_cast<const uint8_t *>(msg.data().data()), msg.width(), msg.height(), layout,
            camera_jpeg_quality_, gain);
        if (jpeg.empty() || shutting_down_.load(std::memory_order_acquire)) continue;
        const int64_t frame_sim_ns =
            static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL +
            static_cast<int64_t>(msg.header().stamp().nsec());
        int64_t stamp_mono_ns = recv_mono_ns;
        if (frame_sim_ns > 0 && has_sim_clock_offset_.load(std::memory_order_acquire))
        {
            const int64_t updated_ns = sim_clock_mono_updated_ns_.load(std::memory_order_relaxed);
            if (recv_mono_ns - updated_ns <= 2000000000LL)
            {
                const int64_t mapped = frame_sim_ns + sim_to_mono_offset_ns_.load(std::memory_order_relaxed);
                if (mapped > 0 && mapped <= recv_mono_ns && (recv_mono_ns - mapped) <= 5000000000LL)
                {
                    stamp_mono_ns = mapped;
                }
            }
        }
        const Gzs1Origin origin{sensor_id, sensor_id == 0u ? ++camera0_seq_ : ++camera1_seq_, stamp_mono_ns};
        const auto       frame = encodeCameraFrame(origin, msg.width(), msg.height(), jpeg);
        sendFrame(sensor_id == 0u ? camera0_pub_ : camera1_pub_,
                  sensor_id == 0u ? camera0_pub_mtx_ : camera1_pub_mtx_, frame);
    }
}

void GazeboSimLinkBridge::runCameraControlLoop()
{
    while (!camera_ctrl_stop_.load(std::memory_order_acquire))
    {
        zmq_pollitem_t item{camera_rep_, 0, ZMQ_POLLIN, 0};
        if (zmq_poll(&item, 1, 50) <= 0 || !(item.revents & ZMQ_POLLIN)) continue;
        zmq_msg_t req;
        zmq_msg_init(&req);
        const int rc = zmq_msg_recv(&req, camera_rep_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&req);
            continue;
        }
        std::string why;
        const auto  decoded =
            decodeCameraReq(static_cast<const uint8_t *>(zmq_msg_data(&req)), zmq_msg_size(&req), why);
        zmq_msg_close(&req);

        CameraRepPayload rep;
        uint16_t         rep_sensor_id = 0u;
        if (!decoded)
        {
            rep.op   = CameraOp::Catalog;
            rep.ok   = false;
            rep.text = why;
        }
        else
        {
            rep.op        = decoded->op;
            rep_sensor_id = decoded->sensor_id;
            std::lock_guard<std::mutex> lock(camera_ctrl_mtx_);
            if (decoded->op == CameraOp::Catalog)
            {
                rep.ok = true;
                for (const auto &cfg : camera_streams_)
                {
                    rep.cameras.push_back(CameraCatalogEntry{cfg.device_id, cfg.sensor_id, cfg.width_px, cfg.height_px,
                                                             kGzs1FourccMjpg, cfg.rate_hz, cfg.frame_endpoint});
                }
            }
            else
            {
                CameraStreamConfig *target = nullptr;
                for (auto &cfg : camera_streams_)
                {
                    if (cfg.device_id == static_cast<int32_t>(decoded->sensor_id))
                    {
                        target = &cfg;
                        break;
                    }
                }
                if (!target)
                {
                    rep.ok   = false;
                    rep.text = "unknown camera device_id=" + std::to_string(decoded->sensor_id);
                }
                else if (target->sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                                 : unplug_camera1_.load(std::memory_order_acquire))
                {
                    rep.ok   = false;
                    rep.text = "camera unplugged: device_id=" + std::to_string(decoded->sensor_id);
                }
                else if (decoded->cid == kV4l2CidExposureAuto)
                {
                    if (decoded->op == CameraOp::Get)
                    {
                        rep.ok    = true;
                        rep.value = target->exposure_auto;
                    }
                    else if (decoded->value == kV4l2ExposureManual || decoded->value == kV4l2ExposureAperturePriority)
                    {
                        target->exposure_auto = decoded->value;
                        rep.ok                = true;
                        rep.value             = target->exposure_auto;
                    }
                    else
                    {
                        rep.ok   = false;
                        rep.text = "unsupported V4L2_CID_EXPOSURE_AUTO value=" + std::to_string(decoded->value);
                    }
                }
                else if (decoded->cid == kV4l2CidExposureAbsolute)
                {
                    if (decoded->op == CameraOp::Get)
                    {
                        rep.ok    = true;
                        rep.value = target->exposure_absolute;
                    }
                    else if (decoded->value >= 1 && decoded->value <= 10000)
                    {
                        target->exposure_absolute = decoded->value;
                        rep.ok                    = true;
                        rep.value                 = target->exposure_absolute;
                    }
                    else
                    {
                        rep.ok   = false;
                        rep.text = "V4L2_CID_EXPOSURE_ABSOLUTE out of range 1..10000: " + std::to_string(decoded->value);
                    }
                }
                else
                {
                    rep.ok   = false;
                    rep.text = "unsupported V4L2 control cid=" + std::to_string(decoded->cid);
                }
            }
        }
        const auto frame = encodeCameraRep({rep_sensor_id, ++camera_rep_seq_, steadyNowNs()}, rep);
        zmq_send(camera_rep_, frame.data(), frame.size(), ZMQ_DONTWAIT);
    }
}

void GazeboSimLinkBridge::onRosImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_imu_.load(std::memory_order_acquire)) return;
    ImuSamplePayload p;
    p.accel_mps2 = {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
    p.gyro_rad_s = {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
    p.quat_xyzw  = {msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w};
    const double qn = p.quat_xyzw[0] * p.quat_xyzw[0] + p.quat_xyzw[1] * p.quat_xyzw[1] +
                      p.quat_xyzw[2] * p.quat_xyzw[2] + p.quat_xyzw[3] * p.quat_xyzw[3];
    p.flags = (std::isfinite(qn) && qn > 0.5) ? kImuFlagOrientationValid : 0u;

    const double sim_rate = current_sim_rate_.load(std::memory_order_acquire);
    const bool   ori_ok   = (p.flags & kImuFlagOrientationValid) != 0u;
    p.gyro_rad_s          = gazebo_sim::scaleGyroForHostClock(p.gyro_rad_s, sim_rate);
    p.accel_mps2          = gazebo_sim::scaleAccelForHostClock(p.accel_mps2, p.quat_xyzw, ori_ok, sim_rate);

    const int64_t stamped_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
                               static_cast<int64_t>(msg->header.stamp.nanosec);
    Gzs1Origin origin;
    origin.sensor_id     = 0u;
    origin.seq           = ++imu_seq_;
    origin.stamp_mono_ns = stamped_ns > 0 ? stamped_ns : steadyNowNs();
    sendFrame(imu_pub_, imu_pub_mtx_, encodeImuSample(origin, p));
}

void GazeboSimLinkBridge::pollWheelCommands()
{
    std::lock_guard<std::mutex> lock(wheel_cmd_poll_mtx_);
    if (!wheel_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t         now_mono_ns = steadyNowNs();
    WheelCmdDrainSelector selector(now_mono_ns, default_watchdog_ms_, last_forwarded_stamp_mono_ns_);
    int                   drained = 0;
    for (; drained < kMaxWheelCmdDrainBatch; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, wheel_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        std::string why;
        const auto  decoded = decodeWheelCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
        if (!selector.consider(*decoded, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused stale GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
    }
    if (drained >= kMaxWheelCmdDrainBatch)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[GazeboSimLinkBridge] wheel_cmd backlog hit drain cap (%d frames)", drained);
    }
    if (!selector.newest()) return;
    if (unplug_wheels_.load(std::memory_order_acquire)) return;

    const auto &newest            = *selector.newest();
    last_forwarded_stamp_mono_ns_ = newest.header.stamp_mono_ns;

    gazebo_sim::PluginWheelCmdPacket pkt;
    pkt.enable_byte        = newest.payload.enable ? 1u : 0u;
    pkt.watchdog_ms        = newest.payload.watchdog_ms;
    pkt.left_vel_rad_s     = newest.payload.left_vel_rad_s;
    pkt.right_vel_rad_s    = newest.payload.right_vel_rad_s;
    pkt.accel_limit_rad_s2 = newest.payload.accel_limit_rad_s2;
    pkt.decel_limit_rad_s2 = newest.payload.decel_limit_rad_s2;
    pkt.stamp_mono_ns      = newest.header.stamp_mono_ns;

    gz::msgs::Bytes out;
    out.set_data(gazebo_sim::encodePluginWheelCmd(pkt));
    gz_wheel_cmd_pub_.Publish(out);
}

void GazeboSimLinkBridge::pollArmCommands()
{
    std::lock_guard<std::mutex> lock(arm_cmd_poll_mtx_);
    if (!arm_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t now_mono_ns = steadyNowNs();
    for (int drained = 0; drained < 64; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, arm_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        std::string why;
        const auto  decoded = decodeArmCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_ARM_CMD frame: %s", why.c_str());
            continue;
        }
        if (!gazebo_sim::checkArmCmdFreshness(decoded->header.stamp_mono_ns, now_mono_ns, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] dropped GZ_ARM_CMD frame: %s", why.c_str());
            continue;
        }
        if (unplug_arm_.load(std::memory_order_acquire)) continue;
        gazebo_sim::PluginArmCmdPacket pkt;
        pkt.kind          = static_cast<uint32_t>(decoded->payload.kind);
        pkt.scalar        = decoded->payload.scalar;
        pkt.stamp_mono_ns = decoded->header.stamp_mono_ns;
        pkt.target_rad    = decoded->payload.target_rad;
        gz::msgs::Bytes out;
        out.set_data(gazebo_sim::encodePluginArmCmd(pkt));
        gz_arm_cmd_pub_.Publish(out);
    }
}

void GazeboSimLinkBridge::pollGripperCommands()
{
    std::lock_guard<std::mutex> lock(gripper_cmd_poll_mtx_);
    if (!gripper_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t now_mono_ns = steadyNowNs();
    for (int drained = 0; drained < 64; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, gripper_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        std::string why;
        const auto  decoded = decodeGripperCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_GRIPPER_CMD frame: %s", why.c_str());
            continue;
        }
        if (!gazebo_sim::checkGripperCmdFreshness(decoded->header.stamp_mono_ns, now_mono_ns, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] dropped GZ_GRIPPER_CMD frame: %s", why.c_str());
            continue;
        }
        if (unplug_gripper_.load(std::memory_order_acquire)) continue;
        gazebo_sim::PluginGripperCmdPacket pkt;
        pkt.kind            = static_cast<uint32_t>(decoded->payload.kind);
        pkt.target          = decoded->payload.target;
        pkt.speed_fraction  = decoded->payload.speed_fraction;
        pkt.effort_fraction = decoded->payload.effort_fraction;
        pkt.stamp_mono_ns   = decoded->header.stamp_mono_ns;
        gz::msgs::Bytes out;
        out.set_data(gazebo_sim::encodePluginGripperCmd(pkt));
        gz_gripper_cmd_pub_.Publish(out);
    }
}

void GazeboSimLinkBridge::runClockSyncLoop()
{
    while (!clock_sync_stop_.load(std::memory_order_acquire))
    {
        zmq_pollitem_t item{clock_sync_rep_, 0, ZMQ_POLLIN, 0};
        if (zmq_poll(&item, 1, 50) <= 0 || !(item.revents & ZMQ_POLLIN)) continue;
        zmq_msg_t req;
        zmq_msg_init(&req);
        const int rc = zmq_msg_recv(&req, clock_sync_rep_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&req);
            continue;
        }
        const int64_t     t2_ns = steadyNowNs();
        uint32_t          magic = 0u;
        int64_t           t1_ns = 0;
        const auto       *bytes = static_cast<const uint8_t *>(zmq_msg_data(&req));
        const std::size_t n     = zmq_msg_size(&req);
        if (n == 12u)
        {
            std::memcpy(&magic, bytes, 4u);
            std::memcpy(&t1_ns, bytes + 4u, 8u);
        }
        zmq_msg_close(&req);
        uint8_t        reply[28]{};
        const uint32_t out_magic = (magic == kClockSyncMagic) ? kClockSyncMagic : 0u;
        const int64_t  t3_ns     = steadyNowNs();
        std::memcpy(reply, &out_magic, 4u);
        std::memcpy(reply + 4u, &t1_ns, 8u);
        std::memcpy(reply + 12u, &t2_ns, 8u);
        std::memcpy(reply + 20u, &t3_ns, 8u);
        zmq_send(clock_sync_rep_, reply, sizeof(reply), ZMQ_DONTWAIT);
    }
}

void GazeboSimLinkBridge::handleInjectFault(const std::shared_ptr<srv::InjectFault::Request> req,
                                            std::shared_ptr<srv::InjectFault::Response> res)
{
    const std::string &ft  = req->fault_type;
    const double       mag = req->magnitude;
    if (!std::isfinite(mag))
    {
        std::ostringstream oss;
        oss << "magnitude=" << mag << " (non-finite)";
        res->accepted = false;
        res->message  = oss.str();
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type='%s': %s", ft.c_str(), res->message.c_str());
        return;
    }
    std::string dur_why;
    if (!gazebo_sim::validateFaultDurationS(req->duration_s, dur_why))
    {
        res->accepted = false;
        res->message  = dur_why;
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type='%s': %s", ft.c_str(), res->message.c_str());
        return;
    }
    const double dur = req->duration_s;

    const auto pub_wheel = [&](double slip, int enc_drop, int silence, double d) {
        std::ostringstream os;
        os << slip << " " << enc_drop << " " << silence << " " << d;
        gz::msgs::StringMsg m;
        m.set_data(os.str());
        gz_wheel_fault_pub_.Publish(m);
    };
    const auto pub_lidar = [&](int sid, double drop, int silence, double d) {
        std::ostringstream os;
        os << sid << " " << drop << " " << silence << " " << d;
        gz::msgs::StringMsg m;
        m.set_data(os.str());
        gz_lidar_fault_pub_.Publish(m);
    };
    const auto pub_imu = [&](double gz_step, double ax_step, int silence, double d) {
        std::ostringstream os;
        os << gz_step << " " << ax_step << " " << silence << " " << d;
        std_msgs::msg::String m;
        m.data = os.str();
        imu_fault_pub_->publish(m);
    };

    if (ft == "wheel_slip_burst")          pub_wheel(mag > 0.0 ? mag : 8.0, 0, 0, dur);
    else if (ft == "encoder_dropout")      pub_wheel(1.0, 1, 0, dur);
    else if (ft == "wheel_stream_silence") pub_wheel(1.0, 0, 1, dur);
    else if (ft == "lidar_beam_dropout")   pub_lidar(static_cast<int>(req->sensor_id), std::clamp(mag, 0.0, 1.0), 0, dur);
    else if (ft == "lidar_silence")        pub_lidar(static_cast<int>(req->sensor_id), -1.0, 1, dur);
    else if (ft == "imu_bias_step")        pub_imu(mag, 0.0, 0, dur);
    else if (ft == "imu_silence")          pub_imu(0.0, 0.0, 1, dur);
    else if (ft == "clear_all")
    {
        pub_wheel(1.0, 0, 0, 0.0);
        pub_lidar(-1, -1.0, 0, 0.0);
        pub_imu(0.0, 0.0, 0, 0.0);
    }
    else
    {
        res->accepted = false;
        res->message  = "unknown fault_type: " + ft;
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type=%s", ft.c_str());
        return;
    }

    res->accepted = true;
    res->message  = "injected " + ft;
    RCLCPP_INFO(get_logger(), "[GazeboSimLinkBridge] injected fault=%s mag=%.4f dur=%.2fs sensor_id=%u",
                ft.c_str(), mag, dur, static_cast<unsigned int>(req->sensor_id));
}

std::atomic<bool> *GazeboSimLinkBridge::unplugFlagForParam(const std::string &name)
{
    if (name == "unplug_imu") return &unplug_imu_;
    if (name == "unplug_lidar_0") return &unplug_lidar0_;
    if (name == "unplug_lidar_1") return &unplug_lidar1_;
    if (name == "unplug_depth_0") return &unplug_depth0_;
    if (name == "unplug_depth_1") return &unplug_depth1_;
    if (name == "unplug_camera_0") return &unplug_camera0_;
    if (name == "unplug_camera_1") return &unplug_camera1_;
    if (name == "unplug_wheels") return &unplug_wheels_;
    if (name == "unplug_arm") return &unplug_arm_;
    if (name == "unplug_gripper") return &unplug_gripper_;
    return nullptr;
}

void GazeboSimLinkBridge::publishRosLidarUnplug(uint16_t sensor_id, bool unplugged)
{
    if (shutting_down_.load(std::memory_order_acquire) || !ros_lidar_fault_pub_) return;
    std_msgs::msg::String msg;
    msg.data = std::to_string(sensor_id) + " -1.0 " + (unplugged ? "1" : "0") + " 0.0";
    ros_lidar_fault_pub_->publish(msg);
}

rcl_interfaces::msg::SetParametersResult GazeboSimLinkBridge::onParametersSet(
    const std::vector<rclcpp::Parameter> &params)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : params)
    {
        if (unplugFlagForParam(param.get_name()) && param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
        {
            result.successful = false;
            result.reason     = param.get_name() + " must be a boolean";
            return result;
        }
    }
    for (const auto &param : params)
    {
        const std::string &name = param.get_name();
        std::atomic<bool> *flag = unplugFlagForParam(name);
        if (!flag) continue;
        const bool unplugged = param.as_bool();
        flag->store(unplugged, std::memory_order_release);
        RCLCPP_INFO(get_logger(), "[GazeboSimLinkBridge] sensor %s -> %s",
                    name.c_str(), unplugged ? "UNPLUGGED" : "PLUGGED");
        if (name == "unplug_lidar_0") publishRosLidarUnplug(0u, unplugged);
        else if (name == "unplug_lidar_1") publishRosLidarUnplug(1u, unplugged);
        else if (name == "unplug_gripper" && unplugged && gz_gripper_cmd_pub_.Valid() &&
                 !shutting_down_.load(std::memory_order_acquire))
        {
            gazebo_sim::PluginGripperCmdPacket stop_pkt;
            stop_pkt.kind          = gazebo_sim::kPluginGripperCmdStop;
            stop_pkt.stamp_mono_ns = steadyNowNs();
            gz::msgs::Bytes out;
            out.set_data(gazebo_sim::encodePluginGripperCmd(stop_pkt));
            gz_gripper_cmd_pub_.Publish(out);
        }
    }
    return result;
}

}  // namespace gazebo_sim_bridge
