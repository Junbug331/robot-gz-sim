#pragma once

// ROS 2 Jazzy + Gazebo Transport <-> ZeroMQ GZS1 bridge node and /gazebo_sim/inject_fault service.
// All ZeroMQ sockets bind strictly to 127.0.0.1 by default on ports 26550..26570 and 26595.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/world_stats.pb.h>
#include <gz/transport/Node.hh>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include <gazebo_sim_policy/CameraDeliveryPolicy.h>
#include <gazebo_sim_policy/ContactMonitorPolicy.h>
#include <gazebo_sim_policy/SimStepProtocol.h>
#include <gazebo_sim_policy/SimRunHealth.h>
#include <gazebo_sim_policy/WallClockPauseTracker.h>
#include <gazebo_sim_policy/WheelCmdTracePolicy.h>

#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_bridge/srv/inject_fault.hpp"

namespace gazebo_sim_bridge
{

inline int64_t mapSimTimeToHostMonoNs(int64_t frame_sim_ns,
                                      int64_t clock_sim_ns,
                                      int64_t clock_mono_ns,
                                      int64_t now_mono_ns,
                                      double sim_rate,
                                      int64_t max_age_ns         = 5000000000LL,
                                      int64_t max_clock_stale_ns = 2000000000LL)
{
    if (frame_sim_ns <= 0 || clock_sim_ns <= 0 || clock_mono_ns <= 0) return now_mono_ns;
    if (now_mono_ns - clock_mono_ns > max_clock_stale_ns) return now_mono_ns;
    const double rate   = std::clamp(std::isfinite(sim_rate) ? sim_rate : 1.0, 0.1, 10.0);
    int64_t      mapped = now_mono_ns;
    if (frame_sim_ns <= clock_sim_ns)
    {
        const double raw_age_ns = static_cast<double>(clock_sim_ns - frame_sim_ns) / rate;
        if (!std::isfinite(raw_age_ns) || raw_age_ns > static_cast<double>(max_age_ns)) return now_mono_ns;
        const int64_t age_mono_ns = std::clamp<int64_t>(std::llround(raw_age_ns), 0LL, max_age_ns);
        mapped                    = clock_mono_ns - age_mono_ns;
    }
    else
    {
        const double raw_lead_ns = static_cast<double>(frame_sim_ns - clock_sim_ns) / rate;
        if (!std::isfinite(raw_lead_ns)) return now_mono_ns;
        mapped = std::min(clock_mono_ns + static_cast<int64_t>(std::llround(raw_lead_ns)), now_mono_ns);
    }
    if (mapped > 0 && mapped <= now_mono_ns && (now_mono_ns - mapped) <= max_age_ns) return mapped;
    return now_mono_ns;
}

class GazeboSimLinkBridge final : public rclcpp::Node
{
public:
    explicit GazeboSimLinkBridge(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~GazeboSimLinkBridge() override;

    rclcpp::CallbackGroup::SharedPtr depthCallbackGroup(uint16_t sensor_id) const
    {
        return sensor_id == 0u ? depth0_cb_group_ : depth1_cb_group_;
    }
    rclcpp::CallbackGroup::SharedPtr imuCallbackGroup() const { return imu_cb_group_; }
    rclcpp::CallbackGroup::SharedPtr cmdCallbackGroup() const { return cmd_cb_group_; }
    rclcpp::CallbackGroup::SharedPtr serviceCallbackGroup() const { return service_cb_group_; }

    bool embedImuEnabled() const noexcept { return embed_imu_; }
    bool enableDepthEnabled() const noexcept { return enable_depth_; }
    bool useSimTimeClockEnabled() const noexcept { return use_sim_time_clock_; }
    const std::atomic<double> *simRatePtr() const noexcept { return &current_sim_rate_; }
    void onDirectImu(const sensor_msgs::msg::Imu &msg);
    void setDirectImuFaultCallback(std::function<void(const std::string &)> cb);
    void setDirectImuClockCallback(std::function<void(int64_t)> cb);
    void freezeRunHealth();

private:
    void *bindSocket(int zmq_type, const std::string &endpoint);
    void  closeZmqSockets();
    void  sendFrame(void *&sock, std::mutex &mtx, const std::vector<uint8_t> &frame);
    void  sendBytes(void *&sock, std::mutex &mtx, const void *data, std::size_t size);

    void onGzWheelState(const gz::msgs::Bytes &msg);
    void onGzArmState(const gz::msgs::Bytes &msg);
    void onGzGripperState(const gz::msgs::Bytes &msg);
    void onGzSweptLidar(uint16_t sensor_id, const gz::msgs::Bytes &msg);
    void onGzContacts(const gz::msgs::StringMsg &msg);
    void onGzWheelCasterContacts(const gz::msgs::StringMsg &msg);
    void onGzPersonTruth(const gz::msgs::StringMsg &msg);
    void onGzGroundTruth(const gz::msgs::StringMsg &msg);
    void onGzClock(const gz::msgs::Clock &msg);
    void onGzWorldStats(const gz::msgs::WorldStatistics &msg);
    void subscribeDepth(const std::string &prefix, bool enable_depth_0, bool enable_depth_1);
    void onGzDepthImage(uint16_t sensor_id, const gz::msgs::Image &msg);
    void onGzCameraImage(uint16_t sensor_id, const gz::msgs::Image &msg);
    void onRosImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void handleImuSample(const sensor_msgs::msg::Imu &msg);
    void runCommandPollLoop();
    void runWheelCmdTraceWriterLoop();
    void pollWheelCommands();
    void pollArmCommands();
    void pollGripperCommands();
    void runClockSyncLoop();
    void handleSimStepRequest(const uint8_t *bytes, std::size_t n);
    void drainPendingCommandsSync(uint32_t timeout_ms);
    gazebo_sim::SimStepReply buildSimStepReply(uint32_t step_seq, gazebo_sim::SimStepStatus status,
                                               uint32_t steps_executed, int64_t sim_time_ns,
                                               uint64_t wall_step_us) const;
    void runCameraControlLoop();
    void runCameraEncodeLoop(uint16_t sensor_id);
    void handleInjectFault(const std::shared_ptr<srv::InjectFault::Request> req,
                           std::shared_ptr<srv::InjectFault::Response> res);
    rcl_interfaces::msg::SetParametersResult onParametersSet(const std::vector<rclcpp::Parameter> &params);
    void publishRosLidarUnplug(uint16_t sensor_id, bool unplugged);
    std::atomic<bool> *unplugFlagForParam(const std::string &name);
    int64_t            mapSimStampToMonoNs(int64_t frame_sim_ns, int64_t now_mono_ns);

    static bool    isValidRosNs(const std::string &ns);
    static bool    isValidGzTopic(const std::string &topic);
    static bool    isAllowedNativeIpcEndpoint(const std::string &endpoint, std::string &path_out, std::string &why);
    static int64_t steadyNowNs();

    void *zmq_ctx_        = nullptr;
    void *wheel_pub_      = nullptr;
    void *wheel_cmd_sub_  = nullptr;
    void *lidar0_pub_     = nullptr;
    void *lidar1_pub_     = nullptr;
    void *lidar0_ipc_pub_ = nullptr;
    void *lidar1_ipc_pub_ = nullptr;
    std::string lidar0_ipc_path_;
    std::string lidar1_ipc_path_;
    void *imu_pub_       = nullptr;
    void *arm_pub_         = nullptr;
    void *arm_cmd_sub_     = nullptr;
    void *gripper_pub_     = nullptr;
    void *gripper_cmd_sub_ = nullptr;
    void *gt_pub_          = nullptr;
    void *clock_pub_       = nullptr;
    void *clock_sync_rep_  = nullptr;
    void *cmd_wake_rx_     = nullptr;
    void *cmd_wake_tx_     = nullptr;
    void *depth0_pub_      = nullptr;
    void *depth1_pub_      = nullptr;
    void *camera_rep_      = nullptr;
    void *camera0_pub_     = nullptr;
    void *camera1_pub_     = nullptr;

    std::mutex wheel_pub_mtx_;
    std::mutex lidar0_pub_mtx_;
    std::mutex lidar1_pub_mtx_;
    std::mutex imu_pub_mtx_;
    std::mutex arm_pub_mtx_;
    std::mutex gripper_pub_mtx_;
    std::mutex gt_pub_mtx_;
    std::mutex gt_build_mtx_;
    std::mutex contacts_mtx_;
    std::mutex wc_contacts_mtx_;
    std::mutex lidar_bias_mtx_;
    std::mutex people_truth_mtx_;
    std::mutex clock_pub_mtx_;
    std::mutex direct_imu_fault_mtx_;
    std::mutex direct_imu_clock_mtx_;
    std::mutex depth0_pub_mtx_;
    std::mutex depth1_pub_mtx_;
    std::mutex camera0_pub_mtx_;
    std::mutex camera1_pub_mtx_;
    std::mutex camera_ctrl_mtx_;
    std::mutex depth_timing_pub_mtx_;

    // Preallocated per-channel send/decode buffers guarded by their matching channel mutexes.
    std::vector<uint8_t>               wheel_send_buf_;
    std::vector<uint8_t>               arm_send_buf_;
    std::vector<uint8_t>               gripper_send_buf_;
    std::vector<uint8_t>               imu_send_buf_;
    std::vector<uint8_t>               clock_send_buf_;
    std::array<std::vector<uint8_t>, 2> lidar_send_buf_;
    std::array<LidarScanPayload, 2>    lidar_payload_scratch_;
    std::array<std::vector<uint8_t>, 2> depth_send_buf_;
    std::array<std::vector<uint8_t>, 2> camera_send_buf_;
    std::string                         gt_contacts_suffix_scratch_;
    std::string                         gt_wc_suffix_scratch_;
    std::string                         gt_extra_suffix_scratch_;
    std::string                         gt_merged_scratch_;
    std::vector<gazebo_sim::ParsedPersonTruth> gt_people_scratch_;

    struct CameraStreamConfig
    {
        int32_t     device_id         = -1;
        uint16_t    sensor_id         = 0;
        uint32_t    width_px          = 640;
        uint32_t    height_px         = 360;
        double      rate_hz           = 30.0;
        std::string frame_endpoint;
        int32_t     exposure_auto              = 3;    // V4L2_EXPOSURE_APERTURE_PRIORITY
        int32_t     exposure_absolute          = 157;  // 15.7 ms (100 us units)
        int32_t     nominal_exposure_absolute  = 157;  // manual exposure yielding gain=1.0
    };
    std::vector<CameraStreamConfig> camera_streams_;
    int                             camera_jpeg_quality_ = 80;

    WheelStateForwarder wheel_forwarder_;

    std::atomic<uint32_t> lidar0_seq_{0};
    std::atomic<uint32_t> lidar1_seq_{0};
    std::atomic<uint32_t> imu_seq_{0};
    std::atomic<uint32_t> arm_seq_{0};
    std::atomic<uint32_t> gripper_seq_{0};
    std::atomic<uint32_t> clock_seq_{0};
    std::atomic<uint32_t> depth0_seq_{0};
    std::atomic<uint32_t> depth1_seq_{0};
    std::atomic<uint32_t> camera0_seq_{0};
    std::atomic<uint32_t> camera1_seq_{0};
    std::atomic<uint32_t> camera_rep_seq_{0};

    std::atomic<bool> shutting_down_{false};
    std::atomic<bool> unplug_imu_{false};
    std::atomic<bool> unplug_lidar0_{false};
    std::atomic<bool> unplug_lidar1_{false};
    std::atomic<bool> unplug_depth0_{false};
    std::atomic<bool> unplug_depth1_{false};
    std::atomic<bool> unplug_camera0_{false};
    std::atomic<bool> unplug_camera1_{false};
    std::atomic<bool> unplug_wheels_{false};
    std::atomic<bool> unplug_arm_{false};
    std::atomic<bool> unplug_gripper_{false};
    std::atomic<bool> cmd_poll_stop_{false};
    std::thread       cmd_poll_thread_;
    int32_t           sim_slot_{0};
    bool              wheel_cmd_trace_enabled_{false};
    std::string       wheel_cmd_trace_path_;
    uint64_t          wheel_cmd_recv_seq_{0u};
    std::mutex        wheel_cmd_trace_mtx_;
    std::condition_variable wheel_cmd_trace_cv_;
    gazebo_sim::WheelCmdTraceRing wheel_cmd_trace_ring_;
    std::atomic<bool> wheel_cmd_trace_stop_{false};
    std::thread       wheel_cmd_trace_thread_;
    std::vector<gazebo_sim::WheelCmdTraceRecord> wheel_cmd_trace_batch_;
    std::atomic<bool> clock_sync_stop_{false};
    std::thread       clock_sync_thread_;
    std::atomic<bool> camera_ctrl_stop_{false};
    std::thread       camera_ctrl_thread_;
    struct CameraMailbox
    {
        std::mutex                      mtx;
        std::condition_variable         cv;
        bool                            has_frame    = false;
        int64_t                         recv_mono_ns = 0;
        std::atomic<uint64_t>           frame_gen{0u};
        std::array<gz::msgs::Image, 3>  slots;
        std::size_t                     write_idx    = 0u;
        std::size_t                     ready_idx    = 1u;
        std::size_t                     read_idx     = 2u;
    };
    std::array<CameraMailbox, 2> camera_mailboxes_;
    std::array<int64_t, 2>       last_cam_sim_ns_{0, 0};
    std::array<int64_t, 2>       last_cam_stamp_ns_{0, 0};
    std::array<int64_t, 2>       camera_delivery_latency_ns_{0, 0};
    std::array<gazebo_sim::CameraDeliveryPolicy, 2> camera_delivery_policy_;
    std::atomic<bool>            camera_encode_stop_{false};
    std::array<std::thread, 2>   camera_encode_threads_;

    bool              embed_imu_{false};
    bool              enable_depth_{false};
    bool              use_sim_time_clock_{false};
    bool              lockstep_enabled_{false};
    bool              wait_for_unpause_{false};
    std::atomic<bool> world_paused_{false};
    double            lidar_nominal_period_s_{0.10};
    std::mutex        health_mtx_;
    gazebo_sim::SimRunHealthTracker run_health_;
    std::string       world_name_;
    int64_t           step_dt_ns_{1000000LL};
    bool              expect_lidar0_{true};
    bool              expect_lidar1_{false};
    bool              expect_camera0_{false};
    bool              expect_camera1_{false};
    std::atomic<bool> clock_pub_enabled_{false};
    std::atomic<bool> has_any_lidar_bias_{false};
    std::atomic<bool> has_any_people_truth_{false};
    std::atomic<bool> wheel_first_frame_ready_{false};
    std::atomic<bool> lidar0_first_frame_ready_{false};
    std::atomic<bool> lidar1_first_frame_ready_{false};
    std::atomic<bool> camera0_first_frame_ready_{false};
    std::atomic<bool> camera1_first_frame_ready_{false};
    std::atomic<bool> sim_ready_latched_{false};
    gazebo_sim::WallClockPauseTracker wall_pause_tracker_{0.10};
    bool              isSimReady(int64_t gt_sim_ns) const noexcept;

    uint32_t             default_watchdog_ms_          = 400u;
    int64_t              last_forwarded_stamp_mono_ns_ = 0;
    int64_t                       sim_clock_period_ns_          = 10000000LL;
    int64_t                       last_sim_clock_sim_ns_        = -1;
    int64_t                       last_gz_clock_rx_sim_ns_      = -1;
    std::atomic<int64_t>          last_clock_advance_mono_ns_{0};
    std::atomic<int64_t>          latest_sim_ns_{0};
    std::mutex                    sim_clock_step_mtx_;
    std::condition_variable       sim_clock_step_cv_;
    std::mutex                    cmd_drain_mtx_;
    std::condition_variable       cmd_drain_cv_;
    uint64_t                      cmd_drain_req_seq_{0u};
    uint64_t                      cmd_drain_done_seq_{0u};
    std::function<void(int64_t)>  direct_imu_clock_cb_;
    int64_t                       anchor_clock_sim_ns_          = 0;
    int64_t                       anchor_clock_mono_ns_         = 0;
    std::atomic<bool>             has_sim_clock_offset_{false};
    std::mutex                    sim_rate_mtx_;
    gazebo_sim::SimRateEstimator  sim_rate_estimator_;
    std::atomic<double>           current_sim_rate_{1.0};
    int64_t                       cached_contacts_sim_ns_{0};
    uint64_t                      cached_contacts_hb_seq_{0u};
    int64_t                       cached_contacts_hb_sim_ns_{0};
    std::string                   cached_contacts_gt_suffix_;
    int64_t                       cached_wc_contacts_sim_ns_{0};
    uint64_t                      cached_wc_contacts_hb_seq_{0u};
    int64_t                       cached_wc_contacts_hb_sim_ns_{0};
    std::string                   cached_wc_contacts_gt_suffix_{gazebo_sim::emptyWheelCasterContactsGtSuffix()};
    std::array<bool, 2>           has_lidar_range_bias_{false, false};
    std::array<double, 2>         cached_lidar_range_bias_m_{0.0, 0.0};
    std::array<int64_t, 2>        cached_lidar_bias_sim_ns_{0, 0};
    std::map<std::string, gazebo_sim::ParsedPersonTruth> cached_people_truth_;
    bool                          imu_uses_sim_time_stamp_  = false;
    bool                          imu_rate_scaled_upstream_ = false;
    int64_t                       last_imu_sim_ns_          = 0;
    int64_t                         last_imu_mono_ns_ = 0;
    gazebo_sim::RefGravityLockState imu_ref_gravity_state_{};

    gz::transport::Node::Publisher gz_wheel_cmd_pub_;
    gz::transport::Node::Publisher gz_arm_cmd_pub_;
    gz::transport::Node::Publisher gz_gripper_cmd_pub_;
    gz::transport::Node::Publisher gz_wheel_fault_pub_;
    gz::transport::Node::Publisher gz_lidar_fault_pub_;

    gz::transport::Node::Publisher depth_timing_pub_;
    bool                           require_depth_stamp_ = false;
    struct DepthIntrinsicsCache
    {
        bool     valid  = false;
        uint32_t width  = 0u;
        uint32_t height = 0u;
        double   fx     = 0.0;
        double   fy     = 0.0;
        double   cx     = 0.0;
        double   cy     = 0.0;
    };
    std::mutex                                                      depth_info_mtx_[2];
    DepthIntrinsicsCache                                            depth_info_[2];
    std::atomic<int64_t>                                            last_depth_err_ns_[2]{{0}, {0}};
    rclcpp::CallbackGroup::SharedPtr                                depth0_cb_group_;
    rclcpp::CallbackGroup::SharedPtr                                depth1_cb_group_;
    rclcpp::CallbackGroup::SharedPtr                                imu_cb_group_;
    rclcpp::CallbackGroup::SharedPtr                                cmd_cb_group_;
    rclcpp::CallbackGroup::SharedPtr                                service_cb_group_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr   depth_info_sub_[2];
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr        depth_sub_[2];
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr   imu_sub_;
    std::function<void(const std::string &)>                 direct_imu_fault_cb_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr      imu_fault_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr      ros_lidar_fault_pub_;
    rclcpp::Service<srv::InjectFault>::SharedPtr             fault_srv_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    std::optional<gz::transport::Node>                       gz_node_;
};

}  // namespace gazebo_sim_bridge
