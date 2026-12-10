#pragma once

// ROS 2 Jazzy + Gazebo Transport <-> ZeroMQ GZS1 bridge node and /gazebo_sim/inject_fault service.
// All ZeroMQ sockets bind strictly to 127.0.0.1 by default on ports 26550..26570 and 26595.

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_bridge/srv/inject_fault.hpp"

namespace gazebo_sim_bridge
{

class GazeboSimLinkBridge final : public rclcpp::Node
{
public:
    explicit GazeboSimLinkBridge(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~GazeboSimLinkBridge() override;

private:
    void *bindSocket(int zmq_type, const std::string &endpoint);
    void  sendFrame(void *sock, std::mutex &mtx, const std::vector<uint8_t> &frame);
    void  sendBytes(void *sock, std::mutex &mtx, const void *data, std::size_t size);

    void onGzWheelState(const gz::msgs::Bytes &msg);
    void onGzArmState(const gz::msgs::Bytes &msg);
    void onGzSweptLidar(uint16_t sensor_id, const gz::msgs::Bytes &msg);
    void onGzGroundTruth(const gz::msgs::StringMsg &msg);
    void onGzClock(const gz::msgs::Clock &msg);
    void onGzDepthImage(uint16_t sensor_id, const gz::msgs::Image &msg);
    void onRosImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void pollWheelCommands();
    void pollArmCommands();
    void runClockSyncLoop();
    void handleInjectFault(const std::shared_ptr<srv::InjectFault::Request> req,
                           std::shared_ptr<srv::InjectFault::Response> res);

    static int64_t steadyNowNs();

    void *zmq_ctx_       = nullptr;
    void *wheel_pub_     = nullptr;
    void *wheel_cmd_sub_ = nullptr;
    void *lidar0_pub_    = nullptr;
    void *lidar1_pub_    = nullptr;
    void *imu_pub_       = nullptr;
    void *arm_pub_       = nullptr;
    void *arm_cmd_sub_   = nullptr;
    void *gt_pub_          = nullptr;
    void *clock_pub_       = nullptr;
    void *clock_sync_rep_  = nullptr;
    void *depth0_pub_      = nullptr;
    void *depth1_pub_      = nullptr;

    std::mutex wheel_pub_mtx_;
    std::mutex lidar0_pub_mtx_;
    std::mutex lidar1_pub_mtx_;
    std::mutex imu_pub_mtx_;
    std::mutex arm_pub_mtx_;
    std::mutex gt_pub_mtx_;
    std::mutex clock_pub_mtx_;
    std::mutex depth0_pub_mtx_;
    std::mutex depth1_pub_mtx_;

    WheelStateForwarder wheel_forwarder_;

    std::atomic<uint32_t> lidar0_seq_{0};
    std::atomic<uint32_t> lidar1_seq_{0};
    std::atomic<uint32_t> imu_seq_{0};
    std::atomic<uint32_t> arm_seq_{0};
    std::atomic<uint32_t> clock_seq_{0};
    std::atomic<uint32_t> depth0_seq_{0};
    std::atomic<uint32_t> depth1_seq_{0};

    std::atomic<bool> clock_sync_stop_{false};
    std::thread       clock_sync_thread_;

    uint32_t default_watchdog_ms_          = 400u;
    int64_t  last_forwarded_stamp_mono_ns_ = 0;
    int64_t  sim_clock_period_ns_          = 10000000LL;
    int64_t  last_sim_clock_sim_ns_        = -1;

    gz::transport::Node            gz_node_;
    gz::transport::Node::Publisher gz_wheel_cmd_pub_;
    gz::transport::Node::Publisher gz_arm_cmd_pub_;
    gz::transport::Node::Publisher gz_wheel_fault_pub_;
    gz::transport::Node::Publisher gz_lidar_fault_pub_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr    imu_fault_pub_;
    rclcpp::Service<srv::InjectFault>::SharedPtr           fault_srv_;
    rclcpp::TimerBase::SharedPtr                           cmd_poll_timer_;
};

}  // namespace gazebo_sim_bridge
