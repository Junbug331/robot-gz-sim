#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"

#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>();
    std::shared_ptr<gazebo_sim_bridge::ImuNoiseDelayNode> imu_node;
    if (bridge->embedImuEnabled())
    {
        auto *bridge_raw = bridge.get();
        imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(
            rclcpp::NodeOptions(),
            [bridge_raw](const sensor_msgs::msg::Imu &sample) { bridge_raw->onDirectImu(sample); },
            bridge->simRatePtr());
        auto *imu_raw = imu_node.get();
        bridge->setDirectImuFaultCallback(
            [imu_raw](const std::string &payload) { imu_raw->handleFaultPayload(payload); });
        bridge->setDirectImuClockCallback(
            [imu_raw](int64_t sim_ns) { imu_raw->advanceSimClock(sim_ns); });
    }
    // Depth streams need dedicated callback-group threads; headless/non-depth runs only serve
    // parameter/fault RPCs on ROS 2 and need 2 spin threads instead of 5.
    const std::size_t executor_threads = bridge->enableDepthEnabled() ? 5u : 2u;
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), executor_threads);
    executor.add_node(bridge);
    if (imu_node) executor.add_node(imu_node);
    executor.spin();
    bridge->freezeRunHealth();
    if (imu_node)
    {
        executor.remove_node(imu_node);
        bridge->setDirectImuClockCallback({});
        bridge->setDirectImuFaultCallback({});
        imu_node->clearDirectImuCallback();
        imu_node.reset();
    }
    executor.remove_node(bridge);
    bridge.reset();
    rclcpp::shutdown();
    return 0;
}
