#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"

#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>();
    // Five dedicated threads match the five mutually-exclusive callback groups
    // (front depth, rear depth, IMU, command poll timer, fault service).
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 5u);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
