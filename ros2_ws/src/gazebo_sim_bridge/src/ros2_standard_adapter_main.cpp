#include "gazebo_sim_bridge/Ros2StandardAdapterNode.h"

#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<gazebo_sim_bridge::Ros2StandardAdapterNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
