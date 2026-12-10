#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"

#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
