#include "pedestrian_fusion_node.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PedestrianFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}