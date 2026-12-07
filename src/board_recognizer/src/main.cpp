#include "recognizer_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>


int main(int argc, char*argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<board_recognizer::DetectorNode>(rclcpp::NodeOptions{});
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
