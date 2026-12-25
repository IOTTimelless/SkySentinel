#include <csignal>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros2_gst_video_bridge/video_bridge_node.hpp"

int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<skysentinel::video::VideoBridgeNode>();
    rclcpp::spin(node);
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
