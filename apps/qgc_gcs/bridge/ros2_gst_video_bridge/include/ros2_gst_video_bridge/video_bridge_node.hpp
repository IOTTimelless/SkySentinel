#pragma once

#include <atomic>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include "ros2_gst_video_bridge/video_encoder.hpp"
#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::video {

// ROS 2 Humble video bridge node:
// - Subscribes to /drone/camera/image_raw (RAW) and /sky_sentinel/perception/annotated_image (ANNOTATED)
// - Subscribes to /sky_sentinel/qgc_bridge/video_source for live runtime source switching
// - Streams UDP RTP H.264 (or MJPEG fallback) to 127.0.0.1:5600 for QGC VideoManager
class VideoBridgeNode : public rclcpp::Node {
public:
    explicit VideoBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~VideoBridgeNode() override;

    ipc::v1::VideoSourceType active_source() const noexcept {
        return active_source_.load();
    }

private:
    void on_raw_image(const sensor_msgs::msg::Image::SharedPtr msg);
    void on_annotated_image(const sensor_msgs::msg::Image::SharedPtr msg);
    void on_source_select(const std_msgs::msg::String::SharedPtr msg);
    void handle_image(const sensor_msgs::msg::Image::SharedPtr& msg);

    std::atomic<ipc::v1::VideoSourceType> active_source_{ipc::v1::VideoSourceType::RAW};
    StreamerConfig base_cfg_{};
    VideoRtpStreamer streamer_;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr annotated_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr source_sub_;
};

}  // namespace skysentinel::video
