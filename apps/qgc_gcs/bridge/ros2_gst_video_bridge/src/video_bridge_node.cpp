#include "ros2_gst_video_bridge/video_bridge_node.hpp"

namespace skysentinel::video {

namespace {

bool parse_ros_encoding(const std::string& enc, PixelFormat& out) {
    if (enc == "rgb8") {
        out = PixelFormat::RGB8;
        return true;
    }
    if (enc == "bgr8") {
        out = PixelFormat::BGR8;
        return true;
    }
    if (enc == "mono8") {
        out = PixelFormat::MONO8;
        return true;
    }
    return false;
}

}  // namespace

VideoBridgeNode::VideoBridgeNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("ros2_gst_video_bridge", options) {
    this->declare_parameter<std::string>(
        "target_host", std::string(ipc::v1::kDefaultVideoHost));
    this->declare_parameter<int>(
        "target_port", static_cast<int>(ipc::v1::kDefaultVideoRtpPort));
    this->declare_parameter<int>("fps", 15);
    this->declare_parameter<int>("bitrate_bps", 1500000);
    this->declare_parameter<bool>("prefer_h264", true);
    this->declare_parameter<std::string>("initial_source", "RAW");
    this->declare_parameter<std::string>("raw_topic", "/drone/camera/image_raw");
    this->declare_parameter<std::string>(
        "annotated_topic", "/sky_sentinel/perception/annotated_image");

    base_cfg_.target_host = this->get_parameter("target_host").as_string();
    base_cfg_.target_port = static_cast<std::uint16_t>(this->get_parameter("target_port").as_int());
    base_cfg_.fps = this->get_parameter("fps").as_int();
    base_cfg_.bitrate_bps = this->get_parameter("bitrate_bps").as_int();
    base_cfg_.prefer_h264 = this->get_parameter("prefer_h264").as_bool();

    const auto init_src = ipc::v1::parse_video_source(
        this->get_parameter("initial_source").as_string());
    if (init_src.has_value()) {
        active_source_.store(*init_src);
    }

    const auto caps = probe_available_codecs();
    RCLCPP_INFO(
        this->get_logger(),
        "Video codec probe: libx264=%d, mjpeg=%d, rtp=%d -> preferred=%s, target=udp://%s:%u",
        caps.has_libx264 ? 1 : 0,
        caps.has_mjpeg ? 1 : 0,
        caps.has_rtp_muxer ? 1 : 0,
        caps.preferred_codec.c_str(),
        base_cfg_.target_host.c_str(),
        static_cast<unsigned>(base_cfg_.target_port));

    // Pre-open with default 640x480; push_frame auto-reconfigures on real frame dimensions.
    std::string err;
    if (!streamer_.open(base_cfg_, err)) {
        RCLCPP_WARN(
            this->get_logger(),
            "Initial video streamer open deferred (%s); will retry on first frame",
            err.c_str());
    }

    raw_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        this->get_parameter("raw_topic").as_string(),
        rclcpp::SensorDataQoS(),
        std::bind(&VideoBridgeNode::on_raw_image, this, std::placeholders::_1));

    annotated_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        this->get_parameter("annotated_topic").as_string(),
        rclcpp::SensorDataQoS(),
        std::bind(&VideoBridgeNode::on_annotated_image, this, std::placeholders::_1));

    source_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/sky_sentinel/qgc_bridge/video_source",
        rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&VideoBridgeNode::on_source_select, this, std::placeholders::_1));
}

VideoBridgeNode::~VideoBridgeNode() {
    streamer_.close();
}

void VideoBridgeNode::on_raw_image(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (active_source_.load() != ipc::v1::VideoSourceType::RAW) {
        return;
    }
    handle_image(msg);
}

void VideoBridgeNode::on_annotated_image(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (active_source_.load() != ipc::v1::VideoSourceType::ANNOTATED) {
        return;
    }
    handle_image(msg);
}

void VideoBridgeNode::on_source_select(const std_msgs::msg::String::SharedPtr msg) {
    const auto parsed = ipc::v1::parse_video_source(msg->data);
    if (!parsed.has_value()) {
        RCLCPP_WARN(this->get_logger(), "Ignoring invalid video source: '%s'", msg->data.c_str());
        return;
    }
    active_source_.store(*parsed);
    RCLCPP_INFO(this->get_logger(), "Active video source switched to %s", msg->data.c_str());
}

void VideoBridgeNode::handle_image(const sensor_msgs::msg::Image::SharedPtr& msg) {
    PixelFormat fmt{};
    if (!parse_ros_encoding(msg->encoding, fmt)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            5000,
            "Unsupported image encoding '%s' (expected rgb8/bgr8/mono8)",
            msg->encoding.c_str());
        return;
    }

    std::string err;
    if (!streamer_.push_frame(
            msg->data.data(),
            static_cast<int>(msg->width),
            static_cast<int>(msg->height),
            static_cast<int>(msg->step),
            fmt,
            err)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Video encode/push failed: %s",
            err.c_str());
    }
}

}  // namespace skysentinel::video
