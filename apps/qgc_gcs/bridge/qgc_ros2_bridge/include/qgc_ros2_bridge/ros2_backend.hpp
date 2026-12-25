#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <sky_sentinel_msgs/msg/mission_summary.hpp>
#include <sky_sentinel_msgs/msg/motion_status.hpp>
#include <sky_sentinel_msgs/msg/navigation_map_slice.hpp>
#include <sky_sentinel_msgs/msg/perception_result.hpp>
#include <sky_sentinel_msgs/srv/execute_path.hpp>
#include <sky_sentinel_msgs/srv/exploration_command.hpp>
#include <sky_sentinel_msgs/srv/inspect_device.hpp>
#include <sky_sentinel_msgs/srv/motion_command.hpp>
#include <sky_sentinel_msgs/srv/plan_route.hpp>
#include <sky_sentinel_msgs/srv/trigger_mission.hpp>

#include "qgc_ros2_bridge/rpc_dispatcher.hpp"
#include "qgc_ros2_bridge/safety_gate.hpp"

namespace skysentinel::bridge {

// ROS 2 Humble bridge node implementing IBridgeBackend.
// Strictly follows SkySentinel control invariants:
// - NEVER publishes to /fmu/in/* or /planning/pos_cmd
// - NEVER calls Gazebo /set_entity_state
// - Does NOT subscribe to /sky_sentinel/gt/* unless explicitly opted in via eval.set_gt_overlay
class Ros2BridgeBackend : public rclcpp::Node, public IBridgeBackend {
public:
    using BroadcastFn = std::function<void(const std::string& ndjson_line)>;

    Ros2BridgeBackend(
        SafetyGate& safety_gate,
        BroadcastFn broadcast_fn,
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    ~Ros2BridgeBackend() override = default;

    double current_ros_sim_sec() const override;

    ipc::v1::MotionCommandResponse call_motion_command(
        const ipc::v1::MotionCommandRequest& req) override;
    ipc::v1::ExecutePathResponse call_execute_path(
        const ipc::v1::ExecutePathRequest& req) override;
    ipc::v1::TriggerMissionResponse call_trigger_mission(
        const ipc::v1::TriggerMissionRequest& req) override;
    ipc::v1::PlanRouteResponse call_plan_route(
        const ipc::v1::PlanRouteRequest& req) override;
    ipc::v1::ExplorationCommandResponse call_exploration_command(
        const ipc::v1::ExplorationCommandRequest& req) override;
    ipc::v1::InspectDeviceResponse call_inspect_device(
        const ipc::v1::InspectDeviceRequest& req) override;
    ipc::v1::SaveSnapshotResponse call_save_snapshot(
        const ipc::v1::SaveSnapshotRequest& req) override;

    ipc::v1::VideoSetSourceResponse set_video_source(
        const ipc::v1::VideoSetSourceRequest& req) override;
    ipc::v1::VideoSourceType active_video_source() const override;
    std::string video_stream_uri() const override;
    std::string video_codec() const override;

    ipc::v1::EvalSetGtOverlayResponse set_gt_overlay(bool enabled) override;
    bool gt_overlay_enabled() const override;

private:
    void on_motion_status(const sky_sentinel_msgs::msg::MotionStatus::SharedPtr msg);
    void on_map_slice(const sky_sentinel_msgs::msg::NavigationMapSlice::SharedPtr msg);
    void on_mission_summary(const sky_sentinel_msgs::msg::MissionSummary::SharedPtr msg);
    void on_exploration_status(const std_msgs::msg::String::SharedPtr msg);
    void on_map_handover(const std_msgs::msg::String::SharedPtr msg);
    void on_perception_result(const sky_sentinel_msgs::msg::PerceptionResult::SharedPtr msg);
    void on_gt_odom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void on_health_timer();

    void emit_notification(std::string_view method, const nlohmann::json& params);

    SafetyGate& gate_;
    BroadcastFn broadcast_;

    std::chrono::milliseconds service_wait_timeout_{1000};
    std::chrono::milliseconds service_call_timeout_{5000};

    rclcpp::Clock::SharedPtr clock_;
    rclcpp::CallbackGroup::SharedPtr sub_cb_group_;
    rclcpp::CallbackGroup::SharedPtr client_cb_group_;

    // Subscriptions
    rclcpp::Subscription<sky_sentinel_msgs::msg::MotionStatus>::SharedPtr motion_status_sub_;
    rclcpp::Subscription<sky_sentinel_msgs::msg::NavigationMapSlice>::SharedPtr map_slice_sub_;
    rclcpp::Subscription<sky_sentinel_msgs::msg::MissionSummary>::SharedPtr mission_summary_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr exploration_status_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_handover_sub_;
    rclcpp::Subscription<sky_sentinel_msgs::msg::PerceptionResult>::SharedPtr perception_result_sub_;

    // On-demand evaluation-only GT subscription (nullptr by default!)
    mutable std::mutex gt_mutex_;
    bool gt_overlay_enabled_ = false;
    std::int64_t last_gt_emit_mono_ms_ = 0;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_sub_;

    // Video bridge source control publisher (non-flight local media switch)
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr video_source_pub_;
    mutable std::mutex video_mutex_;
    ipc::v1::VideoSourceType active_video_source_ = ipc::v1::VideoSourceType::RAW;
    std::string video_stream_uri_ = "udp://127.0.0.1:5600";
    std::string video_codec_ = "H264_RTP";

    // Service clients
    rclcpp::Client<sky_sentinel_msgs::srv::MotionCommand>::SharedPtr motion_cmd_client_;
    rclcpp::Client<sky_sentinel_msgs::srv::ExecutePath>::SharedPtr execute_path_client_;
    rclcpp::Client<sky_sentinel_msgs::srv::TriggerMission>::SharedPtr mission_trigger_client_;
    rclcpp::Client<sky_sentinel_msgs::srv::PlanRoute>::SharedPtr plan_route_client_;
    rclcpp::Client<sky_sentinel_msgs::srv::ExplorationCommand>::SharedPtr exploration_cmd_client_;
    rclcpp::Client<sky_sentinel_msgs::srv::InspectDevice>::SharedPtr inspect_device_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_snapshot_client_;

    rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace skysentinel::bridge
