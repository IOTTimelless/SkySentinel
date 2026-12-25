#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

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

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/Toolbox.hpp"

namespace sky_sentinel_gcs::communication {

class ROS2Bridge : public rclcpp::Node, public IRosTransport {
 public:
  explicit ROS2Bridge(core::Toolbox& toolbox);

  bool rosAvailable() const override { return rclcpp::ok(); }
  std::map<std::string, bool> serviceReadiness() const override;
  std::size_t countPublishers(const std::string& topic) const override;
  std::vector<std::string> publisherNodeNames(const std::string& topic) const override;
  bool isServiceReady(const std::string& service_key) const override;

  MotionCommandResponse callMotionCommand(const MotionCommandRequest& req, double timeout_s = 8.0) override;
  void callMotionCommandAsync(const MotionCommandRequest& req) override;
  ExecutePathResponse callExecutePath(const ExecutePathRequest& req, double timeout_s = 8.0) override;
  PlanRouteResponse callPlanRoute(const PlanRouteRequest& req, double timeout_s = 8.0) override;
  ExplorationCommandResponse callExplorationCommand(const ExplorationCommandRequest& req, double timeout_s = 4.0) override;
  TriggerMissionResponse callTriggerMission(const TriggerMissionRequest& req, double timeout_s = 8.0) override;

 private:
  void onMotionStatus(const sky_sentinel_msgs::msg::MotionStatus::SharedPtr msg);
  void onMapSlice(const sky_sentinel_msgs::msg::NavigationMapSlice::SharedPtr msg);
  void onMapLayers(const std_msgs::msg::String::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void onMissionSummary(const sky_sentinel_msgs::msg::MissionSummary::SharedPtr msg);
  void onMissionState(const std_msgs::msg::String::SharedPtr msg);
  void onExplorationStatus(const std_msgs::msg::String::SharedPtr msg);
  void onPerceptionResult(const sky_sentinel_msgs::msg::PerceptionResult::SharedPtr msg);
  void onMapHandover(const std_msgs::msg::String::SharedPtr msg);
  void onClock(const rosgraph_msgs::msg::Clock::SharedPtr msg);
  void onTfProbeTimer();

  static geometry_msgs::msg::Pose toRosPose(const WaypointPose& wp);

  core::Toolbox& toolbox_;

  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::TimerBase::SharedPtr tf_probe_timer_;

  std::mutex cloud_throttle_mutex_;
  std::chrono::steady_clock::time_point last_cloud_time_{};

  // 14 subscriptions
  rclcpp::Subscription<sky_sentinel_msgs::msg::MotionStatus>::SharedPtr sub_motion_;
  rclcpp::Subscription<sky_sentinel_msgs::msg::NavigationMapSlice>::SharedPtr sub_map_slice_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_map_layers_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sky_sentinel_msgs::msg::MissionSummary>::SharedPtr sub_mission_summary_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mission_state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_exploration_;
  rclcpp::Subscription<sky_sentinel_msgs::msg::PerceptionResult>::SharedPtr sub_perception_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_map_handover_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_clock_;

  // 6 service clients
  rclcpp::Client<sky_sentinel_msgs::srv::MotionCommand>::SharedPtr client_motion_cmd_;
  rclcpp::Client<sky_sentinel_msgs::srv::ExecutePath>::SharedPtr client_execute_path_;
  rclcpp::Client<sky_sentinel_msgs::srv::TriggerMission>::SharedPtr client_mission_trigger_;
  rclcpp::Client<sky_sentinel_msgs::srv::PlanRoute>::SharedPtr client_plan_route_;
  rclcpp::Client<sky_sentinel_msgs::srv::ExplorationCommand>::SharedPtr client_explore_cmd_;
  rclcpp::Client<sky_sentinel_msgs::srv::InspectDevice>::SharedPtr client_inspect_device_;
};

}  // namespace sky_sentinel_gcs::communication
