#include "sky_sentinel_gcs/communication/ROS2Bridge.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <future>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>

#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"
#include "sky_sentinel_gcs/mission/MissionManager.hpp"

namespace sky_sentinel_gcs::communication {

namespace {

double stampToSec(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

std::string toLower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

nlohmann::json safeParseJson(const std::string& raw) {
  try {
    return nlohmann::json::parse(raw);
  } catch (const nlohmann::json::parse_error&) {
    return nlohmann::json{{"raw", raw}};
  }
}

double round3(double v) {
  return std::round(v * 1000.0) / 1000.0;
}

}  // namespace

ROS2Bridge::ROS2Bridge(core::Toolbox& toolbox)
    : rclcpp::Node("sky_sentinel_gcs_core"), toolbox_(toolbox) {
  sub_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  client_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  timer_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = sub_group_;

  auto sensor_qos = rclcpp::SensorDataQoS();
  auto layers_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

  // 14 topic subscriptions matching gateway.py
  sub_motion_ = this->create_subscription<sky_sentinel_msgs::msg::MotionStatus>(
      "/sky_sentinel/motion/status", 10,
      [this](const sky_sentinel_msgs::msg::MotionStatus::SharedPtr msg) { onMotionStatus(msg); },
      sub_opts);

  sub_map_slice_ = this->create_subscription<sky_sentinel_msgs::msg::NavigationMapSlice>(
      "/sky_sentinel/navigation/map_slice", 1,
      [this](const sky_sentinel_msgs::msg::NavigationMapSlice::SharedPtr msg) { onMapSlice(msg); },
      sub_opts);

  sub_map_layers_ = this->create_subscription<std_msgs::msg::String>(
      "/sky_sentinel/navigation/map_layers", layers_qos,
      [this](const std_msgs::msg::String::SharedPtr msg) { onMapLayers(msg); },
      sub_opts);

  sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/Odometry", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); },
      sub_opts);

  sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/cloud_registered", sensor_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { onPointCloud(msg); },
      sub_opts);

  sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/drone/camera/image_raw", sensor_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) { onImage(msg); },
      sub_opts);

  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/drone/camera/camera_info", sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { onCameraInfo(msg); },
      sub_opts);

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/drone/imu/data", sensor_qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onImu(msg); },
      sub_opts);

  sub_mission_summary_ = this->create_subscription<sky_sentinel_msgs::msg::MissionSummary>(
      "/sky_sentinel/mission/summary", 10,
      [this](const sky_sentinel_msgs::msg::MissionSummary::SharedPtr msg) { onMissionSummary(msg); },
      sub_opts);

  sub_mission_state_ = this->create_subscription<std_msgs::msg::String>(
      "/sky_sentinel/mission/state", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onMissionState(msg); },
      sub_opts);

  sub_exploration_ = this->create_subscription<std_msgs::msg::String>(
      "/sky_sentinel/mode_a/status", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onExplorationStatus(msg); },
      sub_opts);

  sub_perception_ = this->create_subscription<sky_sentinel_msgs::msg::PerceptionResult>(
      "/sky_sentinel/perception/result", 10,
      [this](const sky_sentinel_msgs::msg::PerceptionResult::SharedPtr msg) { onPerceptionResult(msg); },
      sub_opts);

  sub_map_handover_ = this->create_subscription<std_msgs::msg::String>(
      "/sky_sentinel/navigation/map_handover", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onMapHandover(msg); },
      sub_opts);

  sub_clock_ = this->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", sensor_qos,
      [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) { onClock(msg); },
      sub_opts);

  // 6 service clients on Reentrant callback group
  client_motion_cmd_ = this->create_client<sky_sentinel_msgs::srv::MotionCommand>(
      "/sky_sentinel/motion/command", rmw_qos_profile_services_default, client_group_);
  client_execute_path_ = this->create_client<sky_sentinel_msgs::srv::ExecutePath>(
      "/sky_sentinel/motion/execute_path", rmw_qos_profile_services_default, client_group_);
  client_mission_trigger_ = this->create_client<sky_sentinel_msgs::srv::TriggerMission>(
      "/sky_sentinel/mission/trigger", rmw_qos_profile_services_default, client_group_);
  client_plan_route_ = this->create_client<sky_sentinel_msgs::srv::PlanRoute>(
      "/sky_sentinel/navigation/plan_route", rmw_qos_profile_services_default, client_group_);
  client_explore_cmd_ = this->create_client<sky_sentinel_msgs::srv::ExplorationCommand>(
      "/sky_sentinel/mode_a/command", rmw_qos_profile_services_default, client_group_);
  client_inspect_device_ = this->create_client<sky_sentinel_msgs::srv::InspectDevice>(
      "/sky_sentinel/perception/inspect_device", rmw_qos_profile_services_default, client_group_);

  tf_probe_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      [this]() { onTfProbeTimer(); },
      timer_group_);
}

geometry_msgs::msg::Pose ROS2Bridge::toRosPose(const WaypointPose& wp) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = wp.x;
  pose.position.y = wp.y;
  pose.position.z = wp.z;
  pose.orientation.z = std::sin(wp.yaw * 0.5);
  pose.orientation.w = std::cos(wp.yaw * 0.5);
  return pose;
}

std::map<std::string, bool> ROS2Bridge::serviceReadiness() const {
  return {
      {"motion_command", client_motion_cmd_->service_is_ready()},
      {"execute_path", client_execute_path_->service_is_ready()},
      {"plan_route", client_plan_route_->service_is_ready()},
      {"mission_trigger", client_mission_trigger_->service_is_ready()},
      {"exploration_command", client_explore_cmd_->service_is_ready()},
      {"inspect_device", client_inspect_device_->service_is_ready()},
  };
}

bool ROS2Bridge::isServiceReady(const std::string& service_key) const {
  const auto m = serviceReadiness();
  const auto it = m.find(service_key);
  return it != m.end() && it->second;
}

std::size_t ROS2Bridge::countPublishers(const std::string& topic) const {
  return this->count_publishers(topic);
}

std::vector<std::string> ROS2Bridge::publisherNodeNames(const std::string& topic) const {
  std::vector<std::string> names;
  for (const auto& info : this->get_publishers_info_by_topic(topic)) {
    names.push_back(info.node_name());
  }
  return names;
}

MotionCommandResponse ROS2Bridge::callMotionCommand(const MotionCommandRequest& req, double timeout_s) {
  MotionCommandResponse out;
  if (!client_motion_cmd_->wait_for_service(std::chrono::seconds(1))) {
    out.error = "service_unavailable";
    return out;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::MotionCommand::Request>();
  ros_req->command = req.command;
  ros_req->target_z_world = req.target_z_world;
  ros_req->reason = req.reason;

  auto future = client_motion_cmd_->async_send_request(ros_req);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    out.error = "service_timeout";
    return out;
  }
  const auto resp = future.get();
  out.ok = true;
  out.accepted = resp->accepted;
  out.motion_state = resp->motion_state;
  out.message = resp->message;
  return out;
}

void ROS2Bridge::callMotionCommandAsync(const MotionCommandRequest& req) {
  if (!client_motion_cmd_->service_is_ready()) {
    return;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::MotionCommand::Request>();
  ros_req->command = req.command;
  ros_req->target_z_world = req.target_z_world;
  ros_req->reason = req.reason;
  client_motion_cmd_->async_send_request(ros_req);
}

ExecutePathResponse ROS2Bridge::callExecutePath(const ExecutePathRequest& req, double timeout_s) {
  ExecutePathResponse out;
  if (!client_execute_path_->wait_for_service(std::chrono::seconds(1))) {
    out.error = "service_unavailable";
    return out;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::ExecutePath::Request>();
  ros_req->goal_id = req.goal_id;
  ros_req->path_revision = req.path_revision;
  ros_req->frame_id = req.frame_id;
  ros_req->waypoints.reserve(req.waypoints.size());
  for (const auto& wp : req.waypoints) {
    ros_req->waypoints.push_back(toRosPose(wp));
  }
  ros_req->max_speed_mps = req.max_speed_mps;
  ros_req->yaw_rate_radps = req.yaw_rate_radps;
  ros_req->position_tolerance_m = req.position_tolerance_m;
  ros_req->yaw_tolerance_rad = req.yaw_tolerance_rad;
  ros_req->settle_time_s = req.settle_time_s;
  ros_req->timeout_s = req.timeout_s;

  auto future = client_execute_path_->async_send_request(ros_req);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    out.error = "service_timeout";
    return out;
  }
  const auto resp = future.get();
  out.ok = true;
  out.accepted = resp->accepted;
  out.active_revision = resp->active_revision;
  out.message = resp->message;
  return out;
}

PlanRouteResponse ROS2Bridge::callPlanRoute(const PlanRouteRequest& req, double timeout_s) {
  PlanRouteResponse out;
  if (!client_plan_route_->wait_for_service(std::chrono::seconds(2))) {
    out.error = "service_unavailable";
    return out;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::PlanRoute::Request>();
  ros_req->goal_id = req.goal_id;
  ros_req->frame_id = req.frame_id;
  ros_req->map_version = req.map_version;
  ros_req->start = toRosPose(req.start);
  ros_req->goal = toRosPose(req.goal);

  auto future = client_plan_route_->async_send_request(ros_req);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    out.error = "service_timeout";
    return out;
  }
  const auto resp = future.get();
  out.ok = true;
  out.feasible = resp->feasible;
  out.path_revision = resp->path_revision;
  out.message = resp->message;
  out.map_version = resp->map_version;
  out.min_clearance_m = resp->min_clearance_m;
  out.length_m = resp->length_m;
  out.waypoints.reserve(resp->waypoints.size());
  for (const auto& pose : resp->waypoints) {
    const double qz = pose.orientation.z;
    const double qw = pose.orientation.w;
    const double yaw = std::atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz);
    out.waypoints.push_back(WaypointPose{pose.position.x, pose.position.y, pose.position.z, yaw});
  }
  return out;
}

ExplorationCommandResponse ROS2Bridge::callExplorationCommand(const ExplorationCommandRequest& req,
                                                              double timeout_s) {
  ExplorationCommandResponse out;
  if (!client_explore_cmd_->wait_for_service(std::chrono::seconds(1))) {
    out.error = "service_unavailable";
    return out;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::ExplorationCommand::Request>();
  ros_req->command = req.command;

  auto future = client_explore_cmd_->async_send_request(ros_req);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    out.error = "service_timeout";
    return out;
  }
  const auto resp = future.get();
  out.ok = true;
  out.accepted = resp->accepted;
  out.state = resp->state;
  out.message = resp->message;
  return out;
}

TriggerMissionResponse ROS2Bridge::callTriggerMission(const TriggerMissionRequest& req, double timeout_s) {
  TriggerMissionResponse out;
  if (!client_mission_trigger_->wait_for_service(std::chrono::seconds(1))) {
    out.error = "service_unavailable";
    return out;
  }
  auto ros_req = std::make_shared<sky_sentinel_msgs::srv::TriggerMission::Request>();
  ros_req->command = req.command;
  ros_req->mission_id = req.mission_id;
  ros_req->mission_config_path = req.mission_config_path;

  auto future = client_mission_trigger_->async_send_request(ros_req);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    out.error = "service_timeout";
    return out;
  }
  const auto resp = future.get();
  out.ok = true;
  out.accepted = resp->accepted;
  out.message = resp->message;
  out.current_state = resp->current_state;
  return out;
}

void ROS2Bridge::onMotionStatus(const sky_sentinel_msgs::msg::MotionStatus::SharedPtr msg) {
  vehicle::MotionSnapshot snap;
  snap.backend_mode = msg->backend_mode;
  snap.motion_state = msg->motion_state;
  snap.abort_phase = msg->abort_phase;
  snap.armed = msg->armed;
  snap.offboard_active = msg->offboard_active;
  snap.landed = msg->landed;
  snap.failsafe = msg->failsafe;
  snap.ekf_ev_active = msg->ekf_ev_active;
  snap.health_ok = msg->health_ok;
  snap.world_pose = {msg->world_pose.position.x, msg->world_pose.position.y, msg->world_pose.position.z};
  snap.orientation = {msg->world_pose.orientation.x, msg->world_pose.orientation.y,
                      msg->world_pose.orientation.z, msg->world_pose.orientation.w};
  snap.velocity = {msg->velocity_world.x, msg->velocity_world.y, msg->velocity_world.z};
  snap.active_goal_id = msg->active_goal_id;
  snap.active_path_revision = msg->active_path_revision;
  snap.active_waypoint_index = msg->active_waypoint_index;
  snap.total_waypoints = msg->total_waypoints;
  snap.goal_status = msg->goal_status;
  snap.distance_to_goal_m = msg->distance_to_goal_m;
  snap.yaw_error_rad = msg->yaw_error_rad;
  snap.detail = msg->detail;

  auto& store = toolbox_.stateStore();
  store.updateMotion(snap, msg->header.frame_id);
  store.recordSource("motion", "/sky_sentinel/motion/status",
                     "sky_sentinel_msgs/msg/MotionStatus",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
}

void ROS2Bridge::onMapSlice(const sky_sentinel_msgs::msg::NavigationMapSlice::SharedPtr msg) {
  const auto& grid = msg->grid;
  const std::size_t width = grid.info.width;
  const std::size_t height = grid.info.height;
  const std::size_t cells = width * height;
  if (grid.header.frame_id != "world" || cells == 0 || cells > 100000 || grid.data.size() != cells) {
    return;
  }

  nlohmann::json occupied = nlohmann::json::array();
  std::size_t free_count = 0;
  for (std::size_t idx = 0; idx < cells; ++idx) {
    if (grid.data[idx] == 100) {
      occupied.push_back(idx);
    } else if (grid.data[idx] == 0) {
      ++free_count;
    }
  }
  const std::size_t occ_count = occupied.size();
  const std::size_t unknown_count = cells - free_count - occ_count;

  const nlohmann::json payload = {
      {"map_version", msg->map_version},
      {"resolution", grid.info.resolution},
      {"width", width},
      {"height", height},
      {"origin", {grid.info.origin.position.x, grid.info.origin.position.y, grid.info.origin.position.z}},
      {"occupied", occupied},
      {"free_count", free_count},
      {"occupied_count", occ_count},
      {"unknown_count", unknown_count},
  };

  auto& store = toolbox_.stateStore();
  store.setPayload("map_slice", payload);
  store.recordSource("map_slice", "/sky_sentinel/navigation/map_slice",
                     "sky_sentinel_msgs/msg/NavigationMapSlice",
                     grid.header.frame_id, stampToSec(grid.header.stamp));
}

void ROS2Bridge::onMapLayers(const std_msgs::msg::String::SharedPtr msg) {
  try {
    const auto payload = nlohmann::json::parse(msg->data);
    if (!payload.is_object() || !payload.contains("layers") ||
        !payload["layers"].is_array() || payload["layers"].empty()) {
      return;
    }
    toolbox_.stateStore().setMapLayers(payload);
  } catch (const nlohmann::json::parse_error&) {
    return;
  }
}

void ROS2Bridge::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
  const auto& p = msg->pose.pose.position;
  const auto& v = msg->twist.twist.linear;
  const double speed = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  const double ros_time = stampToSec(msg->header.stamp);

  vehicle::OdomSnapshot odom;
  odom.position = {p.x, p.y, p.z};
  odom.speed = speed;
  odom.frame_id = msg->header.frame_id;
  odom.child_frame_id = msg->child_frame_id;

  auto& store = toolbox_.stateStore();
  store.updateOdom(odom, ros_time);
  store.recordSource("odom", "/Odometry", "nav_msgs/msg/Odometry",
                     msg->header.frame_id, ros_time);
}

void ROS2Bridge::onPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  {
    std::lock_guard<std::mutex> lock(cloud_throttle_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (last_cloud_time_.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_cloud_time_).count() < 0.25) {
      return;
    }
    last_cloud_time_ = now;
  }

  const std::size_t count = static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
  nlohmann::json payload = {
      {"count", count},
      {"frame_id", msg->header.frame_id},
      {"display_frame", nullptr},
      {"points", nlohmann::json::array()},
  };

  try {
    double tx = 0.0, ty = 0.0, tz = 0.0;
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    if (msg->header.frame_id != "world") {
      const auto stamp_tp = tf2::TimePoint(
          std::chrono::seconds(msg->header.stamp.sec) +
          std::chrono::nanoseconds(msg->header.stamp.nanosec));
      const auto tf = tf_buffer_->lookupTransform("world", msg->header.frame_id, stamp_tp).transform;
      tx = tf.translation.x;
      ty = tf.translation.y;
      tz = tf.translation.z;
      qx = tf.rotation.x;
      qy = tf.rotation.y;
      qz = tf.rotation.z;
      qw = tf.rotation.w;
    }

    const std::size_t step = std::max<std::size_t>(1, (count + 799) / 800);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    nlohmann::json pts = nlohmann::json::array();
    for (std::size_t idx = 0; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++idx) {
      if (idx % step != 0) {
        continue;
      }
      const double x = *iter_x;
      const double y = *iter_y;
      const double z = *iter_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double a = 2.0 * (qy * z - qz * y);
      const double b = 2.0 * (qz * x - qx * z);
      const double c = 2.0 * (qx * y - qy * x);
      const double rx = x + qw * a + qy * c - qz * b + tx;
      const double ry = y + qw * b + qz * a - qx * c + ty;
      const double rz = z + qw * c + qx * b - qy * a + tz;
      pts.push_back({round3(rx), round3(ry), round3(rz)});
    }
    payload["points"] = std::move(pts);
    payload["display_frame"] = "world";
  } catch (const tf2::TransformException&) {
    // Leave display_frame=null and points=[] when TF lookup fails
  }

  auto& store = toolbox_.stateStore();
  store.setPayload("pointcloud", payload);
  store.recordSource("pointcloud", "/cloud_registered", "sensor_msgs/msg/PointCloud2",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
}

void ROS2Bridge::onImage(const sensor_msgs::msg::Image::SharedPtr msg) {
  const auto encoding = toLower(msg->encoding);
  const bool valid = (encoding == "rgb8" || encoding == "bgr8") &&
                     msg->width > 0 && msg->width <= 4096 &&
                     msg->height > 0 && msg->height <= 4096 &&
                     msg->step >= msg->width * 3 &&
                     msg->data.size() == static_cast<std::size_t>(msg->step) * msg->height;

  const nlohmann::json payload = {
      {"available", valid},
      {"width", msg->width},
      {"height", msg->height},
      {"step", msg->step},
      {"encoding", encoding},
  };
  auto& store = toolbox_.stateStore();
  store.setPayload("camera", payload);
  store.recordSource("camera", "/drone/camera/image_raw", "sensor_msgs/msg/Image",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
}

void ROS2Bridge::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
  const nlohmann::json payload = {
      {"fx", msg->k[0]},
      {"fy", msg->k[4]},
  };
  auto& store = toolbox_.stateStore();
  store.setPayload("camera_info", payload);
  store.recordSource("camera_info", "/drone/camera/camera_info", "sensor_msgs/msg/CameraInfo",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
}

void ROS2Bridge::onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
  vehicle::ImuSnapshot imu;
  imu.linear_acceleration = {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
  imu.angular_velocity = {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
  imu.orientation = {msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w};

  auto& store = toolbox_.stateStore();
  store.updateImu(imu);
  store.recordSource("imu", "/drone/imu/data", "sensor_msgs/msg/Imu",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
}

void ROS2Bridge::onMissionSummary(const sky_sentinel_msgs::msg::MissionSummary::SharedPtr msg) {
  const nlohmann::json payload = {
      {"mission_id", msg->mission_id},
      {"mission_state", msg->mission_state},
      {"total_devices", msg->total_devices},
      {"completed_devices", msg->completed_devices},
      {"abnormal_devices", msg->abnormal_devices},
      {"failed_devices", msg->failed_devices},
      {"skipped_devices", msg->skipped_devices},
      {"report_markdown_path", msg->report_markdown_path},
  };
  auto& store = toolbox_.stateStore();
  store.setPayload("mission", payload);
  store.recordSource("mission", "/sky_sentinel/mission/summary",
                     "sky_sentinel_msgs/msg/MissionSummary",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
  toolbox_.missionManager().onMissionSummary(payload);
}

void ROS2Bridge::onMissionState(const std_msgs::msg::String::SharedPtr msg) {
  const auto payload = safeParseJson(msg->data);
  auto& store = toolbox_.stateStore();
  store.setPayload("mission_state", payload);
  store.recordSource("mission_state", "/sky_sentinel/mission/state",
                     "std_msgs/msg/String", "", std::nullopt);
  toolbox_.missionManager().onMissionState(payload);
}

void ROS2Bridge::onExplorationStatus(const std_msgs::msg::String::SharedPtr msg) {
  const auto payload = safeParseJson(msg->data);
  auto& store = toolbox_.stateStore();
  store.setPayload("exploration", payload);
  store.recordSource("exploration", "/sky_sentinel/mode_a/status",
                     "std_msgs/msg/String", "", std::nullopt);
  toolbox_.flightManager().handleExplorationTermination(payload);
}

void ROS2Bridge::onPerceptionResult(const sky_sentinel_msgs::msg::PerceptionResult::SharedPtr msg) {
  const nlohmann::json payload = {
      {"inspection_id", msg->inspection_id},
      {"device_id", msg->device_id},
      {"device_type", msg->device_type},
      {"detection_status", msg->detection_status},
      {"device_state", msg->device_state},
      {"anomaly_type", msg->anomaly_type},
      {"diagnostic_status", msg->diagnostic_status},
      {"confidence", msg->confidence},
      {"diagnostic_message", msg->diagnostic_message},
      {"mission_id", msg->mission_id},
      {"image_timestamp_sec", stampToSec(msg->image_timestamp)},
  };
  auto& store = toolbox_.stateStore();
  store.setPayload("perception_result", payload);
  store.recordSource("perception_result", "/sky_sentinel/perception/result",
                     "sky_sentinel_msgs/msg/PerceptionResult",
                     msg->header.frame_id, stampToSec(msg->header.stamp));
  toolbox_.missionManager().onPerceptionResult(payload);
}

void ROS2Bridge::onMapHandover(const std_msgs::msg::String::SharedPtr msg) {
  try {
    const auto payload = nlohmann::json::parse(msg->data);
    auto& store = toolbox_.stateStore();
    store.setPayload("map_handover", payload);
    store.recordSource("map_handover", "/sky_sentinel/navigation/map_handover",
                       "std_msgs/msg/String", "", std::nullopt);
  } catch (const nlohmann::json::parse_error&) {
    return;
  }
}

void ROS2Bridge::onClock(const rosgraph_msgs::msg::Clock::SharedPtr msg) {
  const double value = stampToSec(msg->clock);
  auto& store = toolbox_.stateStore();
  store.setPayload("clock", value);
  store.recordSource("clock", "/clock", "rosgraph_msgs/msg/Clock", "", value);
}

void ROS2Bridge::onTfProbeTimer() {
  const auto& target_frame = toolbox_.config().tfTargetFrame();
  bool ok = false;
  try {
    (void)tf_buffer_->lookupTransform("world", target_frame, tf2::TimePointZero);
    ok = true;
  } catch (const tf2::TransformException&) {
    ok = false;
  }
  toolbox_.stateStore().recordTfProbe(target_frame, ok);
}

}  // namespace sky_sentinel_gcs::communication
