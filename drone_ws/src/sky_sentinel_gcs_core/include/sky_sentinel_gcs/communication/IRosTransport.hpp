#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace sky_sentinel_gcs::communication {

struct WaypointPose {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

struct MotionCommandRequest {
  std::string command;
  double target_z_world{1.0};
  std::string reason;
};

struct MotionCommandResponse {
  bool ok{false};
  std::string error;
  bool accepted{false};
  std::string motion_state;
  std::string message;
};

struct ExecutePathRequest {
  std::string goal_id;
  std::uint32_t path_revision{0};
  std::string frame_id{"world"};
  std::vector<WaypointPose> waypoints;
  double max_speed_mps{0.4};
  double yaw_rate_radps{0.8};
  double position_tolerance_m{0.05};
  double yaw_tolerance_rad{0.12};
  double settle_time_s{0.5};
  double timeout_s{120.0};
};

struct ExecutePathResponse {
  bool ok{false};
  std::string error;
  bool accepted{false};
  std::uint32_t active_revision{0};
  std::string message;
};

struct PlanRouteRequest {
  std::string goal_id;
  WaypointPose start;
  WaypointPose goal;
  std::string frame_id{"world"};
  std::string map_version;
};

struct PlanRouteResponse {
  bool ok{false};
  std::string error;
  bool feasible{false};
  std::uint32_t path_revision{0};
  std::string message;
  std::string map_version;
  double min_clearance_m{0.0};
  double length_m{0.0};
  std::vector<WaypointPose> waypoints;
};

struct ExplorationCommandRequest {
  std::string command;
};

struct ExplorationCommandResponse {
  bool ok{false};
  std::string error;
  bool accepted{false};
  std::string state;
  std::string message;
};

struct TriggerMissionRequest {
  std::string command;
  std::string mission_id;
  std::string mission_config_path;
};

struct TriggerMissionResponse {
  bool ok{false};
  std::string error;
  bool accepted{false};
  std::string message;
  std::string current_state;
};

class IRosTransport {
 public:
  virtual ~IRosTransport() = default;

  virtual bool rosAvailable() const = 0;
  virtual std::map<std::string, bool> serviceReadiness() const = 0;
  virtual std::size_t countPublishers(const std::string& topic) const = 0;
  virtual std::vector<std::string> publisherNodeNames(const std::string& topic) const = 0;
  virtual bool isServiceReady(const std::string& service_key) const = 0;

  virtual MotionCommandResponse callMotionCommand(const MotionCommandRequest& req, double timeout_s = 8.0) = 0;
  virtual void callMotionCommandAsync(const MotionCommandRequest& req) = 0;
  virtual ExecutePathResponse callExecutePath(const ExecutePathRequest& req, double timeout_s = 8.0) = 0;
  virtual PlanRouteResponse callPlanRoute(const PlanRouteRequest& req, double timeout_s = 8.0) = 0;
  virtual ExplorationCommandResponse callExplorationCommand(const ExplorationCommandRequest& req, double timeout_s = 4.0) = 0;
  virtual TriggerMissionResponse callTriggerMission(const TriggerMissionRequest& req, double timeout_s = 8.0) = 0;
};

}  // namespace sky_sentinel_gcs::communication
