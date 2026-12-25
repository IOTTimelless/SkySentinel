#include "sky_sentinel_gcs/planning/RoutePlanningManager.hpp"

#include <cmath>
#include <iomanip>
#include <random>
#include <sstream>

#include "sky_sentinel_gcs/core/Errors.hpp"

namespace sky_sentinel_gcs::planning {

namespace {

std::string generateHexId() {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<std::uint64_t> dis;
  std::ostringstream oss;
  oss << std::hex << std::setfill('0') << std::setw(16) << dis(gen)
      << std::setw(16) << dis(gen);
  return oss.str();
}

}  // namespace

void RoutePlanningManager::wire(const core::ConfigManager* config,
                                core::StateStore* state_store,
                                flight::FlightManager* flight_manager,
                                core::EventBus* event_bus,
                                core::LogManager* log_manager,
                                communication::IRosTransport* transport) {
  config_ = config;
  state_store_ = state_store;
  flight_manager_ = flight_manager;
  event_bus_ = event_bus;
  log_manager_ = log_manager;
  transport_ = transport;

  if (flight_manager_) {
    flight_manager_->invalidatePendingPlanCallback([this]() { clearPendingPlan(); });
  }
}

communication::WaypointPose RoutePlanningManager::parseWaypoint(const nlohmann::json& obj) {
  if (!obj.is_object()) {
    throw core::InvalidRequestError("expected a waypoint object");
  }
  if (!obj.contains("x") || !obj.contains("y") || !obj.contains("z") || !obj.contains("yaw") ||
      !obj["x"].is_number() || !obj["y"].is_number() || !obj["z"].is_number() || !obj["yaw"].is_number()) {
    throw core::InvalidRequestError("waypoints must contain numeric x, y, z, yaw");
  }
  communication::WaypointPose pt{
      obj["x"].get<double>(),
      obj["y"].get<double>(),
      obj["z"].get<double>(),
      obj["yaw"].get<double>(),
  };
  if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z) || !std::isfinite(pt.yaw)) {
    throw core::InvalidRequestError("waypoints must be finite");
  }
  return pt;
}

double RoutePlanningManager::dist3(const communication::WaypointPose& a,
                                   const communication::WaypointPose& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void RoutePlanningManager::clearPendingPlan() {
  std::lock_guard<std::mutex> lock(plan_mutex_);
  pending_plan_.reset();
}

bool RoutePlanningManager::hasPendingPlan(
    std::optional<std::chrono::steady_clock::time_point> now_override) const {
  const auto now = now_override.value_or(std::chrono::steady_clock::now());
  std::lock_guard<std::mutex> lock(plan_mutex_);
  return pending_plan_.has_value() && now < pending_plan_->expires;
}

nlohmann::json RoutePlanningManager::planPath(
    const nlohmann::json& payload,
    std::optional<std::chrono::steady_clock::time_point> now_override) {
  if (!payload.is_object()) {
    throw core::InvalidRequestError("expected JSON object");
  }
  std::lock_guard<std::mutex> ctrl_lock(flight_manager_->controlMutex());
  clearPendingPlan();

  const auto motion = flight_manager_->requireMotionFeedback(false, false);
  if (motion.value("motion_state", "") != "READY_HOVER") {
    throw core::ControlRejection("motion must be in READY_HOVER");
  }

  std::vector<communication::WaypointPose> points;
  if (payload.size() == 1 && payload.contains("return_home") &&
      payload["return_home"].is_boolean() && payload["return_home"].get<bool>()) {
    if (!config_->homeWorld().has_value()) {
      throw core::ControlRejection("no launch pose is configured for return");
    }
    const auto& h = *config_->homeWorld();
    points.push_back(communication::WaypointPose{h.x, h.y, h.z, h.yaw});
  } else if (payload.size() == 1 && payload.contains("waypoints")) {
    if (!payload["waypoints"].is_array()) {
      throw core::InvalidRequestError("waypoints must be an array");
    }
    const auto& arr = payload["waypoints"];
    if (arr.empty() || arr.size() > kMaxDestinations) {
      throw core::InvalidRequestError("waypoints must contain 1..12 destinations");
    }
    for (const auto& item : arr) {
      points.push_back(parseWaypoint(item));
    }
  } else {
    throw core::InvalidRequestError("request a waypoint route or return to the configured launch pose");
  }

  const auto& wp = motion["world_pose"];
  const communication::WaypointPose start{
      wp.value("x", 0.0), wp.value("y", 0.0), wp.value("z", 0.0), 0.0};

  const std::string plan_id = generateHexId();
  std::string map_version;
  std::uint32_t path_revision = 0;
  double length_m = 0.0;
  double min_clearance = std::numeric_limits<double>::infinity();
  nlohmann::json result_waypoints = nlohmann::json::array();

  communication::WaypointPose previous = start;
  for (std::size_t i = 0; i < points.size(); ++i) {
    communication::PlanRouteRequest req;
    req.goal_id = plan_id;
    req.frame_id = "world";
    req.map_version = map_version;
    req.start = previous;
    req.goal = points[i];

    const auto out = transport_->callPlanRoute(req, 8.0);
    if (!out.ok || !out.feasible || out.waypoints.empty()) {
      return nlohmann::json{
          {"feasible", false},
          {"failed_waypoint", i + 1},
          {"message", out.ok ? out.message : "planner_unavailable_or_timed_out"},
      };
    }
    if (!map_version.empty() && map_version != out.map_version) {
      throw core::ControlRejection("map changed between planned legs");
    }
    map_version = out.map_version;
    path_revision = out.path_revision;
    length_m += out.length_m;
    min_clearance = std::min(min_clearance, out.min_clearance_m);

    for (const auto& pose : out.waypoints) {
      result_waypoints.push_back({
          {"x", pose.x},
          {"y", pose.y},
          {"z", pose.z},
          {"yaw", pose.yaw},
      });
    }
    previous = out.waypoints.back();
  }

  if (map_version == last_accepted_map_version_ &&
      static_cast<std::int64_t>(path_revision) <= last_accepted_revision_) {
    throw core::ControlRejection("path revision is stale or duplicated");
  }
  if (result_waypoints.empty() || result_waypoints.size() > kMaxWaypoints) {
    throw core::ControlRejection("planned path exceeds max waypoints");
  }

  nlohmann::json result = {
      {"feasible", true},
      {"plan_id", plan_id},
      {"map_version", map_version},
      {"path_revision", path_revision},
      {"waypoints", result_waypoints},
      {"planner", "sky_sentinel_navigation"},
      {"length_m", length_m},
      {"min_clearance_m", min_clearance},
      {"message", "route_certified"},
  };

  const auto now = now_override.value_or(std::chrono::steady_clock::now());
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    pending_plan_ = PendingPlan{
        plan_id,
        now + std::chrono::seconds(kPlanTtlSeconds),
        motion.value("active_path_revision", 0u),
        start,
        map_version,
        result,
        points,
    };
  }

  if (log_manager_) {
    log_manager_->audit("plan_path", "route_certified", {
        {"plan_id", plan_id},
        {"map_version", map_version},
        {"path_revision", path_revision},
        {"waypoint_count", result_waypoints.size()},
    });
  }
  if (event_bus_) {
    event_bus_->publish("plan.certified", {{"plan_id", plan_id}, {"map_version", map_version}});
  }
  return result;
}

nlohmann::json RoutePlanningManager::executePath(
    const nlohmann::json& payload,
    std::optional<std::chrono::steady_clock::time_point> now_override) {
  if (!payload.is_object() || payload.size() != 1 ||
      !payload.contains("plan_id") || !payload["plan_id"].is_string()) {
    throw core::InvalidRequestError("send the certified plan_id only");
  }
  const std::string requested_plan_id = payload["plan_id"].get<std::string>();

  std::lock_guard<std::mutex> ctrl_lock(flight_manager_->controlMutex());
  const auto motion = flight_manager_->requireMotionFeedback(false, false);

  PendingPlan plan;
  const auto now = now_override.value_or(std::chrono::steady_clock::now());
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (!pending_plan_.has_value() ||
        pending_plan_->plan_id != requested_plan_id ||
        now >= pending_plan_->expires) {
      throw core::ControlRejection("plan is missing, expired or already submitted");
    }
    plan = *pending_plan_;
  }

  if (motion.value("motion_state", "") != "READY_HOVER" ||
      motion.value("active_path_revision", 0u) != plan.motion_revision) {
    throw core::ControlRejection("motion state or path revision changed after planning");
  }

  const auto& wp = motion["world_pose"];
  const communication::WaypointPose start{
      wp.value("x", 0.0), wp.value("y", 0.0), wp.value("z", 0.0), 0.0};
  if (dist3(start, plan.start) > 0.05) {
    throw core::ControlRejection("motion start changed after planning");
  }

  // Recheck current Navigation map before handing certified path to Motion.
  communication::PlanRouteRequest check_req;
  check_req.goal_id = plan.plan_id;
  check_req.frame_id = "world";
  check_req.map_version = plan.map_version;
  check_req.start = start;
  check_req.goal = plan.targets.front();
  const auto check_resp = transport_->callPlanRoute(check_req, 8.0);
  if (!check_resp.ok || !check_resp.feasible || check_resp.map_version != plan.map_version) {
    throw core::ControlRejection("certified map is no longer available");
  }

  const auto motion_after = flight_manager_->requireMotionFeedback(false, false);
  const auto& wp_after = motion_after["world_pose"];
  const communication::WaypointPose start_after{
      wp_after.value("x", 0.0), wp_after.value("y", 0.0), wp_after.value("z", 0.0), 0.0};
  if (motion_after.value("motion_state", "") != "READY_HOVER" ||
      motion_after.value("active_path_revision", 0u) != plan.motion_revision ||
      dist3(start_after, start) > 0.02) {
    throw core::ControlRejection("motion changed during the final planner check");
  }

  const std::uint32_t route_rev = plan.result.value("path_revision", 0u);
  const std::uint32_t active_rev = motion_after.value("active_path_revision", 0u);
  const std::uint32_t exec_rev = std::max(route_rev, active_rev + 1);

  communication::ExecutePathRequest exec_req;
  exec_req.goal_id = plan.plan_id;
  exec_req.frame_id = "world";
  exec_req.path_revision = exec_rev;
  for (const auto& item : plan.result["waypoints"]) {
    exec_req.waypoints.push_back(parseWaypoint(item));
  }
  exec_req.max_speed_mps = 0.4;
  exec_req.yaw_rate_radps = 0.8;
  exec_req.position_tolerance_m = 0.05;
  exec_req.yaw_tolerance_rad = 0.12;
  exec_req.settle_time_s = 0.5;
  exec_req.timeout_s = 120.0;

  clearPendingPlan();
  const auto exec_resp = transport_->callExecutePath(exec_req, 8.0);
  if (exec_resp.ok && exec_resp.accepted) {
    if (plan.map_version != last_accepted_map_version_) {
      last_accepted_map_version_ = plan.map_version;
      last_accepted_revision_ = static_cast<std::int64_t>(route_rev);
    } else {
      last_accepted_revision_ = std::max(last_accepted_revision_, static_cast<std::int64_t>(route_rev));
    }
  }
  return nlohmann::json{
      {"plan_id", exec_req.goal_id},
      {"accepted", exec_resp.ok ? exec_resp.accepted : false},
      {"active_revision", exec_resp.active_revision},
      {"message", exec_resp.ok ? exec_resp.message : exec_resp.error},
  };
}

}  // namespace sky_sentinel_gcs::planning
