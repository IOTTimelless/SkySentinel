#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"

namespace sky_sentinel_gcs::planning {

struct PendingPlan {
  std::string plan_id;
  std::chrono::steady_clock::time_point expires;
  std::uint32_t motion_revision{0};
  communication::WaypointPose start;
  std::string map_version;
  nlohmann::json result;
  std::vector<communication::WaypointPose> targets;
};

class RoutePlanningManager {
 public:
  static constexpr std::size_t kMaxWaypoints = 512;
  static constexpr std::size_t kMaxDestinations = 12;
  static constexpr int kPlanTtlSeconds = 30;

  void wire(const core::ConfigManager* config,
            core::StateStore* state_store,
            flight::FlightManager* flight_manager,
            core::EventBus* event_bus,
            core::LogManager* log_manager,
            communication::IRosTransport* transport);

  nlohmann::json planPath(const nlohmann::json& payload,
                          std::optional<std::chrono::steady_clock::time_point> now_override = std::nullopt);

  nlohmann::json executePath(const nlohmann::json& payload,
                             std::optional<std::chrono::steady_clock::time_point> now_override = std::nullopt);

  void clearPendingPlan();
  bool hasPendingPlan(std::optional<std::chrono::steady_clock::time_point> now_override = std::nullopt) const;

 private:
  static communication::WaypointPose parseWaypoint(const nlohmann::json& obj);
  static double dist3(const communication::WaypointPose& a, const communication::WaypointPose& b);

  const core::ConfigManager* config_{nullptr};
  core::StateStore* state_store_{nullptr};
  flight::FlightManager* flight_manager_{nullptr};
  core::EventBus* event_bus_{nullptr};
  core::LogManager* log_manager_{nullptr};
  communication::IRosTransport* transport_{nullptr};

  mutable std::mutex plan_mutex_;
  std::optional<PendingPlan> pending_plan_;
  std::int64_t last_accepted_revision_{-1};
  std::string last_accepted_map_version_;
};

}  // namespace sky_sentinel_gcs::planning
