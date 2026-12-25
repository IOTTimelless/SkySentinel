#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"

namespace sky_sentinel_gcs::core {

class HealthMonitor {
 public:
  static constexpr std::array<const char*, 7> kRequiredSources = {
      "clock", "motion", "odom", "camera", "camera_info", "pointcloud", "tf"};

  static constexpr std::array<const char*, 6> kServiceKeys = {
      "motion_command", "execute_path", "plan_route",
      "mission_trigger", "exploration_command", "inspect_device"};

  static bool gatewayHealth(const nlohmann::json& state_snapshot, bool ros_available);

  static std::string systemState(const nlohmann::json& state_snapshot,
                                 const std::map<std::string, bool>& services,
                                 const std::vector<std::string>& required_services,
                                 bool ros_available);

  static nlohmann::json moduleHealth(const nlohmann::json& state_snapshot,
                                     const std::map<std::string, bool>& services);

  static nlohmann::json buildHealthResponse(const StateStore& store,
                                            const ConfigManager& config,
                                            const std::map<std::string, bool>& services,
                                            bool ros_available);
};

}  // namespace sky_sentinel_gcs::core
