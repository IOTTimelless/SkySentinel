#pragma once

#include <mutex>
#include <string>
#include <unordered_map>

#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/CommandDispatcher.hpp"
#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"

namespace sky_sentinel_gcs::mission {

class MissionManager {
 public:
  void wire(const core::ConfigManager* config,
            core::StateStore* state_store,
            core::CommandDispatcher* dispatcher,
            flight::FlightManager* flight_manager,
            core::EventBus* event_bus,
            core::LogManager* log_manager,
            communication::IRosTransport* transport);

  nlohmann::json triggerMission(const nlohmann::json& payload);

  void onMissionSummary(const nlohmann::json& summary);
  void onMissionState(const nlohmann::json& state_payload);
  void onPerceptionResult(const nlohmann::json& result);

  bool isTerminalState(const std::string& state) const;
  std::string currentMissionId() const;
  std::string currentMissionState() const;

 private:
  const core::ConfigManager* config_{nullptr};
  core::StateStore* state_store_{nullptr};
  core::CommandDispatcher* dispatcher_{nullptr};
  flight::FlightManager* flight_manager_{nullptr};
  core::EventBus* event_bus_{nullptr};
  core::LogManager* log_manager_{nullptr};
  communication::IRosTransport* transport_{nullptr};

  mutable std::mutex mutex_;
  std::string current_mission_id_;
  std::string current_mission_state_{"IDLE"};
  bool navigation_only_{false};
  std::unordered_map<std::string, nlohmann::json> correlated_perceptions_;
};

}  // namespace sky_sentinel_gcs::mission
