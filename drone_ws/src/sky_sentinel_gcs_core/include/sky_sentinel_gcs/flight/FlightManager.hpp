#pragma once

#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/CommandDispatcher.hpp"
#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"

namespace sky_sentinel_gcs::flight {

class FlightManager {
 public:
  void wire(const core::ConfigManager* config,
            core::StateStore* state_store,
            core::CommandDispatcher* dispatcher,
            core::EventBus* event_bus,
            core::LogManager* log_manager,
            communication::IRosTransport* transport);

  void setMissionActive(bool active) { mission_active_ = active; }
  bool isMissionActive() const { return mission_active_; }

  std::mutex& controlMutex() { return control_mutex_; }

  nlohmann::json requireMotionFeedback(bool allow_mission = false,
                                       bool allow_exploration = false) const;

  nlohmann::json dispatchCommand(const nlohmann::json& payload);
  nlohmann::json dispatchExploration(const nlohmann::json& payload);

  void handleExplorationTermination(const nlohmann::json& exploration_payload);

  void invalidatePendingPlanCallback(std::function<void()> cb) {
    invalidate_pending_plan_ = std::move(cb);
  }

 private:
  const core::ConfigManager* config_{nullptr};
  core::StateStore* state_store_{nullptr};
  core::CommandDispatcher* dispatcher_{nullptr};
  core::EventBus* event_bus_{nullptr};
  core::LogManager* log_manager_{nullptr};
  communication::IRosTransport* transport_{nullptr};

  mutable std::mutex control_mutex_;
  bool mission_active_{false};
  std::function<void()> invalidate_pending_plan_;
};

}  // namespace sky_sentinel_gcs::flight
