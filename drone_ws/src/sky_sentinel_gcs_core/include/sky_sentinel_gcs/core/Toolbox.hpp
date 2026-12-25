#pragma once

#include <memory>

namespace sky_sentinel_gcs::core {
class ConfigManager;
class EventBus;
class LogManager;
class StateStore;
class HealthMonitor;
class CommandDispatcher;
}  // namespace sky_sentinel_gcs::core

namespace sky_sentinel_gcs::flight {
class FlightManager;
}  // namespace sky_sentinel_gcs::flight

namespace sky_sentinel_gcs::planning {
class RoutePlanningManager;
}  // namespace sky_sentinel_gcs::planning

namespace sky_sentinel_gcs::mission {
class MissionManager;
}  // namespace sky_sentinel_gcs::mission

namespace sky_sentinel_gcs::communication {
class IRosTransport;
class ROS2Bridge;
}  // namespace sky_sentinel_gcs::communication

namespace sky_sentinel_gcs::gateway {
class LocalApiServer;
}  // namespace sky_sentinel_gcs::gateway

namespace sky_sentinel_gcs::core {

/// 2-phase dependency injection container:
/// Phase 1 (init): construct/register all subsystems.
/// Phase 2 (wire): connect cross-subsystem references before starting I/O.
class Toolbox {
 public:
  Toolbox();
  ~Toolbox();

  Toolbox(const Toolbox&) = delete;
  Toolbox& operator=(const Toolbox&) = delete;

  void init(std::shared_ptr<ConfigManager> config);
  void wire(std::shared_ptr<communication::IRosTransport> transport = nullptr);

  bool isInitialized() const { return initialized_; }
  bool isWired() const { return wired_; }

  ConfigManager& config() { return *config_; }
  const ConfigManager& config() const { return *config_; }

  EventBus& eventBus() { return *event_bus_; }
  LogManager& logManager() { return *log_manager_; }
  StateStore& stateStore() { return *state_store_; }
  CommandDispatcher& commandDispatcher() { return *command_dispatcher_; }
  flight::FlightManager& flightManager() { return *flight_manager_; }
  planning::RoutePlanningManager& routePlanningManager() { return *route_planning_manager_; }
  mission::MissionManager& missionManager() { return *mission_manager_; }

  std::shared_ptr<communication::IRosTransport> transport() const { return transport_; }
  std::shared_ptr<gateway::LocalApiServer> apiServer() const { return api_server_; }

  void setApiServer(std::shared_ptr<gateway::LocalApiServer> server) { api_server_ = std::move(server); }

 private:
  bool initialized_{false};
  bool wired_{false};

  std::shared_ptr<ConfigManager> config_;
  std::shared_ptr<EventBus> event_bus_;
  std::shared_ptr<LogManager> log_manager_;
  std::shared_ptr<StateStore> state_store_;
  std::shared_ptr<CommandDispatcher> command_dispatcher_;
  std::shared_ptr<flight::FlightManager> flight_manager_;
  std::shared_ptr<planning::RoutePlanningManager> route_planning_manager_;
  std::shared_ptr<mission::MissionManager> mission_manager_;
  std::shared_ptr<communication::IRosTransport> transport_;
  std::shared_ptr<gateway::LocalApiServer> api_server_;
};

}  // namespace sky_sentinel_gcs::core
