#include "sky_sentinel_gcs/core/Toolbox.hpp"

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/CommandDispatcher.hpp"
#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"
#include "sky_sentinel_gcs/mission/MissionManager.hpp"
#include "sky_sentinel_gcs/planning/RoutePlanningManager.hpp"

namespace sky_sentinel_gcs::core {

Toolbox::Toolbox() = default;
Toolbox::~Toolbox() = default;

void Toolbox::init(std::shared_ptr<ConfigManager> config) {
  config_ = config ? std::move(config) : std::make_shared<ConfigManager>();
  event_bus_ = std::make_shared<EventBus>();
  log_manager_ = std::make_shared<LogManager>();
  state_store_ = std::make_shared<StateStore>(config_->statusTimeoutS());
  state_store_->setGatewayMetadata(*config_);
  command_dispatcher_ = std::make_shared<CommandDispatcher>(event_bus_.get(), log_manager_.get());

  flight_manager_ = std::make_shared<flight::FlightManager>();
  route_planning_manager_ = std::make_shared<planning::RoutePlanningManager>();
  mission_manager_ = std::make_shared<mission::MissionManager>();

  initialized_ = true;
}

void Toolbox::wire(std::shared_ptr<communication::IRosTransport> transport) {
  if (!initialized_) {
    init(nullptr);
  }
  transport_ = std::move(transport);

  flight_manager_->wire(config_.get(), state_store_.get(), command_dispatcher_.get(),
                        event_bus_.get(), log_manager_.get(), transport_.get());
  route_planning_manager_->wire(config_.get(), state_store_.get(), flight_manager_.get(),
                                event_bus_.get(), log_manager_.get(), transport_.get());
  mission_manager_->wire(config_.get(), state_store_.get(), command_dispatcher_.get(),
                         flight_manager_.get(), event_bus_.get(), log_manager_.get(),
                         transport_.get());

  wired_ = true;
}

}  // namespace sky_sentinel_gcs::core
