#include "sky_sentinel_gcs/mission/MissionManager.hpp"

#include <algorithm>
#include <cctype>
#include <unordered_set>

#include "sky_sentinel_gcs/core/Errors.hpp"

namespace sky_sentinel_gcs::mission {

namespace {

std::string toUpper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

}  // namespace

void MissionManager::wire(const core::ConfigManager* config,
                          core::StateStore* state_store,
                          core::CommandDispatcher* dispatcher,
                          flight::FlightManager* flight_manager,
                          core::EventBus* event_bus,
                          core::LogManager* log_manager,
                          communication::IRosTransport* transport) {
  config_ = config;
  state_store_ = state_store;
  dispatcher_ = dispatcher;
  flight_manager_ = flight_manager;
  event_bus_ = event_bus;
  log_manager_ = log_manager;
  transport_ = transport;
}

bool MissionManager::isTerminalState(const std::string& state) const {
  static const std::unordered_set<std::string> kTerminal = {
      "COMPLETED", "PARTIAL", "FAILED", "ABORTED", "CANCELLED", "IDLE"};
  return kTerminal.count(toUpper(state)) > 0;
}

std::string MissionManager::currentMissionId() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return current_mission_id_;
}

std::string MissionManager::currentMissionState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return current_mission_state_;
}

nlohmann::json MissionManager::triggerMission(const nlohmann::json& payload) {
  if (!payload.is_object()) {
    throw core::InvalidRequestError("expected JSON object");
  }
  std::lock_guard<std::mutex> ctrl_lock(flight_manager_->controlMutex());
  const auto motion = flight_manager_->requireMotionFeedback(true, false);

  const std::string raw_cmd = payload.contains("command") && payload["command"].is_string()
                                  ? payload["command"].get<std::string>()
                                  : "";
  const std::string cmd = core::CommandDispatcher::normalizeCommand(raw_cmd);
  if (cmd != "START" && cmd != "PAUSE" && cmd != "RESUME" && cmd != "CANCEL") {
    throw core::InvalidRequestError("unsupported mission command");
  }
  if (!transport_->isServiceReady("mission_trigger")) {
    throw core::ControlRejection("mission service is unavailable");
  }

  const std::string request_id = payload.contains("request_id") && payload["request_id"].is_string()
                                     ? payload["request_id"].get<std::string>()
                                     : "";
  dispatcher_->validateAndRecordRequestId(request_id, "mission:" + cmd);

  communication::TriggerMissionRequest req;
  req.command = cmd;
  req.mission_id = payload.value("mission_id", "");
  req.mission_config_path = payload.value("mission_config_path", "");

  if (cmd != "START") {
    const auto resp = transport_->callTriggerMission(req, 8.0);
    return nlohmann::json{
        {"request_id", request_id},
        {"accepted", resp.ok ? resp.accepted : false},
        {"current_state", resp.current_state},
        {"message", resp.ok ? resp.message : resp.error},
    };
  }

  if (motion.value("motion_state", "") != "READY_HOVER") {
    throw core::ControlRejection("mission cannot start unless Motion is in READY_HOVER");
  }
  if (flight_manager_->isMissionActive()) {
    throw core::ControlRejection("mission already submitted");
  }

  const auto snap = state_store_->snapshot();
  if (snap.contains("map_handover") && snap["map_handover"].is_object()) {
    const auto handover_state = snap["map_handover"].value("state", "");
    if (!handover_state.empty() && handover_state != "READY") {
      throw core::ControlRejection("map handover is not READY yet");
    }
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    navigation_only_ = payload.value("navigation_only", false);
  }

  const auto resp = transport_->callTriggerMission(req, 8.0);
  if (resp.ok && resp.accepted) {
    flight_manager_->setMissionActive(true);
    std::lock_guard<std::mutex> lock(mutex_);
    current_mission_id_ = req.mission_id;
    current_mission_state_ = resp.current_state.empty() ? "RUNNING" : resp.current_state;
  }

  if (log_manager_) {
    log_manager_->audit("mission_trigger", resp.accepted ? "accepted" : "rejected", {
        {"command", cmd},
        {"mission_id", req.mission_id},
        {"request_id", request_id},
    });
  }

  return nlohmann::json{
      {"request_id", request_id},
      {"mission_id", req.mission_id},
      {"accepted", resp.ok ? resp.accepted : false},
      {"current_state", resp.current_state},
      {"message", resp.ok ? resp.message : resp.error},
  };
}

void MissionManager::onMissionSummary(const nlohmann::json& summary) {
  if (!summary.is_object()) {
    return;
  }
  const std::string mission_id = summary.value("mission_id", "");
  const std::string state = toUpper(summary.value("mission_state", ""));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!mission_id.empty()) {
      current_mission_id_ = mission_id;
    }
    if (!state.empty()) {
      current_mission_state_ = state;
    }
    if (isTerminalState(state)) {
      if (flight_manager_) {
        flight_manager_->setMissionActive(false);
      }
      navigation_only_ = false;
    }
  }
  if (event_bus_ && isTerminalState(state)) {
    event_bus_->publish("mission.terminal", {
        {"mission_id", mission_id},
        {"mission_state", state},
    });
  }
}

void MissionManager::onMissionState(const nlohmann::json& state_payload) {
  if (!state_payload.is_object()) {
    return;
  }
  const bool active = state_payload.value("active", false);
  const std::string state = toUpper(state_payload.value("state", ""));
  if (flight_manager_) {
    flight_manager_->setMissionActive(active && !isTerminalState(state));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_payload.contains("navigation_only") && state_payload["navigation_only"].is_boolean()) {
    navigation_only_ = state_payload["navigation_only"].get<bool>();
  }
  if (!state.empty()) {
    current_mission_state_ = state;
  }
  if (navigation_only_ && isTerminalState(state)) {
    if (flight_manager_) {
      flight_manager_->setMissionActive(false);
    }
  }
}

void MissionManager::onPerceptionResult(const nlohmann::json& result) {
  if (!result.is_object()) {
    return;
  }
  const std::string inspection_id = result.value("inspection_id", "");
  if (inspection_id.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  correlated_perceptions_[inspection_id] = result;
  if (event_bus_) {
    event_bus_->publish("perception.result", {
        {"inspection_id", inspection_id},
        {"mission_id", result.value("mission_id", "")},
        {"device_id", result.value("device_id", "")},
    });
  }
}

}  // namespace sky_sentinel_gcs::mission
