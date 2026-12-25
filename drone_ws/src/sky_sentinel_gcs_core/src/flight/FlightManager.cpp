#include "sky_sentinel_gcs/flight/FlightManager.hpp"

#include "sky_sentinel_gcs/core/Errors.hpp"

namespace sky_sentinel_gcs::flight {

void FlightManager::wire(const core::ConfigManager* config,
                         core::StateStore* state_store,
                         core::CommandDispatcher* dispatcher,
                         core::EventBus* event_bus,
                         core::LogManager* log_manager,
                         communication::IRosTransport* transport) {
  config_ = config;
  state_store_ = state_store;
  dispatcher_ = dispatcher;
  event_bus_ = event_bus;
  log_manager_ = log_manager;
  transport_ = transport;
}

nlohmann::json FlightManager::requireMotionFeedback(bool allow_mission,
                                                    bool allow_exploration) const {
  if (!config_ || !state_store_ || !transport_) {
    throw core::ServiceUnavailableError("FlightManager is not wired");
  }
  const auto data = state_store_->snapshot();
  const auto mission_state = data.contains("mission_state") && data["mission_state"].is_object()
                                 ? data["mission_state"]
                                 : nlohmann::json::object();

  if (!allow_mission && (mission_active_ || mission_state.value("active", false))) {
    throw core::ControlRejection("Motion ownership is reserved by the active mission");
  }

  const auto& motion = data["motion"];
  if (config_->mode() != core::GatewayMode::SITL_CONTROL ||
      !motion.is_object() ||
      motion.value("backend_mode", "") != "SITL_CONTROL") {
    throw core::ControlRejection("fresh SITL_CONTROL motion feedback is required");
  }

  const bool clock_ok = data.contains("health") && data["health"].is_object() &&
                        data["health"].value("clock", false);
  if (!motion.value("health_ok", false) || motion.value("failsafe", false) || !clock_ok) {
    throw core::ControlRejection("motion or simulation clock is unhealthy");
  }

  if (transport_->countPublishers("/sky_sentinel/motion/status") != 1) {
    throw core::ControlRejection("exactly one Motion status publisher is required");
  }
  if (!allow_exploration && transport_->countPublishers("/planning/pos_cmd") > 0) {
    throw core::ControlRejection("browser paths require exclusive Motion ownership");
  }
  return motion;
}

nlohmann::json FlightManager::dispatchCommand(const nlohmann::json& payload) {
  if (!payload.is_object()) {
    throw core::InvalidRequestError("expected JSON object");
  }
  std::lock_guard<std::mutex> lock(control_mutex_);
  const auto motion = requireMotionFeedback(false, true);

  const std::string raw_cmd = payload.contains("command") && payload["command"].is_string()
                                  ? payload["command"].get<std::string>()
                                  : "";
  const std::string request_id = payload.contains("request_id") && payload["request_id"].is_string()
                                     ? payload["request_id"].get<std::string>()
                                     : "";

  const std::string motion_state = motion.value("motion_state", "");
  const std::string normalized_cmd = core::CommandDispatcher::normalizeCommand(raw_cmd);
  const std::string effective_state =
      (normalized_cmd == "TAKEOFF" && motion_state == "IDLE") ? "LANDED" : motion_state;

  const bool motion_online = state_store_->isSourceOnline("motion");
  const auto cmd = dispatcher_->validateAndRecordMotionCommand(
      raw_cmd,
      request_id,
      effective_state,
      *config_,
      motion_online);

  if (invalidate_pending_plan_) {
    invalidate_pending_plan_();
  }

  communication::MotionCommandRequest req;
  req.command = cmd;
  req.target_z_world = 1.0;
  req.reason = "GCS-2 " + request_id;

  const auto resp = transport_->callMotionCommand(req, 8.0);
  if (!resp.ok) {
    return nlohmann::json{
        {"request_id", request_id},
        {"accepted", false},
        {"message", resp.error},
    };
  }
  return nlohmann::json{
      {"request_id", request_id},
      {"accepted", resp.accepted},
      {"motion_state", resp.motion_state},
      {"message", resp.message},
  };
}

nlohmann::json FlightManager::dispatchExploration(const nlohmann::json& payload) {
  if (!payload.is_object()) {
    throw core::InvalidRequestError("expected JSON object");
  }
  std::lock_guard<std::mutex> lock(control_mutex_);
  const auto motion = requireMotionFeedback(false, true);

  const std::string raw_cmd = payload.contains("command") && payload["command"].is_string()
                                  ? payload["command"].get<std::string>()
                                  : "";
  const auto cmd = core::CommandDispatcher::normalizeCommand(raw_cmd);

  const auto snap = state_store_->snapshot();
  const auto status = snap.contains("exploration") && snap["exploration"].is_object()
                          ? snap["exploration"]
                          : nlohmann::json::object();
  const bool is_native = status.value("backend", "") == "native";

  communication::ExplorationCommandRequest exp_req;
  exp_req.command = cmd;

  if (cmd == "CANCEL") {
    const auto exp_resp = transport_->callExplorationCommand(exp_req, 4.0);
    communication::MotionCommandRequest hold_req;
    hold_req.command = is_native ? "CANCEL_PATH" : "DISABLE_EXTERNAL_TRAJ";
    hold_req.reason = "GCS-2 exploration cancel";
    const auto hold_resp = transport_->callMotionCommand(hold_req, 8.0);

    nlohmann::json out = {
        {"accepted", exp_resp.ok ? exp_resp.accepted : false},
        {"message", exp_resp.ok ? exp_resp.message : exp_resp.error},
        {"motion_release", {
                               {"accepted", hold_resp.ok ? hold_resp.accepted : false},
                               {"motion_state", hold_resp.motion_state},
                               {"message", hold_resp.ok ? hold_resp.message : hold_resp.error},
                           }},
    };
    if (exp_resp.ok) {
      out["state"] = exp_resp.state;
    }
    return out;
  }

  if (cmd != "START") {
    throw core::InvalidRequestError("unsupported exploration command");
  }

  std::vector<std::string> reasons;
  if (motion.value("motion_state", "") != "READY_HOVER") {
    reasons.push_back("motion_state=" + motion.value("motion_state", ""));
  }
  if (!is_native) {
    const auto pubs = transport_->publisherNodeNames("/planning/pos_cmd");
    if (pubs.size() != 1 || pubs[0] != "traj_server") {
      reasons.push_back("missing_traj_server");
    }
    if (status.value("terminated", false)) {
      reasons.push_back("exploration_already_terminated");
    }
  }
  if (status.value("triggered", false) && !status.value("terminated", false)) {
    reasons.push_back("exploration_already_triggered");
  }
  const bool iso_ok = status.contains("isolation_audit") &&
                      status["isolation_audit"].is_object() &&
                      status["isolation_audit"].value("ok", false);
  if (!iso_ok) {
    reasons.push_back("isolation_audit_not_ok");
  }
  if (!transport_->isServiceReady("exploration_command")) {
    reasons.push_back("exploration_service_not_ready");
  }

  if (!reasons.empty()) {
    std::string joined;
    for (std::size_t i = 0; i < reasons.size(); ++i) {
      if (i > 0) joined += ", ";
      joined += reasons[i];
    }
    throw core::ControlRejection("Mode A graph, publisher, or exploration state not ready (" + joined + ")");
  }

  if (invalidate_pending_plan_) {
    invalidate_pending_plan_();
  }

  if (is_native) {
    if (payload.contains("polygon") && payload["polygon"].is_array() && payload["polygon"].size() >= 3) {
      nlohmann::json poly_payload = {{"polygon", payload["polygon"]}};
      exp_req.command = "START:" + poly_payload.dump();
    }
    const auto exp_resp = transport_->callExplorationCommand(exp_req, 4.0);
    return nlohmann::json{
        {"accepted", exp_resp.ok ? exp_resp.accepted : false},
        {"state", exp_resp.state},
        {"message", exp_resp.ok ? exp_resp.message : exp_resp.error},
    };
  }

  communication::MotionCommandRequest enable_req;
  enable_req.command = "ENABLE_EXTERNAL_TRAJ";
  enable_req.reason = "GCS-2 exploration start";
  const auto ack = transport_->callMotionCommand(enable_req, 8.0);
  if (!ack.ok || !ack.accepted) {
    return nlohmann::json{
        {"accepted", false},
        {"motion_state", ack.motion_state},
        {"message", ack.ok ? ack.message : ack.error},
    };
  }

  const auto exp_resp = transport_->callExplorationCommand(exp_req, 4.0);
  if (!exp_resp.ok || !exp_resp.accepted) {
    communication::MotionCommandRequest disable_req;
    disable_req.command = "DISABLE_EXTERNAL_TRAJ";
    disable_req.reason = "GCS-2 exploration start rollback";
    transport_->callMotionCommand(disable_req, 8.0);
  }
  return nlohmann::json{
      {"accepted", exp_resp.ok ? exp_resp.accepted : false},
      {"state", exp_resp.state},
      {"message", exp_resp.ok ? exp_resp.message : exp_resp.error},
  };
}

void FlightManager::handleExplorationTermination(const nlohmann::json& exploration_payload) {
  if (!config_ || !state_store_ || !transport_) {
    return;
  }
  if (config_->mode() != core::GatewayMode::SITL_CONTROL || !exploration_payload.is_object()) {
    return;
  }
  if (!exploration_payload.value("terminated", false) ||
      exploration_payload.value("handover_pending", false)) {
    return;
  }
  const auto motion = state_store_->latestMotion();
  if (!motion.has_value() || motion->motion_state != "EXTERNAL_TRAJ") {
    return;
  }
  if (!transport_->isServiceReady("motion_command")) {
    return;
  }
  communication::MotionCommandRequest hold_req;
  hold_req.command = "DISABLE_EXTERNAL_TRAJ";
  hold_req.reason = "GCS-2 exploration terminated";
  transport_->callMotionCommandAsync(hold_req);
}

}  // namespace sky_sentinel_gcs::flight
