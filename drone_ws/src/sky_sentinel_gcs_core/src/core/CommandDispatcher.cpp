#include "sky_sentinel_gcs/core/CommandDispatcher.hpp"

#include <algorithm>
#include <cctype>
#include <unordered_set>

#include "sky_sentinel_gcs/core/Errors.hpp"

namespace sky_sentinel_gcs::core {

namespace {

const std::unordered_set<std::string>& safeCommands() {
  static const std::unordered_set<std::string> kCmds = {
      "TAKEOFF", "HOVER", "PAUSE", "RESUME", "CANCEL_PATH", "LAND", "ABORT"};
  return kCmds;
}

bool isAllowedTransition(const std::string& cmd, const std::string& current_state) {
  if (current_state == "EXTERNAL_TRAJ") {
    return false;
  }
  if (cmd == "TAKEOFF") {
    return current_state == "LANDED";
  }
  if (cmd == "LAND") {
    return current_state == "READY_HOVER";
  }
  if (cmd == "PAUSE") {
    return current_state == "EXECUTING_PATH";
  }
  if (cmd == "RESUME") {
    return current_state == "PAUSED";
  }
  if (cmd == "CANCEL_PATH") {
    return current_state == "EXECUTING_PATH" || current_state == "PAUSED";
  }
  // HOVER, ABORT allowed in any non-EXTERNAL_TRAJ state
  return true;
}

}  // namespace

CommandDispatcher::CommandDispatcher(EventBus* event_bus, LogManager* log_manager)
    : event_bus_(event_bus), log_manager_(log_manager) {}

std::string CommandDispatcher::normalizeCommand(const std::string& cmd) {
  std::size_t first = cmd.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  std::size_t last = cmd.find_last_not_of(" \t\r\n");
  std::string out = cmd.substr(first, last - first + 1);
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return out;
}

bool CommandDispatcher::isSupportedMotionCommand(const std::string& cmd) {
  return safeCommands().count(normalizeCommand(cmd)) > 0;
}

std::string CommandDispatcher::validateAndRecordMotionCommand(
    const std::string& raw_command,
    const std::string& request_id,
    const std::string& current_motion_state,
    const ConfigManager& config,
    bool motion_online) {
  const auto cmd = normalizeCommand(raw_command);

  if (config.mode() != GatewayMode::SITL_CONTROL) {
    throw ControlRejection("control is disabled unless gateway mode is SITL_CONTROL");
  }
  if (!isSupportedMotionCommand(cmd)) {
    throw ControlRejection("unsupported motion command: " + (cmd.empty() ? std::string("<empty>") : cmd));
  }
  if (!motion_online) {
    throw ControlRejection("motion status is missing or stale");
  }
  if (request_id.empty() || request_id.size() > kMaxRequestIdLen) {
    throw InvalidRequestError("request_id is required");
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (commands_.find(request_id) != commands_.end()) {
    throw ControlRejection("duplicate command request");
  }
  if ((cmd == "TAKEOFF" || cmd == "LAND") && !config.verticalPad()) {
    throw ControlRejection("vertical motion is only available in the A-zone pad profile");
  }
  if (!isAllowedTransition(cmd, current_motion_state)) {
    throw ControlRejection(cmd + " unavailable in " + current_motion_state);
  }
  if (commands_.size() >= kMaxCommandHistory) {
    throw ControlRejection("command history limit reached; restart Gateway for a new session");
  }

  commands_[request_id] = cmd;

  if (log_manager_) {
    log_manager_->audit("motion_command", "accepted_for_dispatch", {
        {"command", cmd},
        {"request_id", request_id},
        {"motion_state", current_motion_state},
    });
  }
  if (event_bus_) {
    event_bus_->publish("command.dispatched", {
        {"command", cmd},
        {"request_id", request_id},
    });
  }
  return cmd;
}

void CommandDispatcher::validateAndRecordRequestId(const std::string& request_id,
                                                     const std::string& action_label) {
  if (request_id.empty() || request_id.size() > kMaxRequestIdLen) {
    throw InvalidRequestError("request_id is required");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (commands_.find(request_id) != commands_.end() || commands_.size() >= kMaxCommandHistory) {
    throw ControlRejection("duplicate command or command history limit reached");
  }
  commands_[request_id] = action_label;
  if (log_manager_) {
    log_manager_->audit(action_label, "recorded", {{"request_id", request_id}});
  }
}

bool CommandDispatcher::hasRequestId(const std::string& request_id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return commands_.find(request_id) != commands_.end();
}

std::size_t CommandDispatcher::historySize() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return commands_.size();
}

void CommandDispatcher::clearHistory() {
  std::lock_guard<std::mutex> lock(mutex_);
  commands_.clear();
}

}  // namespace sky_sentinel_gcs::core
