#pragma once

#include <cstddef>
#include <mutex>
#include <string>
#include <unordered_map>

#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"

namespace sky_sentinel_gcs::core {

class CommandDispatcher {
 public:
  static constexpr std::size_t kMaxCommandHistory = 4096;
  static constexpr std::size_t kMaxRequestIdLen = 128;

  CommandDispatcher(EventBus* event_bus = nullptr, LogManager* log_manager = nullptr);

  static bool isSupportedMotionCommand(const std::string& cmd);
  static std::string normalizeCommand(const std::string& cmd);

  std::string validateAndRecordMotionCommand(const std::string& raw_command,
                                             const std::string& request_id,
                                             const std::string& current_motion_state,
                                             const ConfigManager& config,
                                             bool motion_online);

  void validateAndRecordRequestId(const std::string& request_id,
                                    const std::string& action_label);

  bool hasRequestId(const std::string& request_id) const;
  std::size_t historySize() const;
  void clearHistory();

 private:
  EventBus* event_bus_{nullptr};
  LogManager* log_manager_{nullptr};
  mutable std::mutex mutex_;
  std::unordered_map<std::string, std::string> commands_;
};

}  // namespace sky_sentinel_gcs::core
