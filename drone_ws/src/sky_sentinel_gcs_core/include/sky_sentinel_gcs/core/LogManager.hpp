#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace sky_sentinel_gcs::core {

enum class LogLevel {
  Debug,
  Info,
  Warn,
  Error,
  Audit
};

struct LogEntry {
  std::uint64_t seq{0};
  double timestamp_s{0.0};
  LogLevel level{LogLevel::Info};
  std::string category;
  std::string message;
  nlohmann::json metadata;
};

class LogManager {
 public:
  explicit LogManager(std::size_t capacity = 1024);

  void log(LogLevel level,
           const std::string& category,
           const std::string& message,
           const nlohmann::json& metadata = nlohmann::json::object());

  void audit(const std::string& action,
             const std::string& outcome,
             const nlohmann::json& detail = nlohmann::json::object());

  std::vector<LogEntry> recent(std::size_t limit = 100) const;
  std::vector<LogEntry> auditEntries(std::size_t limit = 100) const;
  std::size_t size() const;
  void clear();

  static std::string levelToString(LogLevel level);

 private:
  std::size_t capacity_;
  mutable std::mutex mutex_;
  std::uint64_t next_seq_{1};
  std::deque<LogEntry> entries_;
};

}  // namespace sky_sentinel_gcs::core
