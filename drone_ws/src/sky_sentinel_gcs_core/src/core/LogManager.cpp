#include "sky_sentinel_gcs/core/LogManager.hpp"

#include <algorithm>

namespace sky_sentinel_gcs::core {

LogManager::LogManager(std::size_t capacity)
    : capacity_(capacity > 0 ? capacity : 1) {}

void LogManager::log(LogLevel level,
                     const std::string& category,
                     const std::string& message,
                     const nlohmann::json& metadata) {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const double ts = std::chrono::duration<double>(now).count();
  std::lock_guard<std::mutex> lock(mutex_);
  if (entries_.size() >= capacity_) {
    entries_.pop_front();
  }
  entries_.push_back(LogEntry{next_seq_++, ts, level, category, message, metadata});
}

void LogManager::audit(const std::string& action,
                       const std::string& outcome,
                       const nlohmann::json& detail) {
  log(LogLevel::Audit, action, outcome, detail);
}

std::vector<LogEntry> LogManager::recent(std::size_t limit) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<LogEntry> out;
  const std::size_t count = std::min(limit, entries_.size());
  out.reserve(count);
  const auto start = entries_.end() - static_cast<std::ptrdiff_t>(count);
  out.insert(out.end(), start, entries_.end());
  return out;
}

std::vector<LogEntry> LogManager::auditEntries(std::size_t limit) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<LogEntry> out;
  for (auto it = entries_.rbegin(); it != entries_.rend() && out.size() < limit; ++it) {
    if (it->level == LogLevel::Audit) {
      out.push_back(*it);
    }
  }
  std::reverse(out.begin(), out.end());
  return out;
}

std::size_t LogManager::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return entries_.size();
}

void LogManager::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  entries_.clear();
}

std::string LogManager::levelToString(LogLevel level) {
  switch (level) {
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info: return "INFO";
    case LogLevel::Warn: return "WARN";
    case LogLevel::Error: return "ERROR";
    case LogLevel::Audit: return "AUDIT";
  }
  return "INFO";
}

}  // namespace sky_sentinel_gcs::core
