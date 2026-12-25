#include "sky_sentinel_gcs/core/EventBus.hpp"

#include <algorithm>

namespace sky_sentinel_gcs::core {

EventBus::SubscriptionId EventBus::subscribe(const std::string& topic, Handler handler) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto id = next_id_++;
  entries_.push_back(Entry{id, topic, std::move(handler)});
  return id;
}

void EventBus::unsubscribe(SubscriptionId id) {
  std::lock_guard<std::mutex> lock(mutex_);
  entries_.erase(
      std::remove_if(entries_.begin(), entries_.end(),
                     [id](const Entry& e) { return e.id == id; }),
      entries_.end());
}

void EventBus::publish(const std::string& topic, const nlohmann::json& payload) {
  std::vector<Handler> targets;
  std::uint64_t seq = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seq = next_seq_++;
    for (const auto& entry : entries_) {
      if (entry.topic == topic || entry.topic == "*") {
        targets.push_back(entry.handler);
      }
    }
  }
  const Event event{topic, payload, seq};
  for (const auto& handler : targets) {
    if (handler) {
      handler(event);
    }
  }
}

std::size_t EventBus::subscriberCount(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::size_t count = 0;
  for (const auto& entry : entries_) {
    if (entry.topic == topic || entry.topic == "*") {
      ++count;
    }
  }
  return count;
}

}  // namespace sky_sentinel_gcs::core
