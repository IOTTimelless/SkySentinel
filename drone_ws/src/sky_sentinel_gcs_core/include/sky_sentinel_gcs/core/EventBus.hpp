#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

namespace sky_sentinel_gcs::core {

struct Event {
  std::string topic;
  nlohmann::json payload;
  std::uint64_t seq{0};
};

class EventBus {
 public:
  using SubscriptionId = std::uint64_t;
  using Handler = std::function<void(const Event&)>;

  SubscriptionId subscribe(const std::string& topic, Handler handler);
  void unsubscribe(SubscriptionId id);
  void publish(const std::string& topic, const nlohmann::json& payload = nlohmann::json::object());

  std::size_t subscriberCount(const std::string& topic) const;

 private:
  struct Entry {
    SubscriptionId id;
    std::string topic;
    Handler handler;
  };

  mutable std::mutex mutex_;
  SubscriptionId next_id_{1};
  std::uint64_t next_seq_{1};
  std::vector<Entry> entries_;
};

}  // namespace sky_sentinel_gcs::core
