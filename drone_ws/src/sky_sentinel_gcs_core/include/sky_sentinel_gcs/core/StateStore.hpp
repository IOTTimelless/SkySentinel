#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/vehicle/VehicleModel.hpp"

namespace sky_sentinel_gcs::core {

struct SourceRecord {
  std::string topic;
  std::string type;
  std::string frame_id;
  std::optional<double> ros_time;
  double received_at{0.0};
  std::chrono::steady_clock::time_point received_monotonic;
  std::uint64_t sequence{0};
  bool forced_offline{false};
};

class StateStore {
 public:
  using Clock = std::chrono::steady_clock;

  explicit StateStore(double online_timeout_s = 2.0);

  void setGatewayMetadata(const ConfigManager& config);
  void setClockOffsetNow(Clock::time_point now);
  void setOnlineTimeoutS(double timeout_s);

  void recordSource(const std::string& key,
                    const std::string& topic,
                    const std::string& msg_type,
                    const std::string& frame_id,
                    std::optional<double> ros_time,
                    std::optional<Clock::time_point> now_override = std::nullopt);

  void recordTfProbe(const std::string& target_frame,
                     bool online,
                     std::optional<Clock::time_point> now_override = std::nullopt);

  void setPayload(const std::string& key, const nlohmann::json& payload);
  void setMapLayers(const nlohmann::json& payload);

  void updateMotion(const vehicle::MotionSnapshot& motion, const std::string& frame_id);
  void updateOdom(const vehicle::OdomSnapshot& odom, double ros_time);
  void updateImu(const vehicle::ImuSnapshot& imu);

  nlohmann::json snapshot(std::optional<Clock::time_point> now_override = std::nullopt) const;
  nlohmann::json mapLayersSnapshot() const;
  bool hasMapLayers() const;

  std::optional<double> sourceAgeS(const std::string& key,
                                   std::optional<Clock::time_point> now_override = std::nullopt) const;
  bool isSourceOnline(const std::string& key,
                      std::optional<Clock::time_point> now_override = std::nullopt) const;
  std::optional<vehicle::MotionSnapshot> latestMotion() const;
  nlohmann::json latestPayload(const std::string& key) const;

  void reset();

 private:
  double online_timeout_s_{2.0};
  mutable std::mutex mutex_;
  double started_at_wall_{0.0};
  std::string mode_str_{"SITL_CONTROL"};
  std::string session_id_;
  bool vertical_pad_{false};
  bool return_home_available_{false};

  vehicle::VehicleModel vehicle_;
  std::unordered_map<std::string, SourceRecord> sources_;
  std::unordered_map<std::string, nlohmann::json> payloads_;
  nlohmann::json map_layers_cache_;
  nlohmann::json map_layers_meta_;
};

}  // namespace sky_sentinel_gcs::core
