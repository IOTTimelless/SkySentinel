#include "sky_sentinel_gcs/core/StateStore.hpp"

namespace sky_sentinel_gcs::core {

StateStore::StateStore(double online_timeout_s)
    : online_timeout_s_(online_timeout_s) {
  started_at_wall_ = std::chrono::duration<double>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();
}

void StateStore::setGatewayMetadata(const ConfigManager& config) {
  std::lock_guard<std::mutex> lock(mutex_);
  mode_str_ = config.modeString();
  session_id_ = config.sessionId();
  online_timeout_s_ = config.statusTimeoutS();
  vertical_pad_ = (config.mode() == GatewayMode::SITL_CONTROL) && config.verticalPad();
  return_home_available_ = (config.mode() == GatewayMode::SITL_CONTROL) && config.homeWorld().has_value();
}

void StateStore::setOnlineTimeoutS(double timeout_s) {
  std::lock_guard<std::mutex> lock(mutex_);
  online_timeout_s_ = timeout_s;
}

void StateStore::recordSource(const std::string& key,
                              const std::string& topic,
                              const std::string& msg_type,
                              const std::string& frame_id,
                              std::optional<double> ros_time,
                              std::optional<Clock::time_point> now_override) {
  const auto mono_now = now_override.value_or(Clock::now());
  const double wall_now = std::chrono::duration<double>(
                              std::chrono::system_clock::now().time_since_epoch())
                              .count();
  std::lock_guard<std::mutex> lock(mutex_);
  auto& rec = sources_[key];
  rec.topic = topic;
  rec.type = msg_type;
  rec.frame_id = frame_id;
  rec.ros_time = ros_time;
  rec.received_at = wall_now;
  rec.received_monotonic = mono_now;
  rec.sequence += 1;
  rec.forced_offline = false;
}

void StateStore::recordTfProbe(const std::string& target_frame,
                               bool online,
                               std::optional<Clock::time_point> now_override) {
  const auto mono_now = now_override.value_or(Clock::now());
  const double wall_now = std::chrono::duration<double>(
                              std::chrono::system_clock::now().time_since_epoch())
                              .count();
  std::lock_guard<std::mutex> lock(mutex_);
  auto& rec = sources_["tf"];
  rec.topic = "/tf";
  rec.type = "tf2_msgs/msg/TFMessage";
  rec.frame_id = target_frame;
  rec.ros_time = std::nullopt;
  rec.received_at = wall_now;
  rec.received_monotonic = online ? mono_now : (mono_now - std::chrono::seconds(10));
  rec.sequence = 1;
  rec.forced_offline = !online;
}

void StateStore::setPayload(const std::string& key, const nlohmann::json& payload) {
  std::lock_guard<std::mutex> lock(mutex_);
  payloads_[key] = payload;
}

void StateStore::setMapLayers(const nlohmann::json& payload) {
  std::lock_guard<std::mutex> lock(mutex_);
  map_layers_cache_ = payload;
  nlohmann::json heights = nlohmann::json::array();
  if (payload.contains("layers") && payload["layers"].is_array()) {
    for (const auto& layer : payload["layers"]) {
      heights.push_back(layer.value("z_world", nlohmann::json(nullptr)));
    }
  }
  map_layers_meta_ = nlohmann::json{
      {"map_version", payload.value("map_version", nlohmann::json(nullptr))},
      {"frame_id", payload.value("frame_id", "world")},
      {"resolution", payload.value("resolution", nlohmann::json(nullptr))},
      {"width", payload.value("width", nlohmann::json(nullptr))},
      {"height", payload.value("height", nlohmann::json(nullptr))},
      {"origin_world", payload.value("origin_world", nlohmann::json(nullptr))},
      {"bounds_world", payload.value("bounds_world", nlohmann::json(nullptr))},
      {"robot_radius_m", payload.value("robot_radius_m", nlohmann::json(nullptr))},
      {"default_z_world", payload.value("default_z_world", nlohmann::json(nullptr))},
      {"heights_world", heights},
  };
}

void StateStore::updateMotion(const vehicle::MotionSnapshot& motion, const std::string& frame_id) {
  vehicle_.updateMotion(motion, frame_id);
}

void StateStore::updateOdom(const vehicle::OdomSnapshot& odom, double ros_time) {
  vehicle_.updateOdom(odom, ros_time);
}

void StateStore::updateImu(const vehicle::ImuSnapshot& imu) {
  vehicle_.updateImu(imu);
}

nlohmann::json StateStore::snapshot(std::optional<Clock::time_point> now_override) const {
  const auto now = now_override.value_or(Clock::now());
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json out = {
      {"schema_version", "gcs.state.v1"},
      {"mode", mode_str_},
      {"gateway", {
                      {"mode", mode_str_},
                      {"source", "sky_sentinel_gcs_core"},
                      {"started_at", started_at_wall_},
                      {"session_id", session_id_},
                      {"vertical_pad", vertical_pad_},
                      {"return_home_available", return_home_available_},
                  }},
      {"motion", vehicle_.motionJson()},
      {"odom", vehicle_.odomJson()},
      {"trajectory", vehicle_.trajectoryJson()},
      {"world_trajectory", vehicle_.worldTrajectoryJson()},
      {"imu", vehicle_.imuJson()},
      {"pointcloud", nullptr},
      {"map_slice", nullptr},
      {"map_layers_meta", map_layers_meta_.is_null() ? nlohmann::json(nullptr) : map_layers_meta_},
      {"camera", {{"available", false}}},
      {"camera_info", nullptr},
      {"mission", nullptr},
      {"mission_state", nullptr},
      {"mission_request", nullptr},
      {"exploration", nullptr},
      {"map_handover", nullptr},
      {"perception_result", nullptr},
      {"clock", nullptr},
      {"mission_targets", nlohmann::json::array()},
      {"health", nlohmann::json::object()},
      {"sources", nlohmann::json::object()},
  };

  for (const auto& [k, v] : payloads_) {
    out[k] = v;
  }

  for (const auto& [key, rec] : sources_) {
    const double age_s = std::chrono::duration<double>(now - rec.received_monotonic).count();
    const bool online = (!rec.forced_offline) && (age_s >= 0.0) && (age_s < online_timeout_s_);
    nlohmann::json src = {
        {"topic", rec.topic},
        {"type", rec.type},
        {"frame_id", rec.frame_id},
        {"ros_time", rec.ros_time.has_value() ? nlohmann::json(*rec.ros_time) : nlohmann::json(nullptr)},
        {"received_at", rec.received_at},
        {"sequence", rec.sequence},
        {"age_s", age_s},
        {"online", online},
    };
    out["sources"][key] = src;
    out["health"][key] = online;
    if (!online) {
      if (key == "camera") {
        out["camera"] = nlohmann::json{{"available", false}};
      } else {
        out[key] = nullptr;
      }
      if (key == "odom") {
        out["trajectory"] = nlohmann::json::array();
      }
      if (key == "motion") {
        out["world_trajectory"] = nlohmann::json::array();
      }
    }
  }

  return out;
}

nlohmann::json StateStore::mapLayersSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (map_layers_cache_.is_null() || map_layers_cache_.empty()) {
    return nlohmann::json{{"available", false}, {"layers", nlohmann::json::array()}};
  }
  nlohmann::json out = map_layers_cache_;
  out["available"] = true;
  return out;
}

bool StateStore::hasMapLayers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return !map_layers_cache_.is_null() && !map_layers_cache_.empty();
}

std::optional<double> StateStore::sourceAgeS(const std::string& key,
                                             std::optional<Clock::time_point> now_override) const {
  const auto now = now_override.value_or(Clock::now());
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = sources_.find(key);
  if (it == sources_.end()) {
    return std::nullopt;
  }
  return std::chrono::duration<double>(now - it->second.received_monotonic).count();
}

bool StateStore::isSourceOnline(const std::string& key,
                                std::optional<Clock::time_point> now_override) const {
  const auto now = now_override.value_or(Clock::now());
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = sources_.find(key);
  if (it == sources_.end() || it->second.forced_offline) {
    return false;
  }
  const double age_s = std::chrono::duration<double>(now - it->second.received_monotonic).count();
  return age_s >= 0.0 && age_s < online_timeout_s_;
}

std::optional<vehicle::MotionSnapshot> StateStore::latestMotion() const {
  if (!vehicle_.hasMotion()) {
    return std::nullopt;
  }
  return vehicle_.motion();
}

nlohmann::json StateStore::latestPayload(const std::string& key) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = payloads_.find(key);
  if (it == payloads_.end()) {
    return nullptr;
  }
  return it->second;
}

void StateStore::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  vehicle_.reset();
  sources_.clear();
  payloads_.clear();
  map_layers_cache_ = nullptr;
  map_layers_meta_ = nullptr;
}

}  // namespace sky_sentinel_gcs::core
