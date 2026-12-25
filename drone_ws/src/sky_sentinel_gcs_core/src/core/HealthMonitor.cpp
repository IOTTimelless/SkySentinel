#include "sky_sentinel_gcs/core/HealthMonitor.hpp"

#include <sstream>

namespace sky_sentinel_gcs::core {

namespace {

bool isSourceOnline(const nlohmann::json& sources, const std::string& key) {
  if (!sources.is_object() || !sources.contains(key) || !sources[key].is_object()) {
    return false;
  }
  return sources[key].value("online", false);
}

nlohmann::json sourceHealth(const nlohmann::json& sources, const std::string& name) {
  if (!sources.is_object() || !sources.contains(name) || !sources[name].is_object()) {
    return nlohmann::json{
        {"status", "offline"},
        {"source", nullptr},
        {"age_s", nullptr},
        {"reason", "missing:" + name},
    };
  }
  const auto& item = sources[name];
  const bool online = item.value("online", false);
  nlohmann::json out = {
      {"status", online ? "online" : "offline"},
      {"source", item.contains("topic") ? item["topic"] : nlohmann::json(nullptr)},
      {"age_s", item.contains("age_s") ? item["age_s"] : nlohmann::json(nullptr)},
  };
  if (!online) {
    const bool has_topic = item.contains("topic") && item["topic"].is_string() && !item["topic"].get<std::string>().empty();
    out["reason"] = (has_topic ? "stale:" : "missing:") + name;
  }
  return out;
}

nlohmann::json combinedHealth(const nlohmann::json& sources,
                              const std::map<std::string, bool>& services,
                              const std::vector<std::string>& names,
                              const std::string& service_name,
                              bool require_all) {
  nlohmann::json items = nlohmann::json::array();
  std::vector<std::string> reasons;
  bool any_online = false;
  bool all_online = true;

  for (const auto& name : names) {
    auto s = sourceHealth(sources, name);
    const bool is_on = (s.value("status", "offline") == "online");
    any_online = any_online || is_on;
    all_online = all_online && is_on;
    if (!is_on && s.contains("reason")) {
      reasons.push_back(s["reason"].get<std::string>());
    }
    items.push_back(std::move(s));
  }

  bool online = require_all ? all_online : any_online;
  if (!require_all && any_online) {
    reasons.clear();
  }
  if (!service_name.empty()) {
    const auto it = services.find(service_name);
    if (it == services.end() || !it->second) {
      online = false;
      reasons.push_back("service_missing:" + service_name);
    }
  }

  nlohmann::json out = {
      {"status", online ? "online" : "offline"},
      {"sources", items},
      {"service", service_name.empty() ? nlohmann::json(nullptr) : nlohmann::json(service_name)},
  };
  if (!online && !reasons.empty()) {
    std::ostringstream oss;
    for (std::size_t i = 0; i < reasons.size(); ++i) {
      if (i > 0) oss << ";";
      oss << reasons[i];
    }
    out["reason"] = oss.str();
  }
  return out;
}

}  // namespace

bool HealthMonitor::gatewayHealth(const nlohmann::json& state_snapshot, bool ros_available) {
  if (!ros_available) {
    return false;
  }
  const auto& sources = state_snapshot.contains("sources") ? state_snapshot["sources"] : nlohmann::json::object();
  for (const char* key : kRequiredSources) {
    if (!isSourceOnline(sources, key)) {
      return false;
    }
  }
  if (!state_snapshot.contains("motion") || !state_snapshot["motion"].is_object()) {
    return false;
  }
  return state_snapshot["motion"].value("health_ok", false);
}

std::string HealthMonitor::systemState(const nlohmann::json& state_snapshot,
                                       const std::map<std::string, bool>& services,
                                       const std::vector<std::string>& required_services,
                                       bool ros_available) {
  if (!ros_available) {
    return "ERROR";
  }
  const auto& sources = state_snapshot.contains("sources") ? state_snapshot["sources"] : nlohmann::json::object();
  bool required_online = true;
  bool any_observed = false;
  for (const char* key : kRequiredSources) {
    const bool on = isSourceOnline(sources, key);
    required_online = required_online && on;
    any_observed = any_observed || on;
  }

  bool services_online = true;
  if (required_services.empty()) {
    for (const char* key : kServiceKeys) {
      const auto it = services.find(key);
      if (it == services.end() || !it->second) {
        services_online = false;
        break;
      }
    }
  } else {
    for (const auto& key : required_services) {
      const auto it = services.find(key);
      if (it == services.end() || !it->second) {
        services_online = false;
        break;
      }
    }
  }

  const bool motion_healthy = state_snapshot.contains("motion") &&
                              state_snapshot["motion"].is_object() &&
                              state_snapshot["motion"].value("health_ok", false);

  if (required_online && services_online && motion_healthy) {
    return "READY";
  }
  return any_observed ? "DEGRADED" : "INITIALIZING";
}

nlohmann::json HealthMonitor::moduleHealth(const nlohmann::json& state_snapshot,
                                           const std::map<std::string, bool>& services) {
  const auto& sources = state_snapshot.contains("sources") ? state_snapshot["sources"] : nlohmann::json::object();

  nlohmann::json imu_health;
  if (sources.is_object() && sources.contains("imu") && sources["imu"].is_object()) {
    imu_health = sourceHealth(sources, "imu");
  } else {
    imu_health = {
        {"status", "unavailable"},
        {"reason", "no independent IMU topic observed by gateway"},
    };
  }

  return nlohmann::json{
      {"gazebo", sourceHealth(sources, "clock")},
      {"mid360", sourceHealth(sources, "pointcloud")},
      {"fast_lio", combinedHealth(sources, services, {"odom", "tf"}, "", true)},
      {"navigation", combinedHealth(sources, services, {"map_slice"}, "plan_route", true)},
      {"mission", combinedHealth(sources, services, {"mission", "mission_state"}, "mission_trigger", false)},
      {"perception", combinedHealth(sources, services, {"camera", "camera_info"}, "inspect_device", true)},
      {"imu", imu_health},
  };
}

nlohmann::json HealthMonitor::buildHealthResponse(const StateStore& store,
                                                  const ConfigManager& config,
                                                  const std::map<std::string, bool>& services,
                                                  bool ros_available) {
  const auto data = store.snapshot();
  const auto& sources = data.contains("sources") ? data["sources"] : nlohmann::json::object();

  nlohmann::json required_sources = nlohmann::json::object();
  std::vector<std::string> reasons;
  for (const char* key : kRequiredSources) {
    const bool online = isSourceOnline(sources, key);
    required_sources[key] = online;
    if (!online) {
      reasons.push_back(std::string("source:") + key);
    }
  }

  std::vector<std::string> req_svcs = config.requiredServices();
  if (req_svcs.empty()) {
    for (const char* key : kServiceKeys) {
      req_svcs.emplace_back(key);
    }
  }

  nlohmann::json required_services_json = nlohmann::json::object();
  for (const auto& key : req_svcs) {
    const auto it = services.find(key);
    const bool ok = (it != services.end() && it->second);
    required_services_json[key] = ok;
    if (!ok) {
      reasons.push_back("service:" + key);
    }
  }

  const bool motion_ok = data.contains("motion") && data["motion"].is_object() &&
                         data["motion"].value("health_ok", false);
  if (!motion_ok) {
    reasons.push_back("motion:health_ok=false");
  }

  nlohmann::json services_json = nlohmann::json::object();
  for (const char* key : kServiceKeys) {
    const auto it = services.find(key);
    services_json[key] = (it != services.end() && it->second);
  }

  const bool gw_ok = gatewayHealth(data, ros_available) && reasons.empty();
  const auto sys_state = systemState(data, services, req_svcs, ros_available);

  return nlohmann::json{
      {"ok", gw_ok},
      {"system_state", sys_state},
      {"mode", config.modeString()},
      {"ros", ros_available},
      {"sources", sources},
      {"required_sources", required_sources},
      {"services", services_json},
      {"required_services", required_services_json},
      {"modules", moduleHealth(data, services)},
      {"reasons", reasons},
  };
}

}  // namespace sky_sentinel_gcs::core
