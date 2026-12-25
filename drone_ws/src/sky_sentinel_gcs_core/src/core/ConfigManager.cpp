#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/HealthMonitor.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace sky_sentinel_gcs::core {

namespace {

std::string toUpper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

std::string trim(const std::string& s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

}  // namespace

GatewayMode ConfigManager::parseMode(const std::string& value) {
  const auto upper = toUpper(trim(value));
  if (upper == "OBSERVE_ONLY") {
    return GatewayMode::OBSERVE_ONLY;
  }
  if (upper == "KINEMATIC") {
    return GatewayMode::KINEMATIC;
  }
  if (upper == "SITL_CONTROL") {
    return GatewayMode::SITL_CONTROL;
  }
  throw std::invalid_argument("Unsupported GCS mode: " + value);
}

std::string ConfigManager::modeString() const {
  switch (mode_) {
    case GatewayMode::OBSERVE_ONLY: return "OBSERVE_ONLY";
    case GatewayMode::KINEMATIC: return "KINEMATIC";
    case GatewayMode::SITL_CONTROL: return "SITL_CONTROL";
  }
  return "SITL_CONTROL";
}

void ConfigManager::loadFromEnvironment() {
  if (const char* env_mode = std::getenv("GCS_MODE")) {
    if (*env_mode != '\0') {
      mode_ = parseMode(env_mode);
    }
  }
  if (const char* env_port = std::getenv("GCS_CORE_PORT")) {
    if (*env_port != '\0') {
      http_port_ = std::stoi(env_port);
    }
  }
  if (const char* env_session = std::getenv("GCS_SESSION_ID")) {
    session_id_ = env_session;
  }
  if (const char* env_vpad = std::getenv("GCS_VERTICAL_PAD")) {
    vertical_pad_ = (std::string(env_vpad) == "1");
  }
  if (const char* env_tf = std::getenv("GCS_TF_TARGET_FRAME")) {
    if (*env_tf != '\0') {
      tf_target_frame_ = env_tf;
    }
  }
  if (const char* env_home = std::getenv("GCS_HOME_WORLD")) {
    if (*env_home != '\0') {
      std::stringstream ss(env_home);
      std::string item;
      std::vector<double> vals;
      while (std::getline(ss, item, ',')) {
        vals.push_back(std::stod(trim(item)));
      }
      if (vals.size() != 4 || !std::isfinite(vals[0]) || !std::isfinite(vals[1]) ||
          !std::isfinite(vals[2]) || !std::isfinite(vals[3])) {
        throw std::invalid_argument("GCS_HOME_WORLD must contain finite x,y,z,yaw");
      }
      home_world_ = HomePose{vals[0], vals[1], vals[2], vals[3]};
    }
  }
  if (const char* env_req = std::getenv("GCS_REQUIRED_SERVICES")) {
    required_services_.clear();
    std::stringstream ss(env_req);
    std::string item;
    while (std::getline(ss, item, ',')) {
      const auto cleaned = trim(item);
      if (!cleaned.empty() &&
          std::find(HealthMonitor::kServiceKeys.begin(),
                    HealthMonitor::kServiceKeys.end(),
                    cleaned) != HealthMonitor::kServiceKeys.end()) {
        required_services_.push_back(cleaned);
      }
    }
  }
}

void ConfigManager::applyCliArgs(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--port" && i + 1 < argc) {
      http_port_ = std::stoi(argv[++i]);
    } else if (arg == "--mode" && i + 1 < argc) {
      mode_ = parseMode(argv[++i]);
    } else if (arg == "--session-id" && i + 1 < argc) {
      session_id_ = argv[++i];
    } else if (arg == "--tf-target-frame" && i + 1 < argc) {
      tf_target_frame_ = argv[++i];
    }
  }
}

}  // namespace sky_sentinel_gcs::core
