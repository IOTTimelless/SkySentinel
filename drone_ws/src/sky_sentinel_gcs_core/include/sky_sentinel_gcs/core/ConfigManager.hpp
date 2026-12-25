#pragma once

#include <optional>
#include <string>
#include <vector>

namespace sky_sentinel_gcs::core {

enum class GatewayMode {
  OBSERVE_ONLY,
  KINEMATIC,
  SITL_CONTROL
};

struct HomePose {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

class ConfigManager {
 public:
  ConfigManager() = default;

  void loadFromEnvironment();
  void applyCliArgs(int argc, char** argv);

  GatewayMode mode() const { return mode_; }
  void setMode(GatewayMode mode) { mode_ = mode; }
  std::string modeString() const;
  static GatewayMode parseMode(const std::string& value);

  double statusTimeoutS() const { return status_timeout_s_; }
  void setStatusTimeoutS(double timeout_s) { status_timeout_s_ = timeout_s; }

  bool verticalPad() const { return vertical_pad_; }
  void setVerticalPad(bool enabled) { vertical_pad_ = enabled; }

  const std::optional<HomePose>& homeWorld() const { return home_world_; }
  void setHomeWorld(const std::optional<HomePose>& home) { home_world_ = home; }

  const std::string& tfTargetFrame() const { return tf_target_frame_; }
  void setTfTargetFrame(const std::string& frame) { tf_target_frame_ = frame; }

  const std::string& httpHost() const { return http_host_; }
  int httpPort() const { return http_port_; }
  void setHttpPort(int port) { http_port_ = port; }

  const std::string& sessionId() const { return session_id_; }
  void setSessionId(const std::string& id) { session_id_ = id; }

  const std::vector<std::string>& requiredServices() const { return required_services_; }
  void setRequiredServices(const std::vector<std::string>& services) { required_services_ = services; }

 private:
  GatewayMode mode_{GatewayMode::SITL_CONTROL};
  double status_timeout_s_{2.0};
  bool vertical_pad_{false};
  std::optional<HomePose> home_world_;
  std::string tf_target_frame_{"camera_init"};
  std::string http_host_{"127.0.0.1"};
  int http_port_{8770};
  std::string session_id_;
  std::vector<std::string> required_services_;
};

}  // namespace sky_sentinel_gcs::core
