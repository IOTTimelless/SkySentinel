#pragma once

#include <atomic>
#include <memory>

#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/Toolbox.hpp"

namespace sky_sentinel_gcs::communication {
class ROS2Bridge;
}  // namespace sky_sentinel_gcs::communication

namespace sky_sentinel_gcs::core {

class Application {
 public:
  Application();
  ~Application();

  Application(const Application&) = delete;
  Application& operator=(const Application&) = delete;

  int run(int argc, char** argv);
  void requestShutdown();

 private:
  std::atomic<bool> shutdown_requested_{false};
  Toolbox toolbox_;
  std::shared_ptr<communication::ROS2Bridge> bridge_;
};

}  // namespace sky_sentinel_gcs::core
