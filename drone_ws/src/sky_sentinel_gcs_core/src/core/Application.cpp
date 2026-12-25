#include "sky_sentinel_gcs/core/Application.hpp"

#include <csignal>
#include <iostream>

#include <rclcpp/rclcpp.hpp>

#include "sky_sentinel_gcs/communication/ROS2Bridge.hpp"
#include "sky_sentinel_gcs/gateway/LocalApiServer.hpp"

namespace sky_sentinel_gcs::core {

namespace {
Application* g_app_instance = nullptr;

void signalHandler(int) {
  if (g_app_instance) {
    g_app_instance->requestShutdown();
  }
}
}  // namespace

Application::Application() {
  g_app_instance = this;
}

Application::~Application() {
  if (g_app_instance == this) {
    g_app_instance = nullptr;
  }
}

void Application::requestShutdown() {
  shutdown_requested_.store(true);
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

int Application::run(int argc, char** argv) {
  auto config = std::make_shared<ConfigManager>();
  config->loadFromEnvironment();
  config->applyCliArgs(argc, argv);

  // Phase 1: Init Toolbox
  toolbox_.init(config);

  // Initialize ROS 2
  rclcpp::init(argc, argv);
  bridge_ = std::make_shared<communication::ROS2Bridge>(toolbox_);

  // Phase 2: Wire Toolbox
  toolbox_.wire(bridge_);

  auto api_server = std::make_shared<gateway::LocalApiServer>(
      toolbox_, config->httpHost(), config->httpPort());
  toolbox_.setApiServer(api_server);

  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  api_server->start();
  std::cout << "sky_sentinel_gcs_core listening http://"
            << config->httpHost() << ":" << api_server->port()
            << " mode=" << config->modeString() << std::endl;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(bridge_);
  executor.spin();

  api_server->stop();
  bridge_.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}

}  // namespace sky_sentinel_gcs::core
