#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "qgc_ros2_bridge/ndjson_tcp_server.hpp"
#include "qgc_ros2_bridge/ros2_backend.hpp"
#include "qgc_ros2_bridge/rpc_dispatcher.hpp"
#include "qgc_ros2_bridge/safety_gate.hpp"

namespace {
std::atomic<bool> g_stop_requested{false};
void handle_signal(int /*sig*/) {
    g_stop_requested.store(true);
    rclcpp::shutdown();
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    std::signal(SIGPIPE, SIG_IGN);

    rclcpp::init(argc, argv);

    std::string bind_host = std::string(skysentinel::ipc::v1::kDefaultHost);
    std::uint16_t port = skysentinel::ipc::v1::kDefaultPort;

    if (const char* env_port = std::getenv("QGC_BRIDGE_PORT")) {
        const int parsed = std::atoi(env_port);
        if (parsed > 0 && parsed <= 65535) {
            port = static_cast<std::uint16_t>(parsed);
        }
    }

    skysentinel::bridge::SafetyGate gate;
    skysentinel::bridge::NdjsonTcpServer server(bind_host, port);

    auto backend = std::make_shared<skysentinel::bridge::Ros2BridgeBackend>(
        gate,
        [&server](const std::string& ndjson_line) { server.broadcast(ndjson_line); });

    skysentinel::bridge::RpcDispatcher dispatcher(gate, *backend);
    server.set_line_handler(
        [&dispatcher](std::uint64_t /*client_id*/, const std::string& line) {
            return dispatcher.handle_line(line);
        });

    if (!server.start()) {
        RCLCPP_FATAL(
            backend->get_logger(),
            "Failed to start NDJSON TCP server on %s:%u",
            bind_host.c_str(),
            static_cast<unsigned>(port));
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(
        backend->get_logger(),
        "NDJSON TCP server listening on %s:%u",
        bind_host.c_str(),
        static_cast<unsigned>(server.bound_port()));

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(backend);
    executor.spin();

    server.stop();
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
