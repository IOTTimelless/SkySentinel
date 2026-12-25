#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::bridge {

// Thread-safe loopback TCP NDJSON server (127.0.0.1:<port>).
// Isolates socket accept/read IO from ROS 2 executor callbacks.
class NdjsonTcpServer {
public:
    using LineHandler = std::function<std::string(std::uint64_t client_id, const std::string& line)>;

    NdjsonTcpServer(
        std::string bind_host = std::string(ipc::v1::kDefaultHost),
        std::uint16_t port = ipc::v1::kDefaultPort);
    ~NdjsonTcpServer();

    NdjsonTcpServer(const NdjsonTcpServer&) = delete;
    NdjsonTcpServer& operator=(const NdjsonTcpServer&) = delete;

    void set_line_handler(LineHandler handler);

    // Starts listening socket & accept thread. Returns true on success.
    // Pass port=0 in constructor to bind an ephemeral port (query via bound_port()).
    bool start();

    // Stops accepting, closes all clients, joins all threads.
    void stop();

    bool is_running() const noexcept { return running_.load(); }
    std::uint16_t bound_port() const noexcept { return bound_port_.load(); }
    std::size_t client_count() const;

    // Sends a single NDJSON line (appends '\n' if missing) to all connected clients.
    void broadcast(const std::string& json_line);

    // Sends a single NDJSON line to one client.
    bool send_to_client(std::uint64_t client_id, const std::string& json_line);

private:
    struct ClientSession {
        std::uint64_t id = 0;
        int fd = -1;
        std::mutex write_mutex;
        std::atomic<bool> closed{false};
        std::thread reader_thread;
    };

    void accept_loop();
    void client_read_loop(std::shared_ptr<ClientSession> session);
    bool write_all_locked(int fd, const char* data, std::size_t len);
    void remove_client(std::uint64_t client_id);

    std::string bind_host_;
    std::uint16_t requested_port_;
    std::atomic<std::uint16_t> bound_port_{0};
    std::atomic<bool> running_{false};
    int listen_fd_ = -1;

    LineHandler handler_;
    std::thread accept_thread_;

    mutable std::mutex clients_mutex_;
    std::uint64_t next_client_id_ = 1;
    std::unordered_map<std::uint64_t, std::shared_ptr<ClientSession>> clients_;
};

}  // namespace skysentinel::bridge
