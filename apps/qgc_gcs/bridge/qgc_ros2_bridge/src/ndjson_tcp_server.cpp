#include "qgc_ros2_bridge/ndjson_tcp_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <vector>

namespace skysentinel::bridge {

NdjsonTcpServer::NdjsonTcpServer(std::string bind_host, std::uint16_t port)
    : bind_host_(std::move(bind_host)), requested_port_(port) {}

NdjsonTcpServer::~NdjsonTcpServer() {
    stop();
}

void NdjsonTcpServer::set_line_handler(LineHandler handler) {
    handler_ = std::move(handler);
}

bool NdjsonTcpServer::start() {
    if (running_.load()) {
        return true;
    }

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        return false;
    }

    int opt = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(requested_port_);
    if (::inet_pton(AF_INET, bind_host_.c_str(), &addr.sin_addr) != 1) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }

    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }

    socklen_t addr_len = sizeof(addr);
    if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &addr_len) == 0) {
        bound_port_.store(ntohs(addr.sin_port));
    }

    if (::listen(listen_fd_, 16) < 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }

    running_.store(true);
    accept_thread_ = std::thread(&NdjsonTcpServer::accept_loop, this);
    return true;
}

void NdjsonTcpServer::stop() {
    if (!running_.exchange(false)) {
        return;
    }

    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
        ::close(listen_fd_);
        listen_fd_ = -1;
    }

    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }

    std::vector<std::shared_ptr<ClientSession>> sessions;
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        sessions.reserve(clients_.size());
        for (auto& kv : clients_) {
            sessions.push_back(kv.second);
        }
        clients_.clear();
    }

    for (auto& s : sessions) {
        s->closed.store(true);
        if (s->fd >= 0) {
            ::shutdown(s->fd, SHUT_RDWR);
            ::close(s->fd);
            s->fd = -1;
        }
        if (s->reader_thread.joinable()) {
            s->reader_thread.join();
        }
    }
}

std::size_t NdjsonTcpServer::client_count() const {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    return clients_.size();
}

void NdjsonTcpServer::broadcast(const std::string& json_line) {
    std::string payload = json_line;
    if (payload.empty() || payload.back() != '\n') {
        payload.push_back('\n');
    }

    std::vector<std::shared_ptr<ClientSession>> snapshot;
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        snapshot.reserve(clients_.size());
        for (const auto& kv : clients_) {
            snapshot.push_back(kv.second);
        }
    }

    for (auto& session : snapshot) {
        if (session->closed.load()) {
            continue;
        }
        std::lock_guard<std::mutex> wlock(session->write_mutex);
        if (session->closed.load() || session->fd < 0) {
            continue;
        }
        if (!write_all_locked(session->fd, payload.data(), payload.size())) {
            session->closed.store(true);
            ::shutdown(session->fd, SHUT_RDWR);
        }
    }
}

bool NdjsonTcpServer::send_to_client(std::uint64_t client_id, const std::string& json_line) {
    std::shared_ptr<ClientSession> session;
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        auto it = clients_.find(client_id);
        if (it == clients_.end()) {
            return false;
        }
        session = it->second;
    }

    std::string payload = json_line;
    if (payload.empty() || payload.back() != '\n') {
        payload.push_back('\n');
    }

    std::lock_guard<std::mutex> wlock(session->write_mutex);
    if (session->closed.load() || session->fd < 0) {
        return false;
    }
    return write_all_locked(session->fd, payload.data(), payload.size());
}

void NdjsonTcpServer::accept_loop() {
    while (running_.load()) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client_fd = ::accept(
            listen_fd_, reinterpret_cast<sockaddr*>(&client_addr), &client_len);
        if (client_fd < 0) {
            if (errno == EINTR && running_.load()) {
                continue;
            }
            break;
        }

        int nodelay = 1;
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        auto session = std::make_shared<ClientSession>();
        session->fd = client_fd;

        {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            session->id = next_client_id_++;
            clients_[session->id] = session;
        }

        session->reader_thread = std::thread(
            &NdjsonTcpServer::client_read_loop, this, session);
    }
}

void NdjsonTcpServer::client_read_loop(std::shared_ptr<ClientSession> session) {
    std::string buffer;
    buffer.reserve(4096);
    char chunk[4096];

    while (running_.load() && !session->closed.load()) {
        const ssize_t n = ::recv(session->fd, chunk, sizeof(chunk), 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            break;
        }

        buffer.append(chunk, static_cast<std::size_t>(n));
        if (buffer.size() > ipc::v1::kMaxNdjsonLineBytes) {
            // Line exceeds 4 MiB safety limit: disconnect abusive/corrupted client.
            break;
        }

        std::size_t pos = 0;
        while ((pos = buffer.find('\n')) != std::string::npos) {
            std::string line = buffer.substr(0, pos);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            buffer.erase(0, pos + 1);

            if (line.empty() || !handler_) {
                continue;
            }

            std::string reply = handler_(session->id, line);
            if (!reply.empty()) {
                if (reply.back() != '\n') {
                    reply.push_back('\n');
                }
                std::lock_guard<std::mutex> wlock(session->write_mutex);
                if (!session->closed.load() && session->fd >= 0) {
                    if (!write_all_locked(session->fd, reply.data(), reply.size())) {
                        session->closed.store(true);
                        break;
                    }
                }
            }
        }
    }

    session->closed.store(true);
    {
        std::lock_guard<std::mutex> wlock(session->write_mutex);
        if (session->fd >= 0) {
            ::shutdown(session->fd, SHUT_RDWR);
            ::close(session->fd);
            session->fd = -1;
        }
    }

    // If still running, detach from active clients map cleanly.
    if (running_.load()) {
        remove_client(session->id);
    }
}

bool NdjsonTcpServer::write_all_locked(int fd, const char* data, std::size_t len) {
    std::size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            return false;
        }
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

void NdjsonTcpServer::remove_client(std::uint64_t client_id) {
    std::shared_ptr<ClientSession> removed;
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        auto it = clients_.find(client_id);
        if (it != clients_.end()) {
            removed = it->second;
            clients_.erase(it);
        }
    }
    if (removed && removed->reader_thread.get_id() == std::this_thread::get_id()) {
        removed->reader_thread.detach();
    }
}

}  // namespace skysentinel::bridge
