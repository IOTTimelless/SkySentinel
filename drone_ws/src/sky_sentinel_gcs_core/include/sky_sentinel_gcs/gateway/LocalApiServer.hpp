#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include <boost/asio.hpp>
#include <nlohmann/json.hpp>

#include "sky_sentinel_gcs/core/Toolbox.hpp"

namespace sky_sentinel_gcs::gateway {

class LocalApiServer {
 public:
  LocalApiServer(core::Toolbox& toolbox, const std::string& host, int port);
  ~LocalApiServer();

  LocalApiServer(const LocalApiServer&) = delete;
  LocalApiServer& operator=(const LocalApiServer&) = delete;

  void start();
  void stop();

  int port() const { return port_; }
  bool isRunning() const { return running_.load(); }

  /// Public request router (also usable directly in unit tests).
  std::pair<int, nlohmann::json> handleRequest(const std::string& method,
                                               const std::string& target,
                                               const std::string& body) const;

 private:
  void acceptLoop();
  void handleSession(boost::asio::ip::tcp::socket socket);

  core::Toolbox& toolbox_;
  std::string host_;
  int port_;

  boost::asio::io_context io_context_;
  std::unique_ptr<boost::asio::ip::tcp::acceptor> acceptor_;
  std::thread server_thread_;
  std::atomic<bool> running_{false};
};

}  // namespace sky_sentinel_gcs::gateway
