#include "sky_sentinel_gcs/gateway/LocalApiServer.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/Errors.hpp"
#include "sky_sentinel_gcs/core/HealthMonitor.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"
#include "sky_sentinel_gcs/mission/MissionManager.hpp"
#include "sky_sentinel_gcs/planning/RoutePlanningManager.hpp"

namespace sky_sentinel_gcs::gateway {

namespace {

std::string reasonPhrase(int status) {
  switch (status) {
    case 200: return "OK";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 405: return "Method Not Allowed";
    case 409: return "Conflict";
    case 503: return "Service Unavailable";
    default: return "OK";
  }
}

std::string toUpper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

std::string toLower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

}  // namespace

LocalApiServer::LocalApiServer(core::Toolbox& toolbox, const std::string& host, int port)
    : toolbox_(toolbox), host_(host), port_(port) {}

LocalApiServer::~LocalApiServer() {
  stop();
}

void LocalApiServer::start() {
  if (running_.load()) {
    return;
  }
  const auto addr = boost::asio::ip::make_address(host_);
  boost::asio::ip::tcp::endpoint endpoint(addr, static_cast<unsigned short>(port_));
  acceptor_ = std::make_unique<boost::asio::ip::tcp::acceptor>(io_context_);
  acceptor_->open(endpoint.protocol());
  acceptor_->set_option(boost::asio::ip::tcp::acceptor::reuse_address(true));
  acceptor_->bind(endpoint);
  acceptor_->listen();
  port_ = static_cast<int>(acceptor_->local_endpoint().port());

  running_.store(true);
  acceptLoop();
  server_thread_ = std::thread([this]() {
    io_context_.run();
  });
}

void LocalApiServer::stop() {
  if (!running_.exchange(false)) {
    return;
  }
  boost::system::error_code ec;
  if (acceptor_) {
    acceptor_->close(ec);
  }
  io_context_.stop();
  if (server_thread_.joinable()) {
    server_thread_.join();
  }
  acceptor_.reset();
}

void LocalApiServer::acceptLoop() {
  if (!running_.load() || !acceptor_) {
    return;
  }
  acceptor_->async_accept([this](boost::system::error_code ec, boost::asio::ip::tcp::socket socket) {
    if (!ec && running_.load()) {
      std::thread([this, s = std::move(socket)]() mutable {
        handleSession(std::move(s));
      }).detach();
    }
    if (running_.load()) {
      acceptLoop();
    }
  });
}

void LocalApiServer::handleSession(boost::asio::ip::tcp::socket socket) {
  try {
    boost::asio::streambuf buf;
    boost::system::error_code ec;
    boost::asio::read_until(socket, buf, "\r\n\r\n", ec);
    if (ec && ec != boost::asio::error::eof) {
      return;
    }

    std::istream stream(&buf);
    std::string request_line;
    if (!std::getline(stream, request_line)) {
      return;
    }
    if (!request_line.empty() && request_line.back() == '\r') {
      request_line.pop_back();
    }

    std::istringstream rl(request_line);
    std::string method, target, version;
    rl >> method >> target >> version;

    std::size_t content_length = 0;
    std::string header_line;
    while (std::getline(stream, header_line)) {
      if (!header_line.empty() && header_line.back() == '\r') {
        header_line.pop_back();
      }
      if (header_line.empty()) {
        break;
      }
      const auto colon = header_line.find(':');
      if (colon != std::string::npos) {
        const auto name = toLower(header_line.substr(0, colon));
        if (name == "content-length") {
          content_length = static_cast<std::size_t>(std::stoul(header_line.substr(colon + 1)));
        }
      }
    }

    std::string body;
    if (content_length > 0) {
      const std::size_t already = buf.size();
      if (already < content_length) {
        boost::asio::read(socket, buf, boost::asio::transfer_exactly(content_length - already), ec);
      }
      body.resize(content_length);
      stream.read(&body[0], static_cast<std::streamsize>(content_length));
    }

    const auto qpos = target.find('?');
    if (qpos != std::string::npos) {
      target = target.substr(0, qpos);
    }

    const auto [status, resp_json] = handleRequest(toUpper(method), target, body);
    const std::string payload = resp_json.dump();

    std::ostringstream resp;
    resp << "HTTP/1.1 " << status << " " << reasonPhrase(status) << "\r\n"
         << "Content-Type: application/json\r\n"
         << "Cache-Control: no-store\r\n"
         << "Connection: close\r\n"
         << "Content-Length: " << payload.size() << "\r\n\r\n"
         << payload;

    const std::string wire = resp.str();
    boost::asio::write(socket, boost::asio::buffer(wire), ec);
    socket.shutdown(boost::asio::ip::tcp::socket::shutdown_both, ec);
  } catch (...) {
    // Ignore malformed client socket errors
  }
}

std::pair<int, nlohmann::json> LocalApiServer::handleRequest(const std::string& method,
                                                             const std::string& target,
                                                             const std::string& body) const {
  if (method == "GET") {
    if (target == "/api/state") {
      return {200, toolbox_.stateStore().snapshot()};
    }
    if (target == "/api/map/layers") {
      if (!toolbox_.stateStore().hasMapLayers()) {
        return {503, nlohmann::json{{"available", false}, {"layers", nlohmann::json::array()}}};
      }
      return {200, toolbox_.stateStore().mapLayersSnapshot()};
    }
    if (target == "/api/health") {
      const auto transport = toolbox_.transport();
      const bool ros_ok = transport ? transport->rosAvailable() : false;
      const auto services = transport ? transport->serviceReadiness() : std::map<std::string, bool>{};
      return {200, core::HealthMonitor::buildHealthResponse(
                       toolbox_.stateStore(), toolbox_.config(), services, ros_ok)};
    }
    return {404, nlohmann::json{{"error", "not_found"}}};
  }

  if (method == "POST") {
    try {
      const nlohmann::json payload = body.empty() ? nlohmann::json::object() : nlohmann::json::parse(body);
      if (!payload.is_object()) {
        throw core::InvalidRequestError("expected a JSON object");
      }

      if (target == "/api/control/command") {
        auto result = toolbox_.flightManager().dispatchCommand(payload);
        const int code = result.value("accepted", false) ? 200 : 409;
        return {code, result};
      }
      if (target == "/api/control/path") {
        auto result = toolbox_.routePlanningManager().executePath(payload);
        const int code = result.value("accepted", false) ? 200 : 409;
        return {code, result};
      }
      if (target == "/api/plan/path") {
        auto result = toolbox_.routePlanningManager().planPath(payload);
        const int code = result.value("feasible", false) ? 200 : 409;
        return {code, result};
      }
      if (target == "/api/control/exploration") {
        auto result = toolbox_.flightManager().dispatchExploration(payload);
        const int code = result.value("accepted", false) ? 200 : 409;
        return {code, result};
      }
      if (target == "/api/control/mission") {
        auto result = toolbox_.missionManager().triggerMission(payload);
        const int code = result.value("accepted", false) ? 200 : 409;
        return {code, result};
      }
      return {404, nlohmann::json{{"error", "not_found"}}};
    } catch (const core::ControlRejection& exc) {
      return {409, nlohmann::json{{"accepted", false}, {"error", exc.what()}}};
    } catch (const core::InvalidRequestError& exc) {
      return {400, nlohmann::json{{"accepted", false}, {"error", std::string("invalid request: ") + exc.what()}}};
    } catch (const nlohmann::json::parse_error& exc) {
      return {400, nlohmann::json{{"accepted", false}, {"error", std::string("invalid request: ") + exc.what()}}};
    } catch (const std::exception& exc) {
      return {503, nlohmann::json{{"accepted", false}, {"error", std::string("control failure: ") + exc.what()}}};
    }
  }

  return {405, nlohmann::json{{"error", "method_not_allowed"}}};
}

}  // namespace sky_sentinel_gcs::gateway
