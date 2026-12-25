#pragma once

#include <stdexcept>
#include <string>

namespace sky_sentinel_gcs::core {

class ControlRejection : public std::runtime_error {
 public:
  explicit ControlRejection(const std::string& msg) : std::runtime_error(msg) {}
};

class InvalidRequestError : public std::invalid_argument {
 public:
  explicit InvalidRequestError(const std::string& msg) : std::invalid_argument(msg) {}
};

class ServiceUnavailableError : public std::runtime_error {
 public:
  explicit ServiceUnavailableError(const std::string& msg) : std::runtime_error(msg) {}
};

}  // namespace sky_sentinel_gcs::core
