#pragma once

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_set>

#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::bridge {

struct GateDecision {
    ipc::v1::ErrorCode error_code = ipc::v1::ErrorCode::OK;
    std::string message;

    bool ok() const noexcept { return error_code == ipc::v1::ErrorCode::OK; }
};

struct GateSnapshot {
    bool motion_received = false;
    bool motion_fresh = false;
    std::int64_t motion_age_ms = -1;
    ipc::v1::BackendMode backend_mode = ipc::v1::BackendMode::UNKNOWN;
    bool health_ok = false;
    std::string active_map_version;
};

class SafetyGate {
public:
    explicit SafetyGate(
        std::uint32_t stale_ms = ipc::v1::kMotionStatusStaleMs,
        std::size_t idempotency_capacity = ipc::v1::kIdempotencyCacheCapacity);

    // Update authoritative motion state from /sky_sentinel/motion/status
    void update_motion_status(
        ipc::v1::BackendMode mode,
        bool health_ok,
        std::int64_t now_monotonic_ms);

    // Update active map version from /sky_sentinel/navigation/map_slice
    void update_map_version(std::string map_version);

    // Inspect current gate state for bridge.health notifications
    GateSnapshot snapshot(std::int64_t now_monotonic_ms) const;

    // Evaluate a write-control RPC against all fail-closed invariants:
    // 1. Non-empty idempotency_key
    // 2. MotionStatus received and fresh (<= stale_ms)
    // 3. backend_mode != OBSERVE_ONLY && != UNKNOWN
    // 4. health_ok == true (except motion.command ABORT)
    // 5. expected_map_version matches active_map_version (when expected is non-empty)
    // 6. idempotency_key not seen within ring buffer (records key on pass)
    GateDecision check_write_control(
        std::string_view method,
        std::string_view sub_command,
        std::string_view idempotency_key,
        std::string_view expected_map_version,
        std::int64_t now_monotonic_ms);

    // Standalone idempotency check for non-control RPCs (e.g., save_snapshot, inspect_device)
    // when caller supplies a non-empty idempotency_key.
    GateDecision check_optional_idempotency(std::string_view idempotency_key);

private:
    bool record_idempotency_key_locked(std::string_view key);

    std::uint32_t stale_ms_;
    std::size_t idempotency_capacity_;

    mutable std::mutex mutex_;
    bool motion_received_ = false;
    std::int64_t last_motion_monotonic_ms_ = 0;
    ipc::v1::BackendMode backend_mode_ = ipc::v1::BackendMode::UNKNOWN;
    bool health_ok_ = false;
    std::string active_map_version_;

    std::deque<std::string> idempotency_fifo_;
    std::unordered_set<std::string> idempotency_set_;
};

}  // namespace skysentinel::bridge
