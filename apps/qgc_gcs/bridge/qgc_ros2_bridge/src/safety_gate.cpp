#include "qgc_ros2_bridge/safety_gate.hpp"

#include <utility>

namespace skysentinel::bridge {

SafetyGate::SafetyGate(
    std::uint32_t stale_ms,
    std::size_t idempotency_capacity)
    : stale_ms_(stale_ms),
      idempotency_capacity_(idempotency_capacity > 0 ? idempotency_capacity : 1) {}

void SafetyGate::update_motion_status(
    ipc::v1::BackendMode mode,
    bool health_ok,
    std::int64_t now_monotonic_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    motion_received_ = true;
    last_motion_monotonic_ms_ = now_monotonic_ms;
    backend_mode_ = mode;
    health_ok_ = health_ok;
}

void SafetyGate::update_map_version(std::string map_version) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_map_version_ = std::move(map_version);
}

GateSnapshot SafetyGate::snapshot(std::int64_t now_monotonic_ms) const {
    std::lock_guard<std::mutex> lock(mutex_);
    GateSnapshot snap{};
    snap.motion_received = motion_received_;
    snap.backend_mode = backend_mode_;
    snap.health_ok = health_ok_;
    snap.active_map_version = active_map_version_;
    if (motion_received_) {
        const std::int64_t age = now_monotonic_ms - last_motion_monotonic_ms_;
        snap.motion_age_ms = age >= 0 ? age : 0;
        snap.motion_fresh = snap.motion_age_ms <= static_cast<std::int64_t>(stale_ms_);
    } else {
        snap.motion_age_ms = -1;
        snap.motion_fresh = false;
    }
    return snap;
}

GateDecision SafetyGate::check_write_control(
    std::string_view method,
    std::string_view sub_command,
    std::string_view idempotency_key,
    std::string_view expected_map_version,
    std::int64_t now_monotonic_ms) {
    if (idempotency_key.empty()) {
        return {
            ipc::v1::ErrorCode::INVALID_COMMAND,
            "Write control RPC requires a non-empty idempotency_key"};
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // 1. Freshness gate (fail-closed if MotionStatus missing or stale > 1500 ms)
    if (!motion_received_) {
        return {
            ipc::v1::ErrorCode::STALE_SOURCE,
            "MotionStatus has not been received yet (fail-closed)"};
    }
    const std::int64_t age_ms = now_monotonic_ms - last_motion_monotonic_ms_;
    if (age_ms > static_cast<std::int64_t>(stale_ms_)) {
        return {
            ipc::v1::ErrorCode::STALE_SOURCE,
            "MotionStatus is stale (" + std::to_string(age_ms) + " ms > " +
                std::to_string(stale_ms_) + " ms)"};
    }

    // 2. Authoritative backend_mode gate (OBSERVE_ONLY and UNKNOWN are strictly read-only)
    if (backend_mode_ == ipc::v1::BackendMode::OBSERVE_ONLY ||
        backend_mode_ == ipc::v1::BackendMode::UNKNOWN) {
        return {
            ipc::v1::ErrorCode::REJECTED_READ_ONLY,
            std::string("Write control rejected in backend_mode=") +
                std::string(ipc::v1::to_string(backend_mode_))};
    }

    // 3. Health gate (emergency ABORT is permitted when health_ok == false)
    const bool is_abort = ipc::v1::is_emergency_abort(method, sub_command);
    if (!health_ok_ && !is_abort) {
        return {
            ipc::v1::ErrorCode::REJECTED_READ_ONLY,
            "Write control rejected because MotionStatus.health_ok is false (only ABORT allowed)"};
    }

    // 4. Optional map version binding check (prevents stale/cross-zone execution)
    if (!expected_map_version.empty() && active_map_version_ != expected_map_version) {
        return {
            ipc::v1::ErrorCode::MAP_VERSION_MISMATCH,
            "Expected map_version='" + std::string(expected_map_version) +
                "' does not match active map_version='" + active_map_version_ + "'"};
    }

    // 5. Idempotency deduplication ring buffer
    if (!record_idempotency_key_locked(idempotency_key)) {
        return {
            ipc::v1::ErrorCode::DUPLICATE_IDEMPOTENCY_KEY,
            "Duplicate idempotency_key='" + std::string(idempotency_key) + "'"};
    }

    return {ipc::v1::ErrorCode::OK, "OK"};
}

GateDecision SafetyGate::check_optional_idempotency(std::string_view idempotency_key) {
    if (idempotency_key.empty()) {
        return {ipc::v1::ErrorCode::OK, "OK"};
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!record_idempotency_key_locked(idempotency_key)) {
        return {
            ipc::v1::ErrorCode::DUPLICATE_IDEMPOTENCY_KEY,
            "Duplicate idempotency_key='" + std::string(idempotency_key) + "'"};
    }
    return {ipc::v1::ErrorCode::OK, "OK"};
}

bool SafetyGate::record_idempotency_key_locked(std::string_view key) {
    std::string key_str(key);
    if (idempotency_set_.find(key_str) != idempotency_set_.end()) {
        return false;
    }
    if (idempotency_fifo_.size() >= idempotency_capacity_) {
        idempotency_set_.erase(idempotency_fifo_.front());
        idempotency_fifo_.pop_front();
    }
    idempotency_fifo_.push_back(key_str);
    idempotency_set_.insert(std::move(key_str));
    return true;
}

}  // namespace skysentinel::bridge
