#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "qgc_ros2_bridge/safety_gate.hpp"
#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::bridge {

// Abstract backend adapter so RpcDispatcher can be tested offline without a live ROS 2 graph.
class IBridgeBackend {
public:
    virtual ~IBridgeBackend() = default;

    virtual double current_ros_sim_sec() const = 0;

    virtual ipc::v1::MotionCommandResponse call_motion_command(
        const ipc::v1::MotionCommandRequest& req) = 0;
    virtual ipc::v1::ExecutePathResponse call_execute_path(
        const ipc::v1::ExecutePathRequest& req) = 0;
    virtual ipc::v1::TriggerMissionResponse call_trigger_mission(
        const ipc::v1::TriggerMissionRequest& req) = 0;
    virtual ipc::v1::PlanRouteResponse call_plan_route(
        const ipc::v1::PlanRouteRequest& req) = 0;
    virtual ipc::v1::ExplorationCommandResponse call_exploration_command(
        const ipc::v1::ExplorationCommandRequest& req) = 0;
    virtual ipc::v1::InspectDeviceResponse call_inspect_device(
        const ipc::v1::InspectDeviceRequest& req) = 0;
    virtual ipc::v1::SaveSnapshotResponse call_save_snapshot(
        const ipc::v1::SaveSnapshotRequest& req) = 0;

    virtual ipc::v1::VideoSetSourceResponse set_video_source(
        const ipc::v1::VideoSetSourceRequest& req) = 0;
    virtual ipc::v1::VideoSourceType active_video_source() const = 0;
    virtual std::string video_stream_uri() const = 0;
    virtual std::string video_codec() const = 0;

    virtual ipc::v1::EvalSetGtOverlayResponse set_gt_overlay(bool enabled) = 0;
    virtual bool gt_overlay_enabled() const = 0;
};

class RpcDispatcher {
public:
    using ClockFn = std::function<std::int64_t()>;

    RpcDispatcher(
        SafetyGate& safety_gate,
        IBridgeBackend& backend,
        ClockFn monotonic_clock = {});

    // Process one NDJSON request line and return one serialized JSON-RPC 2.0 response line.
    std::string handle_line(const std::string& raw_line);

    // Process already-parsed JSON request and return JSON-RPC 2.0 response object.
    nlohmann::json handle_json(const nlohmann::json& req);

private:
    nlohmann::json handle_hello(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_heartbeat(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_motion_command(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_motion_execute_path(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_mission_trigger(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_navigation_plan_route(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_exploration_command(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_perception_inspect_device(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_mapping_save_snapshot(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_video_set_source(const nlohmann::json& id, const nlohmann::json& params);
    nlohmann::json handle_eval_set_gt_overlay(const nlohmann::json& id, const nlohmann::json& params);

    SafetyGate& gate_;
    IBridgeBackend& backend_;
    ClockFn monotonic_clock_;
};

}  // namespace skysentinel::bridge
