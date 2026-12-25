#include "qgc_ros2_bridge/rpc_dispatcher.hpp"

#include "qgc_ros2_bridge/json_codec.hpp"

namespace skysentinel::bridge {

RpcDispatcher::RpcDispatcher(
    SafetyGate& safety_gate,
    IBridgeBackend& backend,
    ClockFn monotonic_clock)
    : gate_(safety_gate),
      backend_(backend),
      monotonic_clock_(
          monotonic_clock ? std::move(monotonic_clock) : codec::now_monotonic_ms) {}

std::string RpcDispatcher::handle_line(const std::string& raw_line) {
    nlohmann::json parsed = nlohmann::json::parse(raw_line, nullptr, false);
    if (parsed.is_discarded() || !parsed.is_object()) {
        return codec::make_rpc_error(
                   nullptr,
                   ipc::v1::ErrorCode::INVALID_COMMAND,
                   "Malformed JSON-RPC 2.0 request")
            .dump();
    }
    return handle_json(parsed).dump();
}

nlohmann::json RpcDispatcher::handle_json(const nlohmann::json& req) {
    const nlohmann::json id = req.contains("id") ? req["id"] : nlohmann::json(nullptr);
    if (!req.contains("method") || !req["method"].is_string()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "Missing string 'method' field");
    }

    const std::string method = req["method"].get<std::string>();
    const nlohmann::json params =
        (req.contains("params") && req["params"].is_object())
            ? req["params"]
            : nlohmann::json::object();

    if (method == ipc::v1::methods::kHello) {
        return handle_hello(id, params);
    }
    if (method == ipc::v1::methods::kHeartbeat) {
        return handle_heartbeat(id, params);
    }
    if (method == ipc::v1::methods::kMotionCommand) {
        return handle_motion_command(id, params);
    }
    if (method == ipc::v1::methods::kMotionExecutePath) {
        return handle_motion_execute_path(id, params);
    }
    if (method == ipc::v1::methods::kMissionTrigger) {
        return handle_mission_trigger(id, params);
    }
    if (method == ipc::v1::methods::kNavigationPlanRoute) {
        return handle_navigation_plan_route(id, params);
    }
    if (method == ipc::v1::methods::kExplorationCommand) {
        return handle_exploration_command(id, params);
    }
    if (method == ipc::v1::methods::kPerceptionInspectDevice) {
        return handle_perception_inspect_device(id, params);
    }
    if (method == ipc::v1::methods::kMappingSaveSnapshot) {
        return handle_mapping_save_snapshot(id, params);
    }
    if (method == ipc::v1::methods::kVideoSetSource) {
        return handle_video_set_source(id, params);
    }
    if (method == ipc::v1::methods::kEvalSetGtOverlay) {
        return handle_eval_set_gt_overlay(id, params);
    }

    return codec::make_rpc_error(
        id, ipc::v1::ErrorCode::INVALID_COMMAND, "Unknown RPC method: " + method);
}

nlohmann::json RpcDispatcher::handle_hello(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string client_proto = params.value(
        "protocol_version", std::string(ipc::v1::kProtocolVersion));
    if (client_proto != ipc::v1::kProtocolVersion) {
        return codec::make_rpc_error(
            id,
            ipc::v1::ErrorCode::INVALID_COMMAND,
            "Unsupported protocol_version: " + client_proto);
    }

    ipc::v1::HelloResponse resp{};
    resp.protocol_version = std::string(ipc::v1::kProtocolVersion);
    resp.bridge_version = "0.1.0";
    resp.enable_real_control = ipc::v1::kEnableRealControl;
    resp.gt_overlay_enabled = backend_.gt_overlay_enabled();
    resp.active_video_source = std::string(ipc::v1::to_string(backend_.active_video_source()));
    resp.video_stream_uri = backend_.video_stream_uri();
    resp.video_codec = backend_.video_codec();
    resp.heartbeat_interval_ms = ipc::v1::kHeartbeatIntervalMs;
    resp.motion_status_stale_ms = ipc::v1::kMotionStatusStaleMs;
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_heartbeat(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::uint64_t seq = params.value("seq", std::uint64_t{0});
    auto ts = codec::make_timestamp(backend_.current_ros_sim_sec());
    ts.monotonic_ms = monotonic_clock_();
    return codec::make_rpc_result(
        id,
        nlohmann::json{
            {"seq", seq},
            {"stamp", codec::to_json(ts)},
        });
}

nlohmann::json RpcDispatcher::handle_motion_command(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string cmd_str = params.value("command", "");
    const auto parsed_cmd = ipc::v1::parse_motion_command(cmd_str);
    if (!parsed_cmd.has_value()) {
        return codec::make_rpc_error(
            id,
            ipc::v1::ErrorCode::INVALID_COMMAND,
            "Invalid motion command '" + cmd_str + "' (note: use HOVER, not HOLD)");
    }

    const bool operator_confirmed = params.value("operator_confirmed", false);
    if (*parsed_cmd == ipc::v1::MotionCommandType::ABORT && !operator_confirmed) {
        return codec::make_rpc_error(
            id,
            ipc::v1::ErrorCode::INVALID_COMMAND,
            "ABORT requires operator_confirmed=true");
    }

    const std::string idempotency_key = params.value("idempotency_key", "");
    const auto decision = gate_.check_write_control(
        ipc::v1::methods::kMotionCommand,
        cmd_str,
        idempotency_key,
        "",
        monotonic_clock_());
    if (!decision.ok()) {
        return codec::make_rpc_error(id, decision.error_code, decision.message);
    }

    ipc::v1::MotionCommandRequest req{};
    req.idempotency_key = idempotency_key;
    req.command = *parsed_cmd;
    req.target_z_world = params.value("target_z_world", 0.0);
    req.reason = params.value("reason", "");
    req.operator_confirmed = operator_confirmed;

    const auto resp = backend_.call_motion_command(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_motion_execute_path(
    const nlohmann::json& id, const nlohmann::json& params) {
    if (!params.contains("waypoints") || !params["waypoints"].is_array() ||
        params["waypoints"].empty()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "motion.execute_path requires non-empty waypoints");
    }

    const std::string idempotency_key = params.value("idempotency_key", "");
    const std::string expected_map_version = params.value("expected_map_version", "");
    const auto decision = gate_.check_write_control(
        ipc::v1::methods::kMotionExecutePath,
        "",
        idempotency_key,
        expected_map_version,
        monotonic_clock_());
    if (!decision.ok()) {
        return codec::make_rpc_error(id, decision.error_code, decision.message);
    }

    ipc::v1::ExecutePathRequest req{};
    req.idempotency_key = idempotency_key;
    req.goal_id = params.value("goal_id", "");
    req.path_revision = params.value("path_revision", std::uint32_t{0});
    req.expected_map_version = expected_map_version;
    req.frame_id = params.value("frame_id", "world");
    req.max_speed_mps = params.value("max_speed_mps", 1.0);
    req.yaw_rate_radps = params.value("yaw_rate_radps", 0.8);
    req.position_tolerance_m = params.value("position_tolerance_m", 0.2);
    req.yaw_tolerance_rad = params.value("yaw_tolerance_rad", 0.15);
    req.settle_time_s = params.value("settle_time_s", 0.5);
    req.timeout_s = params.value("timeout_s", 60.0);

    for (const auto& wp_json : params["waypoints"]) {
        ipc::v1::Pose3D pose{};
        if (!codec::from_json(wp_json, pose)) {
            return codec::make_rpc_error(
                id, ipc::v1::ErrorCode::INVALID_COMMAND, "Invalid waypoint Pose3D");
        }
        req.waypoints.push_back(pose);
    }

    const auto resp = backend_.call_execute_path(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_mission_trigger(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string cmd_str = params.value("command", "");
    const auto parsed_cmd = ipc::v1::parse_mission_command(cmd_str);
    if (!parsed_cmd.has_value()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "Invalid mission command: " + cmd_str);
    }

    const std::string idempotency_key = params.value("idempotency_key", "");
    const std::string expected_map_version = params.value("expected_map_version", "");
    const auto decision = gate_.check_write_control(
        ipc::v1::methods::kMissionTrigger,
        cmd_str,
        idempotency_key,
        expected_map_version,
        monotonic_clock_());
    if (!decision.ok()) {
        return codec::make_rpc_error(id, decision.error_code, decision.message);
    }

    ipc::v1::TriggerMissionRequest req{};
    req.idempotency_key = idempotency_key;
    req.command = *parsed_cmd;
    req.mission_id = params.value("mission_id", "");
    req.mission_config_path = params.value("mission_config_path", "");
    req.expected_map_version = expected_map_version;

    const auto resp = backend_.call_trigger_mission(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_navigation_plan_route(
    const nlohmann::json& id, const nlohmann::json& params) {
    ipc::v1::PlanRouteRequest req{};
    req.goal_id = params.value("goal_id", "");
    req.frame_id = params.value("frame_id", "world");
    req.map_version = params.value("map_version", "");
    if (!params.contains("start") || !codec::from_json(params["start"], req.start) ||
        !params.contains("goal") || !codec::from_json(params["goal"], req.goal)) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "navigation.plan_route requires start and goal Pose3D");
    }

    const auto resp = backend_.call_plan_route(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_exploration_command(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string cmd_str = params.value("command", "");
    const auto parsed_cmd = ipc::v1::parse_exploration_command(cmd_str);
    if (!parsed_cmd.has_value()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "Invalid exploration command: " + cmd_str);
    }

    const std::string idempotency_key = params.value("idempotency_key", "");
    const auto decision = gate_.check_write_control(
        ipc::v1::methods::kExplorationCommand,
        cmd_str,
        idempotency_key,
        "",
        monotonic_clock_());
    if (!decision.ok()) {
        return codec::make_rpc_error(id, decision.error_code, decision.message);
    }

    ipc::v1::ExplorationCommandRequest req{};
    req.idempotency_key = idempotency_key;
    req.command = *parsed_cmd;

    const auto resp = backend_.call_exploration_command(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_perception_inspect_device(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string idempotency_key = params.value("idempotency_key", "");
    const auto idem = gate_.check_optional_idempotency(idempotency_key);
    if (!idem.ok()) {
        return codec::make_rpc_error(id, idem.error_code, idem.message);
    }

    ipc::v1::InspectDeviceRequest req{};
    req.idempotency_key = idempotency_key;
    req.inspection_id = params.value("inspection_id", "");
    req.mission_id = params.value("mission_id", "");
    req.device_id = params.value("device_id", "");
    req.expected_device_type = params.value("expected_device_type", "");
    req.save_artifacts = params.value("save_artifacts", true);
    req.output_dir = params.value("output_dir", "");
    if (params.contains("camera_pose_world")) {
        codec::from_json(params["camera_pose_world"], req.camera_pose_world);
    }

    const auto resp = backend_.call_inspect_device(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_mapping_save_snapshot(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string idempotency_key = params.value("idempotency_key", "");
    const auto idem = gate_.check_optional_idempotency(idempotency_key);
    if (!idem.ok()) {
        return codec::make_rpc_error(id, idem.error_code, idem.message);
    }

    ipc::v1::SaveSnapshotRequest req{};
    req.idempotency_key = idempotency_key;

    const auto resp = backend_.call_save_snapshot(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_video_set_source(
    const nlohmann::json& id, const nlohmann::json& params) {
    const std::string src_str = params.value("source", "");
    const auto parsed = ipc::v1::parse_video_source(src_str);
    if (!parsed.has_value()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "Invalid video source: " + src_str);
    }

    ipc::v1::VideoSetSourceRequest req{};
    req.source = *parsed;
    const auto resp = backend_.set_video_source(req);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

nlohmann::json RpcDispatcher::handle_eval_set_gt_overlay(
    const nlohmann::json& id, const nlohmann::json& params) {
    if (!params.contains("enabled") || !params["enabled"].is_boolean()) {
        return codec::make_rpc_error(
            id, ipc::v1::ErrorCode::INVALID_COMMAND, "eval.set_gt_overlay requires boolean 'enabled'");
    }
    const bool enabled = params["enabled"].get<bool>();
    const auto resp = backend_.set_gt_overlay(enabled);
    if (resp.error_code != ipc::v1::ErrorCode::OK) {
        return codec::make_rpc_error(id, resp.error_code, resp.message);
    }
    return codec::make_rpc_result(id, codec::to_json(resp));
}

}  // namespace skysentinel::bridge
