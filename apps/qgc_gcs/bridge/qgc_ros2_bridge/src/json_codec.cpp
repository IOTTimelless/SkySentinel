#include "qgc_ros2_bridge/json_codec.hpp"

#include <chrono>
#include <cmath>

namespace skysentinel::bridge::codec {

namespace {

nlohmann::json finite_or_null(double v) {
    if (std::isfinite(v)) {
        return v;
    }
    return nullptr;
}

}  // namespace

std::int64_t now_utc_ms() {
    const auto now = std::chrono::system_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               now.time_since_epoch())
        .count();
}

std::int64_t now_monotonic_ms() {
    const auto now = std::chrono::steady_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               now.time_since_epoch())
        .count();
}

ipc::v1::TimestampTriple make_timestamp(double ros_sim_sec) {
    ipc::v1::TimestampTriple ts{};
    ts.ros_sim_sec = std::isfinite(ros_sim_sec) ? ros_sim_sec : 0.0;
    ts.utc_ms = now_utc_ms();
    ts.monotonic_ms = now_monotonic_ms();
    return ts;
}

nlohmann::json make_rpc_result(const nlohmann::json& id, const nlohmann::json& result) {
    return nlohmann::json{
        {"jsonrpc", std::string(ipc::v1::kJsonRpcVersion)},
        {"id", id},
        {"result", result},
    };
}

nlohmann::json make_rpc_error(
    const nlohmann::json& id,
    ipc::v1::ErrorCode code,
    std::string_view message) {
    return nlohmann::json{
        {"jsonrpc", std::string(ipc::v1::kJsonRpcVersion)},
        {"id", id},
        {"error",
         {
             {"code", static_cast<std::int32_t>(code)},
             {"message", std::string(message)},
             {"data", {{"error_code", std::string(ipc::v1::to_string(code))}}},
         }},
    };
}

nlohmann::json make_notification(std::string_view method, const nlohmann::json& params) {
    return nlohmann::json{
        {"jsonrpc", std::string(ipc::v1::kJsonRpcVersion)},
        {"method", std::string(method)},
        {"params", params},
    };
}

nlohmann::json to_json(const ipc::v1::TimestampTriple& ts) {
    return nlohmann::json{
        {"ros_sim_sec", finite_or_null(ts.ros_sim_sec)},
        {"utc_ms", ts.utc_ms},
        {"monotonic_ms", ts.monotonic_ms},
    };
}

nlohmann::json to_json(const ipc::v1::Point3D& pt) {
    return nlohmann::json{
        {"x", finite_or_null(pt.x)},
        {"y", finite_or_null(pt.y)},
        {"z", finite_or_null(pt.z)},
    };
}

nlohmann::json to_json(const ipc::v1::Quaternion& q) {
    return nlohmann::json{
        {"x", finite_or_null(q.x)},
        {"y", finite_or_null(q.y)},
        {"z", finite_or_null(q.z)},
        {"w", finite_or_null(q.w)},
    };
}

nlohmann::json to_json(const ipc::v1::Pose3D& pose) {
    return nlohmann::json{
        {"position", to_json(pose.position)},
        {"orientation", to_json(pose.orientation)},
    };
}

nlohmann::json to_json(const ipc::v1::Vector3D& vec) {
    return nlohmann::json{
        {"x", finite_or_null(vec.x)},
        {"y", finite_or_null(vec.y)},
        {"z", finite_or_null(vec.z)},
    };
}

bool from_json(const nlohmann::json& j, ipc::v1::Pose3D& out) {
    if (!j.is_object()) {
        return false;
    }
    if (j.contains("position") && j["position"].is_object()) {
        const auto& p = j["position"];
        out.position.x = p.value("x", 0.0);
        out.position.y = p.value("y", 0.0);
        out.position.z = p.value("z", 0.0);
    }
    if (j.contains("orientation") && j["orientation"].is_object()) {
        const auto& o = j["orientation"];
        out.orientation.x = o.value("x", 0.0);
        out.orientation.y = o.value("y", 0.0);
        out.orientation.z = o.value("z", 0.0);
        out.orientation.w = o.value("w", 1.0);
    }
    return true;
}

nlohmann::json to_json(const ipc::v1::MotionStatusData& d) {
    return nlohmann::json{
        {"stamp", to_json(d.stamp)},
        {"frame_id", d.frame_id},
        {"backend_mode", std::string(ipc::v1::to_string(d.backend_mode))},
        {"motion_state", d.motion_state},
        {"abort_phase", std::string(ipc::v1::to_string(d.abort_phase))},
        {"armed", d.armed},
        {"offboard_active", d.offboard_active},
        {"landed", d.landed},
        {"failsafe", d.failsafe},
        {"ekf_ev_active", d.ekf_ev_active},
        {"health_ok", d.health_ok},
        {"world_pose", to_json(d.world_pose)},
        {"velocity_world", to_json(d.velocity_world)},
        {"active_goal_id", d.active_goal_id},
        {"active_path_revision", d.active_path_revision},
        {"active_waypoint_index", d.active_waypoint_index},
        {"total_waypoints", d.total_waypoints},
        {"goal_status", d.goal_status},
        {"distance_to_goal_m", finite_or_null(d.distance_to_goal_m)},
        {"yaw_error_rad", finite_or_null(d.yaw_error_rad)},
        {"detail", d.detail},
    };
}

nlohmann::json to_json(const ipc::v1::NavigationMapSliceData& d) {
    return nlohmann::json{
        {"stamp", to_json(d.stamp)},
        {"map_version", d.map_version},
        {"frame_id", d.frame_id},
        {"resolution_m", finite_or_null(d.resolution_m)},
        {"width", d.width},
        {"height", d.height},
        {"origin", to_json(d.origin)},
        {"cells", d.cells},
    };
}

nlohmann::json to_json(const ipc::v1::ImageQualityData& q) {
    return nlohmann::json{
        {"status", q.status},
        {"acceptable", q.acceptable},
        {"sharpness", finite_or_null(q.sharpness)},
        {"mean_brightness", finite_or_null(q.mean_brightness)},
        {"underexposed_ratio", finite_or_null(q.underexposed_ratio)},
        {"overexposed_ratio", finite_or_null(q.overexposed_ratio)},
        {"occlusion_ratio", finite_or_null(q.occlusion_ratio)},
        {"width", q.width},
        {"height", q.height},
        {"reason", q.reason},
    };
}

nlohmann::json to_json(const ipc::v1::DeviceDetectionData& det) {
    return nlohmann::json{
        {"device_type", det.device_type},
        {"confidence", finite_or_null(det.confidence)},
        {"bbox_x", det.bbox_x},
        {"bbox_y", det.bbox_y},
        {"bbox_w", det.bbox_w},
        {"bbox_h", det.bbox_h},
        {"evidence", det.evidence},
    };
}

nlohmann::json to_json(const ipc::v1::PerceptionResultData& r) {
    nlohmann::json dets = nlohmann::json::array();
    for (const auto& det : r.detections) {
        dets.push_back(to_json(det));
    }
    return nlohmann::json{
        {"stamp", to_json(r.stamp)},
        {"inspection_id", r.inspection_id},
        {"mission_id", r.mission_id},
        {"device_id", r.device_id},
        {"device_type", r.device_type},
        {"detection_status", r.detection_status},
        {"device_state", r.device_state},
        {"anomaly_type", r.anomaly_type},
        {"diagnostic_status", r.diagnostic_status},
        {"confidence", finite_or_null(r.confidence)},
        {"estimated_reading", finite_or_null(r.estimated_reading)},
        {"image_timestamp_sec", finite_or_null(r.image_timestamp_sec)},
        {"image_path", r.image_path},
        {"annotated_image_path", r.annotated_image_path},
        {"quality", to_json(r.quality)},
        {"detections", std::move(dets)},
        {"diagnostic_message", r.diagnostic_message},
        {"inference_time_ms", finite_or_null(r.inference_time_ms)},
        {"model_name", r.model_name},
        {"model_version", r.model_version},
    };
}

nlohmann::json to_json(const ipc::v1::DeviceInspectionRecordData& rec) {
    return nlohmann::json{
        {"device_id", rec.device_id},
        {"device_type", rec.device_type},
        {"lifecycle_state", rec.lifecycle_state},
        {"observation_pose", to_json(rec.observation_pose)},
        {"perception", to_json(rec.perception)},
        {"retry_count", rec.retry_count},
        {"failure_reason", rec.failure_reason},
        {"duration_sec", finite_or_null(rec.duration_sec)},
    };
}

nlohmann::json to_json(const ipc::v1::MissionSummaryData& m) {
    nlohmann::json recs = nlohmann::json::array();
    for (const auto& rec : m.records) {
        recs.push_back(to_json(rec));
    }
    return nlohmann::json{
        {"stamp", to_json(m.stamp)},
        {"mission_id", m.mission_id},
        {"mission_state", m.mission_state},
        {"mission_start_time", finite_or_null(m.mission_start_time)},
        {"mission_end_time", finite_or_null(m.mission_end_time)},
        {"total_devices", m.total_devices},
        {"completed_devices", m.completed_devices},
        {"abnormal_devices", m.abnormal_devices},
        {"failed_devices", m.failed_devices},
        {"skipped_devices", m.skipped_devices},
        {"inspection_duration", finite_or_null(m.inspection_duration)},
        {"report_json_path", m.report_json_path},
        {"report_markdown_path", m.report_markdown_path},
        {"records", std::move(recs)},
    };
}

nlohmann::json to_json(const ipc::v1::ExplorationStatusData& e) {
    nlohmann::json parsed = nlohmann::json::parse(e.raw_json, nullptr, false);
    return nlohmann::json{
        {"stamp", to_json(e.stamp)},
        {"raw_json", parsed.is_discarded() ? nlohmann::json(e.raw_json) : parsed},
    };
}

nlohmann::json to_json(const ipc::v1::MapHandoverData& h) {
    nlohmann::json parsed = nlohmann::json::parse(h.raw_json, nullptr, false);
    return nlohmann::json{
        {"stamp", to_json(h.stamp)},
        {"raw_json", parsed.is_discarded() ? nlohmann::json(h.raw_json) : parsed},
    };
}

nlohmann::json to_json(const ipc::v1::GtPoseOverlayData& gt) {
    return nlohmann::json{
        {"stamp", to_json(gt.stamp)},
        {"frame_id", gt.frame_id},
        {"evaluation_only", true},  // Invariant: always true
        {"warning", "EVALUATION_ONLY_DO_NOT_USE_FOR_CONTROL"},
        {"pose", to_json(gt.pose)},
    };
}

nlohmann::json to_json(const ipc::v1::HelloResponse& r) {
    return nlohmann::json{
        {"protocol_version", r.protocol_version},
        {"bridge_version", r.bridge_version},
        {"enable_real_control", ipc::v1::kEnableRealControl},  // Hardcoded false invariant
        {"gt_overlay_enabled", r.gt_overlay_enabled},
        {"active_video_source", r.active_video_source},
        {"video_stream_uri", r.video_stream_uri},
        {"video_codec", r.video_codec},
        {"heartbeat_interval_ms", r.heartbeat_interval_ms},
        {"motion_status_stale_ms", r.motion_status_stale_ms},
    };
}

nlohmann::json to_json(const ipc::v1::MotionCommandResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"accepted", r.accepted},
        {"motion_state", r.motion_state},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::ExecutePathResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"accepted", r.accepted},
        {"active_revision", r.active_revision},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::TriggerMissionResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"accepted", r.accepted},
        {"current_state", r.current_state},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::PlanRouteResponse& r) {
    nlohmann::json wps = nlohmann::json::array();
    for (const auto& wp : r.waypoints) {
        wps.push_back(to_json(wp));
    }
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"feasible", r.feasible},
        {"path_revision", r.path_revision},
        {"map_version", r.map_version},
        {"min_clearance_m", finite_or_null(r.min_clearance_m)},
        {"length_m", finite_or_null(r.length_m)},
        {"waypoints", std::move(wps)},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::ExplorationCommandResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"accepted", r.accepted},
        {"state", r.state},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::InspectDeviceResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"success", r.success},
        {"message", r.message},
        {"result", to_json(r.result)},
    };
}

nlohmann::json to_json(const ipc::v1::SaveSnapshotResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"success", r.success},
        {"snapshot_path", r.snapshot_path},
        {"sha256", r.sha256},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::VideoSetSourceResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"accepted", r.accepted},
        {"active_source", std::string(ipc::v1::to_string(r.active_source))},
        {"stream_uri", r.stream_uri},
        {"codec", r.codec},
        {"message", r.message},
    };
}

nlohmann::json to_json(const ipc::v1::EvalSetGtOverlayResponse& r) {
    return nlohmann::json{
        {"error_code", std::string(ipc::v1::to_string(r.error_code))},
        {"enabled", r.enabled},
        {"evaluation_only", true},
        {"message", r.message},
    };
}

}  // namespace skysentinel::bridge::codec
