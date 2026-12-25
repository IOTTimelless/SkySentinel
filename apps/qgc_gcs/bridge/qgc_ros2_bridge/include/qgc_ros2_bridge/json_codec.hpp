#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::bridge::codec {

// Monotonic & UTC wall-clock helpers
std::int64_t now_utc_ms();
std::int64_t now_monotonic_ms();
ipc::v1::TimestampTriple make_timestamp(double ros_sim_sec = 0.0);

// JSON-RPC 2.0 envelope helpers
nlohmann::json make_rpc_result(const nlohmann::json& id, const nlohmann::json& result);
nlohmann::json make_rpc_error(
    const nlohmann::json& id,
    ipc::v1::ErrorCode code,
    std::string_view message);
nlohmann::json make_notification(std::string_view method, const nlohmann::json& params);

// Primitive geometry & timestamp serialization
nlohmann::json to_json(const ipc::v1::TimestampTriple& ts);
nlohmann::json to_json(const ipc::v1::Point3D& pt);
nlohmann::json to_json(const ipc::v1::Quaternion& q);
nlohmann::json to_json(const ipc::v1::Pose3D& pose);
nlohmann::json to_json(const ipc::v1::Vector3D& vec);

bool from_json(const nlohmann::json& j, ipc::v1::Pose3D& out);

// Push event payload serialization
nlohmann::json to_json(const ipc::v1::MotionStatusData& data);
nlohmann::json to_json(const ipc::v1::NavigationMapSliceData& data);
nlohmann::json to_json(const ipc::v1::ImageQualityData& data);
nlohmann::json to_json(const ipc::v1::DeviceDetectionData& data);
nlohmann::json to_json(const ipc::v1::PerceptionResultData& data);
nlohmann::json to_json(const ipc::v1::DeviceInspectionRecordData& data);
nlohmann::json to_json(const ipc::v1::MissionSummaryData& data);
nlohmann::json to_json(const ipc::v1::ExplorationStatusData& data);
nlohmann::json to_json(const ipc::v1::MapHandoverData& data);
nlohmann::json to_json(const ipc::v1::GtPoseOverlayData& data);

// Handshake & RPC response serialization
nlohmann::json to_json(const ipc::v1::HelloResponse& resp);
nlohmann::json to_json(const ipc::v1::MotionCommandResponse& resp);
nlohmann::json to_json(const ipc::v1::ExecutePathResponse& resp);
nlohmann::json to_json(const ipc::v1::TriggerMissionResponse& resp);
nlohmann::json to_json(const ipc::v1::PlanRouteResponse& resp);
nlohmann::json to_json(const ipc::v1::ExplorationCommandResponse& resp);
nlohmann::json to_json(const ipc::v1::InspectDeviceResponse& resp);
nlohmann::json to_json(const ipc::v1::SaveSnapshotResponse& resp);
nlohmann::json to_json(const ipc::v1::VideoSetSourceResponse& resp);
nlohmann::json to_json(const ipc::v1::EvalSetGtOverlayResponse& resp);

}  // namespace skysentinel::bridge::codec
