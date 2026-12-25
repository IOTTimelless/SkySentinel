#pragma once

// SkySentinel QGC <-> ROS 2 Bridge Local IPC Protocol (v1)
// Pure C++17 header with zero third-party dependencies.
// Shared by apps/qgc_gcs/bridge/ (ROS 2 Humble) and apps/qgc_gcs/custom/ (Qt6 QGC).

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace skysentinel::ipc::v1 {

// ============================================================================
// Transport & Protocol Constants
// ============================================================================

inline constexpr std::string_view kProtocolVersion = "skysentinel.qgc.ipc.v1";
inline constexpr std::string_view kJsonRpcVersion = "2.0";
inline constexpr std::string_view kDefaultHost = "127.0.0.1";
inline constexpr std::uint16_t kDefaultPort = 19450;

// Default video bridge target (UDP RTP H.264 for QGC VideoManager, or MJPEG fallback)
inline constexpr std::string_view kDefaultVideoHost = "127.0.0.1";
inline constexpr std::uint16_t kDefaultVideoRtpPort = 5600;

// Watchdog & framing parameters
inline constexpr std::uint32_t kHeartbeatIntervalMs = 1000;
inline constexpr std::uint32_t kHeartbeatTimeoutMs = 3000;
inline constexpr std::uint32_t kMotionStatusStaleMs = 1500;
inline constexpr std::size_t kMaxNdjsonLineBytes = 4U * 1024U * 1024U;  // 4 MiB
inline constexpr std::size_t kIdempotencyCacheCapacity = 256U;

// Safety invariants (fail-closed)
inline constexpr bool kEnableRealControl = false;

// ============================================================================
// JSON-RPC Method & Event Names
// ============================================================================

namespace methods {
// Session lifecycle
inline constexpr std::string_view kHello = "hello";
inline constexpr std::string_view kHeartbeat = "heartbeat";

// Request-response RPCs (Control, Navigation, Exploration, Mission, Perception, Mapping)
inline constexpr std::string_view kMotionCommand = "motion.command";
inline constexpr std::string_view kMotionExecutePath = "motion.execute_path";
inline constexpr std::string_view kMissionTrigger = "mission.trigger";
inline constexpr std::string_view kNavigationPlanRoute = "navigation.plan_route";
inline constexpr std::string_view kExplorationCommand = "exploration.command";
inline constexpr std::string_view kPerceptionInspectDevice = "perception.inspect_device";
inline constexpr std::string_view kMappingSaveSnapshot = "mapping.save_snapshot";

// Local auxiliary controls (Video source switching & Evaluation GT overlay toggle)
inline constexpr std::string_view kVideoSetSource = "video.set_source";
inline constexpr std::string_view kEvalSetGtOverlay = "eval.set_gt_overlay";
}  // namespace methods

namespace events {
// Server -> Client NDJSON JSON-RPC 2.0 Notifications (no "id" field)
inline constexpr std::string_view kTelemetryMotionStatus = "telemetry.motion_status";
inline constexpr std::string_view kMapSlice = "map.slice";
inline constexpr std::string_view kMissionSummary = "mission.summary";
inline constexpr std::string_view kExplorationStatus = "exploration.status";
inline constexpr std::string_view kNavigationMapHandover = "navigation.map_handover";
inline constexpr std::string_view kPerceptionResult = "perception.result";
inline constexpr std::string_view kEvalGtPose = "eval.gt_pose";  // Disabled by default
inline constexpr std::string_view kBridgeHealth = "bridge.health";
}  // namespace events

// ============================================================================
// Error Codes
// ============================================================================

enum class ErrorCode : std::int32_t {
    OK = 0,
    REJECTED_READ_ONLY = -32001,
    STALE_SOURCE = -32002,
    MAP_VERSION_MISMATCH = -32003,
    DUPLICATE_IDEMPOTENCY_KEY = -32004,
    SERVICE_UNAVAILABLE = -32005,
    TIMEOUT = -32006,
    INVALID_COMMAND = -32602,
    INTERNAL_ERROR = -32603,
};

constexpr std::string_view to_string(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::OK: return "OK";
        case ErrorCode::REJECTED_READ_ONLY: return "REJECTED_READ_ONLY";
        case ErrorCode::STALE_SOURCE: return "STALE_SOURCE";
        case ErrorCode::MAP_VERSION_MISMATCH: return "MAP_VERSION_MISMATCH";
        case ErrorCode::DUPLICATE_IDEMPOTENCY_KEY: return "DUPLICATE_IDEMPOTENCY_KEY";
        case ErrorCode::SERVICE_UNAVAILABLE: return "SERVICE_UNAVAILABLE";
        case ErrorCode::TIMEOUT: return "TIMEOUT";
        case ErrorCode::INVALID_COMMAND: return "INVALID_COMMAND";
        case ErrorCode::INTERNAL_ERROR: return "INTERNAL_ERROR";
    }
    return "INTERNAL_ERROR";
}

inline std::optional<ErrorCode> parse_error_code(std::string_view s) noexcept {
    if (s == "OK") return ErrorCode::OK;
    if (s == "REJECTED_READ_ONLY") return ErrorCode::REJECTED_READ_ONLY;
    if (s == "STALE_SOURCE") return ErrorCode::STALE_SOURCE;
    if (s == "MAP_VERSION_MISMATCH") return ErrorCode::MAP_VERSION_MISMATCH;
    if (s == "DUPLICATE_IDEMPOTENCY_KEY") return ErrorCode::DUPLICATE_IDEMPOTENCY_KEY;
    if (s == "SERVICE_UNAVAILABLE") return ErrorCode::SERVICE_UNAVAILABLE;
    if (s == "TIMEOUT") return ErrorCode::TIMEOUT;
    if (s == "INVALID_COMMAND") return ErrorCode::INVALID_COMMAND;
    if (s == "INTERNAL_ERROR") return ErrorCode::INTERNAL_ERROR;
    return std::nullopt;
}

// ============================================================================
// Domain Enums (Aligned strictly with drone_ws/src/sky_sentinel_* source code)
// ============================================================================

enum class BackendMode : std::uint8_t {
    UNKNOWN = 0,
    OBSERVE_ONLY = 1,
    KINEMATIC = 2,
    SITL_CONTROL = 3,
    MOCK = 4,
};

constexpr std::string_view to_string(BackendMode mode) noexcept {
    switch (mode) {
        case BackendMode::UNKNOWN: return "UNKNOWN";
        case BackendMode::OBSERVE_ONLY: return "OBSERVE_ONLY";
        case BackendMode::KINEMATIC: return "KINEMATIC";
        case BackendMode::SITL_CONTROL: return "SITL_CONTROL";
        case BackendMode::MOCK: return "MOCK";
    }
    return "UNKNOWN";
}

inline BackendMode parse_backend_mode(std::string_view s) noexcept {
    if (s == "OBSERVE_ONLY") return BackendMode::OBSERVE_ONLY;
    if (s == "KINEMATIC") return BackendMode::KINEMATIC;
    if (s == "SITL_CONTROL") return BackendMode::SITL_CONTROL;
    if (s == "MOCK") return BackendMode::MOCK;
    return BackendMode::UNKNOWN;
}

// IMPORTANT: Source code in sitl_motion_node.py / kinematic_driver accepts "HOVER", NOT "HOLD".
enum class MotionCommandType : std::uint8_t {
    TAKEOFF = 0,
    HOVER = 1,
    PAUSE = 2,
    RESUME = 3,
    CANCEL_PATH = 4,
    LAND = 5,
    ABORT = 6,
    ENABLE_EXTERNAL_TRAJ = 7,
    DISABLE_EXTERNAL_TRAJ = 8,
};

constexpr std::string_view to_string(MotionCommandType cmd) noexcept {
    switch (cmd) {
        case MotionCommandType::TAKEOFF: return "TAKEOFF";
        case MotionCommandType::HOVER: return "HOVER";
        case MotionCommandType::PAUSE: return "PAUSE";
        case MotionCommandType::RESUME: return "RESUME";
        case MotionCommandType::CANCEL_PATH: return "CANCEL_PATH";
        case MotionCommandType::LAND: return "LAND";
        case MotionCommandType::ABORT: return "ABORT";
        case MotionCommandType::ENABLE_EXTERNAL_TRAJ: return "ENABLE_EXTERNAL_TRAJ";
        case MotionCommandType::DISABLE_EXTERNAL_TRAJ: return "DISABLE_EXTERNAL_TRAJ";
    }
    return "INVALID";
}

inline std::optional<MotionCommandType> parse_motion_command(std::string_view s) noexcept {
    if (s == "TAKEOFF") return MotionCommandType::TAKEOFF;
    if (s == "HOVER") return MotionCommandType::HOVER;
    if (s == "PAUSE") return MotionCommandType::PAUSE;
    if (s == "RESUME") return MotionCommandType::RESUME;
    if (s == "CANCEL_PATH") return MotionCommandType::CANCEL_PATH;
    if (s == "LAND") return MotionCommandType::LAND;
    if (s == "ABORT") return MotionCommandType::ABORT;
    if (s == "ENABLE_EXTERNAL_TRAJ") return MotionCommandType::ENABLE_EXTERNAL_TRAJ;
    if (s == "DISABLE_EXTERNAL_TRAJ") return MotionCommandType::DISABLE_EXTERNAL_TRAJ;
    // Explicitly reject legacy/doc typo "HOLD" so callers fail-closed with INVALID_COMMAND.
    return std::nullopt;
}

enum class AbortPhase : std::uint8_t {
    NONE = 0,
    MISSION_ABORTED = 1,
    HANDOVER_REQUESTED = 2,
    AWAITING_PX4_CONFIRMATION = 3,
    SAFE_EXIT_COMPLETE = 4,
};

constexpr std::string_view to_string(AbortPhase phase) noexcept {
    switch (phase) {
        case AbortPhase::NONE: return "NONE";
        case AbortPhase::MISSION_ABORTED: return "MISSION_ABORTED";
        case AbortPhase::HANDOVER_REQUESTED: return "HANDOVER_REQUESTED";
        case AbortPhase::AWAITING_PX4_CONFIRMATION: return "AWAITING_PX4_CONFIRMATION";
        case AbortPhase::SAFE_EXIT_COMPLETE: return "SAFE_EXIT_COMPLETE";
    }
    return "NONE";
}

inline AbortPhase parse_abort_phase(std::string_view s) noexcept {
    if (s == "MISSION_ABORTED") return AbortPhase::MISSION_ABORTED;
    if (s == "HANDOVER_REQUESTED") return AbortPhase::HANDOVER_REQUESTED;
    if (s == "AWAITING_PX4_CONFIRMATION") return AbortPhase::AWAITING_PX4_CONFIRMATION;
    if (s == "SAFE_EXIT_COMPLETE") return AbortPhase::SAFE_EXIT_COMPLETE;
    return AbortPhase::NONE;
}

enum class MissionCommandType : std::uint8_t {
    START = 0,
    PAUSE = 1,
    RESUME = 2,
    CANCEL = 3,
};

constexpr std::string_view to_string(MissionCommandType cmd) noexcept {
    switch (cmd) {
        case MissionCommandType::START: return "START";
        case MissionCommandType::PAUSE: return "PAUSE";
        case MissionCommandType::RESUME: return "RESUME";
        case MissionCommandType::CANCEL: return "CANCEL";
    }
    return "INVALID";
}

inline std::optional<MissionCommandType> parse_mission_command(std::string_view s) noexcept {
    if (s == "START") return MissionCommandType::START;
    if (s == "PAUSE") return MissionCommandType::PAUSE;
    if (s == "RESUME") return MissionCommandType::RESUME;
    if (s == "CANCEL") return MissionCommandType::CANCEL;
    return std::nullopt;
}

enum class ExplorationCommandType : std::uint8_t {
    START = 0,
    CANCEL = 1,
    RELEASE = 2,
};

constexpr std::string_view to_string(ExplorationCommandType cmd) noexcept {
    switch (cmd) {
        case ExplorationCommandType::START: return "START";
        case ExplorationCommandType::CANCEL: return "CANCEL";
        case ExplorationCommandType::RELEASE: return "RELEASE";
    }
    return "INVALID";
}

inline std::optional<ExplorationCommandType> parse_exploration_command(std::string_view s) noexcept {
    if (s == "START") return ExplorationCommandType::START;
    if (s == "CANCEL") return ExplorationCommandType::CANCEL;
    if (s == "RELEASE") return ExplorationCommandType::RELEASE;
    return std::nullopt;
}

enum class VideoSourceType : std::uint8_t {
    RAW = 0,        // /drone/camera/image_raw
    ANNOTATED = 1,  // /sky_sentinel/perception/annotated_image
};

constexpr std::string_view to_string(VideoSourceType src) noexcept {
    switch (src) {
        case VideoSourceType::RAW: return "RAW";
        case VideoSourceType::ANNOTATED: return "ANNOTATED";
    }
    return "RAW";
}

inline std::optional<VideoSourceType> parse_video_source(std::string_view s) noexcept {
    if (s == "RAW") return VideoSourceType::RAW;
    if (s == "ANNOTATED") return VideoSourceType::ANNOTATED;
    return std::nullopt;
}

enum class LinkState : std::uint8_t {
    DISCONNECTED = 0,
    CONNECTING = 1,
    ONLINE = 2,
    STALE = 3,
    OFFLINE = 4,
};

constexpr std::string_view to_string(LinkState state) noexcept {
    switch (state) {
        case LinkState::DISCONNECTED: return "DISCONNECTED";
        case LinkState::CONNECTING: return "CONNECTING";
        case LinkState::ONLINE: return "ONLINE";
        case LinkState::STALE: return "STALE";
        case LinkState::OFFLINE: return "OFFLINE";
    }
    return "OFFLINE";
}

// ============================================================================
// Safety Gate Classification Helpers
// ============================================================================

// Returns true for RPCs that mutate vehicle motion, mission execution, or exploration state.
constexpr bool is_write_control_method(std::string_view method) noexcept {
    return method == methods::kMotionCommand ||
           method == methods::kMotionExecutePath ||
           method == methods::kMissionTrigger ||
           method == methods::kExplorationCommand;
}

// ABORT is allowed even when health_ok == false, provided backend_mode != OBSERVE_ONLY.
constexpr bool is_emergency_abort(std::string_view method, std::string_view command) noexcept {
    return method == methods::kMotionCommand && command == "ABORT";
}

// ============================================================================
// Common Geometry & Timestamp Data Structures (World ENU)
// ============================================================================

struct TimestampTriple {
    double ros_sim_sec = 0.0;        // ROS /clock simulation time in seconds
    std::int64_t utc_ms = 0;         // Wall-clock UTC milliseconds since epoch
    std::int64_t monotonic_ms = 0;   // Monotonic clock milliseconds (for staleness)
};

struct Point3D {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quaternion {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct Pose3D {
    Point3D position{};
    Quaternion orientation{};
};

struct Vector3D {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// ============================================================================
// Session Handshake & Heartbeat
// ============================================================================

struct HelloRequest {
    std::string client_name = "skysentinel_qgc";
    std::string client_version = "0.1.0";
    std::string protocol_version = std::string(kProtocolVersion);
};

struct HelloResponse {
    std::string protocol_version = std::string(kProtocolVersion);
    std::string bridge_version = "0.1.0";
    bool enable_real_control = kEnableRealControl;
    bool gt_overlay_enabled = false;
    std::string active_video_source = "RAW";
    std::string video_stream_uri = "udp://127.0.0.1:5600";
    std::string video_codec = "H264_RTP";
    std::uint32_t heartbeat_interval_ms = kHeartbeatIntervalMs;
    std::uint32_t motion_status_stale_ms = kMotionStatusStaleMs;
};

struct HeartbeatPayload {
    std::uint64_t seq = 0;
    TimestampTriple stamp{};
};

// ============================================================================
// Push Event Payloads (Server -> Client)
// ============================================================================

struct MotionStatusData {
    TimestampTriple stamp{};
    std::string frame_id = "world";
    BackendMode backend_mode = BackendMode::UNKNOWN;
    std::string motion_state = "UNKNOWN";
    AbortPhase abort_phase = AbortPhase::NONE;
    bool armed = false;
    bool offboard_active = false;
    bool landed = true;
    bool failsafe = false;
    bool ekf_ev_active = false;
    bool health_ok = false;
    Pose3D world_pose{};
    Vector3D velocity_world{};
    std::string active_goal_id;
    std::uint32_t active_path_revision = 0;
    std::uint32_t active_waypoint_index = 0;
    std::uint32_t total_waypoints = 0;
    std::string goal_status;
    double distance_to_goal_m = 0.0;
    double yaw_error_rad = 0.0;
    std::string detail;
};

struct NavigationMapSliceData {
    TimestampTriple stamp{};
    std::string map_version;
    std::string frame_id = "world";
    double resolution_m = 0.1;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    Pose3D origin{};
    // Row-major OccupancyGrid cells: -1 = unknown, 0 = free, 100 = occupied
    std::vector<std::int8_t> cells;
};

struct DeviceDetectionData {
    std::string device_type = "unknown";  // valve | gauge | cabinet | unknown
    float confidence = 0.0f;
    std::int32_t bbox_x = 0;
    std::int32_t bbox_y = 0;
    std::int32_t bbox_w = 0;
    std::int32_t bbox_h = 0;
    std::string evidence;
};

struct ImageQualityData {
    std::string status = "IMAGE_QUALITY_LOW";  // OK | IMAGE_QUALITY_LOW
    bool acceptable = false;
    float sharpness = 0.0f;
    float mean_brightness = 0.0f;
    float underexposed_ratio = 0.0f;
    float overexposed_ratio = 0.0f;
    float occlusion_ratio = 0.0f;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::string reason;
};

struct PerceptionResultData {
    TimestampTriple stamp{};
    std::string inspection_id;
    std::string mission_id;
    std::string device_id;
    std::string device_type = "unknown";
    std::string detection_status = "NOT_DETECTED";
    std::string device_state = "UNKNOWN";
    std::string anomaly_type = "UNKNOWN";
    std::string diagnostic_status = "UNKNOWN";
    float confidence = 0.0f;
    float estimated_reading = std::numeric_limits<float>::quiet_NaN();
    double image_timestamp_sec = 0.0;
    std::string image_path;
    std::string annotated_image_path;
    ImageQualityData quality{};
    std::vector<DeviceDetectionData> detections;
    std::string diagnostic_message;
    float inference_time_ms = 0.0f;
    std::string model_name;
    std::string model_version;
};

struct DeviceInspectionRecordData {
    std::string device_id;
    std::string device_type;
    std::string lifecycle_state = "PENDING";
    Pose3D observation_pose{};
    PerceptionResultData perception{};
    std::int32_t retry_count = 0;
    std::string failure_reason;
    double duration_sec = 0.0;
};

struct MissionSummaryData {
    TimestampTriple stamp{};
    std::string mission_id;
    std::string mission_state = "IDLE";
    double mission_start_time = 0.0;
    double mission_end_time = 0.0;
    std::uint32_t total_devices = 0;
    std::uint32_t completed_devices = 0;
    std::uint32_t abnormal_devices = 0;
    std::uint32_t failed_devices = 0;
    std::uint32_t skipped_devices = 0;
    double inspection_duration = 0.0;
    std::string report_json_path;
    std::string report_markdown_path;
    std::vector<DeviceInspectionRecordData> records;
};

struct ExplorationStatusData {
    TimestampTriple stamp{};
    std::string raw_json;  // Forwarded payload from /sky_sentinel/mode_a/status
};

struct MapHandoverData {
    TimestampTriple stamp{};
    std::string raw_json;  // Forwarded payload from /sky_sentinel/navigation/map_handover
};

// Strictly isolated evaluation-only Ground Truth overlay payload.
// Must NEVER be consumed by localization, navigation, control, or perception logic.
struct GtPoseOverlayData {
    TimestampTriple stamp{};
    std::string frame_id = "world";
    bool evaluation_only = true;
    std::string warning = "EVALUATION_ONLY_DO_NOT_USE_FOR_CONTROL";
    Pose3D pose{};
};

// ============================================================================
// RPC Request & Response Payloads
// ============================================================================

struct MotionCommandRequest {
    std::string idempotency_key;
    MotionCommandType command = MotionCommandType::HOVER;
    double target_z_world = 0.0;
    std::string reason;
    bool operator_confirmed = false;  // Required true for ABORT
};

struct MotionCommandResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool accepted = false;
    std::string motion_state;
    std::string message;
};

struct ExecutePathRequest {
    std::string idempotency_key;
    std::string goal_id;
    std::uint32_t path_revision = 0;
    std::string expected_map_version;
    std::string frame_id = "world";
    std::vector<Pose3D> waypoints;
    double max_speed_mps = 1.0;
    double yaw_rate_radps = 0.8;
    double position_tolerance_m = 0.2;
    double yaw_tolerance_rad = 0.15;
    double settle_time_s = 0.5;
    double timeout_s = 60.0;
};

struct ExecutePathResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool accepted = false;
    std::uint32_t active_revision = 0;
    std::string message;
};

struct TriggerMissionRequest {
    std::string idempotency_key;
    MissionCommandType command = MissionCommandType::START;
    std::string mission_id;
    std::string mission_config_path;
    std::string expected_map_version;
};

struct TriggerMissionResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool accepted = false;
    std::string current_state;
    std::string message;
};

struct PlanRouteRequest {
    std::string goal_id;
    Pose3D start{};
    Pose3D goal{};
    std::string frame_id = "world";
    std::string map_version;
};

struct PlanRouteResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool feasible = false;
    std::uint32_t path_revision = 0;
    std::string map_version;
    double min_clearance_m = 0.0;
    double length_m = 0.0;
    std::vector<Pose3D> waypoints;
    std::string message;
};

struct ExplorationCommandRequest {
    std::string idempotency_key;
    ExplorationCommandType command = ExplorationCommandType::START;
};

struct ExplorationCommandResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool accepted = false;
    std::string state;
    std::string message;
};

struct InspectDeviceRequest {
    std::string idempotency_key;
    std::string inspection_id;
    std::string mission_id;
    std::string device_id;
    std::string expected_device_type;
    bool save_artifacts = true;
    std::string output_dir;
    Pose3D camera_pose_world{};
};

struct InspectDeviceResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool success = false;
    std::string message;
    PerceptionResultData result{};
};

struct SaveSnapshotRequest {
    std::string idempotency_key;
};

struct SaveSnapshotResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool success = false;
    std::string snapshot_path;
    std::string sha256;
    std::string message;
};

struct VideoSetSourceRequest {
    VideoSourceType source = VideoSourceType::RAW;
};

struct VideoSetSourceResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool accepted = false;
    VideoSourceType active_source = VideoSourceType::RAW;
    std::string stream_uri;
    std::string codec;
    std::string message;
};

struct EvalSetGtOverlayRequest {
    bool enabled = false;  // Default false; must be explicitly opted in for evaluation
};

struct EvalSetGtOverlayResponse {
    ErrorCode error_code = ErrorCode::OK;
    bool enabled = false;
    bool evaluation_only = true;
    std::string message;
};

}  // namespace skysentinel::ipc::v1
