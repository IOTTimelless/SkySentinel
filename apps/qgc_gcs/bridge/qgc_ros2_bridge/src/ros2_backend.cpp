#include "qgc_ros2_bridge/ros2_backend.hpp"

#include <future>

#include "qgc_ros2_bridge/json_codec.hpp"

namespace skysentinel::bridge {

namespace {

ipc::v1::Pose3D from_ros_pose(const geometry_msgs::msg::Pose& p) {
    ipc::v1::Pose3D out{};
    out.position.x = p.position.x;
    out.position.y = p.position.y;
    out.position.z = p.position.z;
    out.orientation.x = p.orientation.x;
    out.orientation.y = p.orientation.y;
    out.orientation.z = p.orientation.z;
    out.orientation.w = p.orientation.w;
    return out;
}

geometry_msgs::msg::Pose to_ros_pose(const ipc::v1::Pose3D& p) {
    geometry_msgs::msg::Pose out{};
    out.position.x = p.position.x;
    out.position.y = p.position.y;
    out.position.z = p.position.z;
    out.orientation.x = p.orientation.x;
    out.orientation.y = p.orientation.y;
    out.orientation.z = p.orientation.z;
    out.orientation.w = p.orientation.w;
    return out;
}

double stamp_to_sec(const builtin_interfaces::msg::Time& t) {
    return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

ipc::v1::PerceptionResultData from_ros_perception(
    const sky_sentinel_msgs::msg::PerceptionResult& msg) {
    ipc::v1::PerceptionResultData out{};
    out.stamp = codec::make_timestamp(stamp_to_sec(msg.header.stamp));
    out.inspection_id = msg.inspection_id;
    out.mission_id = msg.mission_id;
    out.device_id = msg.device_id;
    out.device_type = msg.device_type;
    out.detection_status = msg.detection_status;
    out.device_state = msg.device_state;
    out.anomaly_type = msg.anomaly_type;
    out.diagnostic_status = msg.diagnostic_status;
    out.confidence = msg.confidence;
    out.estimated_reading = msg.estimated_reading;
    out.image_timestamp_sec = stamp_to_sec(msg.image_timestamp);
    out.image_path = msg.image_path;
    out.annotated_image_path = msg.annotated_image_path;

    out.quality.status = msg.quality.status;
    out.quality.acceptable = msg.quality.acceptable;
    out.quality.sharpness = msg.quality.sharpness;
    out.quality.mean_brightness = msg.quality.mean_brightness;
    out.quality.underexposed_ratio = msg.quality.underexposed_ratio;
    out.quality.overexposed_ratio = msg.quality.overexposed_ratio;
    out.quality.occlusion_ratio = msg.quality.occlusion_ratio;
    out.quality.width = msg.quality.width;
    out.quality.height = msg.quality.height;
    out.quality.reason = msg.quality.reason;

    out.detections.reserve(msg.detections.size());
    for (const auto& det : msg.detections) {
        ipc::v1::DeviceDetectionData d{};
        d.device_type = det.device_type;
        d.confidence = det.confidence;
        d.bbox_x = det.bbox_x;
        d.bbox_y = det.bbox_y;
        d.bbox_w = det.bbox_w;
        d.bbox_h = det.bbox_h;
        d.evidence = det.evidence;
        out.detections.push_back(std::move(d));
    }

    out.diagnostic_message = msg.diagnostic_message;
    out.inference_time_ms = msg.inference_time_ms;
    out.model_name = msg.model_name;
    out.model_version = msg.model_version;
    return out;
}

template <typename SrvT>
std::pair<ipc::v1::ErrorCode, typename SrvT::Response::SharedPtr> invoke_service_sync(
    const typename rclcpp::Client<SrvT>::SharedPtr& client,
    const typename SrvT::Request::SharedPtr& request,
    std::chrono::milliseconds wait_timeout,
    std::chrono::milliseconds call_timeout,
    std::string& err_msg) {
    if (!client->wait_for_service(wait_timeout)) {
        err_msg = "ROS 2 service unavailable: " + std::string(client->get_service_name());
        return {ipc::v1::ErrorCode::SERVICE_UNAVAILABLE, nullptr};
    }
    auto future = client->async_send_request(request);
    if (future.wait_for(call_timeout) != std::future_status::ready) {
        err_msg = "ROS 2 service call timed out: " + std::string(client->get_service_name());
        return {ipc::v1::ErrorCode::TIMEOUT, nullptr};
    }
    return {ipc::v1::ErrorCode::OK, future.get()};
}

}  // namespace

Ros2BridgeBackend::Ros2BridgeBackend(
    SafetyGate& safety_gate,
    BroadcastFn broadcast_fn,
    const rclcpp::NodeOptions& options)
    : rclcpp::Node("qgc_ros2_bridge", options),
      gate_(safety_gate),
      broadcast_(std::move(broadcast_fn)) {
    this->declare_parameter<std::string>("video_stream_uri", "udp://127.0.0.1:5600");
    this->declare_parameter<std::string>("video_codec", "H264_RTP");
    this->declare_parameter<int>("service_wait_timeout_ms", 1000);
    this->declare_parameter<int>("service_call_timeout_ms", 5000);

    video_stream_uri_ = this->get_parameter("video_stream_uri").as_string();
    video_codec_ = this->get_parameter("video_codec").as_string();
    service_wait_timeout_ = std::chrono::milliseconds(
        this->get_parameter("service_wait_timeout_ms").as_int());
    service_call_timeout_ = std::chrono::milliseconds(
        this->get_parameter("service_call_timeout_ms").as_int());

    clock_ = this->get_clock();
    sub_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    client_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_cb_group_;

    motion_status_sub_ = this->create_subscription<sky_sentinel_msgs::msg::MotionStatus>(
        "/sky_sentinel/motion/status",
        rclcpp::QoS(10),
        std::bind(&Ros2BridgeBackend::on_motion_status, this, std::placeholders::_1),
        sub_opts);

    // Match route_planner_node VOLATILE publisher durability so map slices are always received
    map_slice_sub_ = this->create_subscription<sky_sentinel_msgs::msg::NavigationMapSlice>(
        "/sky_sentinel/navigation/map_slice",
        rclcpp::QoS(1),
        std::bind(&Ros2BridgeBackend::on_map_slice, this, std::placeholders::_1),
        sub_opts);

    mission_summary_sub_ = this->create_subscription<sky_sentinel_msgs::msg::MissionSummary>(
        "/sky_sentinel/mission/summary",
        rclcpp::QoS(10),
        std::bind(&Ros2BridgeBackend::on_mission_summary, this, std::placeholders::_1),
        sub_opts);

    exploration_status_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/sky_sentinel/mode_a/status",
        rclcpp::QoS(10),
        std::bind(&Ros2BridgeBackend::on_exploration_status, this, std::placeholders::_1),
        sub_opts);

    map_handover_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/sky_sentinel/navigation/map_handover",
        rclcpp::QoS(10),
        std::bind(&Ros2BridgeBackend::on_map_handover, this, std::placeholders::_1),
        sub_opts);

    perception_result_sub_ = this->create_subscription<sky_sentinel_msgs::msg::PerceptionResult>(
        "/sky_sentinel/perception/result",
        rclcpp::QoS(10),
        std::bind(&Ros2BridgeBackend::on_perception_result, this, std::placeholders::_1),
        sub_opts);

    // Local non-flight video source selector topic consumed by ros2_gst_video_bridge
    video_source_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/sky_sentinel/qgc_bridge/video_source",
        rclcpp::QoS(1).transient_local().reliable());

    // Formal ROS 2 service clients (never /fmu/in/*, /planning/pos_cmd, or /set_entity_state)
    motion_cmd_client_ = this->create_client<sky_sentinel_msgs::srv::MotionCommand>(
        "/sky_sentinel/motion/command", rmw_qos_profile_services_default, client_cb_group_);
    execute_path_client_ = this->create_client<sky_sentinel_msgs::srv::ExecutePath>(
        "/sky_sentinel/motion/execute_path", rmw_qos_profile_services_default, client_cb_group_);
    mission_trigger_client_ = this->create_client<sky_sentinel_msgs::srv::TriggerMission>(
        "/sky_sentinel/mission/trigger", rmw_qos_profile_services_default, client_cb_group_);
    plan_route_client_ = this->create_client<sky_sentinel_msgs::srv::PlanRoute>(
        "/sky_sentinel/navigation/plan_route", rmw_qos_profile_services_default, client_cb_group_);
    exploration_cmd_client_ = this->create_client<sky_sentinel_msgs::srv::ExplorationCommand>(
        "/sky_sentinel/mode_a/command", rmw_qos_profile_services_default, client_cb_group_);
    inspect_device_client_ = this->create_client<sky_sentinel_msgs::srv::InspectDevice>(
        "/sky_sentinel/perception/inspect_device", rmw_qos_profile_services_default, client_cb_group_);
    save_snapshot_client_ = this->create_client<std_srvs::srv::Trigger>(
        "/sky_sentinel/mapping/save_snapshot", rmw_qos_profile_services_default, client_cb_group_);

    health_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&Ros2BridgeBackend::on_health_timer, this),
        sub_cb_group_);

    RCLCPP_INFO(
        this->get_logger(),
        "qgc_ros2_bridge initialized (enable_real_control=false, gt_overlay_enabled=false)");
}

double Ros2BridgeBackend::current_ros_sim_sec() const {
    return clock_ ? clock_->now().seconds() : 0.0;
}

void Ros2BridgeBackend::emit_notification(std::string_view method, const nlohmann::json& params) {
    if (!broadcast_) {
        return;
    }
    broadcast_(codec::make_notification(method, params).dump());
}

void Ros2BridgeBackend::on_motion_status(
    const sky_sentinel_msgs::msg::MotionStatus::SharedPtr msg) {
    const auto mode = ipc::v1::parse_backend_mode(msg->backend_mode);
    const std::int64_t now_mono = codec::now_monotonic_ms();
    gate_.update_motion_status(mode, msg->health_ok, now_mono);

    ipc::v1::MotionStatusData data{};
    data.stamp = codec::make_timestamp(stamp_to_sec(msg->header.stamp));
    data.stamp.monotonic_ms = now_mono;
    data.frame_id = msg->header.frame_id.empty() ? "world" : msg->header.frame_id;
    data.backend_mode = mode;
    data.motion_state = msg->motion_state;
    data.abort_phase = ipc::v1::parse_abort_phase(msg->abort_phase);
    data.armed = msg->armed;
    data.offboard_active = msg->offboard_active;
    data.landed = msg->landed;
    data.failsafe = msg->failsafe;
    data.ekf_ev_active = msg->ekf_ev_active;
    data.health_ok = msg->health_ok;
    data.world_pose = from_ros_pose(msg->world_pose);
    data.velocity_world.x = msg->velocity_world.x;
    data.velocity_world.y = msg->velocity_world.y;
    data.velocity_world.z = msg->velocity_world.z;
    data.active_goal_id = msg->active_goal_id;
    data.active_path_revision = msg->active_path_revision;
    data.active_waypoint_index = msg->active_waypoint_index;
    data.total_waypoints = msg->total_waypoints;
    data.goal_status = msg->goal_status;
    data.distance_to_goal_m = msg->distance_to_goal_m;
    data.yaw_error_rad = msg->yaw_error_rad;
    data.detail = msg->detail;

    emit_notification(ipc::v1::events::kTelemetryMotionStatus, codec::to_json(data));
}

void Ros2BridgeBackend::on_map_slice(
    const sky_sentinel_msgs::msg::NavigationMapSlice::SharedPtr msg) {
    gate_.update_map_version(msg->map_version);

    ipc::v1::NavigationMapSliceData data{};
    data.stamp = codec::make_timestamp(stamp_to_sec(msg->grid.header.stamp));
    data.map_version = msg->map_version;
    data.frame_id = msg->grid.header.frame_id.empty() ? "world" : msg->grid.header.frame_id;
    data.resolution_m = msg->grid.info.resolution;
    data.width = msg->grid.info.width;
    data.height = msg->grid.info.height;
    data.origin = from_ros_pose(msg->grid.info.origin);
    data.cells.assign(msg->grid.data.begin(), msg->grid.data.end());

    emit_notification(ipc::v1::events::kMapSlice, codec::to_json(data));
}

void Ros2BridgeBackend::on_mission_summary(
    const sky_sentinel_msgs::msg::MissionSummary::SharedPtr msg) {
    ipc::v1::MissionSummaryData data{};
    data.stamp = codec::make_timestamp(stamp_to_sec(msg->header.stamp));
    data.mission_id = msg->mission_id;
    data.mission_state = msg->mission_state;
    data.mission_start_time = msg->mission_start_time;
    data.mission_end_time = msg->mission_end_time;
    data.total_devices = msg->total_devices;
    data.completed_devices = msg->completed_devices;
    data.abnormal_devices = msg->abnormal_devices;
    data.failed_devices = msg->failed_devices;
    data.skipped_devices = msg->skipped_devices;
    data.inspection_duration = msg->inspection_duration;
    data.report_json_path = msg->report_json_path;
    data.report_markdown_path = msg->report_markdown_path;

    data.records.reserve(msg->records.size());
    for (const auto& rec : msg->records) {
        ipc::v1::DeviceInspectionRecordData r{};
        r.device_id = rec.device_id;
        r.device_type = rec.device_type;
        r.lifecycle_state = rec.lifecycle_state;
        r.observation_pose = from_ros_pose(rec.observation_pose);
        r.perception = from_ros_perception(rec.perception);
        r.retry_count = rec.retry_count;
        r.failure_reason = rec.failure_reason;
        r.duration_sec = rec.duration_sec;
        data.records.push_back(std::move(r));
    }

    emit_notification(ipc::v1::events::kMissionSummary, codec::to_json(data));
}

void Ros2BridgeBackend::on_exploration_status(const std_msgs::msg::String::SharedPtr msg) {
    ipc::v1::ExplorationStatusData data{};
    data.stamp = codec::make_timestamp(current_ros_sim_sec());
    data.raw_json = msg->data;
    emit_notification(ipc::v1::events::kExplorationStatus, codec::to_json(data));
}

void Ros2BridgeBackend::on_map_handover(const std_msgs::msg::String::SharedPtr msg) {
    ipc::v1::MapHandoverData data{};
    data.stamp = codec::make_timestamp(current_ros_sim_sec());
    data.raw_json = msg->data;
    emit_notification(ipc::v1::events::kNavigationMapHandover, codec::to_json(data));
}

void Ros2BridgeBackend::on_perception_result(
    const sky_sentinel_msgs::msg::PerceptionResult::SharedPtr msg) {
    const auto data = from_ros_perception(*msg);
    emit_notification(ipc::v1::events::kPerceptionResult, codec::to_json(data));
}

void Ros2BridgeBackend::on_gt_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const std::int64_t now_mono = codec::now_monotonic_ms();
    {
        std::lock_guard<std::mutex> lock(gt_mutex_);
        if (!gt_overlay_enabled_) {
            return;
        }
        // Downsample GT overlay to <= 10 Hz
        if (now_mono - last_gt_emit_mono_ms_ < 100) {
            return;
        }
        last_gt_emit_mono_ms_ = now_mono;
    }

    ipc::v1::GtPoseOverlayData gt{};
    gt.stamp = codec::make_timestamp(stamp_to_sec(msg->header.stamp));
    gt.stamp.monotonic_ms = now_mono;
    gt.frame_id = msg->header.frame_id.empty() ? "world" : msg->header.frame_id;
    gt.evaluation_only = true;
    gt.pose = from_ros_pose(msg->pose.pose);

    emit_notification(ipc::v1::events::kEvalGtPose, codec::to_json(gt));
}

void Ros2BridgeBackend::on_health_timer() {
    const std::int64_t now_mono = codec::now_monotonic_ms();
    const auto snap = gate_.snapshot(now_mono);
    auto ts = codec::make_timestamp(current_ros_sim_sec());
    ts.monotonic_ms = now_mono;

    emit_notification(
        ipc::v1::events::kBridgeHealth,
        nlohmann::json{
            {"stamp", codec::to_json(ts)},
            {"motion_status_fresh", snap.motion_fresh},
            {"motion_age_ms", snap.motion_age_ms},
            {"ros_connected", rclcpp::ok()},
            {"active_backend_mode", std::string(ipc::v1::to_string(snap.backend_mode))},
            {"active_map_version", snap.active_map_version},
            {"gt_overlay_enabled", gt_overlay_enabled()},
        });
}

ipc::v1::MotionCommandResponse Ros2BridgeBackend::call_motion_command(
    const ipc::v1::MotionCommandRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::MotionCommand::Request>();
    ros_req->command = std::string(ipc::v1::to_string(req.command));
    ros_req->target_z_world = req.target_z_world;
    ros_req->reason = req.reason;

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::MotionCommand>(
        motion_cmd_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::MotionCommandResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.accepted = ros_resp->accepted;
    resp.motion_state = ros_resp->motion_state;
    resp.message = ros_resp->message;
    return resp;
}

ipc::v1::ExecutePathResponse Ros2BridgeBackend::call_execute_path(
    const ipc::v1::ExecutePathRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::ExecutePath::Request>();
    ros_req->goal_id = req.goal_id;
    ros_req->path_revision = req.path_revision;
    ros_req->frame_id = req.frame_id;
    ros_req->waypoints.reserve(req.waypoints.size());
    for (const auto& wp : req.waypoints) {
        ros_req->waypoints.push_back(to_ros_pose(wp));
    }
    ros_req->max_speed_mps = req.max_speed_mps;
    ros_req->yaw_rate_radps = req.yaw_rate_radps;
    ros_req->position_tolerance_m = req.position_tolerance_m;
    ros_req->yaw_tolerance_rad = req.yaw_tolerance_rad;
    ros_req->settle_time_s = req.settle_time_s;
    ros_req->timeout_s = req.timeout_s;

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::ExecutePath>(
        execute_path_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::ExecutePathResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.accepted = ros_resp->accepted;
    resp.active_revision = ros_resp->active_revision;
    resp.message = ros_resp->message;
    return resp;
}

ipc::v1::TriggerMissionResponse Ros2BridgeBackend::call_trigger_mission(
    const ipc::v1::TriggerMissionRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::TriggerMission::Request>();
    ros_req->command = std::string(ipc::v1::to_string(req.command));
    ros_req->mission_id = req.mission_id;
    ros_req->mission_config_path = req.mission_config_path;

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::TriggerMission>(
        mission_trigger_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::TriggerMissionResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.accepted = ros_resp->accepted;
    resp.current_state = ros_resp->current_state;
    resp.message = ros_resp->message;
    return resp;
}

ipc::v1::PlanRouteResponse Ros2BridgeBackend::call_plan_route(
    const ipc::v1::PlanRouteRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::PlanRoute::Request>();
    ros_req->goal_id = req.goal_id;
    ros_req->start = to_ros_pose(req.start);
    ros_req->goal = to_ros_pose(req.goal);
    ros_req->frame_id = req.frame_id;
    ros_req->map_version = req.map_version;

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::PlanRoute>(
        plan_route_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::PlanRouteResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.feasible = ros_resp->feasible;
    resp.path_revision = ros_resp->path_revision;
    resp.map_version = ros_resp->map_version;
    resp.min_clearance_m = ros_resp->min_clearance_m;
    resp.length_m = ros_resp->length_m;
    resp.message = ros_resp->message;
    resp.waypoints.reserve(ros_resp->waypoints.size());
    for (const auto& wp : ros_resp->waypoints) {
        resp.waypoints.push_back(from_ros_pose(wp));
    }
    return resp;
}

ipc::v1::ExplorationCommandResponse Ros2BridgeBackend::call_exploration_command(
    const ipc::v1::ExplorationCommandRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::ExplorationCommand::Request>();
    ros_req->command = std::string(ipc::v1::to_string(req.command));

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::ExplorationCommand>(
        exploration_cmd_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::ExplorationCommandResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.accepted = ros_resp->accepted;
    resp.state = ros_resp->state;
    resp.message = ros_resp->message;
    return resp;
}

ipc::v1::InspectDeviceResponse Ros2BridgeBackend::call_inspect_device(
    const ipc::v1::InspectDeviceRequest& req) {
    auto ros_req = std::make_shared<sky_sentinel_msgs::srv::InspectDevice::Request>();
    ros_req->inspection_id = req.inspection_id;
    ros_req->device_id = req.device_id;
    ros_req->expected_device_type = req.expected_device_type;
    ros_req->save_artifacts = req.save_artifacts;
    ros_req->output_dir = req.output_dir;
    ros_req->camera_pose_world.header.frame_id = "world";
    ros_req->camera_pose_world.header.stamp = this->get_clock()->now();
    ros_req->camera_pose_world.pose = to_ros_pose(req.camera_pose_world);
    ros_req->mission_id = req.mission_id;

    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<sky_sentinel_msgs::srv::InspectDevice>(
        inspect_device_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::InspectDeviceResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.success = ros_resp->success;
    resp.message = ros_resp->message;
    resp.result = from_ros_perception(ros_resp->result);
    return resp;
}

ipc::v1::SaveSnapshotResponse Ros2BridgeBackend::call_save_snapshot(
    const ipc::v1::SaveSnapshotRequest& /*req*/) {
    auto ros_req = std::make_shared<std_srvs::srv::Trigger::Request>();
    std::string err_msg;
    auto [code, ros_resp] = invoke_service_sync<std_srvs::srv::Trigger>(
        save_snapshot_client_, ros_req, service_wait_timeout_, service_call_timeout_, err_msg);

    ipc::v1::SaveSnapshotResponse resp{};
    resp.error_code = code;
    if (code != ipc::v1::ErrorCode::OK || !ros_resp) {
        resp.message = err_msg;
        return resp;
    }
    resp.success = ros_resp->success;
    resp.message = ros_resp->message;
    const auto sep = ros_resp->message.find('|');
    if (sep != std::string::npos) {
        resp.snapshot_path = ros_resp->message.substr(0, sep);
        resp.sha256 = ros_resp->message.substr(sep + 1);
    } else if (ros_resp->success) {
        resp.snapshot_path = ros_resp->message;
    }
    return resp;
}

ipc::v1::VideoSetSourceResponse Ros2BridgeBackend::set_video_source(
    const ipc::v1::VideoSetSourceRequest& req) {
    ipc::v1::VideoSetSourceResponse resp{};
    {
        std::lock_guard<std::mutex> lock(video_mutex_);
        active_video_source_ = req.source;
        resp.stream_uri = video_stream_uri_;
        resp.codec = video_codec_;
    }

    std_msgs::msg::String msg;
    msg.data = std::string(ipc::v1::to_string(req.source));
    video_source_pub_->publish(msg);

    resp.error_code = ipc::v1::ErrorCode::OK;
    resp.accepted = true;
    resp.active_source = req.source;
    resp.message = "Switched video source to " + msg.data;
    return resp;
}

ipc::v1::VideoSourceType Ros2BridgeBackend::active_video_source() const {
    std::lock_guard<std::mutex> lock(video_mutex_);
    return active_video_source_;
}

std::string Ros2BridgeBackend::video_stream_uri() const {
    std::lock_guard<std::mutex> lock(video_mutex_);
    return video_stream_uri_;
}

std::string Ros2BridgeBackend::video_codec() const {
    std::lock_guard<std::mutex> lock(video_mutex_);
    return video_codec_;
}

ipc::v1::EvalSetGtOverlayResponse Ros2BridgeBackend::set_gt_overlay(bool enabled) {
    std::lock_guard<std::mutex> lock(gt_mutex_);
    gt_overlay_enabled_ = enabled;

    if (enabled && !gt_sub_) {
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = sub_cb_group_;
        gt_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/sky_sentinel/gt/model_pose",
            rclcpp::SensorDataQoS(),
            std::bind(&Ros2BridgeBackend::on_gt_odom, this, std::placeholders::_1),
            sub_opts);
        RCLCPP_INFO(
            this->get_logger(),
            "Evaluation-only GT overlay enabled (subscribed /sky_sentinel/gt/model_pose)");
    } else if (!enabled && gt_sub_) {
        gt_sub_.reset();
        RCLCPP_INFO(
            this->get_logger(),
            "Evaluation-only GT overlay disabled (unsubscribed /sky_sentinel/gt/model_pose)");
    }

    ipc::v1::EvalSetGtOverlayResponse resp{};
    resp.error_code = ipc::v1::ErrorCode::OK;
    resp.enabled = enabled;
    resp.evaluation_only = true;
    resp.message = enabled
        ? "GT overlay enabled for evaluation visualization only"
        : "GT overlay disabled";
    return resp;
}

bool Ros2BridgeBackend::gt_overlay_enabled() const {
    std::lock_guard<std::mutex> lock(gt_mutex_);
    return gt_overlay_enabled_;
}

}  // namespace skysentinel::bridge
