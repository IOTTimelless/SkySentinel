#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "qgc_ros2_bridge/json_codec.hpp"
#include "qgc_ros2_bridge/ndjson_tcp_server.hpp"
#include "qgc_ros2_bridge/rpc_dispatcher.hpp"
#include "qgc_ros2_bridge/safety_gate.hpp"

namespace skysentinel::bridge {
namespace {

using namespace skysentinel::ipc::v1;

class MockBridgeBackend : public IBridgeBackend {
public:
    double sim_sec = 42.5;
    int motion_cmd_calls = 0;
    int execute_path_calls = 0;
    int mission_trigger_calls = 0;
    int plan_route_calls = 0;
    int exploration_calls = 0;
    int inspect_calls = 0;
    int snapshot_calls = 0;

    MotionCommandType last_motion_cmd = MotionCommandType::HOVER;
    VideoSourceType video_src = VideoSourceType::RAW;
    bool gt_enabled = false;

    double current_ros_sim_sec() const override { return sim_sec; }

    MotionCommandResponse call_motion_command(const MotionCommandRequest& req) override {
        ++motion_cmd_calls;
        last_motion_cmd = req.command;
        return {ErrorCode::OK, true, "READY_HOVER", "mock motion accepted"};
    }

    ExecutePathResponse call_execute_path(const ExecutePathRequest& req) override {
        ++execute_path_calls;
        return {ErrorCode::OK, true, req.path_revision, "mock path accepted"};
    }

    TriggerMissionResponse call_trigger_mission(const TriggerMissionRequest& /*req*/) override {
        ++mission_trigger_calls;
        return {ErrorCode::OK, true, "NAVIGATING", "mock mission accepted"};
    }

    PlanRouteResponse call_plan_route(const PlanRouteRequest& req) override {
        ++plan_route_calls;
        PlanRouteResponse r{};
        r.error_code = ErrorCode::OK;
        r.feasible = true;
        r.path_revision = 7;
        r.map_version = req.map_version;
        r.min_clearance_m = 0.65;
        r.length_m = 12.3;
        r.waypoints = {req.start, req.goal};
        r.message = "feasible";
        return r;
    }

    ExplorationCommandResponse call_exploration_command(
        const ExplorationCommandRequest& /*req*/) override {
        ++exploration_calls;
        return {ErrorCode::OK, true, "RUNNING", "mock exploration accepted"};
    }

    InspectDeviceResponse call_inspect_device(const InspectDeviceRequest& req) override {
        ++inspect_calls;
        InspectDeviceResponse r{};
        r.error_code = ErrorCode::OK;
        r.success = true;
        r.message = "inspected";
        r.result.inspection_id = req.inspection_id;
        r.result.device_id = req.device_id;
        r.result.detection_status = "DETECTED";
        return r;
    }

    SaveSnapshotResponse call_save_snapshot(const SaveSnapshotRequest& /*req*/) override {
        ++snapshot_calls;
        return {ErrorCode::OK, true, "/tmp/map.bt", "deadbeef", "/tmp/map.bt|deadbeef"};
    }

    VideoSetSourceResponse set_video_source(const VideoSetSourceRequest& req) override {
        video_src = req.source;
        return {ErrorCode::OK, true, video_src, "udp://127.0.0.1:5600", "H264_RTP", "switched"};
    }

    VideoSourceType active_video_source() const override { return video_src; }
    std::string video_stream_uri() const override { return "udp://127.0.0.1:5600"; }
    std::string video_codec() const override { return "H264_RTP"; }

    EvalSetGtOverlayResponse set_gt_overlay(bool enabled) override {
        gt_enabled = enabled;
        return {ErrorCode::OK, gt_enabled, true, enabled ? "enabled" : "disabled"};
    }

    bool gt_overlay_enabled() const override { return gt_enabled; }
};

class BridgeFixture : public ::testing::Test {
protected:
    std::int64_t fake_now_ms = 10000;
    SafetyGate gate{kMotionStatusStaleMs, 8};
    MockBridgeBackend backend;
    RpcDispatcher dispatcher{gate, backend, [this]() { return fake_now_ms; }};

    nlohmann::json rpc(const std::string& method, const nlohmann::json& params, const std::string& id = "1") {
        return dispatcher.handle_json({
            {"jsonrpc", "2.0"},
            {"id", id},
            {"method", method},
            {"params", params},
        });
    }
};

TEST_F(BridgeFixture, HelloHandshakeAndFailClosedInvariants) {
    const auto resp = rpc("hello", {
        {"client_name", "skysentinel_qgc"},
        {"client_version", "0.1.0"},
        {"protocol_version", "skysentinel.qgc.ipc.v1"},
    });
    ASSERT_TRUE(resp.contains("result"));
    EXPECT_EQ(resp["result"]["protocol_version"], "skysentinel.qgc.ipc.v1");
    EXPECT_FALSE(resp["result"]["enable_real_control"].get<bool>());
    EXPECT_FALSE(resp["result"]["gt_overlay_enabled"].get<bool>());
    EXPECT_EQ(resp["result"]["video_codec"], "H264_RTP");

    const auto bad = rpc("hello", {{"protocol_version", "unknown.v9"}});
    ASSERT_TRUE(bad.contains("error"));
    EXPECT_EQ(bad["error"]["data"]["error_code"], "INVALID_COMMAND");
}

TEST_F(BridgeFixture, StaleSourceRejectsAllWriteControls) {
    // No MotionStatus received yet -> STALE_SOURCE
    auto r1 = rpc("motion.command", {
        {"idempotency_key", "k-stale-1"},
        {"command", "TAKEOFF"},
        {"target_z_world", 1.5},
    });
    ASSERT_TRUE(r1.contains("error"));
    EXPECT_EQ(r1["error"]["code"], static_cast<int>(ErrorCode::STALE_SOURCE));
    EXPECT_EQ(r1["error"]["data"]["error_code"], "STALE_SOURCE");
    EXPECT_EQ(backend.motion_cmd_calls, 0);

    // Receive fresh MotionStatus at t=10000 ms
    gate.update_motion_status(BackendMode::KINEMATIC, true, fake_now_ms);
    fake_now_ms += 1500;  // exactly at 1500 ms boundary -> still fresh
    auto r2 = rpc("motion.command", {
        {"idempotency_key", "k-fresh-1"},
        {"command", "HOVER"},
    });
    ASSERT_TRUE(r2.contains("result"));
    EXPECT_TRUE(r2["result"]["accepted"].get<bool>());
    EXPECT_EQ(backend.motion_cmd_calls, 1);

    // Advance past 1500 ms -> STALE_SOURCE
    fake_now_ms += 1;  // 1501 ms
    auto r3 = rpc("motion.command", {
        {"idempotency_key", "k-stale-2"},
        {"command", "LAND"},
    });
    ASSERT_TRUE(r3.contains("error"));
    EXPECT_EQ(r3["error"]["data"]["error_code"], "STALE_SOURCE");
    EXPECT_EQ(backend.motion_cmd_calls, 1);
}

TEST_F(BridgeFixture, ObserveOnlyHardRejectsWriteControlAllowsReadOnly) {
    gate.update_motion_status(BackendMode::OBSERVE_ONLY, true, fake_now_ms);

    // motion.command (even ABORT!) must be hard-rejected in OBSERVE_ONLY
    auto r_abort = rpc("motion.command", {
        {"idempotency_key", "k-obs-abort"},
        {"command", "ABORT"},
        {"operator_confirmed", true},
    });
    ASSERT_TRUE(r_abort.contains("error"));
    EXPECT_EQ(r_abort["error"]["data"]["error_code"], "REJECTED_READ_ONLY");

    // motion.execute_path rejected
    auto r_path = rpc("motion.execute_path", {
        {"idempotency_key", "k-obs-path"},
        {"goal_id", "g1"},
        {"waypoints", {{{"position", {{"x", 1.0}, {"y", 0.0}, {"z", 1.5}}}}}},
    });
    ASSERT_TRUE(r_path.contains("error"));
    EXPECT_EQ(r_path["error"]["data"]["error_code"], "REJECTED_READ_ONLY");

    // mission.trigger rejected
    auto r_mission = rpc("mission.trigger", {
        {"idempotency_key", "k-obs-mission"},
        {"command", "START"},
    });
    ASSERT_TRUE(r_mission.contains("error"));
    EXPECT_EQ(r_mission["error"]["data"]["error_code"], "REJECTED_READ_ONLY");

    // exploration.command rejected
    auto r_exp = rpc("exploration.command", {
        {"idempotency_key", "k-obs-exp"},
        {"command", "START"},
    });
    ASSERT_TRUE(r_exp.contains("error"));
    EXPECT_EQ(r_exp["error"]["data"]["error_code"], "REJECTED_READ_ONLY");

    EXPECT_EQ(backend.motion_cmd_calls, 0);
    EXPECT_EQ(backend.execute_path_calls, 0);
    EXPECT_EQ(backend.mission_trigger_calls, 0);
    EXPECT_EQ(backend.exploration_calls, 0);

    // Read-only / diagnostic RPCs remain allowed in OBSERVE_ONLY
    auto r_plan = rpc("navigation.plan_route", {
        {"goal_id", "g1"},
        {"start", {{"position", {{"x", 0.0}, {"y", 0.0}, {"z", 1.0}}}}},
        {"goal", {{"position", {{"x", 2.0}, {"y", 0.0}, {"z", 1.0}}}}},
        {"map_version", "v1"},
    });
    ASSERT_TRUE(r_plan.contains("result"));
    EXPECT_TRUE(r_plan["result"]["feasible"].get<bool>());

    auto r_snap = rpc("mapping.save_snapshot", {{"idempotency_key", "k-snap-1"}});
    ASSERT_TRUE(r_snap.contains("result"));
    EXPECT_TRUE(r_snap["result"]["success"].get<bool>());
}

TEST_F(BridgeFixture, HealthGateBlocksNormalControlButPermitsConfirmedAbort) {
    gate.update_motion_status(BackendMode::SITL_CONTROL, false, fake_now_ms);

    // Normal TAKEOFF rejected when health_ok == false
    auto r_takeoff = rpc("motion.command", {
        {"idempotency_key", "k-unhealthy-1"},
        {"command", "TAKEOFF"},
    });
    ASSERT_TRUE(r_takeoff.contains("error"));
    EXPECT_EQ(r_takeoff["error"]["data"]["error_code"], "REJECTED_READ_ONLY");

    // ABORT without operator_confirmed=true rejected as INVALID_COMMAND
    auto r_abort_unconfirmed = rpc("motion.command", {
        {"idempotency_key", "k-unhealthy-2"},
        {"command", "ABORT"},
        {"operator_confirmed", false},
    });
    ASSERT_TRUE(r_abort_unconfirmed.contains("error"));
    EXPECT_EQ(r_abort_unconfirmed["error"]["data"]["error_code"], "INVALID_COMMAND");

    // ABORT with operator_confirmed=true ALLOWED even when health_ok == false
    auto r_abort_ok = rpc("motion.command", {
        {"idempotency_key", "k-unhealthy-3"},
        {"command", "ABORT"},
        {"operator_confirmed", true},
        {"reason", "emergency_stop"},
    });
    ASSERT_TRUE(r_abort_ok.contains("result"));
    EXPECT_TRUE(r_abort_ok["result"]["accepted"].get<bool>());
    EXPECT_EQ(backend.last_motion_cmd, MotionCommandType::ABORT);
}

TEST_F(BridgeFixture, HoverEnumAcceptedAndLegacyHoldExplicitlyRejected) {
    gate.update_motion_status(BackendMode::KINEMATIC, true, fake_now_ms);

    auto r_hold = rpc("motion.command", {
        {"idempotency_key", "k-hold"},
        {"command", "HOLD"},
    });
    ASSERT_TRUE(r_hold.contains("error"));
    EXPECT_EQ(r_hold["error"]["code"], static_cast<int>(ErrorCode::INVALID_COMMAND));
    EXPECT_EQ(r_hold["error"]["data"]["error_code"], "INVALID_COMMAND");

    auto r_hover = rpc("motion.command", {
        {"idempotency_key", "k-hover"},
        {"command", "HOVER"},
    });
    ASSERT_TRUE(r_hover.contains("result"));
    EXPECT_TRUE(r_hover["result"]["accepted"].get<bool>());
    EXPECT_EQ(backend.last_motion_cmd, MotionCommandType::HOVER);
}

TEST_F(BridgeFixture, IdempotencyDeduplicationAndMapVersionCheck) {
    gate.update_motion_status(BackendMode::KINEMATIC, true, fake_now_ms);
    gate.update_map_version("zone_c_v4");

    // Map version mismatch rejected (does not consume idempotency key)
    auto r_mismatch = rpc("mission.trigger", {
        {"idempotency_key", "k-mission-1"},
        {"command", "START"},
        {"expected_map_version", "zone_a_v1"},
    });
    ASSERT_TRUE(r_mismatch.contains("error"));
    EXPECT_EQ(r_mismatch["error"]["data"]["error_code"], "MAP_VERSION_MISMATCH");

    // Matching map version succeeds
    auto r_ok = rpc("mission.trigger", {
        {"idempotency_key", "k-mission-1"},
        {"command", "START"},
        {"expected_map_version", "zone_c_v4"},
    });
    ASSERT_TRUE(r_ok.contains("result"));
    EXPECT_TRUE(r_ok["result"]["accepted"].get<bool>());

    // Re-submitting same idempotency_key returns DUPLICATE_IDEMPOTENCY_KEY
    auto r_dup = rpc("mission.trigger", {
        {"idempotency_key", "k-mission-1"},
        {"command", "START"},
        {"expected_map_version", "zone_c_v4"},
    });
    ASSERT_TRUE(r_dup.contains("error"));
    EXPECT_EQ(r_dup["error"]["data"]["error_code"], "DUPLICATE_IDEMPOTENCY_KEY");
    EXPECT_EQ(backend.mission_trigger_calls, 1);
}

TEST_F(BridgeFixture, GtOverlayDefaultDisabledAndStrictlyEvaluationOnly) {
    EXPECT_FALSE(backend.gt_overlay_enabled());

    auto r_on = rpc("eval.set_gt_overlay", {{"enabled", true}});
    ASSERT_TRUE(r_on.contains("result"));
    EXPECT_TRUE(r_on["result"]["enabled"].get<bool>());
    EXPECT_TRUE(r_on["result"]["evaluation_only"].get<bool>());
    EXPECT_TRUE(backend.gt_overlay_enabled());

    // Even if someone tampers with GtPoseOverlayData::evaluation_only=false, codec forces true
    GtPoseOverlayData gt{};
    gt.evaluation_only = false;
    const auto gt_json = codec::to_json(gt);
    EXPECT_TRUE(gt_json["evaluation_only"].get<bool>());
    EXPECT_EQ(gt_json["warning"], "EVALUATION_ONLY_DO_NOT_USE_FOR_CONTROL");

    auto r_off = rpc("eval.set_gt_overlay", {{"enabled", false}});
    ASSERT_TRUE(r_off.contains("result"));
    EXPECT_FALSE(r_off["result"]["enabled"].get<bool>());
    EXPECT_FALSE(backend.gt_overlay_enabled());
}

TEST_F(BridgeFixture, NdjsonTcpServerRoundTripAndBroadcast) {
    gate.update_motion_status(BackendMode::KINEMATIC, true, fake_now_ms);

    NdjsonTcpServer server("127.0.0.1", 0);
    server.set_line_handler([this](std::uint64_t /*cid*/, const std::string& line) {
        return dispatcher.handle_line(line);
    });
    ASSERT_TRUE(server.start());
    const std::uint16_t port = server.bound_port();
    ASSERT_GT(port, 0);

    int sock = ::socket(AF_INET, SOCK_STREAM, 0);
    ASSERT_GE(sock, 0);
    timeval tv{2, 0};
    ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr), 1);
    ASSERT_EQ(::connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);

    auto read_line = [sock]() -> std::string {
        std::string line;
        char c = 0;
        while (::recv(sock, &c, 1, 0) == 1) {
            if (c == '\n') break;
            line.push_back(c);
        }
        return line;
    };

    // 1. Send hello RPC over TCP NDJSON
    const std::string hello_req =
        R"({"jsonrpc":"2.0","id":"tcp-1","method":"hello","params":{"protocol_version":"skysentinel.qgc.ipc.v1"}})" "\n";
    ASSERT_EQ(::send(sock, hello_req.data(), hello_req.size(), 0), static_cast<ssize_t>(hello_req.size()));
    const auto hello_reply = nlohmann::json::parse(read_line());
    EXPECT_EQ(hello_reply["id"], "tcp-1");
    EXPECT_FALSE(hello_reply["result"]["enable_real_control"].get<bool>());

    // 2. Send motion.command(HOVER) over TCP NDJSON
    const std::string hover_req =
        R"({"jsonrpc":"2.0","id":"tcp-2","method":"motion.command","params":{"idempotency_key":"tcp-k1","command":"HOVER"}})" "\n";
    ASSERT_EQ(::send(sock, hover_req.data(), hover_req.size(), 0), static_cast<ssize_t>(hover_req.size()));
    const auto hover_reply = nlohmann::json::parse(read_line());
    EXPECT_EQ(hover_reply["id"], "tcp-2");
    EXPECT_TRUE(hover_reply["result"]["accepted"].get<bool>());

    // 3. Server broadcast push notification
    MotionStatusData ms{};
    ms.backend_mode = BackendMode::KINEMATIC;
    ms.motion_state = "READY_HOVER";
    ms.health_ok = true;
    server.broadcast(codec::make_notification(events::kTelemetryMotionStatus, codec::to_json(ms)).dump());
    const auto notif = nlohmann::json::parse(read_line());
    EXPECT_FALSE(notif.contains("id"));
    EXPECT_EQ(notif["method"], "telemetry.motion_status");
    EXPECT_EQ(notif["params"]["backend_mode"], "KINEMATIC");

    ::close(sock);
    server.stop();
}

}  // namespace
}  // namespace skysentinel::bridge
