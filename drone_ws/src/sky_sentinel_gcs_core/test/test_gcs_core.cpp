#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "sky_sentinel_gcs/communication/IRosTransport.hpp"
#include "sky_sentinel_gcs/core/CommandDispatcher.hpp"
#include "sky_sentinel_gcs/core/ConfigManager.hpp"
#include "sky_sentinel_gcs/core/Errors.hpp"
#include "sky_sentinel_gcs/core/EventBus.hpp"
#include "sky_sentinel_gcs/core/HealthMonitor.hpp"
#include "sky_sentinel_gcs/core/LogManager.hpp"
#include "sky_sentinel_gcs/core/StateStore.hpp"
#include "sky_sentinel_gcs/core/Toolbox.hpp"
#include "sky_sentinel_gcs/flight/FlightManager.hpp"
#include "sky_sentinel_gcs/gateway/LocalApiServer.hpp"
#include "sky_sentinel_gcs/mission/MissionManager.hpp"
#include "sky_sentinel_gcs/planning/RoutePlanningManager.hpp"

using namespace sky_sentinel_gcs;

namespace {

class MockRosTransport : public communication::IRosTransport {
 public:
  bool ros_ok{true};
  std::map<std::string, bool> services{
      {"motion_command", true},
      {"execute_path", true},
      {"plan_route", true},
      {"mission_trigger", true},
      {"exploration_command", true},
      {"inspect_device", true},
  };
  std::map<std::string, std::vector<std::string>> publishers{
      {"/sky_sentinel/motion/status", {"motion_node"}},
  };

  communication::MotionCommandResponse next_motion_resp{true, "", true, "READY_HOVER", "ok"};
  communication::ExecutePathResponse next_exec_resp{true, "", true, 2, "accepted"};
  communication::PlanRouteResponse next_plan_resp;
  std::vector<communication::PlanRouteResponse> plan_responses;
  std::size_t plan_call_index{0};
  communication::ExplorationCommandResponse next_explore_resp{true, "", true, "RUNNING", "started"};
  communication::TriggerMissionResponse next_mission_resp{true, "", true, "accepted", "RUNNING"};

  std::vector<std::string> motion_commands_called;

  bool rosAvailable() const override { return ros_ok; }
  std::map<std::string, bool> serviceReadiness() const override { return services; }

  std::size_t countPublishers(const std::string& topic) const override {
    const auto it = publishers.find(topic);
    return it != publishers.end() ? it->second.size() : 0;
  }

  std::vector<std::string> publisherNodeNames(const std::string& topic) const override {
    const auto it = publishers.find(topic);
    return it != publishers.end() ? it->second : std::vector<std::string>{};
  }

  bool isServiceReady(const std::string& service_key) const override {
    const auto it = services.find(service_key);
    return it != services.end() && it->second;
  }

  communication::MotionCommandResponse callMotionCommand(
      const communication::MotionCommandRequest& req, double) override {
    motion_commands_called.push_back(req.command);
    return next_motion_resp;
  }

  void callMotionCommandAsync(const communication::MotionCommandRequest& req) override {
    motion_commands_called.push_back(req.command);
  }

  communication::ExecutePathResponse callExecutePath(
      const communication::ExecutePathRequest&, double) override {
    return next_exec_resp;
  }

  communication::PlanRouteResponse callPlanRoute(
      const communication::PlanRouteRequest&, double) override {
    if (plan_call_index < plan_responses.size()) {
      return plan_responses[plan_call_index++];
    }
    return next_plan_resp;
  }

  communication::ExplorationCommandResponse callExplorationCommand(
      const communication::ExplorationCommandRequest&, double) override {
    return next_explore_resp;
  }

  communication::TriggerMissionResponse callTriggerMission(
      const communication::TriggerMissionRequest&, double) override {
    return next_mission_resp;
  }
};

void seedHealthySitlState(core::StateStore& store, const std::string& motion_state = "READY_HOVER") {
  const auto now = core::StateStore::Clock::now();
  vehicle::MotionSnapshot m;
  m.backend_mode = "SITL_CONTROL";
  m.motion_state = motion_state;
  m.health_ok = true;
  m.failsafe = false;
  m.active_path_revision = 1;
  m.world_pose = {0.0, 0.0, 1.5};
  store.updateMotion(m, "world");
  store.recordSource("motion", "/sky_sentinel/motion/status", "sky_sentinel_msgs/msg/MotionStatus", "world", 10.0, now);
  store.recordSource("clock", "/clock", "rosgraph_msgs/msg/Clock", "", 10.0, now);
  store.recordSource("odom", "/Odometry", "nav_msgs/msg/Odometry", "world", 10.0, now);
  store.recordSource("camera", "/drone/camera/image_raw", "sensor_msgs/msg/Image", "cam", 10.0, now);
  store.recordSource("camera_info", "/drone/camera/camera_info", "sensor_msgs/msg/CameraInfo", "cam", 10.0, now);
  store.recordSource("pointcloud", "/cloud_registered", "sensor_msgs/msg/PointCloud2", "world", 10.0, now);
  store.recordTfProbe("camera_init", true, now);
}

}  // namespace

TEST(ToolboxTest, TwoPhaseInitAndWire) {
  core::Toolbox toolbox;
  EXPECT_FALSE(toolbox.isInitialized());
  EXPECT_FALSE(toolbox.isWired());

  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::OBSERVE_ONLY);
  toolbox.init(cfg);
  EXPECT_TRUE(toolbox.isInitialized());
  EXPECT_FALSE(toolbox.isWired());
  EXPECT_EQ(toolbox.config().modeString(), "OBSERVE_ONLY");

  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);
  EXPECT_TRUE(toolbox.isWired());
  EXPECT_EQ(toolbox.transport(), transport);
}

TEST(EventBusTest, PublishSubscribeAndUnsubscribe) {
  core::EventBus bus;
  int direct_count = 0;
  int wildcard_count = 0;

  auto id1 = bus.subscribe("flight.state", [&](const core::Event& ev) {
    ++direct_count;
    EXPECT_EQ(ev.payload.value("state", ""), "READY_HOVER");
  });
  auto id2 = bus.subscribe("*", [&](const core::Event&) {
    ++wildcard_count;
  });

  EXPECT_EQ(bus.subscriberCount("flight.state"), 2u);
  bus.publish("flight.state", {{"state", "READY_HOVER"}});
  EXPECT_EQ(direct_count, 1);
  EXPECT_EQ(wildcard_count, 1);

  bus.unsubscribe(id1);
  bus.publish("flight.state", {{"state", "LANDED"}});
  EXPECT_EQ(direct_count, 1);
  EXPECT_EQ(wildcard_count, 2);
  bus.unsubscribe(id2);
}

TEST(StateStoreTest, FreshnessAgeAndStaleEviction) {
  core::StateStore store(2.0);
  const auto t0 = core::StateStore::Clock::now();

  vehicle::MotionSnapshot m;
  m.backend_mode = "SITL_CONTROL";
  m.motion_state = "READY_HOVER";
  m.health_ok = true;
  m.world_pose = {1.0, 2.0, 3.0};
  store.updateMotion(m, "world");
  store.recordSource("motion", "/sky_sentinel/motion/status", "MotionStatus", "world", 1.0, t0);

  auto snap_fresh = store.snapshot(t0 + std::chrono::milliseconds(500));
  EXPECT_TRUE(snap_fresh["sources"]["motion"]["online"].get<bool>());
  EXPECT_LT(snap_fresh["sources"]["motion"]["age_s"].get<double>(), 2.0);
  EXPECT_TRUE(snap_fresh["motion"].is_object());
  EXPECT_EQ(snap_fresh["world_trajectory"].size(), 1u);

  auto snap_stale = store.snapshot(t0 + std::chrono::milliseconds(2500));
  EXPECT_FALSE(snap_stale["sources"]["motion"]["online"].get<bool>());
  EXPECT_GE(snap_stale["sources"]["motion"]["age_s"].get<double>(), 2.0);
  EXPECT_TRUE(snap_stale["motion"].is_null());
  EXPECT_TRUE(snap_stale["world_trajectory"].empty());
}

TEST(HealthMonitorTest, SystemStateLifecycle) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);

  // No ROS -> ERROR
  transport->ros_ok = false;
  auto h_err = core::HealthMonitor::buildHealthResponse(
      toolbox.stateStore(), toolbox.config(), transport->serviceReadiness(), transport->rosAvailable());
  EXPECT_EQ(h_err["system_state"], "ERROR");
  EXPECT_FALSE(h_err["ok"].get<bool>());

  // ROS ok, no sources -> INITIALIZING
  transport->ros_ok = true;
  auto h_init = core::HealthMonitor::buildHealthResponse(
      toolbox.stateStore(), toolbox.config(), transport->serviceReadiness(), transport->rosAvailable());
  EXPECT_EQ(h_init["system_state"], "INITIALIZING");

  // Partial sources -> DEGRADED
  toolbox.stateStore().recordSource("clock", "/clock", "Clock", "", 1.0);
  auto h_deg = core::HealthMonitor::buildHealthResponse(
      toolbox.stateStore(), toolbox.config(), transport->serviceReadiness(), transport->rosAvailable());
  EXPECT_EQ(h_deg["system_state"], "DEGRADED");

  // All required sources & services & motion health_ok -> READY
  seedHealthySitlState(toolbox.stateStore());
  auto h_ready = core::HealthMonitor::buildHealthResponse(
      toolbox.stateStore(), toolbox.config(), transport->serviceReadiness(), transport->rosAvailable());
  EXPECT_EQ(h_ready["system_state"], "READY");
  EXPECT_TRUE(h_ready["ok"].get<bool>());

  // Profile with only 5 required services (zone_c_inspection: exploration_command=false) -> still READY
  cfg->setRequiredServices(
      {"motion_command", "execute_path", "plan_route", "mission_trigger", "inspect_device"});
  auto svcs_zone_c = transport->serviceReadiness();
  svcs_zone_c["exploration_command"] = false;
  auto h_zone_c = core::HealthMonitor::buildHealthResponse(
      toolbox.stateStore(), toolbox.config(), svcs_zone_c, transport->rosAvailable());
  EXPECT_EQ(h_zone_c["system_state"], "READY");
  EXPECT_TRUE(h_zone_c["ok"].get<bool>());
  EXPECT_FALSE(h_zone_c["required_services"].contains("exploration_command"));
}

TEST(CommandDispatcherTest, LifecycleAndNonIdempotentGuard) {
  core::EventBus bus;
  core::LogManager log(16);
  core::CommandDispatcher dispatcher(&bus, &log);
  core::ConfigManager cfg;
  cfg.setMode(core::GatewayMode::SITL_CONTROL);
  cfg.setVerticalPad(true);

  // Valid TAKEOFF from LANDED
  EXPECT_EQ(dispatcher.validateAndRecordMotionCommand("takeoff", "req-1", "LANDED", cfg, true), "TAKEOFF");
  EXPECT_TRUE(dispatcher.hasRequestId("req-1"));
  EXPECT_EQ(log.auditEntries(10).size(), 1u);

  // Duplicate request_id rejected
  EXPECT_THROW(
      dispatcher.validateAndRecordMotionCommand("HOVER", "req-1", "READY_HOVER", cfg, true),
      core::ControlRejection);

  // TAKEOFF unavailable in READY_HOVER
  EXPECT_THROW(
      dispatcher.validateAndRecordMotionCommand("TAKEOFF", "req-2", "READY_HOVER", cfg, true),
      core::ControlRejection);

  // EXTERNAL_TRAJ blocks all motion commands
  EXPECT_THROW(
      dispatcher.validateAndRecordMotionCommand("HOVER", "req-3", "EXTERNAL_TRAJ", cfg, true),
      core::ControlRejection);

  // verticalPad=false blocks LAND
  cfg.setVerticalPad(false);
  EXPECT_THROW(
      dispatcher.validateAndRecordMotionCommand("LAND", "req-4", "READY_HOVER", cfg, true),
      core::ControlRejection);
}

TEST(FlightManagerTest, ModeGatingAndExplorationArbitration) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::OBSERVE_ONLY);
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);
  seedHealthySitlState(toolbox.stateStore(), "READY_HOVER");

  // OBSERVE_ONLY rejects command
  EXPECT_THROW(
      toolbox.flightManager().dispatchCommand({{"command", "HOVER"}, {"request_id", "r1"}}),
      core::ControlRejection);

  // Switch to SITL_CONTROL -> HOVER succeeds
  cfg->setMode(core::GatewayMode::SITL_CONTROL);
  toolbox.stateStore().setGatewayMetadata(*cfg);
  auto res = toolbox.flightManager().dispatchCommand({{"command", "HOVER"}, {"request_id", "r2"}});
  EXPECT_TRUE(res["accepted"].get<bool>());

  // Exploration START fails without traj_server
  toolbox.stateStore().setPayload("exploration", {
      {"triggered", false},
      {"terminated", false},
      {"isolation_audit", {{"ok", true}}},
  });
  EXPECT_THROW(
      toolbox.flightManager().dispatchExploration({{"command", "START"}}),
      core::ControlRejection);

  // With traj_server on /planning/pos_cmd, START succeeds and calls ENABLE_EXTERNAL_TRAJ
  transport->publishers["/planning/pos_cmd"] = {"traj_server"};
  auto exp_res = toolbox.flightManager().dispatchExploration({{"command", "START"}});
  EXPECT_TRUE(exp_res["accepted"].get<bool>());
  EXPECT_EQ(transport->motion_commands_called.back(), "ENABLE_EXTERNAL_TRAJ");
}

TEST(FlightManagerTest, TakeoffFromIdleAndCommandWithTrajServer) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::SITL_CONTROL);
  cfg->setVerticalPad(true);
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  transport->publishers["/planning/pos_cmd"] = {"traj_server"};
  toolbox.wire(transport);

  // TAKEOFF allowed from IDLE even when traj_server publishes /planning/pos_cmd
  seedHealthySitlState(toolbox.stateStore(), "IDLE");
  auto takeoff_idle = toolbox.flightManager().dispatchCommand(
      {{"command", "TAKEOFF"}, {"request_id", "r-takeoff-idle"}});
  EXPECT_TRUE(takeoff_idle["accepted"].get<bool>());
  EXPECT_EQ(transport->motion_commands_called.back(), "TAKEOFF");

  // TAKEOFF still allowed from LANDED
  seedHealthySitlState(toolbox.stateStore(), "LANDED");
  auto takeoff_landed = toolbox.flightManager().dispatchCommand(
      {{"command", "TAKEOFF"}, {"request_id", "r-takeoff-landed"}});
  EXPECT_TRUE(takeoff_landed["accepted"].get<bool>());

  // HOVER/LAND allowed in READY_HOVER even when traj_server publishes /planning/pos_cmd
  seedHealthySitlState(toolbox.stateStore(), "READY_HOVER");
  auto hover_res = toolbox.flightManager().dispatchCommand(
      {{"command", "HOVER"}, {"request_id", "r-hover-traj"}});
  EXPECT_TRUE(hover_res["accepted"].get<bool>());

  // EXTERNAL_TRAJ still blocks motion commands
  seedHealthySitlState(toolbox.stateStore(), "EXTERNAL_TRAJ");
  EXPECT_THROW(
      toolbox.flightManager().dispatchCommand({{"command", "HOVER"}, {"request_id", "r-hover-ext"}}),
      core::ControlRejection);
}

TEST(RoutePlanningManagerTest, TtlExpiryAndMapRevisionCertification) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::SITL_CONTROL);
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);
  seedHealthySitlState(toolbox.stateStore(), "READY_HOVER");

  const auto t0 = std::chrono::steady_clock::now();

  communication::PlanRouteResponse leg1;
  leg1.ok = true;
  leg1.feasible = true;
  leg1.path_revision = 5;
  leg1.map_version = "v1";
  leg1.min_clearance_m = 0.8;
  leg1.length_m = 2.0;
  leg1.waypoints = {{0.0, 0.0, 1.5, 0.0}, {2.0, 0.0, 1.5, 0.0}};

  communication::PlanRouteResponse check_leg;
  check_leg = leg1;

  transport->plan_responses = {leg1, check_leg};

  auto plan_res = toolbox.routePlanningManager().planPath(
      {{"waypoints", {{{"x", 2.0}, {"y", 0.0}, {"z", 1.5}, {"yaw", 0.0}}}}},
      t0);
  EXPECT_TRUE(plan_res["feasible"].get<bool>());
  EXPECT_EQ(plan_res["map_version"], "v1");
  EXPECT_TRUE(toolbox.routePlanningManager().hasPendingPlan(t0 + std::chrono::seconds(10)));

  // Expired after 31s
  EXPECT_FALSE(toolbox.routePlanningManager().hasPendingPlan(t0 + std::chrono::seconds(31)));
  EXPECT_THROW(
      toolbox.routePlanningManager().executePath(
          {{"plan_id", plan_res["plan_id"]}},
          t0 + std::chrono::seconds(31)),
      core::ControlRejection);

  // Within TTL -> executePath succeeds
  auto exec_res = toolbox.routePlanningManager().executePath(
      {{"plan_id", plan_res["plan_id"]}},
      t0 + std::chrono::seconds(5));
  EXPECT_TRUE(exec_res["accepted"].get<bool>());
}

TEST(RoutePlanningManagerTest, MotionRevisionAheadOfPlannerDoesNotBlockNextPlan) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::SITL_CONTROL);
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);

  // Simulate post-exploration Motion active_path_revision=15 while newly bound navigator starts at rev 1.
  seedHealthySitlState(toolbox.stateStore(), "READY_HOVER");
  const auto now = core::StateStore::Clock::now();
  vehicle::MotionSnapshot m;
  m.backend_mode = "SITL_CONTROL";
  m.motion_state = "READY_HOVER";
  m.health_ok = true;
  m.failsafe = false;
  m.active_path_revision = 15;
  m.world_pose = {0.0, 0.0, 1.5};
  toolbox.stateStore().updateMotion(m, "world");
  toolbox.stateStore().recordSource("motion", "/sky_sentinel/motion/status",
                                    "sky_sentinel_msgs/msg/MotionStatus", "world", 11.0, now);

  communication::PlanRouteResponse leg1;
  leg1.ok = true;
  leg1.feasible = true;
  leg1.path_revision = 1;
  leg1.map_version = "explored_v1";
  leg1.min_clearance_m = 0.6;
  leg1.length_m = 1.5;
  leg1.waypoints = {{0.0, 0.0, 1.5, 0.0}, {1.5, 0.0, 1.5, 0.0}};

  communication::PlanRouteResponse leg2 = leg1;
  leg2.path_revision = 2;

  transport->plan_responses = {leg1, leg1, leg2, leg1};
  transport->next_exec_resp = {true, "", true, 16, "accepted"};

  auto plan1 = toolbox.routePlanningManager().planPath(
      {{"waypoints", {{{"x", 1.5}, {"y", 0.0}, {"z", 1.5}, {"yaw", 0.0}}}}}, now);
  EXPECT_TRUE(plan1["feasible"].get<bool>());
  auto exec1 = toolbox.routePlanningManager().executePath({{"plan_id", plan1["plan_id"]}}, now);
  EXPECT_TRUE(exec1["accepted"].get<bool>());

  // Next plan with planner revision 2 (< Motion exec_rev 16) must succeed.
  auto plan2 = toolbox.routePlanningManager().planPath(
      {{"waypoints", {{{"x", 1.5}, {"y", 0.0}, {"z", 1.5}, {"yaw", 0.0}}}}}, now);
  EXPECT_TRUE(plan2["feasible"].get<bool>());

  // Stale/duplicate planner revision 1 on same map_version must still be rejected.
  EXPECT_THROW(
      toolbox.routePlanningManager().planPath(
          {{"waypoints", {{{"x", 1.5}, {"y", 0.0}, {"z", 1.5}, {"yaw", 0.0}}}}}, now),
      core::ControlRejection);
}

TEST(LocalApiServerTest, HttpRouterContracts) {
  core::Toolbox toolbox;
  auto cfg = std::make_shared<core::ConfigManager>();
  cfg->setMode(core::GatewayMode::SITL_CONTROL);
  toolbox.init(cfg);
  auto transport = std::make_shared<MockRosTransport>();
  toolbox.wire(transport);
  seedHealthySitlState(toolbox.stateStore(), "READY_HOVER");

  gateway::LocalApiServer server(toolbox, "127.0.0.1", 0);

  auto [st_code, st_body] = server.handleRequest("GET", "/api/state", "");
  EXPECT_EQ(st_code, 200);
  EXPECT_EQ(st_body["schema_version"], "gcs.state.v1");

  auto [ml_code_err, ml_body_err] = server.handleRequest("GET", "/api/map/layers", "");
  EXPECT_EQ(ml_code_err, 503);

  toolbox.stateStore().setMapLayers({{"map_version", "v1"}, {"layers", {{{"z_world", 1.5}}}}});
  auto [ml_code_ok, ml_body_ok] = server.handleRequest("GET", "/api/map/layers", "");
  EXPECT_EQ(ml_code_ok, 200);
  EXPECT_TRUE(ml_body_ok["available"].get<bool>());

  auto [cmd_code, cmd_body] = server.handleRequest(
      "POST", "/api/control/command", R"({"command":"HOVER","request_id":"http-1"})");
  EXPECT_EQ(cmd_code, 200);
  EXPECT_TRUE(cmd_body["accepted"].get<bool>());

  auto [bad_code, bad_body] = server.handleRequest("POST", "/api/control/command", "{invalid");
  EXPECT_EQ(bad_code, 400);
  EXPECT_FALSE(bad_body["accepted"].get<bool>());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
