# sky_sentinel_gcs_core

C++17 ROS 2 Humble core ground control station (GCS) engine for SkySentinel.

## Architecture

The package is structured around a two-phase dependency injection container (`sky_sentinel_gcs::core::Toolbox`) and separates pure-logic subsystems from ROS 2 transport and HTTP gateway I/O:

- **`sky_sentinel_gcs_core_lib`** (library):
  - `core/`: `Application` (lifecycle, signal handling, `MultiThreadedExecutor`), `Toolbox` (2-phase `init` / `wire`), `ConfigManager`, `EventBus`, `LogManager`, `StateStore`, `HealthMonitor`, `CommandDispatcher`, `Errors`.
  - `vehicle/`: `VehicleModel`.
  - `flight/`: `FlightManager` (mode gating and exploration arbitration).
  - `planning/`: `RoutePlanningManager` (TTL expiry and map revision certification).
  - `mission/`: `MissionManager`.
  - `communication/`: `IRosTransport` interface and `ROS2Bridge` (`rclcpp::Node` subscribing to telemetry/map/sensor topics and invoking `sky_sentinel_msgs` services).
  - `gateway/`: `LocalApiServer` (Boost.Asio HTTP/JSON server + `handleRequest` router).
- **`gcs_core_node`** (executable): Entry point (`src/main.cpp`) instantiating `sky_sentinel_gcs::core::Application` and running the ROS 2 node + HTTP API server.

## Build

Inside the ROS 2 Humble environment (e.g. `skysentinel-dev` container):

```bash
cd /workspace/SkySentinel/drone_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select sky_sentinel_gcs_core
```

## Test

Unit tests (`test/test_gcs_core.cpp`, GoogleTest) are compiled into `test_gcs_core`:

```bash
# Run the compiled C++ unit test binary directly
/workspace/SkySentinel/drone_ws/build/sky_sentinel_gcs_core/test_gcs_core

# Or via colcon test (with ROS 2 Humble sourced)
cd /workspace/SkySentinel/drone_ws
source /opt/ros/humble/setup.bash
colcon test --packages-select sky_sentinel_gcs_core
colcon test-result --verbose --test-result-base build
```

You can also run the repository's L1 test suite (which executes `test_gcs_core` when built):

```bash
./scripts/run_tests.sh --tier L1
```
