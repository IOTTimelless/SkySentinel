cmake_minimum_required(VERSION 3.16)
project(sky_sentinel_gcs_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(sky_sentinel_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)

set(GCS_CORE_SOURCES
  src/core/Toolbox.cpp
  src/core/EventBus.cpp
  src/core/LogManager.cpp
  src/core/ConfigManager.cpp
  src/core/StateStore.cpp
  src/core/HealthMonitor.cpp
  src/core/CommandDispatcher.cpp
  src/core/Application.cpp
  src/vehicle/VehicleModel.cpp
  src/flight/FlightManager.cpp
  src/planning/RoutePlanningManager.cpp
  src/mission/MissionManager.cpp
  src/communication/ROS2Bridge.cpp
  src/gateway/LocalApiServer.cpp
)

add_library(sky_sentinel_gcs_core_lib ${GCS_CORE_SOURCES})
target_include_directories(sky_sentinel_gcs_core_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(sky_sentinel_gcs_core_lib
  nlohmann_json::nlohmann_json
  Boost::system
  Threads::Threads
)
ament_target_dependencies(sky_sentinel_gcs_core_lib
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  rosgraph_msgs
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  sky_sentinel_msgs
)

add_executable(gcs_core_node src/main.cpp)
target_link_libraries(gcs_core_node sky_sentinel_gcs_core_lib)

install(TARGETS
  sky_sentinel_gcs_core_lib
  gcs_core_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gcs_core test/test_gcs_core.cpp)
  target_link_libraries(test_gcs_core sky_sentinel_gcs_core_lib)
endif()

ament_export_include_directories(include)
ament_export_libraries(sky_sentinel_gcs_core_lib)
ament_package()
