cmake_minimum_required(VERSION 3.16)
project(qgc_ros2_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sky_sentinel_msgs REQUIRED)

set(SKYSENTINEL_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../proto/include")

# Pure C++17 core library (no ROS runtime required for fast offline unit testing)
add_library(qgc_bridge_core STATIC
    src/safety_gate.cpp
    src/json_codec.cpp
    src/ndjson_tcp_server.cpp
    src/rpc_dispatcher.cpp
)
target_include_directories(qgc_bridge_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${SKYSENTINEL_PROTO_INCLUDE_DIR}"
)
target_link_libraries(qgc_bridge_core PUBLIC
    nlohmann_json::nlohmann_json
    Threads::Threads
)
target_compile_options(qgc_bridge_core PRIVATE -Wall -Wextra -Wpedantic)

# Full ROS 2 Humble bridge executable
add_executable(qgc_ros2_bridge
    src/ros2_backend.cpp
    src/main.cpp
)
target_link_libraries(qgc_ros2_bridge PRIVATE
    qgc_bridge_core
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${nav_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${sky_sentinel_msgs_TARGETS}
)
target_compile_options(qgc_ros2_bridge PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(test_qgc_bridge tests/test_qgc_bridge.cpp)
    target_link_libraries(test_qgc_bridge PRIVATE
        qgc_bridge_core
        GTest::gtest
        GTest::gtest_main
    )
    target_compile_options(test_qgc_bridge PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME test_qgc_bridge COMMAND test_qgc_bridge)
endif()
