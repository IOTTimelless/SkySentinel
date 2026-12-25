cmake_minimum_required(VERSION 3.16)
project(ros2_gst_video_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

pkg_check_modules(AVCODEC REQUIRED IMPORTED_TARGET libavcodec)
pkg_check_modules(AVFORMAT REQUIRED IMPORTED_TARGET libavformat)
pkg_check_modules(AVUTIL REQUIRED IMPORTED_TARGET libavutil)
pkg_check_modules(SWSCALE REQUIRED IMPORTED_TARGET libswscale)

set(SKYSENTINEL_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../proto/include")

add_library(video_bridge_core STATIC
    src/video_encoder.cpp
)
target_include_directories(video_bridge_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${SKYSENTINEL_PROTO_INCLUDE_DIR}"
)
target_link_libraries(video_bridge_core PUBLIC
    PkgConfig::AVCODEC
    PkgConfig::AVFORMAT
    PkgConfig::AVUTIL
    PkgConfig::SWSCALE
    Threads::Threads
)
target_compile_options(video_bridge_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(ros2_gst_video_bridge
    src/video_bridge_node.cpp
    src/main.cpp
)
target_link_libraries(ros2_gst_video_bridge PRIVATE
    video_bridge_core
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
)
target_compile_options(ros2_gst_video_bridge PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(test_video_bridge tests/test_video_bridge.cpp)
    target_link_libraries(test_video_bridge PRIVATE
        video_bridge_core
        GTest::gtest
        GTest::gtest_main
    )
    target_compile_options(test_video_bridge PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME test_video_bridge COMMAND test_video_bridge)
endif()
