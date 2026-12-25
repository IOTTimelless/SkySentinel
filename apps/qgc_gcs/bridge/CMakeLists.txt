cmake_minimum_required(VERSION 3.16)
project(skysentinel_qgc_bridge LANGUAGES CXX)

option(BUILD_TESTING "Build offline unit tests" ON)
if(BUILD_TESTING)
    enable_testing()
endif()

add_subdirectory(qgc_ros2_bridge)
add_subdirectory(ros2_gst_video_bridge)
