cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_gt_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(gazebo REQUIRED)

add_library(sky_sentinel_ground_truth SHARED
  src/ground_truth_plugin.cpp
)

target_include_directories(sky_sentinel_ground_truth PUBLIC
  ${GAZEBO_INCLUDE_DIRS}
)

target_link_directories(sky_sentinel_ground_truth PUBLIC
  ${GAZEBO_LIBRARY_DIRS}
)

target_link_libraries(sky_sentinel_ground_truth
  ${GAZEBO_LIBRARIES}
)

ament_target_dependencies(sky_sentinel_ground_truth
  rclcpp
  nav_msgs
)

install(TARGETS sky_sentinel_ground_truth
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package()
