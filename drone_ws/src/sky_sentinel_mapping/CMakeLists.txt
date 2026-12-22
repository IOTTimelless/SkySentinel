cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(octomap REQUIRED)

add_executable(read_tree src/read_tree.cpp)
target_compile_features(read_tree PUBLIC cxx_std_17)
target_include_directories(read_tree PRIVATE ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(read_tree ${OCTOMAP_LIBRARIES})

install(TARGETS read_tree
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/world_anchor_node
  scripts/map_snapshot_node
  scripts/sensor_ray_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
