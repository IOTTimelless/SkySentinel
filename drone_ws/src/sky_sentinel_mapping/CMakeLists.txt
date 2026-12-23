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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_read_tree test/test_read_tree.cpp)
  target_compile_features(test_read_tree PUBLIC cxx_std_17)
  target_include_directories(test_read_tree PRIVATE ${OCTOMAP_INCLUDE_DIRS})
  target_link_libraries(test_read_tree ${OCTOMAP_LIBRARIES})
  target_compile_definitions(test_read_tree PRIVATE
    READ_TREE_BIN="$<TARGET_FILE:read_tree>"
  )
  add_dependencies(test_read_tree read_tree)
endif()

ament_package()
