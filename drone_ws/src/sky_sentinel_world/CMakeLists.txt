cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_world)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/show_world.py scripts/generate_assets.py scripts/device_state.py
  scripts/generate_navigation_obstacles.py DESTINATION share/${PROJECT_NAME}/scripts)
ament_package()
