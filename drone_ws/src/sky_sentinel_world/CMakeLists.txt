cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_world)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds config models materials DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/show_world.py scripts/generate_assets.py scripts/device_state.py
  scripts/generate_navigation_obstacles.py scripts/export_model_library.py
  DESTINATION share/${PROJECT_NAME}/scripts)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/sky_sentinel_world.sh.in")
ament_package()
