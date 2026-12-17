cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf config launch
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES THIRD_PARTY_LICENSES.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
