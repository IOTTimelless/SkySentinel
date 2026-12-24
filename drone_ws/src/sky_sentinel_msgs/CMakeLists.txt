cmake_minimum_required(VERSION 3.8)
project(sky_sentinel_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ImageQuality.msg"
  "msg/DeviceDetection.msg"
  "msg/PerceptionResult.msg"
  "msg/InspectionTarget.msg"
  "msg/DeviceInspectionRecord.msg"
  "msg/MissionSummary.msg"
  "msg/MotionStatus.msg"
  "msg/NavigationMapSlice.msg"
  "srv/InspectDevice.srv"
  "srv/TriggerMission.srv"
  "srv/MotionCommand.srv"
  "srv/ExecutePath.srv"
  "srv/PlanRoute.srv"
  "srv/ExplorationCommand.srv"
  "action/ExecuteExploration.action"
  "action/ExecuteRoute.action"
  "action/ExecuteInspection.action"
  "action/ReturnHome.action"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
