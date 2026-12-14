#!/usr/bin/env bash
# Source this file in a clean shell inside skysentinel-dev.
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
project_base=/workspace/mid360-uav-sim
source "$project_base/drone_ws/install/setup.bash"
if [[ -f /workspace/SkySentinel/drone_ws/install/local_setup.bash ]]; then
  source /workspace/SkySentinel/drone_ws/install/local_setup.bash
fi
if [[ -f "$project_base/gazebo_enway_install/share/gazebo-11/setup.sh" ]]; then
  source "$project_base/gazebo_enway_install/share/gazebo-11/setup.sh"
fi
export PATH="$project_base/gazebo_enway_install/bin:$project_base/Micro-XRCE-DDS-Agent-v2.4.2/install/bin:$PATH"
export LD_LIBRARY_PATH="$project_base/gazebo_enway_install/lib:$project_base/sdformat9_install/lib:$project_base/Livox-SDK2/install/lib:$project_base/Micro-XRCE-DDS-Agent-v2.4.2/install/lib:$project_base/mid360_gazebo11_ws/install/livox_laser_simulation/lib:$project_base/third_party/nlopt-2.7.1/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export GAZEBO_MODEL_PATH="$project_base/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="/workspace/SkySentinel/drone_ws/install/sky_sentinel_gt_plugin/lib:$project_base/mid360_gazebo11_ws/install/livox_laser_simulation/lib:$project_base/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic:$project_base/gazebo_enway_install/lib/gazebo-11/plugins:/opt/ros/humble/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
unset project_base
