#!/usr/bin/env bash
# Source this file from any checkout.  Paths are configurable so the host and
# skysentinel-dev container can share the same entry point without rewriting it.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
sky_repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
project_base="${SKY_SENTINEL_UNDERLAY_ROOT:-/workspace/mid360-uav-sim}"
if [[ ! -f "$project_base/drone_ws/install/setup.bash" ]]; then
  echo "SkySentinel underlay is unavailable: $project_base" >&2
  echo "Set SKY_SENTINEL_UNDERLAY_ROOT to the verified underlay checkout." >&2
  return 1 2>/dev/null || exit 1
fi
source "$project_base/drone_ws/install/setup.bash"
sky_install="${SKY_SENTINEL_INSTALL_ROOT:-$sky_repo/drone_ws/install}"
if [[ -f "$sky_install/local_setup.bash" ]]; then
  source "$sky_install/local_setup.bash"
elif [[ -n "${SKY_SENTINEL_INSTALL_ROOT:-}" ]]; then
  echo "SkySentinel overlay is unavailable: $sky_install" >&2
  return 1 2>/dev/null || exit 1
fi
if [[ -f "$project_base/gazebo_enway_install/share/gazebo-11/setup.sh" ]]; then
  source "$project_base/gazebo_enway_install/share/gazebo-11/setup.sh"
fi
export PATH="${SKY_SENTINEL_GAZEBO_ROOT:-$project_base/gazebo_enway_install}/bin:$project_base/Micro-XRCE-DDS-Agent-v2.4.2/install/bin:$PATH"
export LD_LIBRARY_PATH="$project_base/gazebo_enway_install/lib:$project_base/sdformat9_install/lib:$project_base/Livox-SDK2/install/lib:$project_base/Micro-XRCE-DDS-Agent-v2.4.2/install/lib:$project_base/mid360_gazebo11_ws/install/livox_laser_simulation/lib:$project_base/third_party/nlopt-2.7.1/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export GAZEBO_MODEL_PATH="$sky_install/sky_sentinel_world/share/sky_sentinel_world/models:$project_base/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_RESOURCE_PATH="$sky_install/sky_sentinel_world/share/sky_sentinel_world/materials${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
export GAZEBO_PLUGIN_PATH="$sky_install/sky_sentinel_gt_plugin/lib:$project_base/mid360_gazebo11_ws/install/livox_laser_simulation/lib:$project_base/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic:$project_base/gazebo_enway_install/lib/gazebo-11/plugins:/opt/ros/humble/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
unset project_base sky_repo sky_install
