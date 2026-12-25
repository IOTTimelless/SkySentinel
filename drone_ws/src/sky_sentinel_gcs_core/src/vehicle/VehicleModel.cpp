#include "sky_sentinel_gcs/vehicle/VehicleModel.hpp"

#include <cmath>

namespace sky_sentinel_gcs::vehicle {

void VehicleModel::updateMotion(const MotionSnapshot& motion, const std::string& header_frame_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  motion_ = motion;
  has_motion_ = true;

  if (header_frame_id == "world") {
    bool append = world_trajectory_.empty();
    if (!append) {
      const auto& last = world_trajectory_.back();
      const double dx = motion.world_pose.x - last.x;
      const double dy = motion.world_pose.y - last.y;
      const double dz = motion.world_pose.z - last.z;
      append = std::sqrt(dx * dx + dy * dy + dz * dz) >= 0.02;
    }
    if (append) {
      world_trajectory_.push_back(motion.world_pose);
      while (world_trajectory_.size() > kMaxTrajectoryPoints) {
        world_trajectory_.pop_front();
      }
    }
  }
}

void VehicleModel::updateOdom(const OdomSnapshot& odom, double ros_time) {
  std::lock_guard<std::mutex> lock(mutex_);
  odom_ = odom;
  has_odom_ = true;
  trajectory_.push_back(TrajectoryPoint{odom.position.x, odom.position.y, odom.position.z, ros_time});
  while (trajectory_.size() > kMaxTrajectoryPoints) {
    trajectory_.pop_front();
  }
}

void VehicleModel::updateImu(const ImuSnapshot& imu) {
  std::lock_guard<std::mutex> lock(mutex_);
  imu_ = imu;
  has_imu_ = true;
}

void VehicleModel::clearOdomTrajectory() {
  std::lock_guard<std::mutex> lock(mutex_);
  has_odom_ = false;
  trajectory_.clear();
}

void VehicleModel::clearWorldTrajectory() {
  std::lock_guard<std::mutex> lock(mutex_);
  has_motion_ = false;
  world_trajectory_.clear();
}

void VehicleModel::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  has_motion_ = false;
  has_odom_ = false;
  has_imu_ = false;
  motion_ = MotionSnapshot{};
  odom_ = OdomSnapshot{};
  imu_ = ImuSnapshot{};
  trajectory_.clear();
  world_trajectory_.clear();
}

nlohmann::json VehicleModel::motionJson() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_motion_) {
    return nullptr;
  }
  return nlohmann::json{
      {"backend_mode", motion_.backend_mode},
      {"motion_state", motion_.motion_state},
      {"abort_phase", motion_.abort_phase},
      {"armed", motion_.armed},
      {"offboard_active", motion_.offboard_active},
      {"landed", motion_.landed},
      {"failsafe", motion_.failsafe},
      {"ekf_ev_active", motion_.ekf_ev_active},
      {"health_ok", motion_.health_ok},
      {"active_goal_id", motion_.active_goal_id},
      {"active_path_revision", motion_.active_path_revision},
      {"active_waypoint_index", motion_.active_waypoint_index},
      {"total_waypoints", motion_.total_waypoints},
      {"goal_status", motion_.goal_status},
      {"distance_to_goal_m", motion_.distance_to_goal_m},
      {"yaw_error_rad", motion_.yaw_error_rad},
      {"detail", motion_.detail},
      {"world_pose", {{"x", motion_.world_pose.x}, {"y", motion_.world_pose.y}, {"z", motion_.world_pose.z}}},
      {"orientation", {
                          {"x", motion_.orientation.x},
                          {"y", motion_.orientation.y},
                          {"z", motion_.orientation.z},
                          {"w", motion_.orientation.w},
                      }},
      {"velocity", {{"x", motion_.velocity.x}, {"y", motion_.velocity.y}, {"z", motion_.velocity.z}}},
  };
}

nlohmann::json VehicleModel::odomJson() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_odom_) {
    return nullptr;
  }
  return nlohmann::json{
      {"position", {{"x", odom_.position.x}, {"y", odom_.position.y}, {"z", odom_.position.z}}},
      {"speed", odom_.speed},
      {"frame_id", odom_.frame_id},
      {"child_frame_id", odom_.child_frame_id},
  };
}

nlohmann::json VehicleModel::imuJson() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_imu_) {
    return nullptr;
  }
  return nlohmann::json{
      {"linear_acceleration", {
                                  {"x", imu_.linear_acceleration.x},
                                  {"y", imu_.linear_acceleration.y},
                                  {"z", imu_.linear_acceleration.z},
                              }},
      {"angular_velocity", {
                               {"x", imu_.angular_velocity.x},
                               {"y", imu_.angular_velocity.y},
                               {"z", imu_.angular_velocity.z},
                           }},
      {"orientation", {
                          {"x", imu_.orientation.x},
                          {"y", imu_.orientation.y},
                          {"z", imu_.orientation.z},
                          {"w", imu_.orientation.w},
                      }},
  };
}

nlohmann::json VehicleModel::trajectoryJson() const {
  std::lock_guard<std::mutex> lock(mutex_);
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& pt : trajectory_) {
    arr.push_back({{"x", pt.x}, {"y", pt.y}, {"z", pt.z}, {"ros_time", pt.ros_time}});
  }
  return arr;
}

nlohmann::json VehicleModel::worldTrajectoryJson() const {
  std::lock_guard<std::mutex> lock(mutex_);
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& pt : world_trajectory_) {
    arr.push_back({{"x", pt.x}, {"y", pt.y}, {"z", pt.z}});
  }
  return arr;
}

MotionSnapshot VehicleModel::motion() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return motion_;
}

bool VehicleModel::hasMotion() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_motion_;
}

}  // namespace sky_sentinel_gcs::vehicle
