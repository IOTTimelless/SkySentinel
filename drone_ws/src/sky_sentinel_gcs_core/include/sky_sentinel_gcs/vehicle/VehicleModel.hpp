#pragma once

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

namespace sky_sentinel_gcs::vehicle {

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Quat {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct TrajectoryPoint {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double ros_time{0.0};
};

struct MotionSnapshot {
  std::string backend_mode;
  std::string motion_state;
  std::string abort_phase;
  bool armed{false};
  bool offboard_active{false};
  bool landed{false};
  bool failsafe{false};
  bool ekf_ev_active{false};
  bool health_ok{false};
  Vec3 world_pose;
  Quat orientation;
  Vec3 velocity;
  std::string active_goal_id;
  std::uint32_t active_path_revision{0};
  std::uint32_t active_waypoint_index{0};
  std::uint32_t total_waypoints{0};
  std::string goal_status;
  double distance_to_goal_m{0.0};
  double yaw_error_rad{0.0};
  std::string detail;
};

struct OdomSnapshot {
  Vec3 position;
  double speed{0.0};
  std::string frame_id;
  std::string child_frame_id;
};

struct ImuSnapshot {
  Vec3 linear_acceleration;
  Vec3 angular_velocity;
  Quat orientation;
};

class VehicleModel {
 public:
  static constexpr std::size_t kMaxTrajectoryPoints = 500;

  void updateMotion(const MotionSnapshot& motion, const std::string& header_frame_id);
  void updateOdom(const OdomSnapshot& odom, double ros_time);
  void updateImu(const ImuSnapshot& imu);

  void clearOdomTrajectory();
  void clearWorldTrajectory();
  void reset();

  nlohmann::json motionJson() const;
  nlohmann::json odomJson() const;
  nlohmann::json imuJson() const;
  nlohmann::json trajectoryJson() const;
  nlohmann::json worldTrajectoryJson() const;

  MotionSnapshot motion() const;
  bool hasMotion() const;

 private:
  mutable std::mutex mutex_;
  bool has_motion_{false};
  bool has_odom_{false};
  bool has_imu_{false};
  MotionSnapshot motion_;
  OdomSnapshot odom_;
  ImuSnapshot imu_;
  std::deque<TrajectoryPoint> trajectory_;
  std::deque<Vec3> world_trajectory_;
};

}  // namespace sky_sentinel_gcs::vehicle
