#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace sky_sentinel {

class GroundTruthPlugin : public gazebo::WorldPlugin {
 public:
  GroundTruthPlugin() = default;
  ~GroundTruthPlugin() override {
    // Disconnect outside lifecycle_mutex_ first to avoid lock-order inversion
    // with Gazebo's signal dispatcher, then serialize teardown against any
    // in-flight OnWorldUpdate() invocation.
    update_connection_.reset();
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    shutting_down_ = true;
    lidar_pub_.reset();
    imu_pub_.reset();
    model_pub_.reset();
    node_.reset();
  }

  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    if (!world_) {
      gzerr << "[sky_sentinel_ground_truth] World pointer is null.\n";
      return;
    }

    if (sdf) {
      if (sdf->HasElement("model_name")) {
        model_name_ = sdf->Get<std::string>("model_name");
      }
      if (sdf->HasElement("imu_link_name")) {
        imu_link_name_ = sdf->Get<std::string>("imu_link_name");
      }
      if (sdf->HasElement("lidar_link_name")) {
        lidar_link_name_ = sdf->Get<std::string>("lidar_link_name");
      }
      if (sdf->HasElement("world_frame")) {
        world_frame_ = sdf->Get<std::string>("world_frame");
      }
      if (sdf->HasElement("topic_prefix")) {
        topic_prefix_ = sdf->Get<std::string>("topic_prefix");
      }
      if (sdf->HasElement("publish_rate")) {
        publish_rate_hz_ = sdf->Get<double>("publish_rate");
      }
    }

    if (publish_rate_hz_ <= 0.0 || !std::isfinite(publish_rate_hz_)) {
      publish_rate_hz_ = 50.0;
    }
    publish_period_sec_ = 1.0 / publish_rate_hz_;

    if (!rclcpp::ok()) {
      gzerr << "[sky_sentinel_ground_truth] rclcpp is not initialized; "
               "ensure libgazebo_ros_init.so is loaded.\n";
      return;
    }

    node_ = std::make_shared<rclcpp::Node>("sky_sentinel_ground_truth");
    // Reliable volatile QoS matches both reliable and sensor_data (best-effort) subscribers.
    auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable().durability_volatile();

    model_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        topic_prefix_ + "/model_pose", qos);
    imu_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        topic_prefix_ + "/imu_pose", qos);
    lidar_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        topic_prefix_ + "/lidar_pose", qos);

    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
        std::bind(&GroundTruthPlugin::OnWorldUpdate, this));

    RCLCPP_INFO(
        node_->get_logger(),
        "Loaded sky_sentinel_ground_truth: model=%s imu=%s lidar=%s frame=%s rate=%.1fHz prefix=%s",
        model_name_.c_str(), imu_link_name_.c_str(), lidar_link_name_.c_str(),
        world_frame_.c_str(), publish_rate_hz_, topic_prefix_.c_str());
  }

 private:
  static nav_msgs::msg::Odometry MakeOdometry(
      const gazebo::common::Time &sim_time,
      const std::string &frame_id,
      const std::string &child_frame_id,
      const ignition::math::Pose3d &pose,
      const ignition::math::Vector3d &lin_vel,
      const ignition::math::Vector3d &ang_vel) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp.sec = sim_time.sec;
    msg.header.stamp.nanosec = static_cast<uint32_t>(sim_time.nsec);
    msg.header.frame_id = frame_id;
    msg.child_frame_id = child_frame_id;

    msg.pose.pose.position.x = pose.Pos().X();
    msg.pose.pose.position.y = pose.Pos().Y();
    msg.pose.pose.position.z = pose.Pos().Z();

    msg.pose.pose.orientation.x = pose.Rot().X();
    msg.pose.pose.orientation.y = pose.Rot().Y();
    msg.pose.pose.orientation.z = pose.Rot().Z();
    msg.pose.pose.orientation.w = pose.Rot().W();

    msg.twist.twist.linear.x = lin_vel.X();
    msg.twist.twist.linear.y = lin_vel.Y();
    msg.twist.twist.linear.z = lin_vel.Z();

    msg.twist.twist.angular.x = ang_vel.X();
    msg.twist.twist.angular.y = ang_vel.Y();
    msg.twist.twist.angular.z = ang_vel.Z();

    return msg;
  }

  void OnWorldUpdate() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (shutting_down_ || !world_ || !node_) {
      return;
    }

    const gazebo::common::Time sim_time = world_->SimTime();
    if (sim_time < last_pub_time_) {
      last_pub_time_ = gazebo::common::Time::Zero;
    }
    if (has_published_ && (sim_time - last_pub_time_).Double() < publish_period_sec_ - 1e-6) {
      return;
    }

    if (!model_) {
      model_ = world_->ModelByName(model_name_);
      if (!model_) {
        return;
      }
      imu_link_ = model_->GetLink(imu_link_name_);
      lidar_link_ = model_->GetLink(lidar_link_name_);
      RCLCPP_INFO(
          node_->get_logger(),
          "Attached to model '%s' (imu_link=%s, lidar_link=%s).",
          model_name_.c_str(),
          imu_link_ ? "found" : "missing",
          lidar_link_ ? "found" : "missing");
    }

    // Re-resolve links if model was reloaded or links became available later.
    if (!imu_link_) {
      imu_link_ = model_->GetLink(imu_link_name_);
    }
    if (!lidar_link_) {
      lidar_link_ = model_->GetLink(lidar_link_name_);
    }

    model_pub_->publish(MakeOdometry(
        sim_time,
        world_frame_,
        model_name_,
        model_->WorldPose(),
        model_->WorldLinearVel(),
        model_->WorldAngularVel()));

    if (imu_link_) {
      imu_pub_->publish(MakeOdometry(
          sim_time,
          world_frame_,
          model_name_ + "::" + imu_link_name_,
          imu_link_->WorldPose(),
          imu_link_->WorldLinearVel(),
          imu_link_->WorldAngularVel()));
    }

    if (lidar_link_) {
      lidar_pub_->publish(MakeOdometry(
          sim_time,
          world_frame_,
          model_name_ + "::" + lidar_link_name_,
          lidar_link_->WorldPose(),
          lidar_link_->WorldLinearVel(),
          lidar_link_->WorldAngularVel()));
    }

    last_pub_time_ = sim_time;
    has_published_ = true;
  }

  gazebo::physics::WorldPtr world_;
  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr imu_link_;
  gazebo::physics::LinkPtr lidar_link_;
  gazebo::event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr model_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr lidar_pub_;

  std::string model_name_{"iris_mid360"};
  std::string imu_link_name_{"ros_imu_link"};
  std::string lidar_link_name_{"mid360_link"};
  std::string world_frame_{"world"};
  std::string topic_prefix_{"/sky_sentinel/gt"};
  double publish_rate_hz_{50.0};
  double publish_period_sec_{0.02};
  gazebo::common::Time last_pub_time_{gazebo::common::Time::Zero};
  bool has_published_{false};
  std::mutex lifecycle_mutex_;
  bool shutting_down_{false};
};

GZ_REGISTER_WORLD_PLUGIN(GroundTruthPlugin)

}  // namespace sky_sentinel
