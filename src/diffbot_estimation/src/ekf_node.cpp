// ROS 2 wrapper around DiffDriveEkf.
//
//   /joint_states (wheel speeds) --+
//                                  +--> EKF --> /ekf/odom + TF odom -> base_footprint
//   /imu (gyro z)  ----------------+
//
// Each sensor message is handled as: predict up to its timestamp, then update.

#include <cmath>
#include <algorithm>
#include <memory>
#include <optional>
#include <string>

#include "diffbot_estimation/ekf.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace diffbot_estimation
{

class EkfNode : public rclcpp::Node
{
public:
  EkfNode()
  : Node("ekf_node"),
    ekf_({declare_parameter("accel_std", 0.5), declare_parameter("angular_accel_std", 1.0)})
  {
    params_.wheel_radius = declare_parameter("wheel_radius", 0.05);
    params_.wheel_separation = declare_parameter("wheel_separation", 0.34);
    left_joint_ = declare_parameter("left_wheel_joint", "left_wheel_joint");
    right_joint_ = declare_parameter("right_wheel_joint", "right_wheel_joint");

    // Encoder w is given a large std on purpose: slip makes it the least reliable signal.
    const double enc_v_std = declare_parameter("encoder_v_std", 0.02);
    const double enc_w_std = declare_parameter("encoder_w_std", 0.1);
    const double gyro_std = declare_parameter("gyro_std", 0.005);
    r_enc_v_ = enc_v_std * enc_v_std;
    r_enc_w_ = enc_w_std * enc_w_std;
    r_gyro_ = gyro_std * gyro_std;

    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    publish_tf_ = declare_parameter("publish_tf", true);

    // Start at the origin, nearly certain of the pose, unsure of the velocity.
    DiffDriveEkf::Cov p0 = DiffDriveEkf::Cov::Zero();
    p0.diagonal() << 1e-6, 1e-6, 1e-6, 1.0, 1.0;
    ekf_.reset(DiffDriveEkf::State::Zero(), p0);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("ekf/odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {onJointState(*msg);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(*msg);});
  }

private:
  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    int left = -1;
    int right = -1;
    for (size_t i = 0; i < msg.name.size(); ++i) {
      if (msg.name[i] == left_joint_) {left = static_cast<int>(i);}
      if (msg.name[i] == right_joint_) {right = static_cast<int>(i);}
    }
    const int needed = std::max(left, right);
    if (left < 0 || right < 0 || msg.velocity.size() <= static_cast<size_t>(needed)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "joint_states missing wheel velocities");
      return;
    }
    const Twist2D t = wheelsToTwist({msg.velocity[left], msg.velocity[right]}, params_);
    predictTo(msg.header.stamp);
    ekf_.updateWheelOdom(t.v, t.w, r_enc_v_, r_enc_w_);
    publish(msg.header.stamp);
  }

  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    predictTo(msg.header.stamp);
    ekf_.updateGyro(msg.angular_velocity.z, r_gyro_);
    publish(msg.header.stamp);
  }

  // Messages from two topics can arrive slightly out of time order. A message older
  // than the filter's time is fused without predicting backwards; at 30-100 Hz the
  // error from that is a few milliseconds of motion.
  void predictTo(const rclcpp::Time & stamp)
  {
    if (!last_stamp_) {
      last_stamp_ = stamp;
      return;
    }
    const double dt = (stamp - *last_stamp_).seconds();
    if (dt > 0.0) {
      ekf_.predict(dt);
      last_stamp_ = stamp;
    }
  }

  void publish(const rclcpp::Time & stamp)
  {
    // Publish only when time moved forward, so TF never receives a repeated stamp.
    if (last_published_ && stamp <= *last_published_) {
      return;
    }
    last_published_ = stamp;

    const auto & s = ekf_.state();
    const auto & p = ekf_.covariance();
    const double half = s(DiffDriveEkf::THETA) / 2.0;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = s(DiffDriveEkf::X);
    odom.pose.pose.position.y = s(DiffDriveEkf::Y);
    odom.pose.pose.orientation.z = std::sin(half);
    odom.pose.pose.orientation.w = std::cos(half);
    odom.twist.twist.linear.x = s(DiffDriveEkf::V);
    odom.twist.twist.angular.z = s(DiffDriveEkf::W);

    // ROS covariances are 6x6 row-major over (x, y, z, roll, pitch, yaw).
    using I = DiffDriveEkf::Index;
    const int ros_idx[3] = {0, 1, 5};
    const I pose_idx[3] = {I::X, I::Y, I::THETA};
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        odom.pose.covariance[ros_idx[r] * 6 + ros_idx[c]] = p(pose_idx[r], pose_idx[c]);
      }
    }
    odom.twist.covariance[0] = p(I::V, I::V);
    odom.twist.covariance[5] = p(I::V, I::W);
    odom.twist.covariance[30] = p(I::W, I::V);
    odom.twist.covariance[35] = p(I::W, I::W);
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = odom.pose.pose.position.x;
      tf.transform.translation.y = odom.pose.pose.position.y;
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  DiffDriveEkf ekf_;
  DiffDriveParams params_{};
  std::string left_joint_, right_joint_, odom_frame_, base_frame_;
  double r_enc_v_{}, r_enc_w_{}, r_gyro_{};
  bool publish_tf_{true};
  std::optional<rclcpp::Time> last_stamp_;
  std::optional<rclcpp::Time> last_published_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace diffbot_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<diffbot_estimation::EkfNode>());
  rclcpp::shutdown();
  return 0;
}
