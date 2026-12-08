// ROS 2 wrapper around PurePursuit.
//
//   /plan (nav_msgs/Path) + TF map->base_footprint --> pure pursuit @ control_rate --> /cmd_vel
//   /controller/lookahead (PointStamped) shows the point being steered at in RViz.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "diffbot_navigation/pure_pursuit.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace diffbot_navigation
{

class ControllerNode : public rclcpp::Node
{
public:
  ControllerNode()
  : Node("controller_node"), pp_(loadParams())
  {
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    max_pose_age_ = declare_parameter("max_pose_age", 0.5);
    const double rate = declare_parameter("control_rate", 20.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("controller/lookahead", 10);
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      "plan", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::Path::ConstSharedPtr m) {onPlan(*m);});
    timer_ = rclcpp::create_timer(this, get_clock(),
        rclcpp::Duration::from_seconds(1.0 / rate), [this]() {onTimer();});
  }

private:
  PurePursuitParams loadParams()
  {
    PurePursuitParams p;
    p.lookahead = declare_parameter("lookahead", p.lookahead);
    p.speed = declare_parameter("speed", p.speed);
    p.max_w = declare_parameter("max_w", p.max_w);
    p.goal_tolerance = declare_parameter("goal_tolerance", p.goal_tolerance);
    p.rotate_threshold = declare_parameter("rotate_threshold", p.rotate_threshold);
    p.slowdown_gain = declare_parameter("slowdown_gain", p.slowdown_gain);
    p.min_speed = declare_parameter("min_speed", p.min_speed);
    return p;
  }

  void onPlan(const nav_msgs::msg::Path & msg)
  {
    if (msg.header.frame_id != map_frame_) {
      RCLCPP_ERROR(get_logger(), "plan must be in '%s', got '%s'", map_frame_.c_str(),
        msg.header.frame_id.c_str());
      return;
    }
    std::vector<Point2D> path;
    path.reserve(msg.poses.size());
    for (const auto & p : msg.poses) {
      path.push_back({p.pose.position.x, p.pose.position.y});
    }
    if (path.empty()) {
      pp_.clearPath();
      stop();
      return;
    }
    pp_.setPath(path);
    RCLCPP_INFO(get_logger(), "following new plan: %zu poses to (%.2f, %.2f)", path.size(),
      path.back().x, path.back().y);
  }

  void onTimer()
  {
    if (!pp_.hasPath()) {
      return;  // idle: leave /cmd_vel to others (e.g. teleop)
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no robot pose, stopping: %s",
        e.what());
      stop();
      return;
    }
    // Steering on an old pose is how robots drive into walls: stop instead.
    const double age = (now() - rclcpp::Time(tf.header.stamp)).seconds();
    if (age > max_pose_age_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "robot pose is %.2f s old, stopping",
        age);
      stop();
      return;
    }

    const auto & q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const ControlOutput u = pp_.compute(tf.transform.translation.x, tf.transform.translation.y, yaw);

    if (u.goal_reached) {
      stop();
      RCLCPP_INFO(get_logger(), "goal reached (%.2f, %.2f)", u.target.x, u.target.y);
      pp_.clearPath();
      return;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = u.v;
    cmd.angular.z = u.w;
    cmd_pub_->publish(cmd);

    geometry_msgs::msg::PointStamped target;
    target.header.frame_id = map_frame_;
    target.header.stamp = tf.header.stamp;
    target.point.x = u.target.x;
    target.point.y = u.target.y;
    target_pub_->publish(target);
  }

  void stop() {cmd_pub_->publish(geometry_msgs::msg::Twist());}

  PurePursuit pp_;
  std::string map_frame_, base_frame_;
  double max_pose_age_{0.5};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace diffbot_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<diffbot_navigation::ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
