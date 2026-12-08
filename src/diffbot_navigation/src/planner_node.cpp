// ROS 2 wrapper around the A* grid planner.
//
//   /map (OccupancyGrid) ---> inflate ---> /planner/costmap (for RViz)
//   /goal_pose (RViz "2D Goal Pose") + TF map->base_footprint ---> A* ---> /plan (nav_msgs/Path)

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "diffbot_navigation/grid_planner.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace diffbot_navigation
{

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode()
  : Node("planner_node")
  {
    inflation_.radius = declare_parameter("inflation_radius", 0.45);
    inflation_.occupied_threshold = static_cast<int>(declare_parameter("occupied_threshold", 65));
    inflation_.unknown_is_obstacle = declare_parameter("unknown_is_obstacle", true);
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // Maps are latched (transient local): a late subscriber still gets the last one.
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("plan", latched);
    costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("planner/costmap", latched);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {onMap(*m);});
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr g) {onGoal(*g);});
  }

private:
  void onMap(const nav_msgs::msg::OccupancyGrid & msg)
  {
    if (msg.info.origin.orientation.z != 0.0) {
      RCLCPP_WARN_ONCE(get_logger(), "map origin is rotated; rotation is ignored");
    }
    grid_.width = static_cast<int>(msg.info.width);
    grid_.height = static_cast<int>(msg.info.height);
    grid_.resolution = msg.info.resolution;
    grid_.origin_x = msg.info.origin.position.x;
    grid_.origin_y = msg.info.origin.position.y;
    grid_.data = msg.data;
    blocked_ = inflate(grid_, inflation_);

    nav_msgs::msg::OccupancyGrid costmap = msg;
    for (size_t i = 0; i < costmap.data.size(); ++i) {
      costmap.data[i] = blocked_[i] ? 100 : 0;
    }
    costmap_pub_->publish(costmap);
  }

  void onGoal(const geometry_msgs::msg::PoseStamped & goal)
  {
    if (grid_.data.empty()) {
      RCLCPP_WARN(get_logger(), "no map yet; ignoring goal");
      return;
    }
    if (goal.header.frame_id != map_frame_) {
      RCLCPP_ERROR(get_logger(), "goal must be in '%s', got '%s'",
        map_frame_.c_str(), goal.header.frame_id.c_str());
      return;
    }

    geometry_msgs::msg::TransformStamped robot;
    try {
      robot = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_ERROR(get_logger(), "no robot pose: %s", e.what());
      return;
    }

    const Cell start = grid_.worldToCell(robot.transform.translation.x,
        robot.transform.translation.y);
    const Cell goal_cell = grid_.worldToCell(goal.pose.position.x, goal.pose.position.y);

    // Say *why* planning fails: that is the first thing anyone debugging it needs.
    for (const auto & [cell, what] : {std::pair{start, "start"}, std::pair{goal_cell, "goal"}}) {
      if (!grid_.inBounds(cell)) {
        RCLCPP_ERROR(get_logger(), "%s is outside the map", what);
        return;
      }
      if (blocked_[grid_.index(cell)]) {
        RCLCPP_ERROR(get_logger(), "%s is in an obstacle, its inflation zone, or unknown space",
          what);
        return;
      }
    }

    const auto t0 = std::chrono::steady_clock::now();
    const auto result = planAStar(grid_, blocked_, start, goal_cell);
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    if (!result) {
      RCLCPP_ERROR(get_logger(), "no path to goal (%.2f, %.2f)", goal.pose.position.x,
        goal.pose.position.y);
      return;
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = now();
    const auto & cells = result->cells;
    double yaw = 0.0;
    for (size_t i = 0; i < cells.size(); ++i) {
      // Each pose faces the next cell; the last pose keeps the previous heading.
      if (i + 1 < cells.size()) {
        yaw = std::atan2(cells[i + 1].y - cells[i].y, cells[i + 1].x - cells[i].x);
      }
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      grid_.cellToWorld(cells[i], p.pose.position.x, p.pose.position.y);
      p.pose.orientation.z = std::sin(yaw / 2.0);
      p.pose.orientation.w = std::cos(yaw / 2.0);
      path.poses.push_back(p);
    }
    path_pub_->publish(path);
    RCLCPP_INFO(get_logger(), "planned %zu cells, %.2f m, in %.1f ms",
      result->cells.size(), result->cost, ms);
  }

  Grid grid_;
  std::vector<uint8_t> blocked_;
  InflationParams inflation_{0.45};
  std::string map_frame_, base_frame_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
};

}  // namespace diffbot_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<diffbot_navigation::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
