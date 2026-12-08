#pragma once

// Pure-pursuit path follower for a differential-drive robot, kept free of ROS so it can be
// unit-tested (including closed-loop against a simulated robot).
//
// Each tick: find the path point one lookahead distance L ahead of the robot, then drive
// the circular arc through it: curvature k = 2 * y_l / d^2, where (x_l, y_l) is that point in
// the robot frame and d its distance. Diff-drive extras: turn in place when the point is far
// off to the side or behind, and slow down approaching the goal.

#include <cstddef>
#include <vector>

namespace diffbot_navigation
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct PurePursuitParams
{
  double lookahead{0.3};          // m; smaller tracks tighter, larger is smoother but cuts corners
  double speed{0.25};             // m/s cruise speed
  double max_w{1.0};              // rad/s
  double goal_tolerance{0.10};    // m
  double rotate_threshold{1.047}; // rad (60 deg): turn in place beyond this heading error
  double slowdown_gain{0.5};      // v <= gain * distance-to-goal near the end
  double min_speed{0.05};         // m/s floor while slowing down
};

struct ControlOutput
{
  double v{0.0};
  double w{0.0};
  bool goal_reached{false};
  Point2D target;  // the lookahead point being steered toward (for visualisation)
};

class PurePursuit
{
public:
  explicit PurePursuit(const PurePursuitParams & params);

  void setPath(const std::vector<Point2D> & path);
  void clearPath();
  bool hasPath() const {return !path_.empty();}

  // Robot pose in the path's frame.
  ControlOutput compute(double x, double y, double theta);

private:
  Point2D lookaheadPoint(double x, double y);

  PurePursuitParams p_;
  std::vector<Point2D> path_;
  std::size_t closest_{0};  // only moves forward, so a path that bends back can't make it jump
  bool reached_{false};
};

}  // namespace diffbot_navigation
