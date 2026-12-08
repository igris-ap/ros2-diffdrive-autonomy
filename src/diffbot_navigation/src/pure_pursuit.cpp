#include "diffbot_navigation/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace diffbot_navigation
{

PurePursuit::PurePursuit(const PurePursuitParams & params)
: p_(params) {}

void PurePursuit::setPath(const std::vector<Point2D> & path)
{
  path_ = path;
  closest_ = 0;
  reached_ = false;
}

void PurePursuit::clearPath()
{
  path_.clear();
  closest_ = 0;
  reached_ = false;
}

Point2D PurePursuit::lookaheadPoint(double x, double y)
{
  // Advance the closest-point index (forward only). Stop scanning once the path has clearly
  // moved away: on a U-shaped path a later section can pass close to the robot, and jumping
  // to it would skip the bend.
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = closest_; i < path_.size(); ++i) {
    const double d = std::hypot(path_[i].x - x, path_[i].y - y);
    if (d < best) {
      best = d;
      closest_ = i;
    } else if (d > best + p_.lookahead) {
      break;
    }
  }

  // Walk forward to the first segment that leaves the lookahead circle and take the point
  // where it crosses the circle. Interpolating (rather than snapping to a path vertex) keeps
  // the target moving smoothly, so the steering doesn't jump at every grid cell.
  const double l2 = p_.lookahead * p_.lookahead;
  for (size_t i = closest_; i + 1 < path_.size(); ++i) {
    const Point2D & a = path_[i];
    const Point2D & b = path_[i + 1];
    if (std::hypot(b.x - x, b.y - y) < p_.lookahead) {
      continue;
    }
    // Solve |a + t (b - a) - robot|^2 = L^2 for t in [0, 1]; take the larger root.
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double fx = a.x - x, fy = a.y - y;
    const double qa = dx * dx + dy * dy;
    const double qb = 2.0 * (fx * dx + fy * dy);
    const double qc = fx * fx + fy * fy - l2;
    const double disc = qb * qb - 4.0 * qa * qc;
    if (qa > 0.0 && disc >= 0.0) {
      const double t = (-qb + std::sqrt(disc)) / (2.0 * qa);
      if (t >= 0.0 && t <= 1.0) {
        return {a.x + t * dx, a.y + t * dy};
      }
    }
    // Robot is further than L from the path: head for the closest path point to rejoin it.
    return path_[closest_];
  }
  return path_.back();  // within L of the end: steer at the goal itself
}

ControlOutput PurePursuit::compute(double x, double y, double theta)
{
  ControlOutput out;
  if (path_.empty()) {
    return out;
  }
  const Point2D & goal = path_.back();
  const double dist_goal = std::hypot(goal.x - x, goal.y - y);
  // Latch "reached": once there, don't creep back and forth around the tolerance edge.
  if (reached_ || dist_goal < p_.goal_tolerance) {
    reached_ = true;
    out.goal_reached = true;
    out.target = goal;
    return out;
  }

  out.target = lookaheadPoint(x, y);
  const double c = std::cos(theta), s = std::sin(theta);
  const double dx = out.target.x - x, dy = out.target.y - y;
  const double lx = c * dx + s * dy;   // target in the robot frame
  const double ly = -s * dx + c * dy;
  const double d2 = lx * lx + ly * ly;
  if (d2 < 1e-12) {
    return out;
  }

  const double alpha = std::atan2(ly, lx);
  if (std::abs(alpha) > p_.rotate_threshold) {
    // Far off to the side or behind: an arc there would be huge; turn in place instead.
    out.w = std::copysign(p_.max_w, alpha);
    return out;
  }

  const double curvature = 2.0 * ly / d2;
  out.v = std::min(p_.speed, std::max(p_.min_speed, p_.slowdown_gain * dist_goal));
  out.w = out.v * curvature;
  if (std::abs(out.w) > p_.max_w) {
    // Keep the arc, slow down: scaling v keeps the same curvature within the w limit.
    out.v = p_.max_w / std::abs(curvature);
    out.w = std::copysign(p_.max_w, curvature);
  }
  return out;
}

}  // namespace diffbot_navigation
