#include "diffbot_estimation/diff_drive_model.hpp"

#include <cmath>

namespace diffbot_estimation
{

double normalizeAngle(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

WheelSpeeds twistToWheels(const Twist2D & twist, const DiffDriveParams & p)
{
  const double half_l = p.wheel_separation / 2.0;
  return {
    (twist.v - twist.w * half_l) / p.wheel_radius,
    (twist.v + twist.w * half_l) / p.wheel_radius};
}

Twist2D wheelsToTwist(const WheelSpeeds & wheels, const DiffDriveParams & p)
{
  const double v_left = wheels.left * p.wheel_radius;
  const double v_right = wheels.right * p.wheel_radius;
  return {(v_right + v_left) / 2.0, (v_right - v_left) / p.wheel_separation};
}

Pose2D integrate(const Pose2D & pose, const Twist2D & twist, double dt)
{
  const double dtheta = twist.w * dt;
  Pose2D out;

  // Below this the arc formula divides by ~0; a straight line is accurate to O(w*dt^2).
  constexpr double kStraightThreshold = 1e-9;
  if (std::abs(twist.w) < kStraightThreshold) {
    out.x = pose.x + twist.v * dt * std::cos(pose.theta);
    out.y = pose.y + twist.v * dt * std::sin(pose.theta);
  } else {
    // Constant (v, w) traces a circular arc of radius v/w.
    const double r = twist.v / twist.w;
    out.x = pose.x + r * (std::sin(pose.theta + dtheta) - std::sin(pose.theta));
    out.y = pose.y - r * (std::cos(pose.theta + dtheta) - std::cos(pose.theta));
  }
  out.theta = normalizeAngle(pose.theta + dtheta);
  return out;
}

}  // namespace diffbot_estimation
