#pragma once

// Differential-drive kinematics, kept free of ROS so it can be unit-tested directly.
// integrate() is the motion model that the Phase 2 EKF prediction step will use.

namespace diffbot_estimation
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};  // yaw, radians, in [-pi, pi)
};

struct Twist2D
{
  double v{0.0};  // forward speed, m/s
  double w{0.0};  // yaw rate, rad/s
};

struct WheelSpeeds
{
  double left{0.0};   // rad/s
  double right{0.0};  // rad/s
};

struct DiffDriveParams
{
  double wheel_radius;      // m
  double wheel_separation;  // m, centre to centre
};

// Wrap an angle into [-pi, pi).
double normalizeAngle(double angle);

// Inverse kinematics: body twist -> wheel angular speeds.
WheelSpeeds twistToWheels(const Twist2D & twist, const DiffDriveParams & p);

// Forward kinematics: wheel angular speeds -> body twist.
Twist2D wheelsToTwist(const WheelSpeeds & wheels, const DiffDriveParams & p);

// Propagate a pose by a constant twist for dt seconds.
// Uses the exact arc solution, falling back to a straight line when w is ~0.
Pose2D integrate(const Pose2D & pose, const Twist2D & twist, double dt);

}  // namespace diffbot_estimation
