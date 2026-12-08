#include <gtest/gtest.h>

#include <cmath>

#include "diffbot_estimation/diff_drive_model.hpp"

using diffbot_estimation::DiffDriveParams;
using diffbot_estimation::Pose2D;
using diffbot_estimation::Twist2D;
using diffbot_estimation::WheelSpeeds;
using diffbot_estimation::integrate;
using diffbot_estimation::normalizeAngle;
using diffbot_estimation::twistToWheels;
using diffbot_estimation::wheelsToTwist;

namespace
{
// Same numbers as the URDF.
const DiffDriveParams kParams{0.05, 0.34};
constexpr double kTol = 1e-9;
}  // namespace

TEST(NormalizeAngle, WrapsIntoRange)
{
  EXPECT_NEAR(normalizeAngle(0.0), 0.0, kTol);
  EXPECT_NEAR(normalizeAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, kTol);
  EXPECT_NEAR(normalizeAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, kTol);
  EXPECT_NEAR(normalizeAngle(4.0 * M_PI + 0.1), 0.1, kTol);
  // pi and -pi are the same heading; the convention is [-pi, pi).
  EXPECT_NEAR(normalizeAngle(M_PI), -M_PI, kTol);
}

TEST(Kinematics, StraightLineGivesEqualWheels)
{
  const WheelSpeeds w = twistToWheels({0.5, 0.0}, kParams);
  EXPECT_NEAR(w.left, 10.0, kTol);  // 0.5 m/s / 0.05 m
  EXPECT_NEAR(w.right, 10.0, kTol);
}

TEST(Kinematics, TurnInPlaceGivesOppositeWheels)
{
  const WheelSpeeds w = twistToWheels({0.0, 1.0}, kParams);
  EXPECT_NEAR(w.left, -w.right, kTol);
  EXPECT_GT(w.right, 0.0);  // positive yaw (CCW) -> right wheel forward
}

TEST(Kinematics, ForwardAndInverseRoundTrip)
{
  const Twist2D in{0.3, -0.7};
  const Twist2D out = wheelsToTwist(twistToWheels(in, kParams), kParams);
  EXPECT_NEAR(out.v, in.v, kTol);
  EXPECT_NEAR(out.w, in.w, kTol);
}

TEST(Integrate, StraightLineAlongHeading)
{
  const Pose2D p = integrate({1.0, 2.0, M_PI / 2.0}, {0.5, 0.0}, 2.0);
  EXPECT_NEAR(p.x, 1.0, kTol);
  EXPECT_NEAR(p.y, 3.0, kTol);
  EXPECT_NEAR(p.theta, M_PI / 2.0, kTol);
}

TEST(Integrate, QuarterCircleLandsOnAnalyticPoint)
{
  // Radius 1 m, CCW, starting at the origin facing +x: after a quarter turn
  // the robot is at (1, 1) facing +y.
  const double w = 0.5;
  const double dt = (M_PI / 2.0) / w;
  const Pose2D p = integrate({}, {1.0 * w, w}, dt);
  EXPECT_NEAR(p.x, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 1.0, 1e-9);
  EXPECT_NEAR(p.theta, M_PI / 2.0, 1e-9);
}

TEST(Integrate, ManySmallStepsMatchOneBigStep)
{
  // The arc solution is exact, so splitting the interval must not change the answer.
  const Twist2D t{0.4, 0.9};
  Pose2D stepped;
  for (int i = 0; i < 1000; ++i) {
    stepped = integrate(stepped, t, 0.003);
  }
  const Pose2D direct = integrate({}, t, 3.0);
  EXPECT_NEAR(stepped.x, direct.x, 1e-9);
  EXPECT_NEAR(stepped.y, direct.y, 1e-9);
  EXPECT_NEAR(stepped.theta, direct.theta, 1e-9);
}

TEST(Integrate, TinyYawRateIsContinuousWithStraightLine)
{
  // Guard against the v/w blow-up near w = 0.
  const Pose2D straight = integrate({}, {1.0, 0.0}, 1.0);
  const Pose2D almost = integrate({}, {1.0, 1e-7}, 1.0);
  EXPECT_NEAR(straight.x, almost.x, 1e-6);
  EXPECT_NEAR(straight.y, almost.y, 1e-6);
}
