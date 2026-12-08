#pragma once

#include <Eigen/Dense>

#include "diffbot_estimation/diff_drive_model.hpp"

namespace diffbot_estimation
{

// Extended Kalman filter for a planar diff-drive robot.
//
// State  s = [x, y, theta, v, w]
//   x, y, theta : pose in the odom frame
//   v, w        : body forward speed and yaw rate
//
// Process model: constant velocity. The pose moves along the arc given by (v, w);
// v and w are only changed by process noise (unknown accelerations).
//
// Measurements (both linear in the state, so H is constant):
//   wheel encoders -> [v, w]
//   gyro           -> w
// The filter weighs them by their noise: when the wheels slip, the encoder w is
// wrong but the gyro w is not, so a gyro with lower variance pulls theta back.
class DiffDriveEkf
{
public:
  static constexpr int kN = 5;
  using State = Eigen::Matrix<double, kN, 1>;
  using Cov = Eigen::Matrix<double, kN, kN>;

  enum Index { X = 0, Y = 1, THETA = 2, V = 3, W = 4 };

  struct ProcessNoise
  {
    double accel_std;          // m/s^2, unmodelled linear acceleration
    double angular_accel_std;  // rad/s^2, unmodelled angular acceleration
  };

  explicit DiffDriveEkf(const ProcessNoise & q);

  // Start at the given state with the given uncertainty.
  void reset(const State & s0, const Cov & p0);

  // Propagate the state dt seconds forward. dt <= 0 is ignored.
  void predict(double dt);

  // Fuse a wheel-encoder twist. r_v, r_w are measurement variances.
  void updateWheelOdom(double v, double w, double r_v, double r_w);

  // Fuse a gyro yaw-rate reading. r_w is its variance.
  void updateGyro(double w, double r_w);

  const State & state() const {return s_;}
  const Cov & covariance() const {return p_;}
  Pose2D pose() const {return {s_(X), s_(Y), s_(THETA)};}

private:
  // Generic linear-measurement update shared by both sensors.
  template<int M>
  void update(
    const Eigen::Matrix<double, M, 1> & z,
    const Eigen::Matrix<double, M, kN> & h,
    const Eigen::Matrix<double, M, M> & r);

  ProcessNoise q_;
  State s_{State::Zero()};
  Cov p_{Cov::Identity()};
};

}  // namespace diffbot_estimation
