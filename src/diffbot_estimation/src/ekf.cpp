#include "diffbot_estimation/ekf.hpp"

#include <cmath>

namespace diffbot_estimation
{

DiffDriveEkf::DiffDriveEkf(const ProcessNoise & q)
: q_(q) {}

void DiffDriveEkf::reset(const State & s0, const Cov & p0)
{
  s_ = s0;
  s_(THETA) = normalizeAngle(s_(THETA));
  p_ = p0;
}

void DiffDriveEkf::predict(double dt)
{
  if (dt <= 0.0) {
    return;
  }
  const double th = s_(THETA);
  const double v = s_(V);
  const double c = std::cos(th);
  const double s = std::sin(th);

  // Mean: exact arc propagation (Phase 1 motion model). v and w stay constant.
  const Pose2D next = integrate(pose(), {v, s_(W)}, dt);
  s_(X) = next.x;
  s_(Y) = next.y;
  s_(THETA) = next.theta;

  // Jacobian F = df/ds of the first-order (Euler) model. It differs from the exact
  // arc's Jacobian only by O(w * dt^2), which is negligible at the 30-100 Hz rates
  // used here, and it has no special case at w = 0.
  Cov f = Cov::Identity();
  f(X, THETA) = -v * dt * s;
  f(X, V) = dt * c;
  f(Y, THETA) = v * dt * c;
  f(Y, V) = dt * s;
  f(THETA, W) = dt;

  // Process noise: random linear accel a and angular accel alpha held over dt.
  // G maps [a, alpha] into the state; Q = G * diag(var_a, var_alpha) * G^T.
  Eigen::Matrix<double, kN, 2> g = Eigen::Matrix<double, kN, 2>::Zero();
  const double half_dt2 = 0.5 * dt * dt;
  g(X, 0) = half_dt2 * c;
  g(Y, 0) = half_dt2 * s;
  g(V, 0) = dt;
  g(THETA, 1) = half_dt2;
  g(W, 1) = dt;
  const Eigen::Vector2d var(
    q_.accel_std * q_.accel_std, q_.angular_accel_std * q_.angular_accel_std);

  p_ = f * p_ * f.transpose() + g * var.asDiagonal() * g.transpose();
}

void DiffDriveEkf::updateWheelOdom(double v, double w, double r_v, double r_w)
{
  Eigen::Matrix<double, 2, kN> h = Eigen::Matrix<double, 2, kN>::Zero();
  h(0, V) = 1.0;
  h(1, W) = 1.0;
  update<2>(Eigen::Vector2d(v, w), h, Eigen::Vector2d(r_v, r_w).asDiagonal());
}

void DiffDriveEkf::updateGyro(double w, double r_w)
{
  Eigen::Matrix<double, 1, kN> h = Eigen::Matrix<double, 1, kN>::Zero();
  h(0, W) = 1.0;
  update<1>(Eigen::Matrix<double, 1, 1>(w), h, Eigen::Matrix<double, 1, 1>(r_w));
}

template<int M>
void DiffDriveEkf::update(
  const Eigen::Matrix<double, M, 1> & z,
  const Eigen::Matrix<double, M, kN> & h,
  const Eigen::Matrix<double, M, M> & r)
{
  // Neither measurement observes theta, so the innovation needs no angle wrapping.
  const Eigen::Matrix<double, M, 1> innovation = z - h * s_;
  const Eigen::Matrix<double, M, M> s_cov = h * p_ * h.transpose() + r;
  const Eigen::Matrix<double, kN, M> k = p_ * h.transpose() * s_cov.inverse();

  s_ += k * innovation;
  s_(THETA) = normalizeAngle(s_(THETA));

  // Joseph form: stays symmetric positive-definite under rounding, unlike (I - KH) P.
  const Cov i_kh = Cov::Identity() - k * h;
  p_ = i_kh * p_ * i_kh.transpose() + k * r * k.transpose();
}

}  // namespace diffbot_estimation
