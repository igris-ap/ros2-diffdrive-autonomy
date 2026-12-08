#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "diffbot_estimation/ekf.hpp"

using diffbot_estimation::DiffDriveEkf;
using diffbot_estimation::integrate;
using diffbot_estimation::normalizeAngle;
using diffbot_estimation::Pose2D;

namespace
{
using State = DiffDriveEkf::State;
using Cov = DiffDriveEkf::Cov;

DiffDriveEkf makeEkf(double v0 = 0.0, double w0 = 0.0)
{
  DiffDriveEkf ekf({0.5, 1.0});
  State s0 = State::Zero();
  s0(DiffDriveEkf::V) = v0;
  s0(DiffDriveEkf::W) = w0;
  ekf.reset(s0, Cov::Identity() * 1e-3);
  return ekf;
}

bool isSymmetricPositiveDefinite(const Cov & p)
{
  if (!p.isApprox(p.transpose(), 1e-9)) {
    return false;
  }
  Eigen::LLT<Cov> llt(p);
  return llt.info() == Eigen::Success;
}
}  // namespace

TEST(Ekf, PredictMovesAlongHeadingAndGrowsUncertainty)
{
  auto ekf = makeEkf(1.0, 0.0);
  const double var_x_before = ekf.covariance()(DiffDriveEkf::X, DiffDriveEkf::X);
  ekf.predict(0.5);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::X), 0.5, 1e-12);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::Y), 0.0, 1e-12);
  EXPECT_GT(ekf.covariance()(DiffDriveEkf::X, DiffDriveEkf::X), var_x_before);
}

TEST(Ekf, NonPositiveDtIsIgnored)
{
  auto ekf = makeEkf(1.0, 0.5);
  const State s = ekf.state();
  const Cov p = ekf.covariance();
  ekf.predict(0.0);
  ekf.predict(-0.1);
  EXPECT_TRUE(ekf.state().isApprox(s));
  EXPECT_TRUE(ekf.covariance().isApprox(p));
}

TEST(Ekf, GyroUpdatePullsYawRateAndShrinksItsVariance)
{
  auto ekf = makeEkf(0.0, 0.0);
  const double var_before = ekf.covariance()(DiffDriveEkf::W, DiffDriveEkf::W);
  ekf.updateGyro(0.4, 1e-6);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::W), 0.4, 1e-3);
  EXPECT_LT(ekf.covariance()(DiffDriveEkf::W, DiffDriveEkf::W), var_before);
}

TEST(Ekf, FusionTrustsTheLessNoisySensor)
{
  // Encoder says w = 1.0 (noisy), gyro says w = 0.0 (precise).
  // The fused estimate must land much closer to the gyro.
  auto ekf = makeEkf();
  ekf.updateWheelOdom(0.0, 1.0, 1e-4, 1e-1);
  ekf.updateGyro(0.0, 1e-4);
  EXPECT_LT(std::abs(ekf.state()(DiffDriveEkf::W)), 0.05);
}

TEST(Ekf, GyroCorrectsHeadingWhenWheelsSlip)
{
  // The robot drives a true arc, but the encoders over-report the yaw rate by 10%
  // (wheel slip). Encoder-only dead reckoning drifts in heading; the EKF with a
  // gyro should track the true heading closely.
  const double v = 0.3;
  const double w_true = 0.3;
  const double dt = 0.01;
  const int steps = 1000;  // 10 s

  std::mt19937 rng(42);
  std::normal_distribution<double> gyro_noise(0.0, 2e-3);

  auto ekf = makeEkf(v, w_true);
  Pose2D truth;
  Pose2D dead_reckoning;
  for (int i = 0; i < steps; ++i) {
    truth = integrate(truth, {v, w_true}, dt);
    dead_reckoning = integrate(dead_reckoning, {v, 1.1 * w_true}, dt);
    ekf.predict(dt);
    ekf.updateWheelOdom(v, 1.1 * w_true, 1e-4, 1e-2);
    ekf.updateGyro(w_true + gyro_noise(rng), 4e-6);
  }

  const double dr_err = std::abs(normalizeAngle(dead_reckoning.theta - truth.theta));
  const double ekf_err = std::abs(normalizeAngle(ekf.pose().theta - truth.theta));
  EXPECT_GT(dr_err, 0.25);           // 10% of 3 rad of turning
  EXPECT_LT(ekf_err, 0.1 * dr_err);  // the gyro removes >90% of it
}

TEST(Ekf, CovarianceStaysSymmetricPositiveDefinite)
{
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.05);
  auto ekf = makeEkf(0.2, 0.1);
  for (int i = 0; i < 5000; ++i) {
    ekf.predict(0.01);
    if (i % 3 == 0) {
      ekf.updateWheelOdom(0.2 + noise(rng), 0.1 + noise(rng), 1e-3, 1e-2);
    }
    ekf.updateGyro(0.1 + noise(rng), 4e-6);
    ASSERT_TRUE(isSymmetricPositiveDefinite(ekf.covariance())) << "step " << i;
  }
}

TEST(Ekf, HeadingStaysNormalised)
{
  auto ekf = makeEkf(0.0, 2.0);
  for (int i = 0; i < 1000; ++i) {
    ekf.predict(0.01);  // 20 rad total
    const double th = ekf.state()(DiffDriveEkf::THETA);
    ASSERT_GE(th, -M_PI);
    ASSERT_LT(th, M_PI);
  }
}
