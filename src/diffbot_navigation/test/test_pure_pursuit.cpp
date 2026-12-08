#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "diffbot_navigation/pure_pursuit.hpp"

using diffbot_navigation::ControlOutput;
using diffbot_navigation::Point2D;
using diffbot_navigation::PurePursuit;
using diffbot_navigation::PurePursuitParams;

namespace
{
// Densely sampled polyline through the given corners (like an A* path at 5 cm cells).
std::vector<Point2D> polyline(const std::vector<Point2D> & corners, double step = 0.05)
{
  std::vector<Point2D> out{corners.front()};
  for (size_t i = 1; i < corners.size(); ++i) {
    const Point2D a = corners[i - 1], b = corners[i];
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / step)));
    for (int k = 1; k <= n; ++k) {
      out.push_back({a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n});
    }
  }
  return out;
}

double distToPolyline(const std::vector<Point2D> & path, double x, double y)
{
  double best = 1e9;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1].x - path[i].x, dy = path[i + 1].y - path[i].y;
    const double l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((x - path[i].x) * dx + (y - path[i].y) * dy) / l2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    best = std::min(best, std::hypot(path[i].x + t * dx - x, path[i].y + t * dy - y));
  }
  return best;
}

struct SimResult
{
  bool reached{false};
  double time{0.0};
  double max_cross_track{0.0};
  double max_abs_w{0.0};
  double min_v{0.0};
  double max_x{-1e9};
  double final_err{0.0};
};

// Closed loop: controller -> ideal diff-drive kinematics, 50 Hz, up to t_max seconds.
SimResult simulate(const std::vector<Point2D> & path, double x, double y, double th,
  const PurePursuitParams & params, double t_max = 60.0)
{
  PurePursuit pp(params);
  pp.setPath(path);
  SimResult r;
  const double dt = 0.02;
  for (double t = 0.0; t < t_max; t += dt) {
    const ControlOutput u = pp.compute(x, y, th);
    if (u.goal_reached) {
      r.reached = true;
      r.time = t;
      break;
    }
    r.max_abs_w = std::max(r.max_abs_w, std::abs(u.w));
    r.min_v = std::min(r.min_v, u.v);
    x += u.v * std::cos(th) * dt;
    y += u.v * std::sin(th) * dt;
    th += u.w * dt;
    r.max_cross_track = std::max(r.max_cross_track, distToPolyline(path, x, y));
    r.max_x = std::max(r.max_x, x);
  }
  r.final_err = std::hypot(path.back().x - x, path.back().y - y);
  return r;
}
}  // namespace

TEST(PurePursuit, NoPathMeansNoMotion)
{
  PurePursuit pp({});
  const ControlOutput u = pp.compute(0, 0, 0);
  EXPECT_EQ(u.v, 0.0);
  EXPECT_EQ(u.w, 0.0);
  EXPECT_FALSE(u.goal_reached);
}

TEST(PurePursuit, OnAStraightPathDrivesStraight)
{
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {3, 0}}));
  const ControlOutput u = pp.compute(0.5, 0.0, 0.0);
  EXPECT_NEAR(u.w, 0.0, 1e-9);
  EXPECT_NEAR(u.v, 0.25, 1e-9);
  EXPECT_NEAR(u.target.x, 0.8, 1e-9);  // exactly one lookahead ahead
}

TEST(PurePursuit, LeftOfThePathTurnsRight)
{
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {3, 0}}));
  EXPECT_LT(pp.compute(1.0, 0.1, 0.0).w, 0.0);
  PurePursuit pp2({});
  pp2.setPath(polyline({{0, 0}, {3, 0}}));
  EXPECT_GT(pp2.compute(1.0, -0.1, 0.0).w, 0.0);
}

TEST(PurePursuit, CurvatureMatchesArcFormulaAndRespectsTurnLimit)
{
  // Target lands at 45 deg, distance L: k = 2 * (L / sqrt2) / L^2 = sqrt2 / L.
  PurePursuitParams p;
  PurePursuit pp(p);
  pp.setPath(polyline({{0, 0}, {2, 2}}));
  const ControlOutput u = pp.compute(0, 0, 0);
  ASSERT_GT(u.v, 0.0);
  EXPECT_NEAR(u.w / u.v, std::sqrt(2.0) / p.lookahead, 1e-6);
  // At cruise speed that would need 1.18 rad/s; the limit is 1.0, so v is scaled instead.
  EXPECT_NEAR(u.w, p.max_w, 1e-9);
  EXPECT_LT(u.v, p.speed);
}

TEST(PurePursuit, TargetBehindTurnsInPlace)
{
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {3, 0}}));
  const ControlOutput u = pp.compute(0.0, 0.0, M_PI);  // facing away from the path
  EXPECT_EQ(u.v, 0.0);
  EXPECT_NEAR(std::abs(u.w), 1.0, 1e-9);
}

TEST(PurePursuit, GoalReachedIsLatched)
{
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {1, 0}}));
  EXPECT_TRUE(pp.compute(0.95, 0.0, 0.0).goal_reached);
  // Drifting back out of tolerance must not restart motion.
  const ControlOutput u = pp.compute(0.8, 0.0, 0.0);
  EXPECT_TRUE(u.goal_reached);
  EXPECT_EQ(u.v, 0.0);
  // A new path clears the latch.
  pp.setPath(polyline({{0, 0}, {2, 0}}));
  EXPECT_FALSE(pp.compute(0.8, 0.0, 0.0).goal_reached);
}

TEST(PurePursuit, SlowsDownNearTheGoal)
{
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {3, 0}}));
  EXPECT_NEAR(pp.compute(1.0, 0, 0).v, 0.25, 1e-9);
  EXPECT_NEAR(pp.compute(2.8, 0, 0).v, 0.1, 1e-9);  // 0.5 * 0.2 m
}

TEST(PurePursuit, DoesNotJumpToANearbyReturnLeg)
{
  // Hairpin: out along y = 0, back along y = 0.3. The robot has drifted to y = 0.2, so the
  // return leg (0.1 m away) is now closer than the leg it is actually on (0.2 m away).
  // Progress must stay on the outbound leg; jumping would aim it backwards.
  PurePursuit pp({});
  pp.setPath(polyline({{0, 0}, {2, 0}, {2, 0.3}, {0, 0.3}}));
  pp.compute(0.5, 0.0, 0.0);  // establish progress on the outbound leg
  const ControlOutput u = pp.compute(1.0, 0.2, 0.0);
  EXPECT_GT(u.target.x, 1.0);  // still steering ahead along the outbound leg
  EXPECT_GT(u.v, 0.0);
}

TEST(PurePursuitClosedLoop, FollowsAnLShapedPath)
{
  const auto path = polyline({{0, 0}, {2, 0}, {2, 2}});
  const SimResult r = simulate(path, 0, 0, 0, {});
  EXPECT_TRUE(r.reached);
  EXPECT_LT(r.final_err, 0.10);
  // A 90-degree corner is cut by roughly 0.3 * lookahead = 9 cm.
  EXPECT_LT(r.max_cross_track, 0.12);
  EXPECT_LE(r.max_abs_w, 1.0 + 1e-9);
  EXPECT_GE(r.min_v, 0.0);  // never reverses
  EXPECT_LT(r.time, 25.0);
}

TEST(PurePursuitClosedLoop, StartingBackwardsTurnsThenFollows)
{
  const auto path = polyline({{0, 0}, {2, 0}, {2, 1}});
  const SimResult r = simulate(path, 0, 0, M_PI, {});
  EXPECT_TRUE(r.reached);
  EXPECT_LT(r.max_cross_track, 0.12);
}

TEST(PurePursuitClosedLoop, FollowsAUTurnWithoutSkippingIt)
{
  // Out along y = 0, up 0.8 m, back along y = 0.8. The robot must reach the far end
  // rather than jumping to the return leg.
  const auto path = polyline({{0, 0}, {2, 0}, {2, 0.8}, {0, 0.8}});
  const SimResult r = simulate(path, 0, 0, 0, {});
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.max_x, 1.8);
  EXPECT_LT(r.max_cross_track, 0.15);
}

TEST(PurePursuitClosedLoop, RejoinsWhenStartingOffThePath)
{
  const auto path = polyline({{0, 0}, {3, 0}});
  const SimResult r = simulate(path, 0.0, 0.6, 0.0, {});  // 0.6 m to the side, > lookahead
  EXPECT_TRUE(r.reached);
  EXPECT_LT(r.final_err, 0.10);
}
