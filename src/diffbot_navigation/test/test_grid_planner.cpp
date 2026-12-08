#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "diffbot_navigation/grid_planner.hpp"

using diffbot_navigation::Cell;
using diffbot_navigation::Grid;
using diffbot_navigation::inflate;
using diffbot_navigation::planAStar;

namespace
{
constexpr double kRes = 0.05;

Grid emptyGrid(int w, int h)
{
  Grid g;
  g.width = w;
  g.height = h;
  g.resolution = kRes;
  g.data.assign(static_cast<size_t>(w * h), 0);
  return g;
}

std::vector<uint8_t> noInflation(const Grid & g)
{
  std::vector<uint8_t> b(g.data.size(), 0);
  for (size_t i = 0; i < g.data.size(); ++i) {
    b[i] = g.data[i] >= 65 || g.data[i] < 0;
  }
  return b;
}

bool pathIsValid(const Grid & g, const std::vector<uint8_t> & blocked,
  const std::vector<Cell> & cells)
{
  for (size_t i = 0; i < cells.size(); ++i) {
    if (!g.inBounds(cells[i]) || blocked[g.index(cells[i])]) {return false;}
    if (i > 0) {
      const int dx = std::abs(cells[i].x - cells[i - 1].x);
      const int dy = std::abs(cells[i].y - cells[i - 1].y);
      if (dx > 1 || dy > 1 || (dx == 0 && dy == 0)) {return false;}  // must be 8-connected steps
    }
  }
  return true;
}
}  // namespace

TEST(Grid, WorldCellRoundTrip)
{
  Grid g = emptyGrid(10, 10);
  g.origin_x = -1.0;
  g.origin_y = 2.0;
  const Cell c = g.worldToCell(-0.76, 2.31);
  EXPECT_EQ(c.x, 4);
  EXPECT_EQ(c.y, 6);
  double wx, wy;
  g.cellToWorld(c, wx, wy);
  EXPECT_NEAR(wx, -0.775, 1e-12);  // cell centre
  EXPECT_NEAR(wy, 2.325, 1e-12);
}

TEST(Inflation, BlocksExactlyTheDisk)
{
  Grid g = emptyGrid(41, 41);
  g.data[g.index({20, 20})] = 100;
  const auto blocked = inflate(g, {0.25});  // 5 cells
  EXPECT_TRUE(blocked[g.index({20, 20})]);
  EXPECT_TRUE(blocked[g.index({25, 20})]);   // distance 5: inside
  EXPECT_FALSE(blocked[g.index({26, 20})]);  // distance 6: outside
  EXPECT_TRUE(blocked[g.index({23, 24})]);   // distance 5 (3-4-5)
  EXPECT_FALSE(blocked[g.index({24, 24})]);  // distance 5.66: outside
}

TEST(Inflation, UnknownIsObstacleOnlyWhenAsked)
{
  Grid g = emptyGrid(5, 5);
  g.data[g.index({2, 2})] = -1;
  EXPECT_TRUE(inflate(g, {0.0, 65, true})[g.index({2, 2})]);
  EXPECT_FALSE(inflate(g, {0.0, 65, false})[g.index({2, 2})]);
}

TEST(AStar, StraightLineIsOptimal)
{
  const Grid g = emptyGrid(50, 50);
  const auto r = planAStar(g, noInflation(g), {5, 10}, {45, 10});
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->cost, 40 * kRes, 1e-9);
  EXPECT_EQ(r->cells.size(), 41u);
  EXPECT_EQ(r->cells.front(), (Cell{5, 10}));
  EXPECT_EQ(r->cells.back(), (Cell{45, 10}));
}

TEST(AStar, DiagonalCostIsOctile)
{
  const Grid g = emptyGrid(50, 50);
  const auto r = planAStar(g, noInflation(g), {0, 0}, {30, 10});
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->cost, kRes * (20 + 10 * std::sqrt(2.0)), 1e-9);
}

TEST(AStar, GoesThroughTheGapInAWall)
{
  Grid g = emptyGrid(40, 40);
  for (int y = 0; y < 40; ++y) {
    if (y < 30 || y > 33) {g.data[g.index({20, y})] = 100;}  // wall at x=20, gap y=30..33
  }
  const auto blocked = noInflation(g);
  const auto r = planAStar(g, blocked, {5, 5}, {35, 5});
  ASSERT_TRUE(r);
  EXPECT_TRUE(pathIsValid(g, blocked, r->cells));
  bool used_gap = false;
  for (const Cell & c : r->cells) {used_gap |= (c.x == 20 && c.y >= 30 && c.y <= 33);}
  EXPECT_TRUE(used_gap);
}

TEST(AStar, NoPathWhenGoalIsWalledOff)
{
  Grid g = emptyGrid(30, 30);
  for (int i = 10; i <= 20; ++i) {
    g.data[g.index({i, 10})] = g.data[g.index({i, 20})] = 100;
    g.data[g.index({10, i})] = g.data[g.index({20, i})] = 100;
  }
  EXPECT_FALSE(planAStar(g, noInflation(g), {2, 2}, {15, 15}));
}

TEST(AStar, RejectsBlockedOrOutOfBoundsEndpoints)
{
  Grid g = emptyGrid(20, 20);
  g.data[g.index({10, 10})] = 100;
  const auto b = noInflation(g);
  EXPECT_FALSE(planAStar(g, b, {0, 0}, {10, 10}));   // goal in obstacle
  EXPECT_FALSE(planAStar(g, b, {10, 10}, {0, 0}));   // start in obstacle
  EXPECT_FALSE(planAStar(g, b, {0, 0}, {25, 0}));    // goal off the map
}

TEST(AStar, DoesNotCutCorners)
{
  // Two blocked cells touching only at a corner. A diagonal step between them would
  // pass through zero-width space; the planner must go around.
  Grid g = emptyGrid(10, 10);
  g.data[g.index({5, 4})] = 100;
  g.data[g.index({4, 5})] = 100;
  const auto b = noInflation(g);
  const auto r = planAStar(g, b, {4, 4}, {5, 5});
  ASSERT_TRUE(r);
  EXPECT_GT(r->cells.size(), 2u);  // not the single diagonal step
}

TEST(AStar, MatchesDijkstraOnRandomGrids)
{
  // If the heuristic ever overestimated, A* could return a longer path than Dijkstra.
  std::mt19937 rng(123);
  std::uniform_int_distribution<int> coord(0, 59);
  std::bernoulli_distribution wall(0.3);
  int solved = 0;
  for (int trial = 0; trial < 50; ++trial) {
    Grid g = emptyGrid(60, 60);
    for (auto & v : g.data) {v = wall(rng) ? 100 : 0;}
    const Cell s{coord(rng), coord(rng)};
    const Cell t{coord(rng), coord(rng)};
    g.data[g.index(s)] = g.data[g.index(t)] = 0;
    const auto b = noInflation(g);
    const auto astar = planAStar(g, b, s, t, 1.0);
    const auto dijkstra = planAStar(g, b, s, t, 0.0);
    ASSERT_EQ(astar.has_value(), dijkstra.has_value()) << "trial " << trial;
    if (astar) {
      ++solved;
      EXPECT_NEAR(astar->cost, dijkstra->cost, 1e-9) << "trial " << trial;
      EXPECT_TRUE(pathIsValid(g, b, astar->cells));
    }
  }
  EXPECT_GT(solved, 10);  // make sure the test isn't vacuous
}
