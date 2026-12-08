// Integration test: plan on the real SLAM map (maps/room.pgm) and check the paths against
// the TRUE world geometry from room.world, not against the map itself.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "diffbot_navigation/grid_planner.hpp"

using diffbot_navigation::Cell;
using diffbot_navigation::Grid;
using diffbot_navigation::inflate;
using diffbot_navigation::planAStar;

namespace
{
constexpr double kRobotRadius = 0.335;  // rear chassis corner, from the URDF
constexpr double kInflation = 0.45;     // robot radius 0.35 + 0.10 margin

// Minimal reader for map_saver output: trinary PGM (P5) + its YAML origin/resolution.
Grid loadMap(const std::string & yaml_path, const std::string & pgm_path)
{
  Grid g;
  std::ifstream yaml(yaml_path);
  std::string line;
  while (std::getline(yaml, line)) {
    if (line.rfind("resolution:", 0) == 0) {g.resolution = std::stod(line.substr(11));}
    if (line.rfind("origin:", 0) == 0) {
      std::string nums = line.substr(line.find('[') + 1);
      std::replace(nums.begin(), nums.end(), ',', ' ');
      std::istringstream(nums) >> g.origin_x >> g.origin_y;
    }
  }
  std::ifstream pgm(pgm_path, std::ios::binary);
  std::string magic;
  pgm >> magic;
  EXPECT_EQ(magic, "P5");
  // The PGM header may contain '#' comment lines (some map_saver versions write one).
  auto skipComments = [&pgm]() {
      pgm >> std::ws;
      while (pgm.peek() == '#') {
        std::string comment;
        std::getline(pgm, comment);
        pgm >> std::ws;
      }
    };
  int maxval;
  skipComments();
  pgm >> g.width;
  skipComments();
  pgm >> g.height;
  skipComments();
  pgm >> maxval;
  pgm.get();  // single whitespace before pixel data
  std::vector<unsigned char> px(static_cast<size_t>(g.width * g.height));
  pgm.read(reinterpret_cast<char *>(px.data()), static_cast<std::streamsize>(px.size()));
  g.data.resize(px.size());
  for (int row = 0; row < g.height; ++row) {
    for (int x = 0; x < g.width; ++x) {
      const unsigned char v = px[static_cast<size_t>(row * g.width + x)];
      // Image row 0 is the top of the map; grid row 0 is the bottom.
      const int y = g.height - 1 - row;
      g.data[g.index({x, y})] = v < 50 ? 100 : (v > 250 ? 0 : -1);
    }
  }
  return g;
}

// Distance from a point to the nearest true obstacle surface in room.world.
double distToWorld(double px, double py)
{
  struct Box {double cx, cy, hx, hy, yaw;};
  const Box boxes[] = {
    {0, 4, 4.1, 0.1, 0}, {0, -4, 4.1, 0.1, 0}, {4, 0, 0.1, 4.1, 0}, {-4, 0, 0.1, 4.1, 0},
    {1.5, 1.75, 0.1, 2.25, 0}, {2, -2, 0.3, 0.3, 0.4}, {2.5, 2, 0.5, 0.2, 0}};
  double best = std::hypot(px + 2.0, py + 2.0) - 0.3;  // cylinder_1
  for (const Box & b : boxes) {
    const double c = std::cos(-b.yaw), s = std::sin(-b.yaw);
    const double lx = c * (px - b.cx) - s * (py - b.cy);
    const double ly = s * (px - b.cx) + c * (py - b.cy);
    best = std::min(best, std::hypot(std::max(std::abs(lx) - b.hx, 0.0),
      std::max(std::abs(ly) - b.hy, 0.0)));
  }
  return best;
}

class RoomMap : public ::testing::Test
{
protected:
  void SetUp() override
  {
    grid_ = loadMap(ROOM_MAP_DIR "/room.yaml", ROOM_MAP_DIR "/room.pgm");
    blocked_ = inflate(grid_, {kInflation});
  }

  // Plan between world points; check clearance against the true geometry.
  void planAndCheck(double sx, double sy, double gx, double gy, double * min_y = nullptr)
  {
    const auto r = planAStar(grid_, blocked_, grid_.worldToCell(sx, sy),
        grid_.worldToCell(gx, gy));
    ASSERT_TRUE(r) << "no path (" << sx << "," << sy << ") -> (" << gx << "," << gy << ")";
    double worst = 1e9;
    double lowest = 1e9;
    for (const Cell & c : r->cells) {
      double wx, wy;
      grid_.cellToWorld(c, wx, wy);
      worst = std::min(worst, distToWorld(wx, wy));
      lowest = std::min(lowest, wy);
    }
    EXPECT_GT(worst, kRobotRadius) << "path comes within the robot radius of a real obstacle";
    EXPECT_GE(r->cost, std::hypot(gx - sx, gy - sy) - 1e-9);  // can't beat a straight line
    if (min_y) {*min_y = lowest;}
  }

  Grid grid_;
  std::vector<uint8_t> blocked_;
};
}  // namespace

TEST_F(RoomMap, LoadsWithSensibleGeometry)
{
  EXPECT_NEAR(grid_.resolution, 0.05, 1e-9);
  EXPECT_GT(grid_.width, 100);
  EXPECT_GT(grid_.height, 100);
  // The spawn point must be free even after inflation, or no plan can ever start.
  EXPECT_FALSE(blocked_[grid_.index(grid_.worldToCell(0.0, 0.0))]);
}

TEST_F(RoomMap, PlansAcrossOpenSpace)
{
  planAndCheck(0.0, 0.0, -2.5, 2.5);
}

TEST_F(RoomMap, GoesAroundThePartitionToReachTheEastSide)
{
  // Partition: x = 1.5, y from -0.5 to 4. A goal east of it at y = 1 must be reached via
  // the gap south of the partition's end.
  double lowest_y = 0.0;
  planAndCheck(0.0, 1.0, 3.2, 1.0, &lowest_y);
  EXPECT_LT(lowest_y, -0.5 - kInflation + 0.05);
}

TEST_F(RoomMap, RejectsAGoalInsideAnObstacle)
{
  const auto r = planAStar(grid_, blocked_, grid_.worldToCell(0, 0), grid_.worldToCell(2.0, -2.0));
  EXPECT_FALSE(r);  // box_1's centre
}
