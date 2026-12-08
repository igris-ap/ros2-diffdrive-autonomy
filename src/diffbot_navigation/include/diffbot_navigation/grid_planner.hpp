#pragma once

// Grid path planning, kept free of ROS so it can be unit-tested directly.
//   inflate()  : grow obstacles by the robot radius -> plan for a point robot
//   planAStar(): 8-connected A* with an octile heuristic

#include <cstdint>
#include <optional>
#include <vector>

namespace diffbot_navigation
{

struct Cell
{
  int x{0};
  int y{0};
  bool operator==(const Cell & o) const {return x == o.x && y == o.y;}
};

// Same conventions as nav_msgs/OccupancyGrid: row-major starting at the origin
// (bottom-left) cell; values -1 = unknown, 0..100 = occupancy probability.
struct Grid
{
  int width{0};
  int height{0};
  double resolution{0.05};  // m per cell
  double origin_x{0.0};     // world position of cell (0, 0)'s outer corner
  double origin_y{0.0};
  std::vector<int8_t> data;

  bool inBounds(const Cell & c) const {return c.x >= 0 && c.y >= 0 && c.x < width && c.y < height;}
  int index(const Cell & c) const {return c.y * width + c.x;}
  Cell worldToCell(double wx, double wy) const;
  void cellToWorld(const Cell & c, double & wx, double & wy) const;  // cell centre
};

struct InflationParams
{
  double radius;                  // m; robot radius + safety margin
  int occupied_threshold{65};     // occupancy >= this is an obstacle (map_server default)
  bool unknown_is_obstacle{true}; // never plan through unexplored space
};

// Mask over the grid: 1 = the robot's centre may not be in this cell.
std::vector<uint8_t> inflate(const Grid & grid, const InflationParams & params);

struct PlanResult
{
  std::vector<Cell> cells;  // start ... goal
  double cost{0.0};         // path length in metres
};

// heuristic_weight = 1 is A*; 0 turns it into Dijkstra (used by the optimality test).
// Returns nullopt if start/goal are blocked or out of bounds, or no path exists.
std::optional<PlanResult> planAStar(
  const Grid & grid, const std::vector<uint8_t> & blocked,
  const Cell & start, const Cell & goal, double heuristic_weight = 1.0);

}  // namespace diffbot_navigation
