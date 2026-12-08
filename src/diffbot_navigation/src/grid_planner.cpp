#include "diffbot_navigation/grid_planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace diffbot_navigation
{

Cell Grid::worldToCell(double wx, double wy) const
{
  return {static_cast<int>(std::floor((wx - origin_x) / resolution)),
    static_cast<int>(std::floor((wy - origin_y) / resolution))};
}

void Grid::cellToWorld(const Cell & c, double & wx, double & wy) const
{
  wx = origin_x + (c.x + 0.5) * resolution;
  wy = origin_y + (c.y + 0.5) * resolution;
}

std::vector<uint8_t> inflate(const Grid & grid, const InflationParams & params)
{
  std::vector<uint8_t> blocked(grid.data.size(), 0);

  // Disk of cell offsets within the radius, computed once and stamped on every obstacle.
  const int r = static_cast<int>(std::ceil(params.radius / grid.resolution));
  const double r2 = (params.radius / grid.resolution) * (params.radius / grid.resolution);
  std::vector<Cell> disk;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if (dx * dx + dy * dy <= r2) {
        disk.push_back({dx, dy});
      }
    }
  }

  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      const int8_t v = grid.data[grid.index({x, y})];
      const bool obstacle = v >= params.occupied_threshold || (v < 0 && params.unknown_is_obstacle);
      if (!obstacle) {
        continue;
      }
      for (const Cell & d : disk) {
        const Cell c{x + d.x, y + d.y};
        if (grid.inBounds(c)) {
          blocked[grid.index(c)] = 1;
        }
      }
    }
  }
  return blocked;
}

std::optional<PlanResult> planAStar(
  const Grid & grid, const std::vector<uint8_t> & blocked,
  const Cell & start, const Cell & goal, double heuristic_weight)
{
  if (!grid.inBounds(start) || !grid.inBounds(goal) ||
    blocked[grid.index(start)] || blocked[grid.index(goal)])
  {
    return std::nullopt;
  }

  const double res = grid.resolution;
  const double diag = std::sqrt(2.0) * res;

  // Octile distance: exact shortest 8-connected length on an empty grid, so it never
  // overestimates (admissible) and A* returns an optimal path.
  auto heuristic = [&](const Cell & c) {
      const int dx = std::abs(c.x - goal.x);
      const int dy = std::abs(c.y - goal.y);
      return res * (std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy));
    };

  const size_t n = grid.data.size();
  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);

  using Entry = std::pair<double, int>;  // (f = g + w*h, cell index)
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

  const int start_i = grid.index(start);
  const int goal_i = grid.index(goal);
  g[start_i] = 0.0;
  open.push({heuristic_weight * heuristic(start), start_i});

  constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  while (!open.empty()) {
    const int cur = open.top().second;
    open.pop();
    if (closed[cur]) {
      continue;  // stale queue entry (lazy deletion instead of decrease-key)
    }
    closed[cur] = 1;
    if (cur == goal_i) {
      break;
    }
    const Cell c{cur % grid.width, cur / grid.width};

    for (int k = 0; k < 8; ++k) {
      const Cell nb{c.x + kDx[k], c.y + kDy[k]};
      if (!grid.inBounds(nb)) {
        continue;
      }
      const int ni = grid.index(nb);
      if (blocked[ni] || closed[ni]) {
        continue;
      }
      const bool diagonal = k >= 4;
      // No corner cutting: a diagonal step needs both side cells free, otherwise the
      // path would squeeze between two blocked cells that only touch at a corner.
      if (diagonal && (blocked[grid.index({c.x + kDx[k], c.y})] ||
        blocked[grid.index({c.x, c.y + kDy[k]})]))
      {
        continue;
      }
      const double ng = g[cur] + (diagonal ? diag : res);
      if (ng < g[ni]) {
        g[ni] = ng;
        parent[ni] = cur;
        open.push({ng + heuristic_weight * heuristic(nb), ni});
      }
    }
  }

  if (!closed[goal_i]) {
    return std::nullopt;
  }

  PlanResult result;
  result.cost = g[goal_i];
  for (int i = goal_i; i != -1; i = parent[i]) {
    result.cells.push_back({i % grid.width, i / grid.width});
  }
  std::reverse(result.cells.begin(), result.cells.end());
  return result;
}

}  // namespace diffbot_navigation
