#include "mg_navigation/costmap_plugins/keepout_escape_plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"

namespace mg_navigation
{
namespace costmap_plugins
{

namespace
{

constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
const double kStep[8] = {1.0, 1.0, 1.0, 1.0, M_SQRT2, M_SQRT2, M_SQRT2, M_SQRT2};

}  // namespace

bool blocksPlanner(unsigned char cost)
{
  return cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
         cost != nav2_costmap_2d::NO_INFORMATION;
}

EscapePlan planEscape(
  const nav2_costmap_2d::Costmap2D & master, unsigned int rx, unsigned int ry, double max_depth_m,
  const std::function<bool(unsigned int, unsigned int)> & may_lower_lethal)
{
  EscapePlan plan;
  if (rx >= master.getSizeInCellsX() || ry >= master.getSizeInCellsY() ||
    !blocksPlanner(master.getCost(rx, ry)))
  {
    return plan;
  }
  const double resolution = master.getResolution();
  const int reach = static_cast<int>(std::ceil(max_depth_m / resolution)) + 2;
  plan.min_x = std::max(static_cast<int>(rx) - reach, 0);
  plan.min_y = std::max(static_cast<int>(ry) - reach, 0);
  plan.max_x = std::min(static_cast<int>(rx) + reach + 1, static_cast<int>(master.getSizeInCellsX()));
  plan.max_y = std::min(static_cast<int>(ry) + reach + 1, static_cast<int>(master.getSizeInCellsY()));
  const int width = plan.max_x - plan.min_x;
  const int height = plan.max_y - plan.min_y;
  auto local = [&](int x, int y) {return (y - plan.min_y) * width + (x - plan.min_x);};

  // 窓の中のセルの種類: 通れる / 下げられる通れないセル / 壁 (下げない)
  enum class Kind : unsigned char { kPassable, kLowerable, kWall };
  std::vector<Kind> kind(static_cast<size_t>(width * height));
  for (int y = plan.min_y; y < plan.max_y; ++y) {
    for (int x = plan.min_x; x < plan.max_x; ++x) {
      const unsigned char cost = master.getCost(x, y);
      Kind k = Kind::kPassable;
      if (blocksPlanner(cost)) {
        k = (cost == nav2_costmap_2d::LETHAL_OBSTACLE && !may_lower_lethal(x, y)) ?
          Kind::kWall : Kind::kLowerable;
      }
      kind[local(x, y)] = k;
    }
  }
  if (kind[local(rx, ry)] != Kind::kLowerable) {
    plan.status = EscapePlan::Status::kTooDeep;
    return plan;
  }

  // 通れるセルから、下げられるセルの中だけを通る道のり (セルの数) を、ダイクストラ法で求める
  const double max_cells = max_depth_m / resolution;
  std::vector<double> dist(kind.size(), std::numeric_limits<double>::infinity());
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  for (int y = plan.min_y; y < plan.max_y; ++y) {
    for (int x = plan.min_x; x < plan.max_x; ++x) {
      if (kind[local(x, y)] == Kind::kPassable) {
        dist[local(x, y)] = 0.0;
        open.emplace(0.0, local(x, y));
      }
    }
  }
  while (!open.empty()) {
    const auto [d, index] = open.top();
    open.pop();
    if (d > dist[index] || d > max_cells) {
      continue;
    }
    const int x = index % width + plan.min_x;
    const int y = index / width + plan.min_y;
    for (int n = 0; n < 8; ++n) {
      const int nx = x + kDx[n];
      const int ny = y + kDy[n];
      if (nx < plan.min_x || nx >= plan.max_x || ny < plan.min_y || ny >= plan.max_y) {
        continue;
      }
      const int neighbor = local(nx, ny);
      if (kind[neighbor] != Kind::kLowerable) {
        continue;
      }
      const double nd = d + kStep[n];
      if (nd < dist[neighbor]) {
        dist[neighbor] = nd;
        open.emplace(nd, neighbor);
      }
    }
  }
  const double robot_cells = dist[local(rx, ry)];
  if (!std::isfinite(robot_cells) || robot_cells > max_cells) {
    plan.status = EscapePlan::Status::kTooDeep;
    plan.depth_m = std::isfinite(robot_cells) ? robot_cells * resolution : -1.0;
    return plan;
  }
  plan.depth_m = robot_cells * resolution;

  // 中心から続く下げられるセルのうち、深さの上限以内のものを下げる
  std::vector<bool> seen(kind.size(), false);
  std::queue<int> queue;
  queue.push(local(rx, ry));
  seen[local(rx, ry)] = true;
  while (!queue.empty()) {
    const int index = queue.front();
    queue.pop();
    const int x = index % width + plan.min_x;
    const int y = index / width + plan.min_y;
    if (dist[index] <= max_cells) {
      plan.lowered.push_back(master.getIndex(x, y));
    }
    for (int n = 0; n < 8; ++n) {
      const int nx = x + kDx[n];
      const int ny = y + kDy[n];
      if (nx < plan.min_x || nx >= plan.max_x || ny < plan.min_y || ny >= plan.max_y) {
        continue;
      }
      const int neighbor = local(nx, ny);
      if (!seen[neighbor] && kind[neighbor] == Kind::kLowerable) {
        seen[neighbor] = true;
        queue.push(neighbor);
      }
    }
  }
  plan.status = EscapePlan::Status::kFound;
  return plan;
}

}  // namespace costmap_plugins
}  // namespace mg_navigation
