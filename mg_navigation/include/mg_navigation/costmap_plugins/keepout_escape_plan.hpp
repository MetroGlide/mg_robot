#ifndef MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_PLAN_HPP_
#define MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_PLAN_HPP_

#include <functional>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"

namespace mg_navigation
{
namespace costmap_plugins
{

// グローバルプランナ (NavFn) が通れないセル (膨張の内接の帯と致死)。未知は通れるものとして扱う
bool blocksPlanner(unsigned char cost);

// 縁から出るために下げるセル
struct EscapePlan
{
  enum class Status
  {
    kNotInside,  // ロボットの中心が通れないセルにない
    kFound,      // 下げるセルを決めた
    kTooDeep,    // 中心から通れるセルまで、下げてよい深さより遠い (または、下げられないセルに囲まれている)
  };
  Status status{Status::kNotInside};
  // 中心から最も近い通れるセルまでの距離 [m] (分からなければ -1)
  double depth_m{-1.0};
  // 下げるセルの添字 (master の getIndex)
  std::vector<unsigned int> lowered;
  // 見た窓のセルの範囲 [min, max)
  int min_x{0};
  int min_y{0};
  int max_x{0};
  int max_y{0};
};

// ロボットの中心 (rx, ry) が通れないセルにあるとき、中心から続く通れないセルのうち、通れるセルからの距離が
// max_depth_m 以内のものを選ぶ (下げると、中心から通れるセルまでの道ができる)。
// 致死のセルは may_lower_lethal が真のもの (計画用地図の致死) だけを下げ、それ以外 (センサの障害物) は壁として扱う。
// 距離は、下げられるセルの中だけを通る 8 近傍の道のりで測る。
EscapePlan planEscape(
  const nav2_costmap_2d::Costmap2D & master, unsigned int rx, unsigned int ry, double max_depth_m,
  const std::function<bool(unsigned int, unsigned int)> & may_lower_lethal);

}  // namespace costmap_plugins
}  // namespace mg_navigation

#endif  // MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_PLAN_HPP_
