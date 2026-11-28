#pragma once

#include <cstddef>
#include <optional>

#include "builtin_interfaces/msg/time.hpp"
#include "nav_msgs/msg/path.hpp"

namespace mg_navigation
{
namespace bt_plugins
{

// 経路の切り替えの保留 (ヒステリシス) の設定
struct PathSwitchHoldOptions
{
  // 別のルートの候補が、同じルートのまま出続けたら採用するまでの時間 [s]。0 以下で保留しない
  double hold_time{0.0};
  // 2 つの経路の横方向のずれがこれ未満なら、同じルートとみなす [m]
  double same_route_distance{0.4};
  // ルートの比較に使う、始点からの経路の長さ [m]
  double compare_distance{5.0};
  // 候補が今の経路の残りよりこれ以上短ければ、別のルートでもすぐ採用する [m]
  double shorter_margin{0.5};
  // 候補の始点 (ロボットの位置) が今の経路からこれ以上離れていれば、すぐ採用する [m]
  double max_deviation{0.5};
  // 判定の間隔がこれより空いたら、保留をやり直す [s]。再計画の周期より長くする
  double reset_gap{2.5};
};

// 1 回の判定の結果
enum class PathSwitchResult
{
  // 今の経路と同じルート (ルートの中の更新)。採用する
  kSameRoute,
  // ロボットが今の経路から離れている。採用する
  kOffPath,
  // 別のルートだが、今の経路の残りより明確に短い。採用する
  kShorter,
  // 別のルートの候補が、同じルートのまま hold_time 以上出続けた。採用する
  kPersisted,
  // 別のルートの候補の採用を保留し、今の経路を保つ
  kHold,
};

const char * toString(PathSwitchResult result);

struct PathSwitchDecision
{
  PathSwitchResult result{PathSwitchResult::kSameRoute};
  // 候補と今の経路の横方向のずれ (比較する範囲での最大) [m]。kOffPath のときは計算しない (0)
  double route_difference{0.0};
  // ロボットから今の経路への距離 [m]
  double deviation{0.0};
  // 候補の長さ [m]
  double candidate_length{0.0};
  // 今の経路の残りの長さ (ロボットから最も近い点への距離を含む) [m]
  double remaining_length{0.0};
  // この判定で保留を始めたとき true
  bool hold_started{false};
  // この判定で保留が終わったとき true (結果が kHold 以外か、やり直しで打ち切った)
  bool hold_ended{false};
  // 保留が間隔の空きや今の経路の入れ替わりで打ち切られたとき true
  bool hold_interrupted{false};
  // 保留中の、保留を始めてからの時間 [s]
  double held_duration{0.0};
  // 終わった保留の、保留した時間 [s] と、その間に出た互いに別のルートの候補の数
  double ended_held_duration{0.0};
  int ended_alternatives{0};

  bool adopt() const {return result != PathSwitchResult::kHold;}
};

// 経路の点のうち、(x, y) に最も近い点の番号。経路が空なら 0
std::size_t nearestPoseIndex(const nav_msgs::msg::Path & path, double x, double y);

// a の始点から length [m] までの範囲の点について、b (b の始点に最も近い点から先) への距離の最大 [m]
// と、その逆の最大の大きい方。2 つの経路が同じルートを通るかを見る。どちらかが空なら 0
double routeDifference(
  const nav_msgs::msg::Path & a, const nav_msgs::msg::Path & b, double length);

// 定期の再計画の候補を、今の経路から別のルートへ切り替えてよいかを判定する。
// 同じルートの候補・明確に短い候補は採用し、別のルートの候補は、候補どうしが同じルートのまま
// hold_time 以上出続けたときだけ採用する。候補が出るたびにルートが変わる (横切る人を追う、人混み)
// 間は採用しない。候補も今の経路も、同じゴールに届くものだけを渡す
class PathSwitchHold
{
public:
  PathSwitchDecision decide(
    const nav_msgs::msg::Path & candidate, const nav_msgs::msg::Path & current,
    double now, const PathSwitchHoldOptions & options);

  bool holding() const {return held_since_.has_value();}

private:
  void reset();

  std::optional<double> last_decision_;
  // 保留を始めた時刻と、そのときの今の経路の識別 (別の CommitPath による入れ替わりを見る)
  std::optional<double> held_since_;
  builtin_interfaces::msg::Time held_current_stamp_;
  std::size_t held_current_size_{0};
  // 出続けているかを数えている、別のルートの候補 (最新のもの) と、そのルートが出始めた時刻
  std::optional<nav_msgs::msg::Path> alternative_;
  double alternative_since_{0.0};
  int alternatives_{0};
};

}  // namespace bt_plugins
}  // namespace mg_navigation
