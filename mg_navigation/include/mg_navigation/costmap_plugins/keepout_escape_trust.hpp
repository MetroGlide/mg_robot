#ifndef MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_TRUST_HPP_
#define MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_TRUST_HPP_

#include <cstdint>
#include <optional>
#include <string>

namespace mg_navigation
{
namespace costmap_plugins
{

// 自己位置監視の状態 (localization_supervisor_msgs/LocalizationStatus) のうち、判断に使うもの
struct LocalizationView
{
  double received{-1.0};  // 受け取った時刻 [s] (受け取っていなければ負)
  double stamp{-1.0};  // 状態を作った時刻 (header.stamp) [s]
  bool normal{false};
  bool pose_continuous{false};
  uint32_t verify_id{0};
  std::string verify_result;
};

// 縁に入った時点の判定を、縁から出るまで保つ。
//   - 入った後に作られた状態で決める (届くまでは決めない)。NORMAL かつ姿勢が連続なら信じる
//   - 信じない判定は、窓が過ぎて跳びを忘れても変えない。入った後に照合が決着したら
//     (confirmed、または relocated で姿勢が直った) 信じる
//   - 信じる間でも、状態が NORMAL でない・古いときは下げない
class EscapeTrust
{
public:
  enum class Verdict { kPending, kTrusted, kUntrusted };

  struct Step
  {
    bool lower{false};
    // 判定が決まった・変わったときだけ値を持つ (ログ用): trusted / untrusted
    std::optional<std::string> decided;
    // 信じない理由、または信じた理由 (not_normal / jump / stale / continuous / verified)
    std::string reason;
  };

  explicit EscapeTrust(double max_age_sec) : max_age_sec_(max_age_sec) {}

  void setMaxAge(double max_age_sec) {max_age_sec_ = max_age_sec;}

  // inside: ロボットの中心が通れないセルにあるか。now: 今の時刻 [s]
  Step update(bool inside, double now, const LocalizationView & status);

  bool inside() const {return inside_;}
  Verdict verdict() const {return verdict_;}

private:
  bool fresh(double now, const LocalizationView & status) const;

  double max_age_sec_;
  bool inside_{false};
  double entered_{0.0};
  uint32_t entry_verify_id_{0};
  Verdict verdict_{Verdict::kPending};
};

}  // namespace costmap_plugins
}  // namespace mg_navigation

#endif  // MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_TRUST_HPP_
