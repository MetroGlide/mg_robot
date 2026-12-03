#include "mg_navigation/costmap_plugins/keepout_escape_trust.hpp"

namespace mg_navigation
{
namespace costmap_plugins
{

bool EscapeTrust::fresh(double now, const LocalizationView & status) const
{
  return status.received >= 0.0 && now - status.received <= max_age_sec_;
}

EscapeTrust::Step EscapeTrust::update(bool inside, double now, const LocalizationView & status)
{
  Step step;
  if (!inside) {
    inside_ = false;
    verdict_ = Verdict::kPending;
    return step;
  }
  if (!inside_) {
    inside_ = true;
    entered_ = now;
    entry_verify_id_ = status.verify_id;
    verdict_ = Verdict::kPending;
  }

  if (verdict_ == Verdict::kPending && status.stamp >= entered_ && fresh(now, status)) {
    // 入った後に作られた状態で決める (入る前の状態は、入るきっかけの跳びを見ていないことがある)
    if (!status.normal) {
      verdict_ = Verdict::kUntrusted;
      step.reason = "not_normal";
    } else if (!status.pose_continuous) {
      verdict_ = Verdict::kUntrusted;
      step.reason = "jump";
    } else {
      verdict_ = Verdict::kTrusted;
      step.reason = "continuous";
    }
    step.decided = verdict_ == Verdict::kTrusted ? "trusted" : "untrusted";
  } else if (verdict_ == Verdict::kPending && status.received >= 0.0 && !fresh(now, status) &&
    now - entered_ > max_age_sec_)
  {
    // 入ってから状態が届かない (自己位置監視が止まっている)
    verdict_ = Verdict::kUntrusted;
    step.reason = "stale";
    step.decided = "untrusted";
  }

  if (verdict_ == Verdict::kUntrusted && status.verify_id != entry_verify_id_ &&
    (status.verify_result == "confirmed" || status.verify_result == "relocated"))
  {
    // 入った後に照合が決着した (今の姿勢、または補正した姿勢を確かめた)
    verdict_ = Verdict::kTrusted;
    step.reason = "verified";
    step.decided = "trusted";
  }

  step.lower = verdict_ == Verdict::kTrusted && fresh(now, status) && status.normal;
  return step;
}

}  // namespace costmap_plugins
}  // namespace mg_navigation
