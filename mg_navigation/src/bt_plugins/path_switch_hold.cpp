#include "mg_navigation/bt_plugins/path_switch_hold.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "mg_navigation/bt_plugins/path_clearance.hpp"

namespace mg_navigation
{
namespace bt_plugins
{

namespace
{

const geometry_msgs::msg::Point & position(const nav_msgs::msg::Path & path, std::size_t i)
{
  return path.poses[i].pose.position;
}

double segmentLength(const nav_msgs::msg::Path & path, std::size_t i)
{
  const auto & a = position(path, i - 1);
  const auto & b = position(path, i);
  return std::hypot(b.x - a.x, b.y - a.y);
}

// 点 (x, y) から線分 a-b への距離
double distanceToSegment(
  double x, double y, const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length2 = dx * dx + dy * dy;
  double t = 0.0;
  if (length2 > 0.0) {
    t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0);
  }
  return std::hypot(x - (a.x + t * dx), y - (a.y + t * dy));
}

// from から経路に沿って length [m] を超える最初の点の番号 (超えなければ最後の点)
std::size_t indexAfter(const nav_msgs::msg::Path & path, std::size_t from, double length)
{
  double travelled = 0.0;
  std::size_t i = from;
  while (i + 1 < path.poses.size() && travelled <= length) {
    ++i;
    travelled += segmentLength(path, i);
  }
  return i;
}

// 点 (x, y) から、経路の from〜to の折れ線への距離
double distanceToPolyline(
  const nav_msgs::msg::Path & path, std::size_t from, std::size_t to, double x, double y)
{
  if (from == to) {
    const auto & p = position(path, from);
    return std::hypot(x - p.x, y - p.y);
  }
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = from + 1; i <= to; ++i) {
    best = std::min(best, distanceToSegment(x, y, position(path, i - 1), position(path, i)));
  }
  return best;
}

// a の a_from から length [m] までの点について、b の b_from から先 (2 * length までの範囲) への距離の最大
double prefixDeviation(
  const nav_msgs::msg::Path & a, std::size_t a_from, double length,
  const nav_msgs::msg::Path & b, std::size_t b_from)
{
  const std::size_t a_to = indexAfter(a, a_from, length);
  const std::size_t b_to = indexAfter(b, b_from, 2.0 * length);
  double worst = 0.0;
  for (std::size_t i = a_from; i <= a_to; ++i) {
    const auto & p = position(a, i);
    worst = std::max(worst, distanceToPolyline(b, b_from, b_to, p.x, p.y));
  }
  return worst;
}

double lengthFrom(const nav_msgs::msg::Path & path, std::size_t from)
{
  double length = 0.0;
  for (std::size_t i = from + 1; i < path.poses.size(); ++i) {
    length += segmentLength(path, i);
  }
  return length;
}

}  // namespace

const char * toString(PathSwitchResult result)
{
  switch (result) {
    case PathSwitchResult::kSameRoute:
      return "same_route";
    case PathSwitchResult::kOffPath:
      return "off_path";
    case PathSwitchResult::kShorter:
      return "shorter";
    case PathSwitchResult::kPersisted:
      return "persisted";
    case PathSwitchResult::kHold:
      return "hold";
  }
  return "unknown";
}

std::size_t nearestPoseIndex(const nav_msgs::msg::Path & path, double x, double y)
{
  std::size_t best_index = 0;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < path.poses.size(); ++i) {
    const auto & p = position(path, i);
    const double d = std::hypot(p.x - x, p.y - y);
    if (d < best) {
      best = d;
      best_index = i;
    }
  }
  return best_index;
}

double routeDifference(
  const nav_msgs::msg::Path & a, const nav_msgs::msg::Path & b, double length)
{
  if (a.poses.empty() || b.poses.empty()) {
    return 0.0;
  }
  const auto & start = position(a, 0);
  const std::size_t b_from = nearestPoseIndex(b, start.x, start.y);
  return std::max(
    prefixDeviation(a, 0, length, b, b_from),
    prefixDeviation(b, b_from, length, a, 0));
}

void PathSwitchHold::reset()
{
  held_since_.reset();
  alternative_.reset();
  alternatives_ = 0;
}

PathSwitchDecision PathSwitchHold::decide(
  const nav_msgs::msg::Path & candidate, const nav_msgs::msg::Path & current,
  double now, const PathSwitchHoldOptions & options)
{
  PathSwitchDecision decision;

  // 判定が途切れた (再計画のゲートが閉じていた、リカバリーに入っていた) か、別の CommitPath が
  // 今の経路を入れ替えたら、それまでの保留は打ち切る
  const bool gap = last_decision_ && now - *last_decision_ > options.reset_gap;
  const bool replaced = holding() &&
    (current.header.stamp != held_current_stamp_ || current.poses.size() != held_current_size_);
  last_decision_ = now;
  if (holding() && (gap || replaced)) {
    decision.hold_ended = true;
    decision.hold_interrupted = true;
    decision.ended_held_duration = now - *held_since_;
    decision.ended_alternatives = alternatives_;
    reset();
  }

  const auto finish = [&](PathSwitchResult result) {
      decision.result = result;
      if (result == PathSwitchResult::kHold) {
        decision.held_duration = now - *held_since_;
        return decision;
      }
      if (holding()) {
        decision.hold_ended = true;
        decision.ended_held_duration = now - *held_since_;
        decision.ended_alternatives = alternatives_;
      }
      reset();
      return decision;
    };

  if (candidate.poses.empty() || current.poses.empty()) {
    return finish(PathSwitchResult::kOffPath);
  }
  const auto & start = position(candidate, 0);
  const std::size_t nearest = nearestPoseIndex(current, start.x, start.y);
  const auto & closest = position(current, nearest);
  decision.deviation = std::hypot(closest.x - start.x, closest.y - start.y);
  decision.candidate_length = pathLength(candidate);
  decision.remaining_length = decision.deviation + lengthFrom(current, nearest);
  if (decision.deviation > options.max_deviation) {
    return finish(PathSwitchResult::kOffPath);
  }

  decision.route_difference = routeDifference(candidate, current, options.compare_distance);
  if (decision.route_difference < options.same_route_distance) {
    return finish(PathSwitchResult::kSameRoute);
  }
  if (decision.candidate_length + options.shorter_margin < decision.remaining_length) {
    return finish(PathSwitchResult::kShorter);
  }

  if (!holding()) {
    held_since_ = now;
    held_current_stamp_ = current.header.stamp;
    held_current_size_ = current.poses.size();
    decision.hold_started = true;
  }
  // 前の候補と別のルートなら、出続けた時間を数え直す
  if (!alternative_ ||
    routeDifference(candidate, *alternative_, options.compare_distance) >=
    options.same_route_distance)
  {
    alternative_since_ = now;
    ++alternatives_;
  }
  alternative_ = candidate;
  if (now - alternative_since_ >= options.hold_time) {
    return finish(PathSwitchResult::kPersisted);
  }
  return finish(PathSwitchResult::kHold);
}

}  // namespace bt_plugins
}  // namespace mg_navigation
