#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "mg_navigation/bt_plugins/path_switch_hold.hpp"

namespace
{

using mg_navigation::bt_plugins::PathSwitchHold;
using mg_navigation::bt_plugins::PathSwitchHoldOptions;
using mg_navigation::bt_plugins::PathSwitchResult;
using mg_navigation::bt_plugins::routeDifference;

// start_x から x = 10 へ向かう、0.1 m 間隔の経路。x = 3〜6 の間を横に bump [m] ずらす
// (x = 2〜3 と 6〜7 で斜めに移る)。正で左、負で右へ避ける経路になる
nav_msgs::msg::Path makePath(double bump, double start_x = 0.0, double start_y = 0.0)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (double x = start_x; x <= 10.0 + 1e-6; x += 0.1) {
    double y = 0.0;
    if (x >= 3.0 && x <= 6.0) {
      y = bump;
    } else if (x > 2.0 && x < 3.0) {
      y = bump * (x - 2.0);
    } else if (x > 6.0 && x < 7.0) {
      y = bump * (7.0 - x);
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    path.poses.push_back(pose);
  }
  if (!path.poses.empty()) {
    path.poses.front().pose.position.y += start_y;
  }
  return path;
}

nav_msgs::msg::Path stamped(nav_msgs::msg::Path path, int sec)
{
  path.header.stamp.sec = sec;
  return path;
}

PathSwitchHoldOptions options(double hold_time = 3.0)
{
  PathSwitchHoldOptions o;
  o.hold_time = hold_time;
  return o;
}

TEST(RouteDifference, IsZeroForTheSamePath)
{
  EXPECT_NEAR(routeDifference(makePath(1.0), makePath(1.0), 5.0), 0.0, 1e-9);
}

TEST(RouteDifference, IsTheLateralOffsetOfTheOtherSide)
{
  EXPECT_NEAR(routeDifference(makePath(1.0), makePath(-1.0), 5.0), 2.0, 1e-6);
  EXPECT_NEAR(routeDifference(makePath(0.0), makePath(1.0), 5.0), 1.0, 1e-6);
}

TEST(RouteDifference, ComparesFromTheNearestPointOfTheOtherPath)
{
  // 今の経路 (原点から) と、ロボットが進んだ位置 (x = 1) からの同じルートの候補
  EXPECT_NEAR(routeDifference(makePath(1.0, 1.0), makePath(1.0), 5.0), 0.0, 1e-6);
}

TEST(RouteDifference, IgnoresPartsBeyondTheCompareDistance)
{
  // ずれが始まるのは x = 2 から
  EXPECT_NEAR(routeDifference(makePath(0.0), makePath(1.0), 1.5), 0.0, 1e-6);
}

TEST(PathSwitchHold, AdoptsACandidateOnTheSameRoute)
{
  PathSwitchHold hold;
  const auto d = hold.decide(makePath(1.05), stamped(makePath(1.0), 1), 0.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kSameRoute);
  EXPECT_TRUE(d.adopt());
  EXPECT_FALSE(hold.holding());
}

TEST(PathSwitchHold, KeepsTheCurrentSideWhenTheOtherSideFlickers)
{
  // コーンを左へ避ける経路を追従中に、右へ避ける候補と左の候補が交互に出る
  PathSwitchHold hold;
  const auto current = stamped(makePath(1.0), 1);
  auto d = hold.decide(makePath(-1.0), current, 0.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
  EXPECT_TRUE(d.hold_started);
  d = hold.decide(makePath(1.0), current, 1.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kSameRoute);
  EXPECT_TRUE(d.hold_ended);
  EXPECT_FALSE(d.hold_interrupted);
  d = hold.decide(makePath(-1.0), current, 2.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
  d = hold.decide(makePath(-1.0), current, 3.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
}

TEST(PathSwitchHold, AdoptsAnotherRouteThatPersists)
{
  // 直進の経路が遠くの静止物で塞がり、迂回の候補が出続ける
  PathSwitchHold hold;
  const auto current = stamped(makePath(0.0), 1);
  for (int t = 0; t < 3; ++t) {
    const auto d = hold.decide(makePath(1.0, 0.5 * t), current, t, options());
    EXPECT_EQ(d.result, PathSwitchResult::kHold) << "t=" << t;
  }
  const auto d = hold.decide(makePath(1.0, 1.5), current, 3.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kPersisted);
  EXPECT_TRUE(d.adopt());
  EXPECT_TRUE(d.hold_ended);
  EXPECT_DOUBLE_EQ(d.ended_held_duration, 3.0);
  EXPECT_EQ(d.ended_alternatives, 1);
  EXPECT_FALSE(hold.holding());
}

TEST(PathSwitchHold, DoesNotAdoptACandidateThatKeepsMoving)
{
  // 横切る人を追って、候補が出るたびに横へ大きくずれていく
  PathSwitchHold hold;
  const auto current = stamped(makePath(0.0), 1);
  for (int t = 0; t < 5; ++t) {
    const auto d = hold.decide(makePath(0.6 * (t + 1)), current, t, options());
    EXPECT_EQ(d.result, PathSwitchResult::kHold) << "t=" << t;
  }
  // 人が通り過ぎて直進の候補に戻る
  const auto d = hold.decide(makePath(0.0, 1.0), current, 5.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kSameRoute);
  EXPECT_TRUE(d.hold_ended);
  EXPECT_EQ(d.ended_alternatives, 5);
}

TEST(PathSwitchHold, AdoptsAClearlyShorterRouteAtOnce)
{
  PathSwitchHold hold;
  const auto d = hold.decide(makePath(0.0), stamped(makePath(2.0), 1), 0.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kShorter);
  EXPECT_LT(d.candidate_length, d.remaining_length);
}

TEST(PathSwitchHold, AdoptsWhenTheRobotIsOffThePath)
{
  PathSwitchHold hold;
  const auto d = hold.decide(
    makePath(-1.0, 0.0, 1.0), stamped(makePath(1.0), 1), 0.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kOffPath);
  EXPECT_NEAR(d.deviation, 1.0, 1e-6);
}

TEST(PathSwitchHold, RestartsAfterAGapInDecisions)
{
  // 再計画のゲートが閉じていた (判定が途切れた) 後は、保留を数え直す
  PathSwitchHold hold;
  const auto current = stamped(makePath(0.0), 1);
  hold.decide(makePath(1.0), current, 0.0, options());
  hold.decide(makePath(1.0), current, 1.0, options());
  auto d = hold.decide(makePath(1.0), current, 5.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
  EXPECT_TRUE(d.hold_ended);
  EXPECT_TRUE(d.hold_interrupted);
  EXPECT_TRUE(d.hold_started);
  EXPECT_DOUBLE_EQ(d.ended_held_duration, 5.0);
  d = hold.decide(makePath(1.0), current, 7.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
  d = hold.decide(makePath(1.0), current, 8.0, options());
  EXPECT_EQ(d.result, PathSwitchResult::kPersisted);
}

TEST(PathSwitchHold, RestartsWhenTheCurrentPathIsReplaced)
{
  // リカバリーの CommitPath が今の経路を入れ替えたら、保留を数え直す
  PathSwitchHold hold;
  hold.decide(makePath(1.0), stamped(makePath(0.0), 1), 0.0, options());
  hold.decide(makePath(1.0), stamped(makePath(0.0), 1), 1.0, options());
  const auto d = hold.decide(makePath(1.0), stamped(makePath(-1.0), 2), 2.0, options());
  EXPECT_TRUE(d.hold_interrupted);
  EXPECT_EQ(d.result, PathSwitchResult::kHold);
}

}  // namespace
