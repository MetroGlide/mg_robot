#include <gtest/gtest.h>

#include <algorithm>
#include <set>

#include "mg_navigation/costmap_plugins/keepout_escape_plan.hpp"
#include "mg_navigation/costmap_plugins/keepout_escape_trust.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

using mg_navigation::costmap_plugins::blocksPlanner;
using mg_navigation::costmap_plugins::EscapePlan;
using mg_navigation::costmap_plugins::EscapeTrust;
using mg_navigation::costmap_plugins::LocalizationView;
using mg_navigation::costmap_plugins::planEscape;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

namespace
{

// 10m 四方、原点 (0, 0)、解像度 0.1m。x >= 5m (列 50 以上) が計画用地図の致死、その手前 0.3m (列 47〜49) が内接の帯
class KeepoutEscapePlanTest : public ::testing::Test
{
protected:
  KeepoutEscapePlanTest()
  : costmap_(100, 100, 0.1, 0.0, 0.0, FREE_SPACE)
  {
    for (unsigned int y = 0; y < 100; ++y) {
      for (unsigned int x = 47; x < 100; ++x) {
        costmap_.setCost(x, y, x >= 50 ? LETHAL_OBSTACLE : INSCRIBED_INFLATED_OBSTACLE);
      }
    }
  }

  EscapePlan plan(unsigned int x, unsigned int y, double depth)
  {
    return planEscape(costmap_, x, y, depth, [this](unsigned int cx, unsigned int cy) {
               return !sensor_.count(costmap_.getIndex(cx, cy));
             });
  }

  bool lowered(const EscapePlan & p, unsigned int x, unsigned int y) const
  {
    return std::find(p.lowered.begin(), p.lowered.end(), costmap_.getIndex(x, y)) != p.lowered.end();
  }

  nav2_costmap_2d::Costmap2D costmap_;
  // センサの障害物の致死 (計画用地図の致死ではないので下げない)
  std::set<unsigned int> sensor_;
};

TEST(KeepoutEscapeCost, PlannerBlocksInscribedAndLethalButNotUnknown)
{
  EXPECT_FALSE(blocksPlanner(FREE_SPACE));
  EXPECT_FALSE(blocksPlanner(nav2_costmap_2d::MAX_NON_OBSTACLE));
  EXPECT_TRUE(blocksPlanner(INSCRIBED_INFLATED_OBSTACLE));
  EXPECT_TRUE(blocksPlanner(LETHAL_OBSTACLE));
  EXPECT_FALSE(blocksPlanner(NO_INFORMATION));
}

TEST_F(KeepoutEscapePlanTest, NotInsideWhenTheCenterIsPassable)
{
  EXPECT_EQ(plan(40, 50, 1.0).status, EscapePlan::Status::kNotInside);
}

TEST_F(KeepoutEscapePlanTest, ShallowEntryLowersTheBandFromTheCenterToTheEdge)
{
  // 中心が列 52 (致死の縁から 0.3m、通れるセル (列 46) から 0.6m)
  const auto p = plan(52, 50, 1.0);
  ASSERT_EQ(p.status, EscapePlan::Status::kFound);
  EXPECT_NEAR(p.depth_m, 0.6, 1e-6);
  // 中心から通れるセルまでの道が下がる
  for (unsigned int x = 47; x <= 52; ++x) {
    EXPECT_TRUE(lowered(p, x, 50)) << x;
  }
  // 深さの上限 (1.0m) より奥は下げない
  EXPECT_TRUE(lowered(p, 56, 50));
  EXPECT_FALSE(lowered(p, 57, 50));
}

TEST_F(KeepoutEscapePlanTest, TooDeepLowersNothing)
{
  const auto p = plan(60, 50, 1.0);
  EXPECT_EQ(p.status, EscapePlan::Status::kTooDeep);
  EXPECT_TRUE(p.lowered.empty());
}

TEST_F(KeepoutEscapePlanTest, SensorLethalIsAWall)
{
  // 中心の手前の列 49 をセンサの障害物にすると、それを回り込む道のりで測る
  for (unsigned int y = 48; y <= 52; ++y) {
    costmap_.setCost(49, y, LETHAL_OBSTACLE);
    sensor_.insert(costmap_.getIndex(49, y));
  }
  const auto p = plan(51, 50, 1.0);
  ASSERT_EQ(p.status, EscapePlan::Status::kFound);
  EXPECT_GT(p.depth_m, 0.6);
  EXPECT_FALSE(lowered(p, 49, 50));
  // 壁で囲まれて出られなければ、下げない
  for (unsigned int y = 0; y < 100; ++y) {
    costmap_.setCost(49, y, LETHAL_OBSTACLE);
    sensor_.insert(costmap_.getIndex(49, y));
  }
  EXPECT_EQ(plan(51, 50, 1.0).status, EscapePlan::Status::kTooDeep);
}

TEST_F(KeepoutEscapePlanTest, CenterOnASensorObstacleIsNotLowered)
{
  costmap_.setCost(48, 50, LETHAL_OBSTACLE);
  sensor_.insert(costmap_.getIndex(48, 50));
  EXPECT_EQ(plan(48, 50, 1.0).status, EscapePlan::Status::kTooDeep);
}

TEST_F(KeepoutEscapePlanTest, UnconnectedObstaclesAreNotLowered)
{
  // 通れる場所を挟んだ別の障害物 (列 40〜42)
  for (unsigned int y = 0; y < 100; ++y) {
    for (unsigned int x = 40; x <= 42; ++x) {
      costmap_.setCost(x, y, LETHAL_OBSTACLE);
    }
  }
  const auto p = plan(51, 50, 1.0);
  ASSERT_EQ(p.status, EscapePlan::Status::kFound);
  EXPECT_FALSE(lowered(p, 42, 50));
  EXPECT_FALSE(lowered(p, 41, 50));
}

LocalizationView status(double stamp, bool normal, bool continuous, uint32_t verify_id = 0,
  const std::string & verify_result = "")
{
  LocalizationView view;
  view.received = stamp;
  view.stamp = stamp;
  view.normal = normal;
  view.pose_continuous = continuous;
  view.verify_id = verify_id;
  view.verify_result = verify_result;
  return view;
}

TEST(KeepoutEscapeTrust, WaitsForAStatusMadeAfterTheEntry)
{
  EscapeTrust trust(3.0);
  // 入る前の状態は使わない
  auto step = trust.update(true, 10.0, status(9.5, true, true));
  EXPECT_FALSE(step.lower);
  EXPECT_FALSE(step.decided.has_value());
  step = trust.update(true, 11.0, status(10.5, true, true));
  EXPECT_TRUE(step.lower);
  ASSERT_TRUE(step.decided.has_value());
  EXPECT_EQ(*step.decided, "trusted");
  EXPECT_EQ(step.reason, "continuous");
  // 決まった後は出さない
  EXPECT_FALSE(trust.update(true, 12.0, status(11.5, true, true)).decided.has_value());
}

TEST(KeepoutEscapeTrust, JumpIsNotTrustedUntilLeavingEvenAfterTheWindow)
{
  EscapeTrust trust(3.0);
  trust.update(true, 10.0, status(9.5, true, true));
  auto step = trust.update(true, 11.0, status(10.5, true, false));
  EXPECT_FALSE(step.lower);
  EXPECT_EQ(*step.decided, "untrusted");
  EXPECT_EQ(step.reason, "jump");
  // 窓が過ぎて連続に戻っても、入った時点の判定を保つ
  EXPECT_FALSE(trust.update(true, 20.0, status(19.5, true, true)).lower);
  // 出たら判定を捨て、次に入ったら決め直す
  trust.update(false, 21.0, status(20.5, true, true));
  trust.update(true, 22.0, status(21.5, true, true));
  EXPECT_TRUE(trust.update(true, 23.0, status(22.5, true, true)).lower);
}

TEST(KeepoutEscapeTrust, NotNormalIsNotTrusted)
{
  EscapeTrust trust(3.0);
  trust.update(true, 10.0, status(9.5, true, true));
  const auto step = trust.update(true, 11.0, status(10.5, false, true));
  EXPECT_FALSE(step.lower);
  EXPECT_EQ(step.reason, "not_normal");
}

TEST(KeepoutEscapeTrust, VerificationAfterTheEntryTrusts)
{
  EscapeTrust trust(3.0);
  trust.update(true, 10.0, status(9.5, true, true, 4, "confirmed"));
  trust.update(true, 11.0, status(10.5, true, false, 4, "confirmed"));
  // 入る前の照合の結果では信じない
  EXPECT_FALSE(trust.update(true, 12.0, status(11.5, true, false, 4, "confirmed")).lower);
  // 決まらない照合でも信じない
  EXPECT_FALSE(trust.update(true, 13.0, status(12.5, true, false, 5, "undecided")).lower);
  const auto step = trust.update(true, 14.0, status(13.5, true, false, 6, "relocated"));
  EXPECT_TRUE(step.lower);
  EXPECT_EQ(*step.decided, "trusted");
  EXPECT_EQ(step.reason, "verified");
}

TEST(KeepoutEscapeTrust, TrustedButNotNormalOrStaleDoesNotLower)
{
  EscapeTrust trust(3.0);
  trust.update(true, 10.0, status(9.5, true, true));
  EXPECT_TRUE(trust.update(true, 11.0, status(10.5, true, true)).lower);
  EXPECT_FALSE(trust.update(true, 12.0, status(11.5, false, true)).lower);
  EXPECT_FALSE(trust.update(true, 20.0, status(11.5, true, true)).lower);
  EXPECT_TRUE(trust.update(true, 21.0, status(20.5, true, true)).lower);
}

TEST(KeepoutEscapeTrust, StatusThatStopsArrivingIsUntrusted)
{
  EscapeTrust trust(3.0);
  trust.update(true, 10.0, status(9.5, true, true));
  const auto step = trust.update(true, 14.0, status(9.5, true, true));
  EXPECT_FALSE(step.lower);
  EXPECT_EQ(step.reason, "stale");
}

TEST(KeepoutEscapeTrust, NoSupervisorNeverLowers)
{
  EscapeTrust trust(3.0);
  LocalizationView none;
  for (double t = 10.0; t < 20.0; t += 1.0) {
    EXPECT_FALSE(trust.update(true, t, none).lower);
  }
}

}  // namespace
