#include <gtest/gtest.h>

#include <cmath>

#include "slam_gnss_2d/gnss/nav_bridge_core.hpp"

namespace slam_gnss_2d {
namespace gnss {

TEST(NavBridgeCoreTest, CarrierFromFlags) {
  EXPECT_EQ(CarrierFromFlags(0x01), CarrierSolution::kNone);
  EXPECT_EQ(CarrierFromFlags(0x01 | (1 << 6)), CarrierSolution::kFloat);
  EXPECT_EQ(CarrierFromFlags(0x01 | (2 << 6)), CarrierSolution::kFixed);
  // 仕様にない値 (3) は使わない扱い
  EXPECT_EQ(CarrierFromFlags(0x01 | (3 << 6)), CarrierSolution::kNone);
}

TEST(NavBridgeCoreTest, DefaultVarianceIsHaccSquared) {
  PositionQualityConfig config;
  const auto fixed = PositionVariance(config, CarrierSolution::kFixed, 0.05);
  ASSERT_TRUE(fixed.has_value());
  EXPECT_NEAR(*fixed, 0.0025, 1e-12);
  const auto single = PositionVariance(config, CarrierSolution::kNone, 1.0);
  ASSERT_TRUE(single.has_value());
  EXPECT_NEAR(*single, 1.0, 1e-12);
}

TEST(NavBridgeCoreTest, FloorAndScaleApplyPerCarrier) {
  PositionQualityConfig config;
  config.fix_floor_m = 0.1;
  config.float_scale = 4.0;
  // Fix: hAcc が下限より小さいときは下限を使う
  EXPECT_NEAR(*PositionVariance(config, CarrierSolution::kFixed, 0.03), 0.01, 1e-12);
  // Float: 分散に係数がかかる
  EXPECT_NEAR(*PositionVariance(config, CarrierSolution::kFloat, 0.5), 1.0, 1e-12);
  // 単独測位には影響しない
  EXPECT_NEAR(*PositionVariance(config, CarrierSolution::kNone, 0.5), 0.25, 1e-12);
}

TEST(NavBridgeCoreTest, RejectsSingleWhenDisabledAndPoorAccuracy) {
  PositionQualityConfig config;
  config.accept_single = false;
  EXPECT_FALSE(PositionVariance(config, CarrierSolution::kNone, 0.5).has_value());
  EXPECT_TRUE(PositionVariance(config, CarrierSolution::kFloat, 0.5).has_value());
  config.max_covariance_threshold = 49.0;
  // 分散の 2 倍が 49 を超える (hAcc > 4.95 m) ものは使わない
  EXPECT_FALSE(PositionVariance(config, CarrierSolution::kFloat, 5.0).has_value());
  EXPECT_TRUE(PositionVariance(config, CarrierSolution::kFloat, 4.9).has_value());
}

TEST(NavBridgeCoreTest, AntennaToBaseRemovesLeverArm) {
  // 車体が原点で東向きなら、アンテナは (0.26, -0.13)。車体はそこから戻した位置
  const Point2 base = AntennaToBase({0.26, -0.13}, 0.0, 0.26, -0.13);
  EXPECT_NEAR(base.x, 0.0, 1e-12);
  EXPECT_NEAR(base.y, 0.0, 1e-12);
}

TEST(NavBridgeCoreTest, AntennaToBaseRotatesWithYaw) {
  const double yaw = M_PI / 2.0;  // 北向き
  // 北向きの車体の (0.26, -0.13) は、地図では (+0.13, +0.26)
  const Point2 antenna{10.0 + 0.13, 20.0 + 0.26};
  const Point2 base = AntennaToBase(antenna, yaw, 0.26, -0.13);
  EXPECT_NEAR(base.x, 10.0, 1e-12);
  EXPECT_NEAR(base.y, 20.0, 1e-12);
}

TEST(NavBridgeCoreTest, LeverArmUncertaintyVariance) {
  EXPECT_NEAR(LeverArmUncertaintyVariance(0.26, -0.13), 0.26 * 0.26 + 0.13 * 0.13, 1e-12);
}

TEST(NavBridgeCoreTest, VarianceScaleIsOneUntilReceivedAndAfterTimeout) {
  VarianceScale scale(10.0, 100.0);
  EXPECT_DOUBLE_EQ(scale.Current(0.0), 1.0);
  scale.Update(4.0, 100.0);
  EXPECT_DOUBLE_EQ(scale.Current(105.0), 4.0);
  // 自己位置監視が止まって届かなくなったら、GNSS を弱いままにしない
  EXPECT_DOUBLE_EQ(scale.Current(111.0), 1.0);
}

TEST(NavBridgeCoreTest, VarianceScaleIsClamped) {
  VarianceScale scale(10.0, 100.0);
  scale.Update(0.2, 0.0);
  EXPECT_DOUBLE_EQ(scale.Current(1.0), 1.0);
  scale.Update(1e6, 0.0);
  EXPECT_DOUBLE_EQ(scale.Current(1.0), 100.0);
  scale.Update(std::nan(""), 0.0);
  EXPECT_DOUBLE_EQ(scale.Current(1.0), 100.0);
}

TEST(NavBridgeCoreTest, ApplyVarianceScaleOnlyIncreases) {
  EXPECT_DOUBLE_EQ(ApplyVarianceScale(0.25, 4.0), 1.0);
  EXPECT_DOUBLE_EQ(ApplyVarianceScale(0.25, 0.5), 0.25);
}

TEST(NavBridgeCoreTest, GnssPrimaryAcceptsSingleThatNormalRejects) {
  PositionQualityConfig normal;
  normal.single_scale = 4.0;
  normal.fix_floor_m = 0.4;
  normal.fix_scale = 1.44;
  const auto primary = WithGnssPrimary(normal, GnssPrimaryConfig{1.44, 49.0});
  // hAcc 2.8 m の単独測位は、通常は捨て、GNSS を主に使う間は 1.44 倍の分散で使う
  EXPECT_FALSE(PositionVariance(normal, CarrierSolution::kNone, 2.8).has_value());
  ASSERT_TRUE(PositionVariance(primary, CarrierSolution::kNone, 2.8).has_value());
  EXPECT_NEAR(*PositionVariance(primary, CarrierSolution::kNone, 2.8), 2.8 * 2.8 * 1.44, 1e-9);
  // 上限は残る (hAcc 4.5 m → 2 × 分散 = 58 > 49)
  EXPECT_FALSE(PositionVariance(primary, CarrierSolution::kNone, 4.5).has_value());
  // Fix の下限と係数は変えない
  EXPECT_DOUBLE_EQ(*PositionVariance(primary, CarrierSolution::kFixed, 0.01),
                   *PositionVariance(normal, CarrierSolution::kFixed, 0.01));
}

TEST(NavBridgeCoreTest, GnssPrimaryIgnoresExternalVarianceScale) {
  EXPECT_DOUBLE_EQ(EffectiveVarianceScale(false, 100.0), 100.0);
  EXPECT_DOUBLE_EQ(EffectiveVarianceScale(true, 100.0), 1.0);
}

TEST(PublishGateTest, DoesNotPublishWhileStoppedEvenIfGnssWanders) {
  PublishGate gate{PublishGateConfig{}};
  EXPECT_EQ(gate.Check({0.0, 0.0}, Point2{0.0, 0.0}), PublishVerdict::kPublish);
  // 止まったまま GNSS だけが 12 m 動いても出さない
  for (int i = 1; i <= 12; ++i) {
    EXPECT_EQ(gate.Check({static_cast<double>(i), 0.0}, Point2{0.0, 0.0}), PublishVerdict::kNotMoved);
  }
}

TEST(PublishGateTest, PublishesWhenOdometryAndGnssMoveTogether) {
  PublishGate gate{PublishGateConfig{}};
  gate.Check({10.0, 5.0}, Point2{0.0, 0.0});
  EXPECT_EQ(gate.Check({10.5, 5.0}, Point2{0.5, 0.0}), PublishVerdict::kNotMoved);
  // オドメトリの座標と地図の座標は向きが違ってよい (移動量だけを比べる)
  EXPECT_EQ(gate.Check({10.0, 6.2}, Point2{1.2, 0.0}), PublishVerdict::kPublish);
}

TEST(PublishGateTest, RejectsGnssThatMovedDuringStopAndResumesAfterConsistentFixes) {
  PublishGateConfig config;
  config.resume_consecutive = 2;
  PublishGate gate{config};
  gate.Check({0.0, 0.0}, Point2{0.0, 0.0});
  // 止まっている間に GNSS が 12 m 移った後、1 m 動いた: 止まる前の測位から 13 m、オドメトリは 1 m
  EXPECT_EQ(gate.Check({12.0, 0.0}, Point2{0.0, 0.0}), PublishVerdict::kNotMoved);
  EXPECT_EQ(gate.Check({13.0, 0.0}, Point2{1.0, 0.0}), PublishVerdict::kInconsistent);
  // その後はオドメトリと合って動く。合う測位が 2 つ揃ったら出す
  EXPECT_EQ(gate.Check({14.0, 0.0}, Point2{2.0, 0.0}), PublishVerdict::kResuming);
  EXPECT_EQ(gate.Check({15.0, 0.0}, Point2{3.0, 0.0}), PublishVerdict::kPublish);
  EXPECT_EQ(gate.Check({16.0, 0.0}, Point2{4.0, 0.0}), PublishVerdict::kPublish);
}

TEST(PublishGateTest, ToleranceGrowsWithDistance) {
  PublishGate gate{PublishGateConfig{}};
  gate.Check({0.0, 0.0}, Point2{0.0, 0.0});
  // 5 m 動いた間の許容は 1.0 + 0.2 × 5 = 2.0 m
  EXPECT_EQ(gate.Check({6.9, 0.0}, Point2{5.0, 0.0}), PublishVerdict::kPublish);
  EXPECT_EQ(gate.Check({14.0, 0.0}, Point2{10.0, 0.0}), PublishVerdict::kInconsistent);
}

TEST(PublishGateTest, FallsBackToGnssDistanceWithoutOdometry) {
  PublishGate gate{PublishGateConfig{}};
  gate.Check({0.0, 0.0}, std::nullopt);
  EXPECT_EQ(gate.Check({0.5, 0.0}, std::nullopt), PublishVerdict::kNotMoved);
  EXPECT_EQ(gate.Check({5.0, 0.0}, std::nullopt), PublishVerdict::kPublish);
}

TEST(PublishGateTest, GnssSourceKeepsTheFormerBehavior) {
  PublishGateConfig config;
  config.use_odometry = false;
  PublishGate gate{config};
  gate.Check({0.0, 0.0}, Point2{0.0, 0.0});
  // 止まっていても、GNSS が 1 m 動けば出す (従来の動作)
  EXPECT_EQ(gate.Check({1.5, 0.0}, Point2{0.0, 0.0}), PublishVerdict::kPublish);
}

TEST(PublishGateTest, NegativeToleranceDisablesTheMotionCheck) {
  PublishGateConfig config;
  config.motion_tolerance_m = -1.0;
  PublishGate gate{config};
  gate.Check({0.0, 0.0}, Point2{0.0, 0.0});
  EXPECT_EQ(gate.Check({20.0, 0.0}, Point2{1.0, 0.0}), PublishVerdict::kPublish);
}

}  // namespace gnss
}  // namespace slam_gnss_2d
