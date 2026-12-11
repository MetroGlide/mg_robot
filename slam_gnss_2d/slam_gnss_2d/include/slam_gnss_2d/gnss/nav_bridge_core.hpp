#pragma once

#include <cstdint>
#include <optional>

namespace slam_gnss_2d {
namespace gnss {

// u-blox NavPVT の搬送波位相の解の種類 (flags の bit6-7: carrSoln)
enum class CarrierSolution { kNone = 0, kFloat = 1, kFixed = 2 };

// 解の種類ごとに、報告された水平精度 (hAcc) から EKF に渡す位置の分散を決める設定
struct PositionQualityConfig {
  // hAcc をこの値 [m] より小さいとはみなさない (受信機の自己申告が楽観的すぎるときの下限)
  double fix_floor_m{0.02};
  double float_floor_m{0.02};
  double single_floor_m{0.02};
  // 分散にかける係数
  double fix_scale{1.0};
  double float_scale{1.0};
  double single_scale{1.0};
  // false にすると、搬送波位相の解が無い (単独測位) 測位を使わない
  bool accept_single{true};
  // 位置の分散の 2 倍がこの値を超える測位は使わない
  double max_covariance_threshold{49.0};
};

struct Point2 {
  double x{0.0};
  double y{0.0};
};

// NavPVT の flags から搬送波位相の解の種類を取り出す。
CarrierSolution CarrierFromFlags(std::uint8_t flags);

// 水平精度 h_acc_m [m] の測位から、EKF に渡す位置の分散 [m^2] を求める。使わない測位は std::nullopt。
std::optional<double> PositionVariance(
    const PositionQualityConfig& config, CarrierSolution carrier, double h_acc_m);

// アンテナ位置 antenna (map 座標) と車体の向き base_yaw から、車体中心 (base_footprint) の位置を求める。
// lever_x, lever_y は車体座標系でのアンテナの位置。
Point2 AntennaToBase(Point2 antenna, double base_yaw, double lever_x, double lever_y);

// 車体の向きが分からないときに、レバーアームの分だけ位置が不確かになる分散 [m^2] (最悪の場合の二乗)。
double LeverArmUncertaintyVariance(double lever_x, double lever_y);

// 外から指示された、位置の分散の倍率 (自己位置監視が、GNSS と他の情報源の残差から求める)。
// 倍率は 1 以上 max_scale 以下に収め、最後に受け取ってから timeout_sec を過ぎたら 1 に戻す
// (自己位置監視が止まったときに、GNSS を弱いままにしない)。
class VarianceScale {
 public:
  VarianceScale(double timeout_sec, double max_scale);
  void Update(double scale, double now_sec);
  double Current(double now_sec) const;

 private:
  double timeout_sec_;
  double max_scale_;
  double scale_{1.0};
  double received_sec_{0.0};
  bool received_{false};
};

// 分散に倍率をかける (倍率が 1 未満なら、かけない)。
double ApplyVarianceScale(double variance, double scale);

// GNSS を主に使う間 (地図と合わない区間・地図のない区間を、AMCL を止めて GNSS とオドメトリで走る間) の、
// 単独測位の採否と分散の設定。Fix・Float の下限と係数は変えない
struct GnssPrimaryConfig {
  double single_scale{1.0};
  double max_covariance_threshold{49.0};
};

// 通常の設定 base を、GNSS を主に使う間の設定にする (単独測位を使い、その係数と採否の上限を置き換える)。
PositionQualityConfig WithGnssPrimary(const PositionQualityConfig& base, const GnssPrimaryConfig& primary);

// 分散にかける倍率。GNSS を主に使う間は、外からの倍率をかけない (比べる相手の EKF 自体が GNSS に従っていて、
// 倍率で GNSS を弱めると、オドメトリだけで走ることになる)
double EffectiveVarianceScale(bool gnss_primary, double scale);

// 次の測位を出すかを決める設定。
struct PublishGateConfig {
  // 前に判定した測位から、これだけ動くまで次の測位を出さない [m]
  double min_distance_m{1.0};
  // true: 動いた量を車体のオドメトリで測る (止まっている間に GNSS がふらついても出さない)。
  // false: GNSS の移動で測る。オドメトリが分からないときも GNSS の移動で測る
  bool use_odometry{true};
  // GNSS の移動量とオドメトリの移動量の差の許容 = motion_tolerance_m + motion_tolerance_ratio × オドメトリの移動量。
  // motion_tolerance_m が負なら比べない
  double motion_tolerance_m{1.0};
  double motion_tolerance_ratio{0.2};
  // 食い違った後、続けて合う測位がこの数だけ揃ったら、出すのを再開する
  int resume_consecutive{3};
};

enum class PublishVerdict {
  kPublish,       // 出す
  kNotMoved,      // まだ動いていない (使える測位だが、出さない)
  kInconsistent,  // GNSS の移動がオドメトリの移動と食い違う
  kResuming,      // 食い違った後、合う測位が揃うのを待っている
};

// /odom/gps に次の測位を出すかを決める。動いた量は、前に判定した測位 (出さなかったものも含む) から測る。
// 止まっている間は判定しないので、止まる前の測位が基準のまま残り、動き出した後の最初の測位で、
// 止まっている間の GNSS の移動が食い違いとして見つかる。
class PublishGate {
 public:
  explicit PublishGate(const PublishGateConfig& config);
  // gnss は測位の地図の座標、odom は同じときの車体のオドメトリの座標 (分からなければ std::nullopt)
  PublishVerdict Check(Point2 gnss, std::optional<Point2> odom);

 private:
  struct Sample {
    Point2 gnss;
    std::optional<Point2> odom;
  };
  PublishGateConfig config_;
  std::optional<Sample> reference_;
  bool inconsistent_{false};
  int consistent_run_{0};
};

}  // namespace gnss
}  // namespace slam_gnss_2d
