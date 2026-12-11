#include "slam_gnss_2d/gnss/nav_bridge_core.hpp"

#include <algorithm>
#include <cmath>

namespace slam_gnss_2d {
namespace gnss {

CarrierSolution CarrierFromFlags(std::uint8_t flags) {
  switch ((flags >> 6) & 0x03) {
    case 2:
      return CarrierSolution::kFixed;
    case 1:
      return CarrierSolution::kFloat;
    default:
      return CarrierSolution::kNone;
  }
}

std::optional<double> PositionVariance(
    const PositionQualityConfig& config, CarrierSolution carrier, double h_acc_m) {
  double floor_m = config.single_floor_m;
  double scale = config.single_scale;
  switch (carrier) {
    case CarrierSolution::kFixed:
      floor_m = config.fix_floor_m;
      scale = config.fix_scale;
      break;
    case CarrierSolution::kFloat:
      floor_m = config.float_floor_m;
      scale = config.float_scale;
      break;
    case CarrierSolution::kNone:
      if (!config.accept_single) {
        return std::nullopt;
      }
      break;
  }
  const double sigma = std::max(h_acc_m, floor_m);
  const double variance = sigma * sigma * scale;
  if (variance * 2.0 > config.max_covariance_threshold) {
    return std::nullopt;
  }
  return variance;
}

Point2 AntennaToBase(Point2 antenna, double base_yaw, double lever_x, double lever_y) {
  const double c = std::cos(base_yaw);
  const double s = std::sin(base_yaw);
  return {antenna.x - (c * lever_x - s * lever_y), antenna.y - (s * lever_x + c * lever_y)};
}

double LeverArmUncertaintyVariance(double lever_x, double lever_y) {
  return lever_x * lever_x + lever_y * lever_y;
}

VarianceScale::VarianceScale(double timeout_sec, double max_scale)
    : timeout_sec_(timeout_sec), max_scale_(max_scale) {}

void VarianceScale::Update(double scale, double now_sec) {
  if (!std::isfinite(scale)) {
    return;
  }
  scale_ = std::min(std::max(scale, 1.0), max_scale_);
  received_sec_ = now_sec;
  received_ = true;
}

double VarianceScale::Current(double now_sec) const {
  if (!received_ || now_sec - received_sec_ > timeout_sec_) {
    return 1.0;
  }
  return scale_;
}

double ApplyVarianceScale(double variance, double scale) {
  return variance * std::max(scale, 1.0);
}

PositionQualityConfig WithGnssPrimary(const PositionQualityConfig& base, const GnssPrimaryConfig& primary) {
  PositionQualityConfig config = base;
  config.accept_single = true;
  config.single_scale = primary.single_scale;
  config.max_covariance_threshold = primary.max_covariance_threshold;
  return config;
}

double EffectiveVarianceScale(bool gnss_primary, double scale) { return gnss_primary ? 1.0 : scale; }

namespace {

double Distance(Point2 a, Point2 b) { return std::hypot(a.x - b.x, a.y - b.y); }

}  // namespace

PublishGate::PublishGate(const PublishGateConfig& config) : config_(config) {}

PublishVerdict PublishGate::Check(Point2 gnss, std::optional<Point2> odom) {
  if (!reference_.has_value()) {
    reference_ = Sample{gnss, odom};
    return PublishVerdict::kPublish;
  }
  const bool by_odometry = config_.use_odometry && odom.has_value() && reference_->odom.has_value();
  const double moved = by_odometry ? Distance(*odom, *reference_->odom) : Distance(gnss, reference_->gnss);
  if (moved < config_.min_distance_m) {
    return PublishVerdict::kNotMoved;
  }
  bool consistent = true;
  if (by_odometry && config_.motion_tolerance_m >= 0.0) {
    const double gnss_moved = Distance(gnss, reference_->gnss);
    const double tolerance = config_.motion_tolerance_m + config_.motion_tolerance_ratio * moved;
    consistent = std::abs(gnss_moved - moved) <= tolerance;
  }
  reference_ = Sample{gnss, odom};
  if (!consistent) {
    inconsistent_ = true;
    consistent_run_ = 0;
    return PublishVerdict::kInconsistent;
  }
  if (inconsistent_) {
    if (++consistent_run_ < config_.resume_consecutive) {
      return PublishVerdict::kResuming;
    }
    inconsistent_ = false;
    consistent_run_ = 0;
  }
  return PublishVerdict::kPublish;
}

}  // namespace gnss
}  // namespace slam_gnss_2d
