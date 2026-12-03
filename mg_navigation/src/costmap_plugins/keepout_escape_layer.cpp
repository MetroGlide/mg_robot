#include "mg_navigation/costmap_plugins/keepout_escape_layer.hpp"

#include <algorithm>
#include <functional>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mg_navigation
{
namespace costmap_plugins
{

namespace
{

// 窓の外側に足す余裕 [m] (planEscape の窓は、深さの上限に 2 セル足した範囲)
constexpr double kWindowMargin = 0.2;

}  // namespace

void KeepoutEscapeLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("KeepoutEscapeLayer: failed to lock the node");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("max_escape_depth", rclcpp::ParameterValue(1.0));
  declareParameter("static_layer", rclcpp::ParameterValue(std::string("static_layer")));
  declareParameter("status_topic", rclcpp::ParameterValue(std::string("/localization/status")));
  declareParameter("max_age", rclcpp::ParameterValue(3.0));

  std::string status_topic;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".max_escape_depth", max_escape_depth_);
  node->get_parameter(name_ + ".static_layer", static_layer_name_);
  node->get_parameter(name_ + ".status_topic", status_topic);
  node->get_parameter(name_ + ".max_age", max_age_);

  trust_ = std::make_unique<EscapeTrust>(max_age_);
  status_sub_ = node->create_subscription<LocalizationStatus>(
    status_topic, rclcpp::SystemDefaultsQoS(),
    std::bind(&KeepoutEscapeLayer::statusCallback, this, std::placeholders::_1));
  parameters_handle_ = node->add_on_set_parameters_callback(
    std::bind(&KeepoutEscapeLayer::onParameters, this, std::placeholders::_1));
  current_ = true;
}

void KeepoutEscapeLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  trust_ = std::make_unique<EscapeTrust>(max_age_);
  lowering_ = false;
  reported_too_deep_ = false;
  current_ = true;
}

void KeepoutEscapeLayer::statusCallback(LocalizationStatus::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  status_.received = clock_->now().seconds();
  status_.stamp = rclcpp::Time(msg->header.stamp, clock_->get_clock_type()).seconds();
  status_.normal = msg->state == LocalizationStatus::NORMAL;
  status_.pose_continuous = msg->pose_continuous;
  status_.verify_id = msg->verify_id;
  status_.verify_result = msg->verify_result;
}

rcl_interfaces::msg::SetParametersResult KeepoutEscapeLayer::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & parameter : parameters) {
    if (parameter.get_name() == name_ + ".enabled" &&
      parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
    {
      enabled_ = parameter.as_bool();
    } else if (parameter.get_name() == name_ + ".max_escape_depth" &&  // NOLINT
      parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
    {
      max_escape_depth_ = parameter.as_double();
    }
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

nav2_costmap_2d::Costmap2D * KeepoutEscapeLayer::staticLayerCostmap()
{
  for (auto & plugin : *layered_costmap_->getPlugins()) {
    if (plugin->getName() != static_layer_name_) {
      continue;
    }
    auto costmap = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(plugin);
    const auto * master = layered_costmap_->getCostmap();
    if (costmap && costmap->getSizeInCellsX() == master->getSizeInCellsX() &&
      costmap->getSizeInCellsY() == master->getSizeInCellsY())
    {
      return costmap.get();
    }
  }
  return nullptr;
}

void KeepoutEscapeLayer::expandBounds(
  double wx0, double wy0, double wx1, double wy1,
  double * min_x, double * min_y, double * max_x, double * max_y) const
{
  *min_x = std::min(*min_x, wx0);
  *min_y = std::min(*min_y, wy0);
  *max_x = std::max(*max_x, wx1);
  *max_y = std::max(*max_y, wy1);
}

void KeepoutEscapeLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  // 前の周期に下げた窓は、下の層に書き直させる (無効にした直後も)
  if (has_previous_window_) {
    expandBounds(
      previous_window_[0], previous_window_[1], previous_window_[2], previous_window_[3],
      min_x, min_y, max_x, max_y);
    has_previous_window_ = false;
  }
  if (!enabled_) {
    return;
  }
  // ロボットの周りは毎周期、下の層に書き直させる (入ったかの判定と下げる計算を、新しい値で行う)
  const double reach = max_escape_depth_ + kWindowMargin;
  expandBounds(robot_x - reach, robot_y - reach, robot_x + reach, robot_y + reach, min_x, min_y, max_x, max_y);
}

void KeepoutEscapeLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    if (lowering_) {
      RCLCPP_INFO(logger_, "evt=nav.keepout_escape state=off reason=disabled");
      lowering_ = false;
    }
    trust_->update(false, 0.0, status_);
    return;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!master_grid.worldToMap(robot_x_, robot_y_, mx, my)) {
    return;
  }
  const bool inside = blocksPlanner(master_grid.getCost(mx, my));
  trust_->setMaxAge(max_age_);
  const auto step = trust_->update(inside, clock_->now().seconds(), status_);
  if (!inside) {
    if (lowering_) {
      RCLCPP_INFO(logger_, "evt=nav.keepout_escape state=off reason=outside");
    }
    lowering_ = false;
    reported_too_deep_ = false;
    return;
  }

  const auto * static_costmap = staticLayerCostmap();
  const auto may_lower_lethal = [static_costmap](unsigned int x, unsigned int y) {
      return static_costmap != nullptr &&
             static_costmap->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE;
    };
  const auto plan = planEscape(master_grid, mx, my, max_escape_depth_, may_lower_lethal);

  bool lowered = false;
  if (step.lower && plan.status == EscapePlan::Status::kFound) {
    unsigned char * costs = master_grid.getCharMap();
    for (const auto index : plan.lowered) {
      unsigned int x = 0;
      unsigned int y = 0;
      master_grid.indexToCells(index, x, y);
      if (static_cast<int>(x) < min_i || static_cast<int>(x) >= max_i ||
        static_cast<int>(y) < min_j || static_cast<int>(y) >= max_j)
      {
        continue;
      }
      costs[index] = nav2_costmap_2d::MAX_NON_OBSTACLE;
      lowered = true;
    }
    double wx0 = 0.0;
    double wy0 = 0.0;
    double wx1 = 0.0;
    double wy1 = 0.0;
    master_grid.mapToWorld(plan.min_x, plan.min_y, wx0, wy0);
    master_grid.mapToWorld(plan.max_x, plan.max_y, wx1, wy1);
    const double res = master_grid.getResolution();
    previous_window_[0] = wx0 - res;
    previous_window_[1] = wy0 - res;
    previous_window_[2] = wx1 + res;
    previous_window_[3] = wy1 + res;
    has_previous_window_ = true;
  }
  report(step, plan, lowered);
}

void KeepoutEscapeLayer::report(const EscapeTrust::Step & step, const EscapePlan & plan, bool lowered)
{
  if (step.decided) {
    RCLCPP_INFO(
      logger_, "evt=nav.keepout_escape state=%s reason=%s depth=%.2f",
      step.decided->c_str(), step.reason.c_str(), plan.depth_m);
  }
  if (lowered && !lowering_) {
    RCLCPP_INFO(
      logger_, "evt=nav.keepout_escape state=on lowered=%zu depth=%.2f", plan.lowered.size(),
      plan.depth_m);
  } else if (!lowered && lowering_) {
    RCLCPP_INFO(logger_, "evt=nav.keepout_escape state=off reason=not_trusted");
  }
  lowering_ = lowered;
  if (step.lower && plan.status == EscapePlan::Status::kTooDeep && !reported_too_deep_) {
    RCLCPP_INFO(logger_, "evt=nav.keepout_escape state=too_deep depth=%.2f", plan.depth_m);
    reported_too_deep_ = true;
  }
}

}  // namespace costmap_plugins
}  // namespace mg_navigation

PLUGINLIB_EXPORT_CLASS(mg_navigation::costmap_plugins::KeepoutEscapeLayer, nav2_costmap_2d::Layer)
