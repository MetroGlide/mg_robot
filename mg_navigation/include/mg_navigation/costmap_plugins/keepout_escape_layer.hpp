#ifndef MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_LAYER_HPP_
#define MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "localization_supervisor_msgs/msg/localization_status.hpp"
#include "mg_navigation/costmap_plugins/keepout_escape_plan.hpp"
#include "mg_navigation/costmap_plugins/keepout_escape_trust.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mg_navigation
{
namespace costmap_plugins
{

// 自己位置のずれで、ロボットの中心が計画用地図の障害物の縁 (NavFn が通れない、膨張の内接の帯と致死) に入ったとき、
// 自己位置監視が「跳んでいない」と判定していれば、中心から続く縁の帯を、通れる最大のコストに下げる。
// グローバルプランナが始点から出られずに計画に失敗するのを防ぎ、止まらずに縁から出る経路を引けるようにする。
// global_costmap の inflation_layer の後ろに置く (膨張の勾配は、下げる前の地図で付いている)。
class KeepoutEscapeLayer : public nav2_costmap_2d::Layer
{
public:
  using LocalizationStatus = localization_supervisor_msgs::msg::LocalizationStatus;

  KeepoutEscapeLayer() = default;

  void onInitialize() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;

private:
  void statusCallback(LocalizationStatus::ConstSharedPtr msg);
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);
  nav2_costmap_2d::Costmap2D * staticLayerCostmap();
  void expandBounds(
    double wx0, double wy0, double wx1, double wy1,
    double * min_x, double * min_y, double * max_x, double * max_y) const;
  void report(const EscapeTrust::Step & step, const EscapePlan & plan, bool lowered);

  std::mutex mutex_;
  LocalizationView status_;
  rclcpp::Subscription<LocalizationStatus>::SharedPtr status_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_handle_;

  double max_escape_depth_{1.0};
  double max_age_{3.0};
  std::string static_layer_name_{"static_layer"};

  double robot_x_{0.0};
  double robot_y_{0.0};
  // 前の周期に下げた窓 (世界座標 [m])。次の周期に下の層に書き直させる
  bool has_previous_window_{false};
  double previous_window_[4]{0.0, 0.0, 0.0, 0.0};

  std::unique_ptr<EscapeTrust> trust_;
  bool lowering_{false};
  bool reported_too_deep_{false};
};

}  // namespace costmap_plugins
}  // namespace mg_navigation

#endif  // MG_NAVIGATION__COSTMAP_PLUGINS__KEEPOUT_ESCAPE_LAYER_HPP_
