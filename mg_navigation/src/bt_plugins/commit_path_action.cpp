#include "mg_navigation/bt_plugins/commit_path_action.hpp"

#include <string>

#include "mg_navigation/bt_plugins/path_clearance.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mg_navigation
{
namespace bt_plugins
{

CommitPathAction::CommitPathAction(const std::string & name, const BT::NodeConfiguration & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  reporter_ = CommitPathReporter::shared(config().blackboard, node_);
}

BT::NodeStatus CommitPathAction::tick()
{
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    RCLCPP_ERROR(rclcpp::get_logger("CommitPath"), "CommitPath: goal is not set");
    return BT::NodeStatus::FAILURE;
  }
  double goal_tolerance = 0.6;
  getInput("goal_tolerance", goal_tolerance);
  double max_detour_ratio = 2.0;
  getInput("max_detour_ratio", max_detour_ratio);
  double max_detour_margin = 10.0;
  getInput("max_detour_margin", max_detour_margin);
  PathSwitchHoldOptions hold_options;
  getInput("switch_hold_time", hold_options.hold_time);
  getInput("same_route_distance", hold_options.same_route_distance);
  getInput("route_compare_distance", hold_options.compare_distance);
  getInput("switch_shorter_margin", hold_options.shorter_margin);
  getInput("max_path_deviation", hold_options.max_deviation);
  getInput("switch_reset_gap", hold_options.reset_gap);

  // まだ書かれていないキーは空の経路として扱う
  nav_msgs::msg::Path candidate;
  getInput("candidate", candidate);
  nav_msgs::msg::Path current;
  getInput("path", current);

  // ゴールへ届く候補だけを遠回りの判定にかける。上限を超えたら、計画の失敗と同じ空の候補にする
  if (pathReachesGoal(candidate, goal, goal_tolerance)) {
    const auto detour = checkDetour(candidate, goal, max_detour_ratio, max_detour_margin);
    reporter_->reportDetour(detour);
    if (detour.exceeded) {
      candidate = nav_msgs::msg::Path();
    }
  }

  // 今の経路と候補がどちらもゴールに届くとき、別のルートへの切り替えを保留できる。
  // 保留した候補は採用しない (今の経路を保つ)
  if (hold_options.hold_time > 0.0 &&
    pathReachesGoal(candidate, goal, goal_tolerance) &&
    pathReachesGoal(current, goal, goal_tolerance))
  {
    const auto decision = switch_hold_.decide(
      candidate, current, node_->now().seconds(), hold_options);
    reporter_->reportSwitchHold(decision);
    if (!decision.adopt()) {
      candidate = nav_msgs::msg::Path();
    }
  }

  // candidate を採用したときだけ配信する。今の経路を保つときは、配信済みなので送らない
  const bool adopt_candidate = pathReachesGoal(candidate, goal, goal_tolerance);
  const auto selected = selectPathForGoal(candidate, current, goal, goal_tolerance);
  if (selected) {
    setOutput("path", *selected);
    if (adopt_candidate) {
      reporter_->publishCommittedPath(*selected);
    }
    return BT::NodeStatus::SUCCESS;
  }
  if (!current.poses.empty()) {
    RCLCPP_WARN(
      rclcpp::get_logger("CommitPath"),
      "CommitPath: no path reaches the current goal; dropping the path to the previous goal");
  }
  setOutput("path", nav_msgs::msg::Path());
  nav_msgs::msg::Path empty;
  empty.header.frame_id = goal.header.frame_id;
  empty.header.stamp = node_->now();
  reporter_->publishCommittedPath(empty);
  return BT::NodeStatus::FAILURE;
}

}  // namespace bt_plugins
}  // namespace mg_navigation

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<mg_navigation::bt_plugins::CommitPathAction>("CommitPath");
}
