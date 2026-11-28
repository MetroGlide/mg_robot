#pragma once

#include <memory>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mg_navigation/bt_plugins/commit_path_reporter.hpp"
#include "mg_navigation/bt_plugins/path_switch_hold.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mg_navigation
{
namespace bt_plugins
{

// 計画の結果 (candidate) を、追従する経路 (path) に反映する BT ノード。
// ComputePathToPose は失敗すると出力を空にするので、candidate に書かせてこのノードで反映し、
// 計画が失敗しても直前の経路で追従 (RPP の判定) を続けられるようにする。
//
// - candidate の終点が goal から goal_tolerance 以内で、かつ遠回りが上限以内なら、
//   path を candidate にして SUCCESS。遠回りの上限は、
//   max_detour_ratio * (始点からゴールまでの直線距離) + max_detour_margin。
//   プランナが逆走や大回りの経路を引いたときに乗らずに待つための安全柵で、上限を超えた
//   candidate は計画の失敗と同じに扱う。今の path には上限を掛けない
// - そうでなく、今の path の終点が goal に届いていれば、path をそのままにして SUCCESS
// - どちらでもなければ (別のゴールへの経路しかない)、path を空にして FAILURE。
//   古いゴールへの経路を追従し続けて、そこで到着と報告するのを防ぐ
//
// - switch_hold_time が正なら、さらに切り替えの保留 (ヒステリシス) をかける。候補と今の経路が
//   どちらもゴールに届くとき、別のルートの候補は、明確に短いか、候補どうしが同じルートのまま
//   switch_hold_time 以上出続けるまで採用せず、今の path を保って SUCCESS を返す
//   (判定は PathSwitchHold)。定期の再計画だけで使い、ゴールの更新やリカバリーでは使わない
//
// 判定の結果と、採用した経路 (candidate を採用したときと、path を空にしたとき) は、
// 同じ木の CommitPath で共有する CommitPathReporter が配信する。
class CommitPathAction : public BT::SyncActionNode
{
public:
  CommitPathAction(const std::string & name, const BT::NodeConfiguration & conf);

  CommitPathAction() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("candidate", "Newly planned path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Current navigation goal"),
      BT::BidirectionalPort<nav_msgs::msg::Path>("path", "Path to follow"),
      BT::InputPort<double>(
        "goal_tolerance", 0.6, "Max distance [m] between the path end and the goal"),
      BT::InputPort<double>(
        "max_detour_ratio", 2.0,
        "Reject a candidate longer than ratio * straight distance + margin. 0 disables"),
      BT::InputPort<double>(
        "max_detour_margin", 10.0, "Margin [m] added to the detour limit"),
      BT::InputPort<double>(
        "switch_hold_time", 0.0,
        "Adopt a candidate on another route only after it persists this long [s]. 0 disables"),
      BT::InputPort<double>(
        "same_route_distance", 0.4, "Max lateral distance [m] between paths on the same route"),
      BT::InputPort<double>(
        "route_compare_distance", 5.0, "Length [m] from the start compared between routes"),
      BT::InputPort<double>(
        "switch_shorter_margin", 0.5,
        "Adopt another route at once if it is shorter than the rest of the path by this [m]"),
      BT::InputPort<double>(
        "max_path_deviation", 0.5,
        "Adopt at once if the robot is farther than this [m] from the current path"),
      BT::InputPort<double>(
        "switch_reset_gap", 2.5,
        "Restart holding if decisions are apart longer than this [s]"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<CommitPathReporter> reporter_;
  PathSwitchHold switch_hold_;
};

}  // namespace bt_plugins
}  // namespace mg_navigation
