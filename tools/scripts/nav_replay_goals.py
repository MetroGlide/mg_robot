#!/usr/bin/env python3
"""
nav_replay_goals.py

ナビの再生 (nav_replay.sh) で、実機の走行と同じ時刻に同じゴールを Nav2 (navigate_to_pose) に送る。
ゴールはイベントログ (make log-events の CSV) の nav.goal_sent (index, x, y, mode) から、
向きは waypoint.yaml の同じ index の姿勢から取る。時刻はシミュレーション時刻 (/clock。bag の記録時刻)。
再生の始まりの時点で有効だったゴールから送る。Nav2 の準備ができるまでは待ち、その間に時刻を過ぎたゴールは
最後のものだけ送る。BT はモード (normal / queue_wait / keep_moving) ごとに、シーケンサと同じ XML を使う。
"""

import argparse
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
from tools.common.nav_replay import (  # noqa: E402
    Goal, due_goal, first_goal_position, load_goals, load_orientations)

BT_FILES = {
    "normal": "mg_navigate_to_pose.xml",
    "queue_wait": "mg_navigate_to_pose_queue_wait.xml",
    "keep_moving": "mg_navigate_to_pose_keep_moving.xml",
}


class GoalReplayer(Node):
    def __init__(self, goals, orientations) -> None:
        super().__init__("nav_replay_goals",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goals = goals
        self._orientations = orientations
        self._sent = None
        self._bt_dir = os.path.join(get_package_share_directory("mg_waypoint_navigation"), "behavior_trees")
        self.create_timer(0.05, self._tick)

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        if now <= 0.0:
            return
        if self._sent is None:
            self._sent = first_goal_position(self._goals, now)
        if not self._client.server_is_ready():
            return
        goal, self._sent = due_goal(self._goals, self._sent, now)
        if goal is not None:
            self._send(goal)

    def _send(self, goal: Goal) -> None:
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = goal.x
        msg.pose.pose.position.y = goal.y
        q = self._orientations.get(goal.index, {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})
        msg.pose.pose.orientation.x = float(q["x"])
        msg.pose.pose.orientation.y = float(q["y"])
        msg.pose.pose.orientation.z = float(q["z"])
        msg.pose.pose.orientation.w = float(q["w"])
        msg.behavior_tree = os.path.join(self._bt_dir, BT_FILES.get(goal.mode, BT_FILES["normal"]))
        self._client.send_goal_async(msg)
        self.get_logger().info(f"evt=replay.goal_sent index={goal.index} x={goal.x} y={goal.y} mode={goal.mode} "
                               f"recorded_stamp={goal.stamp:.3f}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("events_csv", help="make log-events FORMAT=csv の出力")
    parser.add_argument("waypoint_yaml", help="走行で使った waypoint.yaml")
    args = parser.parse_args()
    rclpy.init()
    node = GoalReplayer(load_goals(args.events_csv), load_orientations(args.waypoint_yaml))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
