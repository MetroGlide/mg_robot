"""ウェイポイントの区間で指定する速度の上限。

set_speed_limit アクションと、~/set_speed_limit サービス (Web UI など) の共通の経路。指定した上限を、
速度の上限の調停 (mg_navigation の speed_limit_arbiter) の要求元 waypoint のトピックへ、変えたときと一定の周期で出す
(調停が起動し直しても届くように)。次に指定するまで保ち、走行の開始・停止では戻さない (走行モードと同じ)。
今の値は ~/speed_limit (transient_local) で配信する (表示用)。
"""
from __future__ import annotations

import math
import threading

import rclpy.node
from nav2_msgs.msg import SpeedLimit
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64

from mg_utils.event_log import EventLog

# 上限なし (nav2_msgs/SpeedLimit の 0 と同じ)
NO_SPEED_LIMIT = 0.0


def check_speed_limit(speed_mps: float) -> float:
    """指定できる上限 [m/s] か (0 は上限なし)。不正なら ValueError。"""
    if isinstance(speed_mps, bool) or not isinstance(speed_mps, (int, float)):
        raise ValueError(f"speed limit must be a number: {speed_mps!r}")
    value = float(speed_mps)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"speed limit must be zero (no limit) or positive: {speed_mps!r}")
    return value


class SpeedLimitRequester:
    """ウェイポイントの区間の速度の上限を保ち、調停へ出し続ける。"""

    def __init__(self, node: rclpy.node.Node):
        topic = node.declare_parameter("speed_limit_topic", "/speed_limit/waypoint").value
        period_sec = node.declare_parameter("speed_limit_period_sec", 1.0).value
        self._events = EventLog(node.get_logger())
        self._lock = threading.Lock()
        self._limit = NO_SPEED_LIMIT
        self._pub = node.create_publisher(SpeedLimit, topic, 10)
        self._state_pub = node.create_publisher(
            Float64, "~/speed_limit",
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        node.create_timer(period_sec, self._publish)
        self._publish_state()

    @property
    def limit(self) -> float:
        """今の上限 [m/s] (0 は上限なし)。"""
        return self._limit

    def set(self, speed_mps: float, source: str) -> float:
        """上限を変える (0 は上限なし)。不正な値は ValueError。source はイベントに残す (action / service)。"""
        value = check_speed_limit(speed_mps)
        with self._lock:
            before, self._limit = self._limit, value
        if before != value:
            self._events.info("sequencer.speed_limit_changed", limit=round(value, 3),
                              before=round(before, 3), source=source)
            self._publish_state()
        self._publish()
        return value

    def _publish(self) -> None:
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = self._limit
        self._pub.publish(msg)

    def _publish_state(self) -> None:
        self._state_pub.publish(Float64(data=self._limit))
