"""AMCL の撒き直し (アクション amcl_reseed) が使う、GNSS の届き具合と地図上の姿勢。

- GNSS の届き具合: GNSS ブリッジの出力 (/odom/gps) を最後に受けてからの時間。区間の出口で、直前に GNSS を
  使えていなかった (オドメトリだけで走ってきた) ことを、イベントで知らせるため。撒く広さは自動では変えない。
- 地図上の姿勢: 自己位置監視がない構成で、撒き直しの中心にする map→base_footprint の TF。必要になったときだけ
  TF の購読を始める。
"""
from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import rclpy.node
import tf2_ros
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.time import Time

GNSS_TOPIC = "/odom/gps"
MAP_FRAME = "map"
BASE_FRAME = "base_footprint"


class ReseedSupport:
    def __init__(self, node: rclpy.node.Node):
        self._node = node
        self._lock = threading.Lock()
        self._last_gnss: Optional[float] = None
        node.create_subscription(Odometry, GNSS_TOPIC, self._on_gnss, 10)
        self._tf_buffer: Optional[tf2_ros.Buffer] = None
        self._tf_listener: Optional[tf2_ros.TransformListener] = None

    def _on_gnss(self, _msg: Odometry) -> None:
        with self._lock:
            self._last_gnss = time.monotonic()

    def seconds_since_gnss(self) -> Optional[float]:
        """GNSS ブリッジの出力を最後に受けてからの時間 [s]。まだ受けていなければ None。"""
        with self._lock:
            return None if self._last_gnss is None else time.monotonic() - self._last_gnss

    def map_pose(self, timeout_sec: float = 2.0) -> Optional[Tuple[float, float, float, float]]:
        """map→base_footprint の姿勢 (x, y, qz, qw)。初回は TF の購読を始めて、届くまで待つ。"""
        with self._lock:
            if self._tf_buffer is None:
                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self._node)
            buffer = self._tf_buffer
        deadline = time.monotonic() + timeout_sec
        while True:
            try:
                transform = buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time(), Duration(seconds=0.0))
            except tf2_ros.TransformException:
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.1)
                continue
            t = transform.transform
            return t.translation.x, t.translation.y, t.rotation.z, t.rotation.w
