"""速度の上限の調停ノード。

要求元ごとのトピック (nav2_msgs/SpeedLimit) を受け、上限のある要求元のうち最も小さい値を、controller_server の
速度の上限のトピックに出す。変わったときと、一定の周期で出す (controller_server が後から起動しても届くように)。

  パラメータ
    sources        要求元の名前の一覧
    input_prefix   要求元のトピックの前置き (<input_prefix>/<要求元>)
    output_topic   controller_server の速度の上限のトピック
    period_sec     出し直す周期 [s]
"""
import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from mg_utils.event_log import EventLog

from .core import Combined, SpeedLimitArbiter


class SpeedLimitArbiterNode(Node):
    def __init__(self) -> None:
        super().__init__('speed_limit_arbiter')
        sources = list(self.declare_parameter('sources', ['localization', 'waypoint']).value)
        prefix = self.declare_parameter('input_prefix', '/speed_limit').value
        output_topic = self.declare_parameter('output_topic', '/speed_limit').value
        period_sec = self.declare_parameter('period_sec', 1.0).value
        self._events = EventLog(self.get_logger())
        self._arbiter = SpeedLimitArbiter(sources)
        self._last: Combined = self._arbiter.combined()
        self._pub = self.create_publisher(SpeedLimit, output_topic, 10)
        for name in sources:
            self.create_subscription(
                SpeedLimit, f'{prefix}/{name}', lambda msg, who=name: self._on_limit(who, msg), 10)
        self.create_timer(period_sec, self._publish)
        self._events.info('node.started', name=self.get_name(), sources=','.join(sources), output=output_topic)

    def _on_limit(self, source: str, msg: SpeedLimit) -> None:
        if msg.percentage and msg.speed_limit > 0.0:
            self.get_logger().warning(
                f'{source}: percentage speed limits are not supported; ignored', throttle_duration_sec=10.0)
            return
        self._arbiter.update(source, float(msg.speed_limit))
        combined = self._arbiter.combined()
        if combined != self._last:
            self._last = combined
            self._events.info('nav.speed_limit_changed', limit=round(combined.limit, 3),
                              holders=','.join(combined.holders))
            self._publish()

    def _publish(self) -> None:
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = self._last.limit
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SpeedLimitArbiterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
