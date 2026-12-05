"""推定器を止めるのをやめたら、GNSS ブリッジの「GNSS を主に使う」状態を戻す (戻し忘れの防止)。

GNSS を主に使う状態 (slam_gnss_2d の ~/set_gnss_primary) は、地図と合わない区間・地図のない区間を、推定器を止めて
走る間だけのもの。区間の出口のアクションで戻すが、出口に着く前に走行を止めた、途中から走り直したなどで
戻らないと、ほかの区間でも単独測位を緩めた採否で使い続ける。止めていた要求元 (自己位置監視の suspension) が
やめたときに、ブリッジへ false を送る。届かない・失敗したときは retry_sec ごとに送り直す。止めている間は送らない
(区間の入口で、止めるのと GNSS を主に使うのを続けて行うため)。
"""
import math
from typing import Any, Mapping, Optional

from localization_supervisor.core.interfaces import ParamSpec
from localization_supervisor.core.supervisor import StepResult
from localization_supervisor.ros.actuators import Actuator
from std_srvs.srv import SetBool


class GnssPrimaryRelease(Actuator):
    PARAMS = {
        'service': ParamSpec(str, '/slam_gnss_nav_bridge/set_gnss_primary'),
        'retry_sec': ParamSpec(float, 2.0, '届かない・失敗したときに、送り直すまでの時間 [s]'),
    }

    def __init__(self, name: str, params: Mapping[str, Any], node: Any) -> None:
        super().__init__(name, params, node)
        self._client = node.create_client(SetBool, self.params['service'])
        self._suspended = False
        self._releasing = False
        self._future: Optional[Any] = None
        self._sent_at = -math.inf

    def apply(self, result: StepResult) -> None:
        suspended = bool(result.suspended_by)
        if self._suspended and not suspended:
            self._releasing, self._future, self._sent_at = True, None, -math.inf
        elif suspended:
            self._releasing, self._future = False, None
        self._suspended = suspended
        if not self._releasing:
            return
        if self._future is not None:
            if not self._future.done():
                return
            response = self._future.result()
            self._future = None
            if response is not None and response.success:
                self._releasing = False
                self.node.get_logger().info('GNSS primary released after the estimator resumed')
                return
        now = self.node.get_clock().now().nanoseconds * 1e-9
        if now - self._sent_at < self.params['retry_sec']:
            return
        self._sent_at = now
        if not self._client.service_is_ready():
            self.node.get_logger().warn(f"{self.params['service']} is not ready")
            return
        self._future = self._client.call_async(SetBool.Request(data=False))
