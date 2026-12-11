"""アクション基底クラスと ROS エンドポイントのキャッシュ"""
from __future__ import annotations

import abc
import threading
import time
from typing import Any, Dict, Optional, Tuple, TYPE_CHECKING

import rclpy.node
from rclpy.callback_groups import ReentrantCallbackGroup

from mg_waypoint_navigation.waypoint import ActionConfig

if TYPE_CHECKING:
    from mg_waypoint_navigation.waypoint_sequencer.costmap_mode import (
        CostmapModeSwitcher,
    )
    from mg_waypoint_navigation.waypoint_sequencer.estimator_reseed import ReseedSupport
    from mg_waypoint_navigation.waypoint_sequencer.map_loader import MapLoader
    from mg_waypoint_navigation.waypoint_sequencer.speed_limit import (
        SpeedLimitRequester,
    )

# publisher を新規に作ったとき、購読側が見つかるまで待つ最大時間 [s]
_SUBSCRIBER_WAIT_SEC = 1.0


class EndpointCache:
    """アクション間で service client / publisher を使い回すためのキャッシュ"""

    def __init__(self, node: rclpy.node.Node):
        self._node = node
        self._callback_group = ReentrantCallbackGroup()
        self._clients: Dict[Tuple[Any, str], Any] = {}
        self._publishers: Dict[Tuple[Any, str], Any] = {}
        self._lock = threading.Lock()

    def get_client(self, srv_type: Any, name: str):
        with self._lock:
            key = (srv_type, name)
            if key not in self._clients:
                self._clients[key] = self._node.create_client(
                    srv_type, name, callback_group=self._callback_group)
            return self._clients[key]

    def get_publisher(self, msg_type: Any, topic: str):
        with self._lock:
            key = (msg_type, topic)
            publisher = self._publishers.get(key)
            if publisher is not None:
                return publisher
            publisher = self._node.create_publisher(msg_type, topic, 1)
            self._publishers[key] = publisher
        # 作った直後に 1 回だけ publish すると、購読側の発見が間に合わず取りこぼされるので、
        # 新規に作ったときだけ購読側が見つかるまで短く待つ (見つからなくても続行する)
        deadline = time.monotonic() + _SUBSCRIBER_WAIT_SEC
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        return publisher

    def call_service(
        self,
        srv_type: Any,
        name: str,
        request: Any,
        timeout_sec: float = 5.0,
    ) -> Optional[Any]:
        """サービスを呼び出し、応答を待つ。

        アクションはノードの executor 外のスレッドで動くため、ここでは spin せず、
        executor が応答を処理するのを Event で待つ。
        """
        client = self.get_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=timeout_sec):
            self._node.get_logger().error(
                f"Service {name} not available after {timeout_sec}s")
            return None

        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=timeout_sec):
            client.remove_pending_request(future)
            self._node.get_logger().error(
                f"Service call to {name} timed out")
            return None
        return future.result()


class ActionFailed(Exception):
    """アクションが失敗した。メッセージは action.failed のイベントに出る。

    実行側 (ActionExecutor) は、失敗しても次のアクションへ進む。
    """


class BaseAction(abc.ABC):
    """on_reached_actions の各アクションが実装するインターフェース"""

    def __init__(
        self,
        config: ActionConfig,
        node: rclpy.node.Node,
        endpoints: EndpointCache,
        map_loader: Optional[MapLoader] = None,
        costmap_switcher: Optional[CostmapModeSwitcher] = None,
        speed_limiter: Optional[SpeedLimitRequester] = None,
        reseed_support: Optional[ReseedSupport] = None,
    ):
        self._config = config
        self._node = node
        self._endpoints = endpoints
        self._map_loader = map_loader
        self._costmap_switcher = costmap_switcher
        self._speed_limiter = speed_limiter
        self._reseed_support = reseed_support

    @abc.abstractmethod
    def execute(self) -> None:
        """アクションを実行する。同期的に完了すること。失敗したら ActionFailed を投げる。"""
        ...

    def _call_service(
        self,
        srv_type: Any,
        name: str,
        request: Any,
        timeout_sec: float = 5.0,
    ) -> Any:
        """サービスを呼ぶ。応答が得られなければ ActionFailed を投げる。"""
        response = self._endpoints.call_service(srv_type, name, request, timeout_sec)
        if response is None:
            raise ActionFailed(f"service {name} did not respond")
        return response

    def __repr__(self) -> str:
        return f"{self.__class__.__name__}(type={self._config.type})"
