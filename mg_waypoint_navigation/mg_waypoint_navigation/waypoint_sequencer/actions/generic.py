"""importlib による汎用サービスコール / トピックパブリッシュアクション"""
from __future__ import annotations

import importlib

import rclpy.node

from mg_waypoint_navigation.waypoint import ActionConfig, build_message
from mg_waypoint_navigation.waypoint_sequencer.actions.base import (
    ActionFailed,
    BaseAction,
    EndpointCache,
)


class GenericServiceAction(BaseAction):
    """YAML で指定したサービスを呼び出す。

    応答に success があって false なら失敗 (ActionFailed) とする。走行は止まらず、イベント action.failed に残る。"""

    def __init__(
        self,
        config: ActionConfig,
        node: rclpy.node.Node,
        endpoints: EndpointCache,
    ):
        super().__init__(config, node, endpoints)
        module = importlib.import_module(config.srv_module)
        self._srv_type = getattr(module, config.srv_class)

    def execute(self) -> None:
        request = build_message(self._srv_type.Request, self._config.request)
        response = self._call_service(self._srv_type, self._config.service, request)
        if getattr(response, "success", True) is False:
            raise ActionFailed(
                f"service {self._config.service} returned success=false: "
                f"{getattr(response, 'message', '')}")


class GenericPublishAction(BaseAction):
    """YAML で指定したトピックにメッセージを1回パブリッシュする"""

    def __init__(
        self,
        config: ActionConfig,
        node: rclpy.node.Node,
        endpoints: EndpointCache,
    ):
        super().__init__(config, node, endpoints)
        module = importlib.import_module(config.msg_module)
        self._msg_type = getattr(module, config.msg_class)

    def execute(self) -> None:
        publisher = self._endpoints.get_publisher(
            self._msg_type, self._config.topic)
        publisher.publish(build_message(self._msg_type, self._config.data))
        self._node.get_logger().debug(
            f"Published to {self._config.topic}: {self._config.data}"
        )
