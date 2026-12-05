"""組み込みアクション: load_map, amcl_reset, amcl_reseed, wait, wait_trigger, set_navigation_mode, set_speed_limit"""
from __future__ import annotations

import time
from typing import Optional

from geometry_msgs.msg import PoseWithCovarianceStamped
from localization_supervisor_msgs.srv import ReseedEstimator
from mg_utils.event_log import EventLog
from std_srvs.srv import Empty, SetBool

from mg_waypoint_navigation.waypoint_sequencer.actions.base import (
    ActionFailed,
    BaseAction,
)


class LoadMapAction(BaseAction):
    """測位マップ / 計画マップを map_server にロードする"""

    def execute(self) -> None:
        ok, message = self._map_loader.load(
            self._config.localization, self._config.planning)
        if not ok:
            raise ActionFailed(f"load_map: {message}")


class AmclResetAction(BaseAction):
    """AMCL のパーティクルフィルタをリセットする"""

    def execute(self) -> None:
        self._call_service(
            Empty, "/reinitialize_global_localization", Empty.Request())


# 撒き直しが使う窓口 (自己位置監視、ゲートの調停のウェイポイントの窓口、GNSS ブリッジ、AMCL)
RESEED_SERVICE = "/localization_supervisor_node/reseed_estimator"
AMCL_GATE_SERVICE = "/amcl_gate_arbiter/waypoint/change_publish_state"
GNSS_PRIMARY_SERVICE = "/slam_gnss_nav_bridge/set_gnss_primary"
NOMOTION_SERVICE = "/request_nomotion_update"
INITIALPOSE_TOPIC = "/initialpose"
# 自己位置監視の窓口を待つ時間 [s] (無ければ、自己位置監視がない構成として /initialpose に送る)
RESEED_SERVICE_WAIT_SEC = 1.0
# GNSS ブリッジの出力がこの時間届いていなければ、オドメトリだけで走ってきたとして知らせる [s]
GNSS_RECENT_SEC = 10.0
# 止まったままで AMCL を更新させる間隔 [s]
NOMOTION_INTERVAL_SEC = 0.2


class AmclReseedAction(BaseAction):
    """地図と合わない区間・地図のない区間の出口で、今の推定姿勢の周りに AMCL を撒き直して戻す。

    UI の位置指定と同じ立場で、照合を待たずに戻す。与える姿勢 (融合の結果) の誤差を std_xy_m・std_yaw_rad で表す。
    1. 自己位置監視に撒き直しを求める (AMCL を止めている間なので予約になる)。自己位置監視がない構成では、
       map→base_footprint の姿勢を、広さを共分散にして /initialpose に送る
    2. AMCL を戻す (ゲートの調停のウェイポイントの窓口)。自己位置監視は、照合の代わりに撒き直して開ける
    3. GNSS ブリッジの「GNSS を主に使う」状態を戻す
    4. nomotion_updates が正なら、止まったままで AMCL を更新させる (出口で止まっていても収束させる)
    直前に GNSS が届いていなければ、イベント action.reseed_without_gnss を出す (広さは変えない)。
    """

    def execute(self) -> None:
        config = self._config
        since = self._reseed_support.seconds_since_gnss() if self._reseed_support is not None else None
        if since is None or since > GNSS_RECENT_SEC:
            EventLog(self._node.get_logger()).warn(
                'action.reseed_without_gnss', since_sec='none' if since is None else round(since, 1))
        if not self._request_reseed(config.std_xy_m, config.std_yaw_rad):
            self._publish_initialpose(config.std_xy_m, config.std_yaw_rad)
        response = self._call_service(SetBool, AMCL_GATE_SERVICE, SetBool.Request(data=True))
        if not response.success:
            raise ActionFailed(f"amcl_reseed: amcl_on failed: {response.message}")
        gnss = self._endpoints.call_service(
            SetBool, GNSS_PRIMARY_SERVICE, SetBool.Request(data=False), timeout_sec=1.0)
        if gnss is None:
            self._node.get_logger().warning(f"amcl_reseed: {GNSS_PRIMARY_SERVICE} did not respond")
        for i in range(config.nomotion_updates):
            if i:
                time.sleep(NOMOTION_INTERVAL_SEC)
            self._call_service(Empty, NOMOTION_SERVICE, Empty.Request())

    def _request_reseed(self, std_xy: float, std_yaw: float) -> bool:
        """自己位置監視に撒き直しを求める。窓口がない・AMCL 検証ゲートがないなら False。"""
        client = self._endpoints.get_client(ReseedEstimator, RESEED_SERVICE)
        if not client.wait_for_service(timeout_sec=RESEED_SERVICE_WAIT_SEC):
            return False
        request = ReseedEstimator.Request(std_xy_m=float(std_xy), std_yaw_rad=float(std_yaw), requester="waypoint")
        response = self._call_service(ReseedEstimator, RESEED_SERVICE, request)
        if not response.success:
            self._node.get_logger().warning(f"amcl_reseed: supervisor refused: {response.message}")
        return bool(response.success)

    def _publish_initialpose(self, std_xy: float, std_yaw: float) -> None:
        pose: Optional[tuple] = self._reseed_support.map_pose() if self._reseed_support is not None else None
        if pose is None:
            raise ActionFailed("amcl_reseed: no map->base_footprint transform to reseed around")
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = pose[2], pose[3]
        msg.pose.covariance[0] = msg.pose.covariance[7] = float(std_xy) ** 2
        msg.pose.covariance[35] = float(std_yaw) ** 2
        self._endpoints.get_publisher(PoseWithCovarianceStamped, INITIALPOSE_TOPIC).publish(msg)


class WaitAction(BaseAction):
    """countdown_ms ミリ秒待機する"""

    def execute(self) -> None:
        ms = self._config.countdown_ms
        if ms > 0:
            self._node.get_logger().info(f"WaitAction: waiting {ms} ms")
            time.sleep(ms / 1000.0)


class WaitTriggerAction(BaseAction):
    """外部トリガー（start()）待ちに移行するアクション。execute() 自体は何もしない。
    FSM が on_reached_actions に wait_trigger を検出した時点で IDLE へ遷移し、
    次の start() 呼び出しまで待機する。"""

    def execute(self) -> None:
        pass


class SetNavigationModeAction(BaseAction):
    """ナビゲーションモード（normal / queue_wait / keep_moving）を切り替え、
    必要なNav2パラメータ（global_costmapの障害物レイヤー等）を動的に変更する。"""

    def execute(self) -> None:
        mode = self._config.mode
        # queue_waitの場合はグローバルコストマップの動的障害物を無視してパスを引かせる。
        # keep_movingは障害物を迂回する経路を引くので、normalと同じく有効にする
        enabled = (mode != "queue_wait")

        ok, _ = self._costmap_switcher.set_global_obstacle_layers(enabled)
        if ok:
            self._node.get_logger().info(
                f"Set navigation mode to '{mode}' "
                f"(global obstacles enabled: {enabled})")
        else:
            raise ActionFailed(f"failed to set navigation mode to '{mode}'")


class SetSpeedLimitAction(BaseAction):
    """速度の上限 (speed_mps。0 は上限なし) を変える。次に変えるまで保つ。"""

    def execute(self) -> None:
        try:
            self._speed_limiter.set(self._config.speed_mps, "action")
        except ValueError as e:
            raise ActionFailed(f"set_speed_limit: {e}") from e
