#!/usr/bin/env python3
import copy
import os
from typing import List

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from ament_index_python.packages import get_package_share_directory

from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import DiagnosticStatusWrapper, DiagnosticTask, Updater
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA, Int16
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from mg_msgs.msg import ActivityLamp, ActivityLampTable
from mg_msgs.msg import NavigationActivity, PauseRequest, SequencerStatus
from mg_msgs.msg import WaypointInfo
from mg_msgs.msg import WaypointList as WaypointListMsg
from mg_msgs.srv import AmclReseed, LoadMaps, SendGoal, SetNavigationMode, SetSpeedLimit, StartSequence, TriggerSequence

from mg_utils.event_log import EventLog
from mg_waypoint_navigation.map_check import check_waypoint_maps
from mg_waypoint_navigation.waypoint import ActionConfig, WaypointList, WaypointsLoader
from mg_waypoint_navigation.waypoint_sequencer.activity import (
    ActivityDebouncer,
    ActivityInputs,
    ActivitySettings,
    compose_activity,
)
from mg_waypoint_navigation.waypoint_sequencer.activity import PRIORITY as ACTIVITY_CODES
from mg_waypoint_navigation.waypoint_sequencer.activity_lamps import load_lamp_table
from mg_waypoint_navigation.waypoint_sequencer.activity_sources import ActivitySources
from mg_waypoint_navigation.waypoint_sequencer.distance_meter import DistanceMeter
from mg_waypoint_navigation.waypoint_sequencer.fsm import WaypointSequencerFSM
from mg_waypoint_navigation.waypoint_sequencer.health import progress_health, waypoints_health
from mg_waypoint_navigation.waypoint_sequencer.states import SequencerState

_LEVELS = {
    'ok': DiagnosticStatus.OK,
    'warn': DiagnosticStatus.WARN,
    'error': DiagnosticStatus.ERROR,
}


class ProgressTask(DiagnosticTask):
    """診断 `progress`: 走行中に位置が進んでいるか。"""

    def __init__(self, node: 'WaypointSequencerNode') -> None:
        super().__init__('progress')
        self._node = node

    def run(self, stat: DiagnosticStatusWrapper) -> DiagnosticStatusWrapper:
        level, message, values = progress_health(
            self._node.fsm.navigation_progress(), self._node.stall_warn_sec)
        stat.summary(_LEVELS[level], message)
        for key, value in values.items():
            stat.add(key, value)
        return stat


class WaypointsTask(DiagnosticTask):
    """診断 `waypoints`: ウェイポイントを読み込めたか、load_map の地図を読めるか。"""

    def __init__(self, node: 'WaypointSequencerNode') -> None:
        super().__init__('waypoints')
        self._node = node

    def run(self, stat: DiagnosticStatusWrapper) -> DiagnosticStatusWrapper:
        level, message, values = waypoints_health(
            self._node.waypoints_load_error, self._node.waypoint_map_errors)
        stat.summary(_LEVELS[level], message)
        for key, value in values.items():
            stat.add(key, value)
        return stat


class WaypointSequencerNode(Node):
    def __init__(self):
        super().__init__("waypoint_sequencer_node")

        self._declare_parameters()
        self._waypoints_load_error = ""
        self._waypoint_map_errors: List[str] = []
        self._distance_meter = DistanceMeter()

        self._fsm = WaypointSequencerFSM(
            self, trigger_accepts_unstarted_idle=self._trigger_accepts_unstarted_idle)

        self._init_ros_communications()
        self._load_waypoints()

    # ------------------------------------------------------------------
    # パラメータ
    # ------------------------------------------------------------------

    def _declare_parameters(self):
        self.declare_parameter("load_path", "")
        self.declare_parameter("publish_waypoint_status", True)
        self.declare_parameter("waypoint_status_freq_hz", 10.0)
        self.declare_parameter("publish_waypoints_list", True)
        # ウェイポイントを読み込むとき、load_map の地図があるかを調べるか
        self._check_waypoint_maps: bool = self.declare_parameter(
            "check_waypoint_maps", True).value

        self._load_path: str = self.get_parameter("load_path").value
        self._publish_status: bool = self.get_parameter(
            "publish_waypoint_status").value
        self._status_freq: float = self.get_parameter(
            "waypoint_status_freq_hz").value
        if self._status_freq <= 0.0:
            self.get_logger().warn(
                f"waypoint_status_freq_hz={self._status_freq} is invalid. Using default 10.0 Hz."
            )
            self._status_freq = 10.0
        self._publish_list: bool = self.get_parameter(
            "publish_waypoints_list").value
        # 走行中に位置が進まない時間がこれを超えたら、/diagnostics に WARN を出す [s]
        self._stall_warn_sec: float = self.declare_parameter(
            "stall_warn_sec", 30.0).value
        # 走行距離の積算に使うオドメトリ。空にすると購読も積算もしない
        self._odom_topic: str = self.declare_parameter("odom_topic", "/odom").value
        # 走行の「いまの活動」(~/activity) を配信するか。false なら購読もしない
        self._publish_activity: bool = self.declare_parameter(
            "publish_activity", True).value
        self._activity_freq: float = self.declare_parameter(
            "activity_freq_hz", 2.0).value
        if self._activity_freq <= 0.0:
            self.get_logger().warn(
                f"activity_freq_hz={self._activity_freq} is invalid. Using default 2.0 Hz."
            )
            self._activity_freq = 2.0
        # ~/trigger (物理ボタンなど) で走行を始めるときのカウントダウン [ms]
        self._trigger_countdown_ms: int = self.declare_parameter(
            "trigger_countdown_ms", 1000).value
        # ~/trigger を、wait_trigger 待ちでない IDLE (未開始・停止後) でも受け付けるか
        self._trigger_accepts_unstarted_idle: bool = self.declare_parameter(
            "trigger_accepts_unstarted_idle", True).value
        # 空にすると、その入力は使わない
        self._activity_collision_topic: str = self.declare_parameter(
            "activity_collision_state_topic", "/collision_monitor_state").value
        self._activity_bt_log_topic: str = self.declare_parameter(
            "activity_bt_log_topic", "/behavior_tree_log").value
        self._activity_nav_status_topic: str = self.declare_parameter(
            "activity_nav_status_topic", "/navigate_to_pose/_action/status").value
        self._activity_path_check_topic: str = self.declare_parameter(
            "activity_path_check_topic", "/navigation/path_candidate_check").value
        self._activity_localization_topic: str = self.declare_parameter(
            "activity_localization_status_topic", "/localization/status").value
        # 自己位置監視の状態がこれより古ければ「届いていない」とする [s]
        self._activity_localization_timeout_sec: float = self.declare_parameter(
            "activity_localization_timeout_sec", 3.0).value
        # 新しい活動がこの秒数続いたときだけ採る。0 なら全ての変化を出す [s]
        self._activity_min_duration_sec: float = self.declare_parameter(
            "activity_min_duration_sec", 1.0).value
        # 活動の code ごとの状態ランプの意味の表。空ならパッケージの config/activity_lamps.yaml
        self._activity_lamps_file: str = self.declare_parameter(
            "activity_lamps_file", "").value or os.path.join(
                get_package_share_directory("mg_waypoint_navigation"), "config",
                "activity_lamps.yaml")
        # 一時停止の要求元のうち、自己位置監視とセンサの見張りのもの (送る側の requester_id と合わせる)
        self._activity_settings = ActivitySettings(
            stall_warn_sec=self._stall_warn_sec,
            localization_requesters=frozenset(self.declare_parameter(
                "activity_localization_requesters", ["localization"]).value),
            watchdog_requesters=frozenset(self.declare_parameter(
                "activity_watchdog_requesters", ["driver_watchdog"]).value),
            # リカバリーの段階が変わるたびに活動の変化 (履歴とイベント) にするか。false なら code の変化だけ
            recovery_step_changes=self.declare_parameter(
                "activity_recovery_step_changes", True).value,
        )

    # ------------------------------------------------------------------
    # ROS 通信初期化
    # ------------------------------------------------------------------

    def _init_ros_communications(self):
        latched_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._start_srv = self.create_service(
            StartSequence, "~/start", self._on_start_srv
        )
        self._trigger_srv = self.create_service(
            TriggerSequence, "~/trigger", self._on_trigger_srv)
        self._stop_srv = self.create_service(
            Trigger, "~/stop", self._on_stop_srv)
        self._reload_srv = self.create_service(
            Trigger, "~/reload_waypoints", self._on_reload_waypoints_srv
        )
        self._reset_distance_srv = self.create_service(
            Trigger, "~/reset_distance", self._on_reset_distance_srv
        )
        self._navigate_to_pose_srv = self.create_service(
            SendGoal, "~/navigate_to_pose", self._on_navigate_to_pose_srv
        )
        # 地図の読み込みは最長 20 秒ほど待つので、他のサービスを止めないよう別のグループで受ける
        self._load_map_srv = self.create_service(
            LoadMaps, "~/load_map", self._on_load_map_srv,
            callback_group=ReentrantCallbackGroup()
        )

        # Web UI などから、ウェイポイントのアクションと同じ切り替えをする (途中から走り直すときの合わせ込み)
        self._set_navigation_mode_srv = self.create_service(
            SetNavigationMode, "~/set_navigation_mode", self._on_set_navigation_mode_srv,
            callback_group=ReentrantCallbackGroup()
        )
        self._set_speed_limit_srv = self.create_service(
            SetSpeedLimit, "~/set_speed_limit", self._on_set_speed_limit_srv
        )
        # 撒き直しは他のノードのサービスの応答を待つので、他のサービスを止めないよう別のグループで受ける
        self._amcl_reseed_srv = self.create_service(
            AmclReseed, "~/amcl_reseed", self._on_amcl_reseed_srv,
            callback_group=ReentrantCallbackGroup()
        )

        self._set_index_sub = self.create_subscription(
            Int16, "~/set_next_waypoint_index", self._on_set_index, 1
        )
        self._pause_request_sub = self.create_subscription(
            PauseRequest, "~/pause_request", self._on_pause_request, 10
        )

        if self._odom_topic:
            # 開始・停止などのサービスと実行順を競わないよう、専用のグループで受ける
            self._odom_sub = self.create_subscription(
                Odometry, self._odom_topic, self._on_odom, qos_profile_sensor_data,
                callback_group=MutuallyExclusiveCallbackGroup()
            )

        if self._publish_status:
            self._status_pub = self.create_publisher(
                SequencerStatus, "~/status", 10
            )
            self._status_timer = self.create_timer(
                1.0 / self._status_freq, self._publish_status_cb
            )

        if self._publish_activity:
            # 表示用の要約が他のコールバックを止めないよう、専用のグループで動かす
            activity_group = MutuallyExclusiveCallbackGroup()
            self._activity_sources = ActivitySources(
                self, activity_group,
                self._activity_collision_topic, self._activity_bt_log_topic,
                self._activity_nav_status_topic, self._activity_path_check_topic,
                self._activity_localization_topic, self._activity_localization_timeout_sec)
            self._activity_debouncer = ActivityDebouncer(self._activity_min_duration_sec)
            # 表が活動の code と食い違うときは、ランプが嘘をつかないよう起動で落とす
            self._activity_lamps = load_lamp_table(self._activity_lamps_file, ACTIVITY_CODES)
            self._activity_lamps_pub = self.create_publisher(
                ActivityLampTable, "~/activity_lamps", latched_qos)
            self._activity_lamps_pub.publish(ActivityLampTable(lamps=[
                ActivityLamp(code=code, response=m.response, motion=m.motion,
                             description=m.description)
                for code, m in self._activity_lamps.items()]))
            self._activity_pub = self.create_publisher(
                NavigationActivity, "~/activity", latched_qos)
            self._activity_timer = self.create_timer(
                1.0 / self._activity_freq, self._publish_activity_cb,
                callback_group=activity_group)

        if self._publish_list:
            self._waypoints_list_pub = self.create_publisher(
                WaypointListMsg, "~/waypoints", latched_qos
            )

        self._markers_pub = self.create_publisher(
            MarkerArray, "~/waypoints_markers", latched_qos
        )

        self._events = EventLog(self.get_logger())
        self._updater = Updater(self)
        self._updater.setHardwareID("waypoint_sequencer")
        self._updater.add(ProgressTask(self))
        self._updater.add(WaypointsTask(self))
        self._events.info("node.started", name="waypoint_sequencer_node")

    @property
    def fsm(self) -> WaypointSequencerFSM:
        return self._fsm

    @property
    def stall_warn_sec(self) -> float:
        return self._stall_warn_sec

    @property
    def waypoints_load_error(self) -> str:
        return self._waypoints_load_error

    @property
    def waypoint_map_errors(self) -> List[str]:
        return self._waypoint_map_errors

    # ------------------------------------------------------------------
    # ウェイポイントロード
    # ------------------------------------------------------------------

    def _load_waypoints(self):
        if not self._load_path:
            self.get_logger().warn("load_path not set. No waypoints loaded.")
            return

        try:
            loader = WaypointsLoader(self._load_path)
            waypoints = loader.load()
        except Exception as e:
            self._waypoints_load_error = str(e)
            self.get_logger().error(f"Failed to load waypoints: {e}")
            return

        self._fsm.load_waypoints(waypoints)
        self.get_logger().info(
            f"Loaded {waypoints.get_size()} waypoints from {self._load_path}"
        )
        self._report_waypoint_problems(waypoints)

        if self._publish_list:
            self._publish_waypoints_list(waypoints)
        self._publish_markers(waypoints)

    def _report_waypoint_problems(self, waypoints: WaypointList):
        """採用したウェイポイントの、走行を止めない問題をログと診断に出す。"""
        for warning in waypoints.warnings:
            self.get_logger().warn(warning)
        self._waypoints_load_error = ""
        self._waypoint_map_errors = (
            check_waypoint_maps(waypoints) if self._check_waypoint_maps else [])
        for error in self._waypoint_map_errors:
            self.get_logger().error(error)

    # ------------------------------------------------------------------
    # サービスコールバック
    # ------------------------------------------------------------------

    def _on_start_srv(
        self, request: StartSequence.Request, response: StartSequence.Response
    ):
        result = self._fsm.start(request.countdown_ms)
        response.success = result.success
        response.message = result.message
        return response

    def _on_trigger_srv(
        self, request: TriggerSequence.Request, response: TriggerSequence.Response
    ):
        result = self._fsm.trigger(request.requester_id, self._trigger_countdown_ms)
        response.success = result.success
        response.message = result.message
        return response

    def _on_stop_srv(self, request: Trigger.Request, response: Trigger.Response):
        result = self._fsm.stop()
        response.success = result.success
        response.message = result.message
        return response

    def _on_reset_distance_srv(self, request: Trigger.Request, response: Trigger.Response):
        before = self._distance_meter.reset()
        self._events.info(
            "sequencer.distance_reset", before=round(before, 1), index=self._fsm.current_index)
        response.success = True
        response.message = "OK"
        return response

    def _on_reload_waypoints_srv(self, request: Trigger.Request, response: Trigger.Response):
        if not self._load_path:
            response.success = False
            response.message = "load_path is not set"
            return response
        try:
            loader = WaypointsLoader(self._load_path)
            waypoints = loader.load()
        except Exception as e:
            response.success = False
            response.message = f"Failed to load waypoints: {e}"
            return response
        result = self._fsm.reload_waypoints(waypoints)
        response.success = result.success
        response.message = result.message
        if result.success:
            self._report_waypoint_problems(waypoints)
            if self._waypoint_map_errors:
                response.message += (
                    f" ({len(self._waypoint_map_errors)} invalid maps in load_map)")
            if self._publish_list:
                self._publish_waypoints_list(waypoints)
            self._publish_markers(waypoints)
        return response

    # ------------------------------------------------------------------
    # トピックコールバック
    # ------------------------------------------------------------------

    def _on_navigate_to_pose_srv(self, request: SendGoal.Request, response: SendGoal.Response):
        result = self._fsm.navigate_to_pose(request.pose, request.navigation_mode)
        response.success = result.success
        response.message = result.message
        return response

    def _on_load_map_srv(self, request: LoadMaps.Request, response: LoadMaps.Response):
        response.success, response.message = self._fsm.map_loader.load(
            request.localization, request.planning)
        return response

    def _on_set_navigation_mode_srv(
            self, request: SetNavigationMode.Request, response: SetNavigationMode.Response):
        result = self._fsm.set_navigation_mode(request.mode)
        response.success = result.success
        response.message = result.message
        return response

    def _on_set_speed_limit_srv(self, request: SetSpeedLimit.Request, response: SetSpeedLimit.Response):
        try:
            limit = self._fsm.speed_limiter.set(request.speed_mps, "service")
        except ValueError as e:
            response.success, response.message = False, str(e)
            return response
        response.success = True
        response.message = f"speed limit: {limit:.2f} m/s" if limit > 0.0 else "speed limit: none"
        return response

    def _on_amcl_reseed_srv(self, request: AmclReseed.Request, response: AmclReseed.Response):
        config = ActionConfig(
            type="amcl_reseed", std_xy_m=request.std_xy_m, std_yaw_rad=request.std_yaw_rad,
            nomotion_updates=request.nomotion_updates)
        response.success, response.message = self._fsm.run_action_now(config)
        return response

    def _on_set_index(self, msg: Int16):
        ok = self._fsm.set_next_index(int(msg.data))
        if not ok:
            self.get_logger().warn(
                f"Cannot set index to {msg.data} in state {self._fsm.state.value}"
            )

    def _on_odom(self, msg: Odometry):
        position = msg.pose.pose.position
        self._distance_meter.update(
            position.x, position.y,
            counting=self._fsm.state in (SequencerState.NAVIGATING, SequencerState.ON_ARRIVING))

    def _on_pause_request(self, msg: PauseRequest):
        self._fsm.pause_request(
            requester_id=msg.requester_id,
            active=msg.active,
        )

    # ------------------------------------------------------------------
    # パブリッシュ
    # ------------------------------------------------------------------

    def _publish_status_cb(self):
        msg = SequencerStatus()
        now = self.get_clock().now().to_msg()
        msg.stamp = now
        msg.state = self._fsm.state.value
        msg.current_index = self._fsm.current_index
        msg.total_waypoints = self._fsm.total_waypoints
        msg.countdown_ms_remaining = self._fsm.countdown_ms_remaining
        msg.is_paused = self._fsm.state == SequencerState.SUSPENDED
        msg.pause_requesters = self._fsm.pause_requesters
        msg.distance_remaining = self._fsm.distance_remaining
        msg.distance_traveled = self._distance_meter.distance
        msg.current_action = self._fsm.current_action
        msg.waiting_trigger = self._fsm.waiting_trigger
        msg.trigger_acceptable = self._fsm.trigger_acceptable
        self._status_pub.publish(msg)

    def _publish_activity_cb(self):
        fsm = self._fsm
        state = fsm.state
        now_sec = self.get_clock().now().nanoseconds / 1e9
        sources = self._activity_sources
        external_goal_active = sources.external_goal_active(fsm.has_live_nav_goal, now_sec)
        driving = (state == SequencerState.NAVIGATING or fsm.manual_goal_active
                   or external_goal_active)
        if not driving:
            sources.clear_navigation_state()
        sources.set_goal((fsm.current_index, fsm.manual_goal_active, external_goal_active))
        progress = fsm.navigation_progress()
        inputs = ActivityInputs(
            state=state,
            current_index=fsm.current_index,
            total_waypoints=fsm.total_waypoints,
            countdown_ms_remaining=fsm.countdown_ms_remaining,
            pause_requesters=tuple(fsm.pause_requesters),
            distance_remaining=fsm.distance_remaining,
            current_action=fsm.current_action,
            waiting_trigger=fsm.waiting_trigger,
            manual_goal_active=fsm.manual_goal_active,
            external_goal_active=external_goal_active,
            collision=sources.collision,
            running_recovery_nodes=sources.recovery_nodes,
            recovery_progress=sources.recovery_progress,
            path_blocked=sources.path_blocked,
            navigation_mode=fsm.driving_navigation_mode,
            stalled_sec=0.0 if progress is None else progress.stalled_sec,
            rejected_detour=sources.rejected_detour,
            trigger_acceptable=fsm.trigger_acceptable,
            localization=sources.localization(now_sec),
            localization_expected=sources.localization_expected,
        )
        activity, elapsed_sec, change = self._activity_debouncer.update(
            compose_activity(inputs, self._activity_settings), now_sec)
        lamp = self._activity_lamps[activity.code]
        if change is not None:
            changed = change.activity
            self._events.info(
                'sequencer.activity_changed', from_=change.from_code, to=changed.code,
                text=changed.text, detail=changed.detail or None,
                lamp_response=lamp.response, lamp_motion=lamp.motion,
                index=changed.index if changed.index >= 0 else None,
                total=changed.total if changed.total > 0 else None,
                navigation_mode=changed.navigation_mode or None,
                from_sec=round(change.from_sec, 1), since_sec=round(change.since_sec, 1))

        msg = NavigationActivity()
        msg.stamp = self.get_clock().now().to_msg()
        msg.code = activity.code
        msg.text = activity.text
        msg.detail = activity.detail
        msg.elapsed_sec = elapsed_sec
        msg.index = activity.index
        msg.total = activity.total
        msg.remaining = activity.remaining
        msg.navigation_mode = activity.navigation_mode
        msg.lamp_response = lamp.response
        msg.lamp_motion = lamp.motion
        self._activity_pub.publish(msg)

    def _publish_waypoints_list(self, waypoints: WaypointList):
        msg = WaypointListMsg()
        msg.loaded_time = self.get_clock().now().to_msg()
        for wp in waypoints.get_all():
            info = WaypointInfo()
            info.index = wp.index
            info.pose = wp.pose
            info.reach_tolerance = wp.navigation.reach_tolerance
            info.is_through_point = wp.navigation.is_through_point
            info.through_tolerance = wp.navigation.through_tolerance
            info.on_reached_action_types = [
                a.type for a in wp.on_reached_actions
            ]
            msg.waypoints.append(info)
        self._waypoints_list_pub.publish(msg)

    def _publish_markers(self, waypoints: WaypointList):
        marker_array = MarkerArray()
        for wp in waypoints.get_all():
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "waypoints"
            marker.id = wp.index
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose = copy.deepcopy(wp.pose.pose)
            marker.pose.position.z = 1.0
            marker.scale.x = 0.5
            marker.scale.y = 0.25
            marker.scale.z = 0.25
            if wp.navigation.is_through_point:
                marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            else:
                marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            marker_array.markers.append(marker)

            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.header.stamp = self.get_clock().now().to_msg()
            text_marker.ns = "waypoints_text"
            text_marker.id = wp.index
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose = copy.deepcopy(wp.pose.pose)
            text_marker.pose.position.z = 1.5
            text_marker.scale.z = 0.4
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text_marker.text = str(wp.index)
            marker_array.markers.append(text_marker)

        self._markers_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointSequencerNode()
    # アクションスレッドのサービス応答や Nav2 の応答を、他のコールバック実行中にも処理できるようにする
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
