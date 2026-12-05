"""ウェイポイントシーケンサーの有限状態機械"""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Callable, List, Optional, Set, Tuple

import rclpy.node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from mg_utils.event_log import EventLog
from mg_waypoint_navigation.waypoint import (
    NAVIGATION_MODES,
    ActionConfig,
    NavigationConfig,
    Waypoint,
    WaypointList,
)
from mg_waypoint_navigation.waypoint_sequencer.action_executor import ActionExecutor
from mg_waypoint_navigation.waypoint_sequencer.navigator import (
    DEFAULT_BT_MODE,
    NavigationResult,
    WaypointNavigator,
)
from mg_waypoint_navigation.waypoint_sequencer.progress_monitor import ProgressStatus
from mg_waypoint_navigation.waypoint_sequencer.speed_limit import SpeedLimitRequester
from mg_waypoint_navigation.waypoint_sequencer.states import (
    ALLOWED_TRANSITIONS,
    CommandResult,
    SequencerState,
)


# 手動ゴールの BT。ウェイポイントの navigation_mode に、Nav2 既定の BT を加えたもの
MANUAL_GOAL_MODES = NAVIGATION_MODES + (DEFAULT_BT_MODE,)

# 走行中ではない状態 (ここから IDLE に戻っても、走行の終了とはしない)
_INACTIVE_STATES = frozenset({
    SequencerState.IDLE,
    SequencerState.GOAL_REACHED,
    SequencerState.ERROR,
})

# 手動ゴールを受け付けるシーケンスの状態 (走行中・停止待ちなどは拒否する)
MANUAL_GOAL_STATES = frozenset({
    SequencerState.IDLE,
    SequencerState.GOAL_REACHED,
    SequencerState.ERROR,
})

# 走行モードを手動で変えられるシーケンスの状態 (Nav2 のゴールがないときに限る)
MODE_CHANGE_STATES = MANUAL_GOAL_STATES | {SequencerState.SUSPENDED}


class CountdownTimer:
    """指定時間後にコールバックを呼ぶ一発タイマー。

    コールバックには開始時の世代番号を渡す。start()/cancel() のたびに世代が進むので、
    受け側で generation と比較すれば、発火済みで処理待ちだった古いタイマーを無視できる。
    """

    def __init__(self, on_done: Callable[[int], None]):
        self._on_done = on_done
        self._timer: Optional[threading.Timer] = None
        self._duration_ms: int = 0
        self._start: float = 0.0
        self._generation: int = 0

    @property
    def generation(self) -> int:
        return self._generation

    def start(self, duration_ms: int) -> None:
        self.cancel()
        self._duration_ms = max(0, duration_ms)
        self._start = time.monotonic()
        self._timer = threading.Timer(
            self._duration_ms / 1000.0, self._on_done, args=(self._generation,))
        self._timer.daemon = True
        self._timer.start()

    def cancel(self) -> None:
        self._generation += 1
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None

    @property
    def remaining_ms(self) -> int:
        if self._timer is None:
            return 0
        elapsed_ms = (time.monotonic() - self._start) * 1000
        return max(0, int(self._duration_ms - elapsed_ms))


class PauseSlotManager:
    """Named Pause Slot を管理する。"""

    def __init__(self):
        self._slots: Set[str] = set()

    @property
    def is_active(self) -> bool:
        return bool(self._slots)

    @property
    def requesters(self) -> List[str]:
        return sorted(self._slots)

    def add(self, requester_id: str) -> None:
        self._slots.add(requester_id)

    def remove(self, requester_id: str) -> None:
        self._slots.discard(requester_id)

    def clear_all(self) -> None:
        self._slots.clear()


class WaypointSequencerFSM:
    """
    SequencerState の遷移と副作用を管理するFSM。

    - 各遷移中状態(ON_STARTING/ON_ARRIVING)への入場は専用エントリー関数経由のみ。
    - 処理完了後は内部コールバックで次の安定状態へ移行する。
    - 外部から _transition() を呼ばない。
    - IDLE は「未開始」と「途中ウェイポイントのトリガー待ち」を兼ねる（_current_index で区別）。
    - 通過点を通過 (PASSED) した後は Nav2 のゴールが走り続けている。すぐ次のウェイポイントへ
      向かう場合はそのゴールを上書きし、それ以外 (アクション実行・終了・トリガー待ち・一時停止)
      では navigator.cancel() で止める。
    - pause は一時停止であり、全スロット解除で中断した箇所から自動再開する。
      ON_ARRIVING 中の pause はアクション完了を待ち、次ウェイポイントへ進む手前で SUSPENDED になる。
    """

    def __init__(self, node: rclpy.node.Node,
                 trigger_accepts_unstarted_idle: bool = True):
        self._node = node
        # trigger() を、wait_trigger 待ちでない IDLE (未開始・停止後) でも受け付けるか
        self._trigger_accepts_unstarted_idle = trigger_accepts_unstarted_idle
        self._events = EventLog(node.get_logger())
        self._navigator = WaypointNavigator(node)
        self._executor = ActionExecutor(node)

        self._state = SequencerState.IDLE
        self._lock = threading.RLock()

        self._waypoints: WaypointList = WaypointList()
        self._current_index: int = 0

        self._stop_pending: bool = False
        self._pre_suspend_state: SequencerState = SequencerState.IDLE
        self._saved_countdown_ms: int = 0
        self._navigation_mode: str = "normal"
        self._navigation_mode_pub = node.create_publisher(
            String, "~/navigation_mode",
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self._publish_navigation_mode()
        # UI などから送った手動ゴールが実行中か (ウェイポイントの走行とは独立に扱う)
        self._manual_goal_active: bool = False
        # wait_trigger で IDLE に止まっているか (未開始の IDLE と区別する)
        self._waiting_trigger: bool = False

        self._countdown_timer = CountdownTimer(self._on_starting_done)
        self._pause_manager = PauseSlotManager()

    # ------------------------------------------------------------------
    # 状態参照
    # ------------------------------------------------------------------

    @property
    def state(self) -> SequencerState:
        return self._state

    @property
    def current_index(self) -> int:
        return self._current_index

    @property
    def total_waypoints(self) -> int:
        return self._waypoints.get_size()

    @property
    def countdown_ms_remaining(self) -> int:
        if self._state != SequencerState.ON_STARTING:
            return 0
        return self._countdown_timer.remaining_ms

    @property
    def pause_requesters(self) -> List[str]:
        return self._pause_manager.requesters

    @property
    def distance_remaining(self) -> float:
        return self._navigator.distance_remaining

    @property
    def waiting_trigger(self) -> bool:
        return self._waiting_trigger

    @property
    def trigger_acceptable(self) -> bool:
        """いま trigger() を呼べば走行を始めるか (表示用)。

        ~/status の配信が FSM の長い処理で止まらないよう、他の参照と同じくロックを取らない。
        受け付けるかの最終の判定は trigger() がロックの中で行う。
        """
        return self._trigger_rejection() is None

    @property
    def current_action(self) -> str:
        """実行中の到着後アクションの type。実行していなければ空文字。"""
        return self._executor.current_action

    @property
    def manual_goal_active(self) -> bool:
        return self._manual_goal_active

    @property
    def has_live_nav_goal(self) -> bool:
        """シーケンサが送った Nav2 ゴールが、結果が返るまでの間にあるか。"""
        return self._navigator.has_live_goal

    @property
    def driving_navigation_mode(self) -> str:
        """直近に送ったゴール (ウェイポイント・手動) のナビゲーションモード。まだ送っていなければ空。"""
        return self._navigator.navigation_mode

    def navigation_progress(self) -> Optional[ProgressStatus]:
        """Nav2 のゴールを走行中なら、位置が進んでいない時間とリカバリー回数。"""
        return self._navigator.progress_status()

    @property
    def map_loader(self):
        return self._executor.map_loader

    def run_action_now(self, config: ActionConfig) -> Tuple[bool, str]:
        """1 つのアクションを今すぐ実行する (Web UI などからの手動の実行。走行の状態は変えない)。"""
        return self._executor.run_now(config)

    def _publish_navigation_mode(self) -> None:
        """次のゴールで使うナビゲーションモードと BT のファイル名を JSON で配信する。"""
        msg = String()
        msg.data = json.dumps({
            "mode": self._navigation_mode,
            "behavior_tree": os.path.basename(
                self._navigator.behavior_tree_for(self._navigation_mode)),
        })
        self._navigation_mode_pub.publish(msg)

    # ------------------------------------------------------------------
    # ウェイポイント設定
    # ------------------------------------------------------------------

    def load_waypoints(self, waypoints: WaypointList) -> None:
        with self._lock:
            self._waypoints = waypoints
            self._current_index = 0
            self._waiting_trigger = False

    def set_next_index(self, index: int) -> bool:
        """IDLE / SUSPENDED 時のみインデックスを変更できる"""
        with self._lock:
            if self._state not in (SequencerState.IDLE, SequencerState.SUSPENDED):
                return False
            if index < 0 or index >= self._waypoints.get_size():
                return False
            self._current_index = index
            self._waiting_trigger = False
            return True

    def reload_waypoints(self, waypoints: WaypointList) -> CommandResult:
        """IDLE / GOAL_REACHED / ERROR 時のみウェイポイントリストを差し替える"""
        with self._lock:
            allowed = {SequencerState.IDLE,
                       SequencerState.GOAL_REACHED, SequencerState.ERROR}
            if self._state not in allowed:
                return CommandResult(False, f"Cannot reload in state {self._state.value}")
            self._waypoints = waypoints
            self._waiting_trigger = False
            size = waypoints.get_size()
            if size == 0:
                self._current_index = 0
            elif self._current_index >= size:
                self._current_index = size - 1
            return CommandResult(True, f"Reloaded {size} waypoints")

    # ------------------------------------------------------------------
    # 外部コマンド
    # ------------------------------------------------------------------

    def navigate_to_pose(self, pose, navigation_mode: str) -> CommandResult:
        """BT を指定して、シーケンスとは独立に 1 つのゴールを Nav2 に送る (手動ゴール)。

        シーケンスが走行中でないとき (IDLE / GOAL_REACHED / ERROR) で、pause 中でないときだけ受け付ける。
        手動ゴールの実行中は start() を拒否し、stop() でキャンセルする。

        normal / queue_wait / keep_moving は、set_navigation_mode アクションと同じく BT と global_costmap の
        センサ障害物層を切り替える (queue_wait で無効、normal と keep_moving で有効)。default は BT も層も変えない。
        戻すのは normal で送るか Nav2 の再起動で、ゴールの終了時には戻さない。
        """
        with self._lock:
            rejection = self._manual_goal_rejection(navigation_mode)
        if rejection is not None:
            return CommandResult(False, rejection)

        if navigation_mode != DEFAULT_BT_MODE:
            # サービスの応答待ち (最長数秒) の間も stop などを受けられるよう、ロックの外で呼ぶ
            ok, message = self._executor.costmap_switcher.set_global_obstacle_layers(
                navigation_mode != "queue_wait")
            if not ok:
                return CommandResult(False, message)

        with self._lock:
            # 層の切り替えの待ちの間に状態が変わっていたら、ゴールは送らない
            rejection = self._manual_goal_rejection(navigation_mode)
            if rejection is not None:
                return CommandResult(False, rejection)
            waypoint = Waypoint(
                index=-1,
                pose=pose,
                navigation=NavigationConfig(is_through_point=False),
            )
            self._manual_goal_active = True
            self._navigator.send_goal(
                waypoint,
                self._on_manual_goal_result,
                navigation_mode=navigation_mode,
            )
            return CommandResult(True, "OK")

    def set_navigation_mode(self, mode: str) -> CommandResult:
        """シーケンスの走行モードを変える (set_navigation_mode アクションと同じ。Web UI などの手動の操作用)。

        Nav2 のゴールがないとき (IDLE / GOAL_REACHED / ERROR / SUSPENDED。手動ゴールの実行中を除く) だけ受け付け、
        次のゴールから効く。走行中に変えると、走っているゴールの BT と global_costmap の層が食い違うため。
        """
        with self._lock:
            rejection = self._mode_change_rejection(mode)
        if rejection is not None:
            return CommandResult(False, rejection)
        # サービスの応答待ちの間も stop などを受けられるよう、ロックの外で呼ぶ
        ok, message = self._executor.costmap_switcher.set_global_obstacle_layers(mode != "queue_wait")
        if not ok:
            return CommandResult(False, message)
        with self._lock:
            rejection = self._mode_change_rejection(mode)
            if rejection is not None:
                return CommandResult(False, rejection)
            before, self._navigation_mode = self._navigation_mode, mode
            self._publish_navigation_mode()
        self._events.info("sequencer.navigation_mode_changed", mode=mode, before=before, source="service")
        return CommandResult(True, f"navigation mode: {mode}")

    def _mode_change_rejection(self, mode: str) -> Optional[str]:
        """ロック保持中に呼ぶ。走行モードを変えられない理由。変えられるなら None。"""
        if mode not in NAVIGATION_MODES:
            return f"Unknown navigation mode {mode!r}; expected one of {NAVIGATION_MODES}"
        if self._state not in MODE_CHANGE_STATES or self._manual_goal_active or self._navigator.has_live_goal:
            return (f"Cannot change the navigation mode in state {self._state.value} while a goal is running; "
                    "pause or stop first")
        return None

    @property
    def speed_limiter(self) -> SpeedLimitRequester:
        """ウェイポイントで指定する速度の上限 (set_speed_limit アクションと ~/set_speed_limit の共通の経路)。"""
        return self._executor.speed_limiter

    def _manual_goal_rejection(self, navigation_mode: str) -> Optional[str]:
        """ロック保持中に呼ぶ。手動ゴールを受け付けられない理由。受け付けられるなら None。"""
        if navigation_mode not in MANUAL_GOAL_MODES:
            return (f"Unknown navigation_mode {navigation_mode!r}; "
                    f"expected one of {MANUAL_GOAL_MODES}")
        if self._state not in MANUAL_GOAL_STATES:
            return (f"Cannot send a manual goal in state {self._state.value}; "
                    "stop the sequence first")
        if self._pause_manager.is_active:
            return f"Paused by {', '.join(self._pause_manager.requesters)}"
        return None

    def start(self, countdown_ms: int) -> CommandResult:
        with self._lock:
            if self._manual_goal_active:
                return CommandResult(
                    False, "A manual goal is running; stop it first")

            if self._pause_manager.is_active and self._state in (
                SequencerState.IDLE, SequencerState.GOAL_REACHED
            ):
                return CommandResult(
                    False,
                    f"Paused by {', '.join(self._pause_manager.requesters)}",
                )

            if self._state == SequencerState.IDLE:
                if self._waypoints.get_size() == 0:
                    return CommandResult(False, "No waypoints loaded")
                self._enter_on_starting(countdown_ms)
                return CommandResult(True, "OK")

            if self._state == SequencerState.GOAL_REACHED:
                self._current_index = 0
                self._enter_on_starting(countdown_ms)
                return CommandResult(True, "OK")

            return CommandResult(False, f"Cannot start from state {self._state.value}")

    def trigger(self, requester_id: str, countdown_ms: int) -> CommandResult:
        """物理ボタンなどからの開始要求。IDLE のときだけ走行を始める。

        start() と違い、GOAL_REACHED からは始めない (最初のウェイポイントから走り直さない)。
        """
        with self._lock:
            reason = self._trigger_rejection()
            if reason is not None:
                self._events.info(
                    'sequencer.trigger_rejected', requester=requester_id,
                    reason=reason, state=self._state.value, index=self._current_index)
                return CommandResult(False, reason)
            self._events.info(
                'sequencer.trigger_accepted', requester=requester_id,
                waiting_trigger=self._waiting_trigger, index=self._current_index)
            self._enter_on_starting(countdown_ms)
            return CommandResult(True, "OK")

    def _trigger_rejection(self) -> Optional[str]:
        """trigger() を断る理由。受け付けるなら None。"""
        if self._manual_goal_active:
            return "manual_goal_active"
        if self._state != SequencerState.IDLE:
            return "not_idle"
        if self._waypoints.get_size() == 0:
            return "no_waypoints"
        if self._pause_manager.is_active:
            return "paused"
        if not self._waiting_trigger and not self._trigger_accepts_unstarted_idle:
            return "not_waiting_trigger"
        return None

    def stop(self) -> CommandResult:
        with self._lock:
            if self._manual_goal_active:
                self._navigator.cancel()
                self._manual_goal_active = False
                if self._state == SequencerState.IDLE:
                    return CommandResult(True, "Manual goal canceled")

            if self._state == SequencerState.IDLE:
                return CommandResult(True, "Already idle")

            if self._state == SequencerState.ON_STARTING:
                self._countdown_timer.cancel()
                self._pause_manager.clear_all()
                self._transition(SequencerState.IDLE)
                return CommandResult(True, "OK")

            if self._state == SequencerState.NAVIGATING:
                self._navigator.cancel()
                self._pause_manager.clear_all()
                self._transition(SequencerState.IDLE)
                return CommandResult(True, "OK")

            if self._state == SequencerState.ON_ARRIVING:
                self._stop_pending = True
                return CommandResult(True, "Stop deferred until actions complete")

            if self._state in (
                SequencerState.SUSPENDED,
                SequencerState.GOAL_REACHED,
                SequencerState.ERROR,
            ):
                self._pause_manager.clear_all()
                self._transition(SequencerState.IDLE)
                return CommandResult(True, "OK")

            return CommandResult(False, f"Unhandled state {self._state.value}")

    def pause_request(self, requester_id: str, active: bool) -> None:
        with self._lock:
            if active:
                self._pause_manager.add(requester_id)
                self._apply_pause()
            else:
                self._pause_manager.remove(requester_id)
                self._try_resume()

    # ------------------------------------------------------------------
    # エントリー関数（各状態への唯一の入口）
    # ------------------------------------------------------------------

    def _enter_on_starting(self, countdown_ms: int) -> None:
        self._transition(SequencerState.ON_STARTING)
        self._countdown_timer.start(countdown_ms)

    def _enter_navigating(self) -> None:
        waypoint = self._waypoints.get(self._current_index)
        self._transition(SequencerState.NAVIGATING)
        self._navigator.send_goal(
            waypoint,
            self._on_navigation_result,
            navigation_mode=self._navigation_mode
        )

    def _enter_on_arriving(self, actions) -> None:
        self._navigator.cancel()
        for action in actions:
            if action.type == "set_navigation_mode":
                self._navigation_mode = getattr(action, "mode", "normal")
                self._publish_navigation_mode()
        self._transition(SequencerState.ON_ARRIVING)
        self._executor.execute(
            actions, self._on_arriving_done, waypoint_index=self._current_index)

    # ------------------------------------------------------------------
    # 内部完了コールバック
    # ------------------------------------------------------------------

    def _on_starting_done(self, generation: int) -> None:
        with self._lock:
            if (self._state != SequencerState.ON_STARTING
                    or generation != self._countdown_timer.generation):
                return
            self._enter_navigating()

    def _on_manual_goal_result(self, result: NavigationResult) -> None:
        with self._lock:
            self._manual_goal_active = False
        self._events.info('sequencer.manual_goal_finished', result=result.value)

    def _on_navigation_result(self, result: NavigationResult) -> None:
        with self._lock:
            if self._state != SequencerState.NAVIGATING:
                return

            if result == NavigationResult.CANCELED:
                return

            if result not in (NavigationResult.SUCCEEDED, NavigationResult.PASSED):
                self._transition(SequencerState.ERROR)
                return

            waypoint = self._waypoints.get(self._current_index)
            self._events.info(
                'sequencer.waypoint_reached', index=self._current_index,
                total=self._waypoints.get_size(), result=result.value)
            if waypoint.on_reached_actions:
                self._enter_on_arriving(waypoint.on_reached_actions)
            else:
                self._advance_to_next()

    def _on_arriving_done(self) -> None:
        with self._lock:
            if self._state != SequencerState.ON_ARRIVING:
                return
            self._advance_to_next()

    # ------------------------------------------------------------------
    # ウェイポイント進行ロジック
    # ------------------------------------------------------------------

    def _advance_to_next(self) -> None:
        if self._stop_pending:
            self._stop_pending = False
            self._pause_manager.clear_all()
            self._navigator.cancel()
            self._transition(SequencerState.IDLE)
            return

        waypoint = self._waypoints.get(self._current_index)
        self._current_index += 1

        if self._current_index >= self._waypoints.get_size():
            self._navigator.cancel()
            self._transition(SequencerState.GOAL_REACHED)
            return

        if any(a.type == "wait_trigger" for a in waypoint.on_reached_actions):
            self._navigator.cancel()
            self._transition(SequencerState.IDLE)
            self._waiting_trigger = self._state == SequencerState.IDLE
            return

        if self._pause_manager.is_active:
            self._navigator.cancel()
            self._pre_suspend_state = SequencerState.NAVIGATING
            self._transition(SequencerState.SUSPENDED)
            return

        self._enter_navigating()

    # ------------------------------------------------------------------
    # Named Pause Slot 管理
    # ------------------------------------------------------------------

    def _apply_pause(self) -> None:
        if self._state == SequencerState.ON_STARTING:
            self._saved_countdown_ms = self._countdown_timer.remaining_ms
            self._countdown_timer.cancel()
            self._pre_suspend_state = SequencerState.ON_STARTING
            self._transition(SequencerState.SUSPENDED)
        elif self._state == SequencerState.NAVIGATING:
            self._navigator.cancel()
            self._pre_suspend_state = SequencerState.NAVIGATING
            self._transition(SequencerState.SUSPENDED)

    def _try_resume(self) -> None:
        if self._pause_manager.is_active or self._state != SequencerState.SUSPENDED:
            return
        if self._pre_suspend_state == SequencerState.ON_STARTING:
            self._enter_on_starting(self._saved_countdown_ms)
        else:
            self._enter_navigating()

    # ------------------------------------------------------------------
    # 状態遷移
    # ------------------------------------------------------------------

    def _transition(self, new_state: SequencerState) -> None:
        allowed = ALLOWED_TRANSITIONS.get(self._state, frozenset())
        if new_state not in allowed:
            self._node.get_logger().error(
                f"FSM: invalid transition {self._state.value} -> {new_state.value}"
            )
            return
        old = self._state
        self._state = new_state
        self._waiting_trigger = False
        fields = dict(
            from_=old.value, to=new_state.value, index=self._current_index,
            total=self._waypoints.get_size())
        if new_state == SequencerState.ERROR:
            self._events.error('sequencer.state_changed', **fields)
        elif new_state == SequencerState.SUSPENDED:
            self._events.warn('sequencer.state_changed', **fields)
        else:
            self._events.info('sequencer.state_changed', **fields)
        self._log_run_events(old, new_state)

    def _log_run_events(self, old: SequencerState, new_state: SequencerState) -> None:
        """走行の開始・終了と、一時停止・再開のイベント。"""
        if new_state == SequencerState.ON_STARTING and old != SequencerState.SUSPENDED:
            self._events.info(
                'sequencer.run_started', index=self._current_index,
                total=self._waypoints.get_size())
        elif new_state == SequencerState.GOAL_REACHED:
            self._events.info(
                'sequencer.run_finished', result='goal_reached', index=self._current_index)
        elif new_state == SequencerState.ERROR:
            self._events.error(
                'sequencer.run_finished', result='error', index=self._current_index)
        elif new_state == SequencerState.IDLE and old not in _INACTIVE_STATES:
            self._events.info(
                'sequencer.run_finished', result='stopped', index=self._current_index)
        if new_state == SequencerState.SUSPENDED:
            self._events.warn(
                'sequencer.paused', index=self._current_index,
                requesters=','.join(self._pause_manager.requesters))
        elif old == SequencerState.SUSPENDED and new_state != SequencerState.IDLE:
            self._events.info('sequencer.resumed', index=self._current_index)
