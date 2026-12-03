"""
WaypointSequencerFSM の状態遷移単体テスト。
ROS2 不要: conftest.py が ROS2 依存を sys.modules でモックする。
"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

from mg_waypoint_navigation.waypoint import ActionConfig, NavigationConfig, Waypoint, WaypointList
from mg_waypoint_navigation.waypoint_sequencer.fsm import WaypointSequencerFSM
from mg_waypoint_navigation.waypoint_sequencer.navigator import NavigationResult
from mg_waypoint_navigation.waypoint_sequencer.states import ALLOWED_TRANSITIONS, SequencerState


# ---------------------------------------------------------------------------
# ヘルパー
# ---------------------------------------------------------------------------

def _make_wl(*action_lists) -> WaypointList:
    """各要素のアクションリストを持つ WaypointList を生成する。"""
    wl = WaypointList()
    for i, actions in enumerate(action_lists):
        wl.add(Waypoint(
            index=i,
            pose=MagicMock(),
            navigation=NavigationConfig(),
            on_reached_actions=actions,
        ))
    return wl


# ---------------------------------------------------------------------------
# フィクスチャ
# ---------------------------------------------------------------------------

@pytest.fixture
def env():
    """FSM + モックナビゲーター + モックアクションエグゼキューターを返す。"""
    node = MagicMock()
    logger = MagicMock()
    node.get_logger.return_value = logger

    nav_cb: list = [None]
    exec_cb: list = [None]

    with (
        patch("mg_waypoint_navigation.waypoint_sequencer.fsm.WaypointNavigator") as MockNav,
        patch("mg_waypoint_navigation.waypoint_sequencer.fsm.ActionExecutor") as MockExec,
    ):
        mock_nav = MagicMock()
        mock_exec = MagicMock()
        MockNav.return_value = mock_nav
        MockExec.return_value = mock_exec
        mock_exec.costmap_switcher.set_global_obstacle_layers.return_value = (
            True, "ok")

        mock_nav.send_goal.side_effect = lambda wp, cb, **kw: nav_cb.__setitem__(
            0, cb)
        mock_exec.execute.side_effect = lambda actions, cb, **kw: exec_cb.__setitem__(
            0, cb)

        fsm = WaypointSequencerFSM(node)

        yield SimpleNamespace(
            fsm=fsm,
            node=node,
            logger=logger,
            nav=mock_nav,
            executor=mock_exec,
            fire_nav_success=lambda: nav_cb[0](NavigationResult.SUCCEEDED),
            fire_nav_passed=lambda: nav_cb[0](NavigationResult.PASSED),
            fire_nav_failed=lambda: nav_cb[0](NavigationResult.FAILED),
            fire_nav_canceled=lambda: nav_cb[0](NavigationResult.CANCELED),
            fire_countdown=lambda: fsm._on_starting_done(
                fsm._countdown_timer.generation),
            fire_actions_done=lambda: exec_cb[0](),
        )


# ---------------------------------------------------------------------------
# 正常フロー
# ---------------------------------------------------------------------------

class TestNormalFlow:
    def test_start_from_idle(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        result = env.fsm.start(0)
        assert result.success
        assert env.fsm.state == SequencerState.ON_STARTING

    def test_start_no_waypoints_fails(self, env):
        result = env.fsm.start(0)
        assert not result.success
        assert env.fsm.state == SequencerState.IDLE

    def test_countdown_transitions_to_navigating(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.nav.send_goal.called

    def test_nav_success_no_actions_advances_to_next(self, env):
        env.fsm.load_waypoints(_make_wl([], []))
        env.fsm.start(0)
        env.fire_countdown()
        assert env.fsm.current_index == 0
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.fsm.current_index == 1

    def test_nav_success_with_actions_to_on_arriving(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.ON_ARRIVING

    def test_on_arriving_not_last_wp_to_navigating(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.fsm.current_index == 1

    def test_on_arriving_last_wp_to_goal_reached(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.GOAL_REACHED

    def test_nav_success_last_wp_no_actions_to_goal_reached(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED

    def test_goal_reached_restart_resets_index(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED
        result = env.fsm.start(0)
        assert result.success
        assert env.fsm.current_index == 0
        assert env.fsm.state == SequencerState.ON_STARTING

    def test_full_sequence_three_wps_no_actions(self, env):
        env.fsm.load_waypoints(_make_wl([], [], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.current_index == 1
        env.fire_nav_success()
        assert env.fsm.current_index == 2
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED


# ---------------------------------------------------------------------------
# 通過点 (PASSED)
# ---------------------------------------------------------------------------

class TestPassed:
    def test_passed_preempts_next_goal_without_cancel(self, env):
        env.fsm.load_waypoints(_make_wl([], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_passed()
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.fsm.current_index == 1
        env.nav.cancel.assert_not_called()
        assert env.nav.send_goal.call_count == 2

    def test_passed_with_actions_cancels(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_passed()
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.nav.cancel.assert_called_once()

    def test_passed_last_waypoint_cancels(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_passed()
        assert env.fsm.state == SequencerState.GOAL_REACHED
        env.nav.cancel.assert_called_once()


# ---------------------------------------------------------------------------
# wait_trigger
# ---------------------------------------------------------------------------

class TestWaitTrigger:
    def test_middle_wp_wait_trigger_to_idle(self, env):
        env.fsm.load_waypoints(_make_wl(
            [],
            [ActionConfig(type="wait_trigger")],
            [],
        ))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()  # wp0: no actions
        assert env.fsm.current_index == 1
        assert env.fsm.state == SequencerState.NAVIGATING
        env.fire_nav_success()  # wp1: wait_trigger
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.current_index == 2

    def test_waiting_trigger_flag(self, env):
        env.fsm.load_waypoints(_make_wl(
            [],
            [ActionConfig(type="wait_trigger")],
            [],
        ))
        assert env.fsm.waiting_trigger is False  # 未開始の IDLE
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fire_nav_success()
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.waiting_trigger is True
        env.fsm.start(0)
        assert env.fsm.waiting_trigger is False

    def test_waiting_trigger_flag_cleared_by_set_next_index(self, env):
        env.fsm.load_waypoints(_make_wl(
            [],
            [ActionConfig(type="wait_trigger")],
            [],
        ))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fire_nav_success()
        env.fire_actions_done()
        assert env.fsm.waiting_trigger is True
        assert env.fsm.set_next_index(0)
        assert env.fsm.waiting_trigger is False

    def test_last_wp_wait_trigger_to_goal_reached(self, env):
        env.fsm.load_waypoints(
            _make_wl([], [ActionConfig(type="wait_trigger")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()  # wp0
        env.fire_nav_success()  # wp1 (last, wait_trigger)
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.GOAL_REACHED

    def test_start_after_wait_trigger_resumes_from_next_index(self, env):
        env.fsm.load_waypoints(_make_wl(
            [],
            [ActionConfig(type="wait_trigger")],
            [],
        ))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()  # wp0
        env.fire_nav_success()  # wp1 wait_trigger
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.current_index == 2

        env.fsm.start(0)
        env.fire_countdown()
        assert env.fsm.state == SequencerState.NAVIGATING
        navigated_wp = env.nav.send_goal.call_args_list[-1][0][0]
        assert navigated_wp.index == 2

    def test_wait_trigger_mixed_actions_to_idle(self, env):
        """wait_trigger と他アクションの混在でも全実行後に IDLE"""
        actions = [ActionConfig(type="wait"),
                   ActionConfig(type="wait_trigger")]
        env.fsm.load_waypoints(_make_wl([], actions, []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()  # wp0
        env.fire_nav_success()  # wp1
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.current_index == 2


# ---------------------------------------------------------------------------
# trigger (物理ボタンなどからの開始要求)
# ---------------------------------------------------------------------------

def _run_to_wait_trigger(env):
    """wp1 の wait_trigger で IDLE に止まるところまで進める。"""
    env.fsm.load_waypoints(_make_wl(
        [],
        [ActionConfig(type="wait_trigger")],
        [],
    ))
    env.fsm.start(0)
    env.fire_countdown()
    env.fire_nav_success()
    env.fire_nav_success()
    env.fire_actions_done()
    assert env.fsm.waiting_trigger is True


class TestTrigger:
    def test_accepted_while_waiting_trigger(self, env):
        _run_to_wait_trigger(env)
        assert env.fsm.trigger_acceptable is True
        result = env.fsm.trigger("mmi", 1000)
        assert result.success
        assert env.fsm.state == SequencerState.ON_STARTING
        assert env.fsm.trigger_acceptable is False
        env.fire_countdown()
        navigated_wp = env.nav.send_goal.call_args_list[-1][0][0]
        assert navigated_wp.index == 2

    def test_countdown_is_passed_to_the_timer(self, env):
        _run_to_wait_trigger(env)
        env.fsm.trigger("mmi", 60_000)
        assert env.fsm.countdown_ms_remaining > 1000

    def test_accepted_in_unstarted_idle_by_default(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        assert env.fsm.trigger_acceptable is True
        assert env.fsm.trigger("mmi", 0).success
        assert env.fsm.state == SequencerState.ON_STARTING

    def test_accepted_after_stop_and_resumes_from_the_index(self, env):
        env.fsm.load_waypoints(_make_wl([], [], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.stop()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.trigger("mmi", 0).success
        env.fire_countdown()
        navigated_wp = env.nav.send_goal.call_args_list[-1][0][0]
        assert navigated_wp.index == 1

    def test_unstarted_idle_rejected_when_disabled(self, env):
        env.fsm._trigger_accepts_unstarted_idle = False
        env.fsm.load_waypoints(_make_wl([]))
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert result.message == "not_waiting_trigger"
        assert env.fsm.state == SequencerState.IDLE

    def test_waiting_trigger_accepted_when_unstarted_idle_disabled(self, env):
        env.fsm._trigger_accepts_unstarted_idle = False
        _run_to_wait_trigger(env)
        assert env.fsm.trigger_acceptable is True
        assert env.fsm.trigger("mmi", 0).success

    def test_rejected_without_waypoints(self, env):
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert result.message == "no_waypoints"

    def test_rejected_in_goal_reached(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert result.message == "not_idle"
        assert env.fsm.state == SequencerState.GOAL_REACHED

    @pytest.mark.parametrize("prepare", ["on_starting", "navigating", "on_arriving"])
    def test_rejected_while_running(self, env, prepare):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(60_000)
        if prepare in ("navigating", "on_arriving"):
            env.fire_countdown()
        if prepare == "on_arriving":
            env.fire_nav_success()
        state = env.fsm.state
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert env.fsm.state == state

    def test_rejected_while_suspended(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        assert not env.fsm.trigger("mmi", 0).success
        assert env.fsm.state == SequencerState.SUSPENDED

    def test_rejected_in_error(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()
        assert env.fsm.state == SequencerState.ERROR
        assert not env.fsm.trigger("mmi", 0).success

    def test_rejected_while_paused_in_idle(self, env):
        _run_to_wait_trigger(env)
        env.fsm.pause_request("p1", True)
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert result.message == "paused"
        env.fsm.pause_request("p1", False)
        assert env.fsm.trigger_acceptable is True

    def test_rejected_while_a_manual_goal_runs(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.navigate_to_pose(MagicMock(), "normal")
        assert env.fsm.trigger_acceptable is False
        result = env.fsm.trigger("mmi", 0)
        assert not result.success
        assert result.message == "manual_goal_active"


# ---------------------------------------------------------------------------
# stop
# ---------------------------------------------------------------------------

class TestStop:
    def test_stop_from_idle_is_noop(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE

    def test_stop_from_on_starting(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE

    def test_stop_from_navigating(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE
        env.nav.cancel.assert_called()

    def test_stop_deferred_from_on_arriving(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.ON_ARRIVING
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.ON_ARRIVING  # まだ ON_ARRIVING
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE

    def test_stop_from_goal_reached(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE

    def test_stop_from_error(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()
        assert env.fsm.state == SequencerState.ERROR
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE


# ---------------------------------------------------------------------------
# pause / resume
# ---------------------------------------------------------------------------

class TestPauseResume:
    def test_pause_from_navigating(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        env.nav.cancel.assert_called()

    def test_pause_from_on_starting(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(60_000)
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED

    def test_resume_to_navigating(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        env.fsm.pause_request("p1", False)
        assert env.fsm.state == SequencerState.NAVIGATING

    def test_resume_to_on_starting(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(60_000)
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        env.fsm.pause_request("p1", False)
        assert env.fsm.state == SequencerState.ON_STARTING

    def test_pause_deferred_from_on_arriving(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.ON_ARRIVING
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.ON_ARRIVING  # deferred
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.SUSPENDED
        assert env.fsm.current_index == 1

    def test_resume_after_on_arriving_goes_to_next(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.pause_request("p1", True)
        env.fire_actions_done()
        env.fsm.pause_request("p1", False)
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.nav.send_goal.call_args_list[-1][0][0].index == 1

    def test_pause_released_during_on_arriving_does_not_suspend(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.pause_request("p1", True)
        env.fsm.pause_request("p1", False)
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.NAVIGATING
        assert env.fsm.current_index == 1

    def test_pause_during_last_on_arriving_reaches_goal(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.pause_request("p1", True)
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.GOAL_REACHED

    def test_pause_during_wait_trigger_on_arriving_goes_idle(self, env):
        env.fsm.load_waypoints(_make_wl(
            [ActionConfig(type="wait_trigger")], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.pause_request("p1", True)
        env.fire_actions_done()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.current_index == 1

    def test_start_rejected_while_paused_in_idle(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.pause_request("p1", True)
        result = env.fsm.start(0)
        assert not result.success
        assert env.fsm.state == SequencerState.IDLE
        env.fsm.pause_request("p1", False)
        assert env.fsm.start(0).success

    def test_stale_countdown_is_ignored(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(60_000)
        stale_generation = env.fsm._countdown_timer.generation
        env.fsm.stop()
        env.fsm.start(60_000)
        env.fsm._on_starting_done(stale_generation)
        assert env.fsm.state == SequencerState.ON_STARTING

    def test_multi_slot_resume_requires_all_released(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        env.fsm.pause_request("p2", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        env.fsm.pause_request("p1", False)
        assert env.fsm.state == SequencerState.SUSPENDED  # p2 まだアクティブ
        env.fsm.pause_request("p2", False)
        assert env.fsm.state == SequencerState.NAVIGATING

    def test_stop_from_suspended(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        result = env.fsm.stop()
        assert result.success
        assert env.fsm.state == SequencerState.IDLE


# ---------------------------------------------------------------------------
# error
# ---------------------------------------------------------------------------

class TestError:
    def test_nav_failure_to_error(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()
        assert env.fsm.state == SequencerState.ERROR

    def test_nav_canceled_ignored(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_canceled()
        assert env.fsm.state == SequencerState.NAVIGATING

    def test_stop_from_error_to_idle(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()
        env.fsm.stop()
        assert env.fsm.state == SequencerState.IDLE


# ---------------------------------------------------------------------------
# set_next_index
# ---------------------------------------------------------------------------

class TestSetNextIndex:
    def test_set_index_in_idle(self, env):
        env.fsm.load_waypoints(_make_wl([], [], []))
        assert env.fsm.set_next_index(2)
        assert env.fsm.current_index == 2

    def test_set_index_in_suspended(self, env):
        env.fsm.load_waypoints(_make_wl([], [], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        assert env.fsm.set_next_index(2)
        assert env.fsm.current_index == 2

    def test_set_index_in_suspended_after_on_arriving(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")], [], []))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        env.fsm.pause_request("p1", True)
        env.fire_actions_done()
        assert env.fsm.set_next_index(2)
        env.fsm.pause_request("p1", False)
        assert env.nav.send_goal.call_args_list[-1][0][0].index == 2

    def test_set_index_in_navigating_fails(self, env):
        env.fsm.load_waypoints(_make_wl([], []))
        env.fsm.start(0)
        env.fire_countdown()
        assert not env.fsm.set_next_index(1)

    def test_set_index_out_of_range_fails(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        assert not env.fsm.set_next_index(5)


# ---------------------------------------------------------------------------
# 禁止遷移（ALLOWED_TRANSITIONS の外側）
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# 手動ゴール (BT を指定して 1 つだけ送る)
# ---------------------------------------------------------------------------

class TestManualGoal:
    @pytest.mark.parametrize("mode", ["normal", "queue_wait", "keep_moving", "default"])
    def test_goal_is_sent_as_a_stop_point_with_the_mode(self, env, mode):
        pose = MagicMock()
        result = env.fsm.navigate_to_pose(pose, mode)
        assert result.success
        waypoint = env.nav.send_goal.call_args.args[0]
        assert waypoint.pose is pose
        assert waypoint.navigation.is_through_point is False
        assert env.nav.send_goal.call_args.kwargs["navigation_mode"] == mode
        assert env.fsm.state == SequencerState.IDLE

    def test_unknown_mode_is_rejected(self, env):
        result = env.fsm.navigate_to_pose(MagicMock(), "fast")
        assert not result.success
        env.nav.send_goal.assert_not_called()

    @pytest.mark.parametrize("prepare", ["on_starting", "navigating", "on_arriving"])
    def test_rejected_while_the_sequence_is_running(self, env, prepare):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        # 実タイマーが先に発火して状態が進まないよう、カウントダウンは長くして手動で進める
        env.fsm.start(600_000)
        if prepare != "on_starting":
            env.fire_countdown()
        if prepare == "on_arriving":
            env.fire_nav_success()
        sent = env.nav.send_goal.call_count

        result = env.fsm.navigate_to_pose(MagicMock(), "normal")

        assert not result.success
        assert "stop the sequence first" in result.message
        assert env.nav.send_goal.call_count == sent

    def test_rejected_while_suspended(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        assert env.fsm.state == SequencerState.SUSPENDED
        assert not env.fsm.navigate_to_pose(MagicMock(), "normal").success

    def test_accepted_after_the_sequence_finished_or_failed(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()
        assert env.fsm.state == SequencerState.GOAL_REACHED
        assert env.fsm.navigate_to_pose(MagicMock(), "normal").success
        env.fire_nav_success()

        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()
        assert env.fsm.state == SequencerState.ERROR
        assert env.fsm.navigate_to_pose(MagicMock(), "normal").success

    def test_rejected_while_paused(self, env):
        env.fsm.pause_request("p1", True)
        result = env.fsm.navigate_to_pose(MagicMock(), "normal")
        assert not result.success
        assert "p1" in result.message
        env.nav.send_goal.assert_not_called()

    def test_start_is_rejected_while_a_manual_goal_runs(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.navigate_to_pose(MagicMock(), "normal")
        result = env.fsm.start(0)
        assert not result.success
        assert env.fsm.state == SequencerState.IDLE

    def test_start_is_allowed_again_after_the_manual_goal_finishes(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.navigate_to_pose(MagicMock(), "normal")
        env.fire_nav_failed()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.start(0).success

    def test_stop_cancels_a_manual_goal_in_idle(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.navigate_to_pose(MagicMock(), "normal")
        result = env.fsm.stop()
        assert result.success
        env.nav.cancel.assert_called_once()
        assert env.fsm.state == SequencerState.IDLE
        assert env.fsm.start(0).success

    def test_stop_without_a_manual_goal_does_not_cancel(self, env):
        env.fsm.stop()
        env.nav.cancel.assert_not_called()

    @pytest.mark.parametrize("mode,layers_enabled", [
        ("normal", True),
        ("queue_wait", False),
        ("keep_moving", True),
    ])
    def test_costmap_layers_follow_the_mode_before_the_goal_is_sent(
            self, env, mode, layers_enabled):
        order = []
        switcher = env.executor.costmap_switcher
        switcher.set_global_obstacle_layers.side_effect = (
            lambda enabled: order.append(("layers", enabled)) or (True, "ok"))
        env.nav.send_goal.side_effect = lambda *a, **kw: order.append("goal")

        assert env.fsm.navigate_to_pose(MagicMock(), mode).success

        assert order == [("layers", layers_enabled), "goal"]

    def test_default_mode_leaves_the_costmap_layers_alone(self, env):
        assert env.fsm.navigate_to_pose(MagicMock(), "default").success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_not_called()

    def test_goal_is_not_sent_when_the_layers_cannot_be_switched(self, env):
        env.executor.costmap_switcher.set_global_obstacle_layers.return_value = (
            False, "global_costmap is not available")
        result = env.fsm.navigate_to_pose(MagicMock(), "queue_wait")
        assert not result.success
        assert "global_costmap" in result.message
        env.nav.send_goal.assert_not_called()
        # 受け付けていないので、START は拒否されない
        env.fsm.load_waypoints(_make_wl([]))
        assert env.fsm.start(600_000).success

    def test_rejected_without_touching_the_layers(self, env):
        env.fsm.pause_request("p1", True)
        assert not env.fsm.navigate_to_pose(MagicMock(), "queue_wait").success
        assert not env.fsm.navigate_to_pose(MagicMock(), "fast").success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_not_called()

    def test_goal_is_not_sent_if_the_state_changed_while_switching_layers(self, env):
        env.fsm.load_waypoints(_make_wl([]))

        def switch(enabled):
            env.fsm.start(600_000)  # 層の切り替えの待ちの間にシーケンスが始まった
            return True, "ok"

        env.executor.costmap_switcher.set_global_obstacle_layers.side_effect = switch
        result = env.fsm.navigate_to_pose(MagicMock(), "queue_wait")
        assert not result.success
        assert "stop the sequence first" in result.message
        env.nav.send_goal.assert_not_called()

    def test_a_new_manual_goal_replaces_the_running_one(self, env):
        env.fsm.navigate_to_pose(MagicMock(), "normal")
        assert env.fsm.navigate_to_pose(MagicMock(), "queue_wait").success
        assert env.nav.send_goal.call_count == 2


def _forbidden_transition_cases():
    all_states = list(SequencerState)
    cases = []
    for from_state in all_states:
        allowed = ALLOWED_TRANSITIONS.get(from_state, frozenset())
        for to_state in all_states:
            if to_state not in allowed:
                cases.append(pytest.param(
                    from_state, to_state,
                    id=f"{from_state.value}->{to_state.value}",
                ))
    return cases


@pytest.mark.parametrize("from_state,to_state", _forbidden_transition_cases())
def test_forbidden_transition(env, from_state, to_state):
    env.fsm._state = from_state
    env.logger.error.reset_mock()
    env.fsm._transition(to_state)
    assert env.fsm.state == from_state, (
        f"Forbidden transition {from_state.value} -> {to_state.value} "
        "should not change state"
    )
    env.logger.error.assert_called()


# ---------------------------------------------------------------------------
# イベントログ
# ---------------------------------------------------------------------------

def _events(env):
    """FSM がロガーに出したイベント (evt=...) を、(レベル, 本文) の一覧で返す。"""
    out = []
    for level in ("info", "warning", "error"):
        for call in getattr(env.logger, level).call_args_list:
            message = call.args[0]
            if message.startswith("evt="):
                out.append((level, message))
    return out


def _names(env):
    return [m.split(" ", 1)[0] for _, m in _events(env)]


class TestSetNavigationMode:
    """手動の走行モードの切り替え (~/set_navigation_mode)。途中から走り直すときの合わせ込みに使う。"""

    def test_changes_the_mode_for_the_next_goal(self, env):
        env.nav.has_live_goal = False
        result = env.fsm.set_navigation_mode("keep_moving")
        assert result.success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_called_with(True)
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        assert env.nav.send_goal.call_args.kwargs["navigation_mode"] == "keep_moving"
        assert any("evt=sequencer.navigation_mode_changed mode=keep_moving" in m for _, m in _events(env))

    def test_queue_wait_disables_the_global_obstacle_layers(self, env):
        env.nav.has_live_goal = False
        assert env.fsm.set_navigation_mode("queue_wait").success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_called_with(False)

    def test_unknown_mode_is_rejected(self, env):
        env.nav.has_live_goal = False
        assert not env.fsm.set_navigation_mode("default").success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_not_called()

    def test_rejected_while_driving(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.nav.has_live_goal = True
        assert not env.fsm.set_navigation_mode("keep_moving").success
        env.executor.costmap_switcher.set_global_obstacle_layers.assert_not_called()

    def test_accepted_while_suspended_and_used_on_resume(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("p1", True)
        env.nav.has_live_goal = False
        assert env.fsm.set_navigation_mode("keep_moving").success
        env.fsm.pause_request("p1", False)
        assert env.nav.send_goal.call_args.kwargs["navigation_mode"] == "keep_moving"

    def test_layer_switch_failure_keeps_the_mode(self, env):
        env.nav.has_live_goal = False
        env.executor.costmap_switcher.set_global_obstacle_layers.return_value = (False, "no service")
        result = env.fsm.set_navigation_mode("keep_moving")
        assert not result.success and result.message == "no service"
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        assert env.nav.send_goal.call_args.kwargs["navigation_mode"] == "normal"


class TestEvents:
    def test_full_run_events(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()

        names = _names(env)
        assert "evt=sequencer.run_started" in names
        assert "evt=sequencer.waypoint_reached" in names
        assert "evt=sequencer.run_finished" in names
        finished = [m for _, m in _events(env) if m.startswith("evt=sequencer.run_finished")]
        assert "result=goal_reached" in finished[0]

    def test_state_changed_event_has_from_to_and_index(self, env):
        env.fsm.load_waypoints(_make_wl([], []))
        env.fsm.start(0)

        assert ("info", "evt=sequencer.state_changed from=IDLE to=ON_STARTING index=0 total=2") \
            in _events(env)

    def test_failure_is_an_error_event(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_failed()

        events = _events(env)
        assert any(level == "error" and "to=ERROR" in m for level, m in events)
        assert any(level == "error" and "result=error" in m for level, m in events)

    def test_pause_and_resume_events(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("driver_watchdog", True)
        env.fsm.pause_request("driver_watchdog", False)

        events = _events(env)
        assert any(level == "warning" and m.startswith("evt=sequencer.paused")
                   and "requesters=driver_watchdog" in m for level, m in events)
        assert "evt=sequencer.resumed" in _names(env)

    def test_stop_while_running_is_a_finished_run(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.stop()

        finished = [m for _, m in _events(env) if m.startswith("evt=sequencer.run_finished")]
        assert len(finished) == 1 and "result=stopped" in finished[0]

    def test_resuming_from_suspended_is_not_a_new_run(self, env):
        env.fsm.load_waypoints(_make_wl([]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fsm.pause_request("a", True)
        env.fsm.pause_request("a", False)

        assert _names(env).count("evt=sequencer.run_started") == 1

    def test_actions_are_run_with_the_waypoint_index(self, env):
        env.fsm.load_waypoints(_make_wl([ActionConfig(type="wait")]))
        env.fsm.start(0)
        env.fire_countdown()
        env.fire_nav_success()

        assert env.executor.execute.call_args.kwargs == {"waypoint_index": 0}
