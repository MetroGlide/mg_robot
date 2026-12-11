"""BT のログからのリカバリーの進み具合と経路の塞がりの読み取り (ROS 非依存) のテスト。

事象は実際の BT の順 (親の RUNNING が先、子の結果のあとに親の結果、止められたノードは IDLE) で並べる。
"""
import pytest

from mg_waypoint_navigation.waypoint_sequencer.activity import RECOVERY_NODE_NAMES
from mg_waypoint_navigation.waypoint_sequencer.bt_progress import (
    BtProgressTracker,
    PATH_BLOCKED_NODES,
    RECOVERY_ROOT_NODE,
    STAGE_HALTED_TEXT,
    STAGE_SUCCESS_TEXT,
    RecoveryProgress,
    StageResult,
)


def feed(tracker, *events):
    for name, status in events:
        tracker.on_event(name, status)


def start_round(tracker):
    feed(tracker,
         ('FollowPath', 'FAILURE'), ('NavigateWithReplanning', 'FAILURE'),
         ('GoalUpdated', 'FAILURE'), ('IsPathClear', 'FAILURE'),
         (RECOVERY_ROOT_NODE, 'RUNNING'))


def make_tracker():
    return BtProgressTracker(RECOVERY_NODE_NAMES)


class TestRecoveryProgress:
    def test_none_outside_a_round(self):
        tracker = make_tracker()
        assert tracker.progress is None
        feed(tracker, ('FollowPath', 'RUNNING'))
        assert tracker.progress is None

    def test_stages_and_their_results(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker,
             ('EscapeKeepout', 'RUNNING'), ('FindFreeStart', 'FAILURE'),
             ('EscapeKeepout', 'FAILURE'),
             ('Replan', 'RUNNING'), ('ComputePathToPose', 'FAILURE'), ('Replan', 'FAILURE'),
             ('ClearAndReplan', 'RUNNING'), ('ClearLocalCostmap', 'RUNNING'),
             ('ClearLocalCostmap', 'SUCCESS'), ('Wait', 'RUNNING'))
        assert tracker.progress == RecoveryProgress(1, 3, 'ClearAndReplan', (
            StageResult('EscapeKeepout', '対象外 (進入禁止の領域の外)'),
            StageResult('Replan', '計画失敗')))
        feed(tracker,
             ('Wait', 'SUCCESS'), ('ComputePathToPose', 'SUCCESS'), ('CommitPath', 'SUCCESS'),
             ('IsPathBlocked', 'SUCCESS'), ('Inverter', 'FAILURE'), ('ClearAndReplan', 'FAILURE'),
             ('BackUpAndReplan', 'RUNNING'), ('IsPathBlocked', 'SUCCESS'), ('BackUp', 'RUNNING'))
        progress = tracker.progress
        assert (progress.step, progress.stage) == (4, 'BackUpAndReplan')
        assert progress.finished[-1] == StageResult(
            'ClearAndReplan', '引き直した経路も塞がっている')

    def test_root_running_after_first_stages(self):
        # ReactiveFallback は tick を終えてから RUNNING になり、最初の段階の事象より後に届くことがある
        tracker = make_tracker()
        feed(tracker,
             ('FollowPath', 'FAILURE'), ('GoalUpdated', 'FAILURE'), ('IsPathClear', 'FAILURE'),
             ('EscapeKeepout', 'RUNNING'), ('FindFreeStart', 'FAILURE'),
             ('EscapeKeepout', 'FAILURE'), ('Replan', 'RUNNING'),
             (RECOVERY_ROOT_NODE, 'RUNNING'))
        assert tracker.progress == RecoveryProgress(1, 2, 'Replan', (
            StageResult('EscapeKeepout', '対象外 (進入禁止の領域の外)'),))

    def test_stage_with_only_its_result(self):
        # 同じ tick ですぐ失敗した Sequence は、RUNNING を経ずに結果だけが届くことがある
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('FindFreeStart', 'FAILURE'), ('EscapeKeepout', 'FAILURE'),
             ('ComputePathToPose', 'FAILURE'), ('Replan', 'FAILURE'),
             ('ClearAndReplan', 'RUNNING'))
        assert tracker.progress == RecoveryProgress(1, 3, 'ClearAndReplan', (
            StageResult('EscapeKeepout', '対象外 (進入禁止の領域の外)'),
            StageResult('Replan', '計画失敗')))

    def test_child_failure_before_round_does_not_leak_into_next_round(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('ComputePathToPose', 'FAILURE'), (RECOVERY_ROOT_NODE, 'FAILURE'),
             (RECOVERY_ROOT_NODE, 'IDLE'))
        start_round(tracker)
        feed(tracker, ('Replan', 'RUNNING'), ('Replan', 'FAILURE'))
        assert tracker.progress.finished == (StageResult('Replan', '失敗'),)

    def test_nested_action_is_not_a_stage(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('SpinLeftAndReplan', 'RUNNING'), ('Spin', 'RUNNING'))
        assert (tracker.progress.step, tracker.progress.stage) == (1, 'SpinLeftAndReplan')
        feed(tracker, ('Spin', 'FAILURE'), ('SpinLeftAndReplan', 'FAILURE'),
             ('Wait', 'RUNNING'))
        progress = tracker.progress
        assert progress.finished == (StageResult('SpinLeftAndReplan', '回転を中止'),)
        # 段階の外の Wait (最後の待機) は段階として数える
        assert (progress.step, progress.stage) == (2, 'Wait')

    def test_halted_by_ignored_conditions_is_not_a_failure_cause(self):
        tracker = make_tracker()
        start_round(tracker)
        # ReactiveFallback が毎周期評価する条件の FAILURE は、段階の結果に数えない
        feed(tracker, ('Replan', 'RUNNING'), ('ComputePathToPose', 'RUNNING'),
             ('IsPathClear', 'FAILURE'), ('GoalUpdated', 'FAILURE'),
             ('ComputePathToPose', 'SUCCESS'), ('CommitPath', 'SUCCESS'),
             ('Replan', 'FAILURE'))
        assert tracker.progress.finished == (StageResult('Replan', '失敗'),)

    def test_success_and_halt(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('Replan', 'RUNNING'), ('Replan', 'SUCCESS'))
        assert tracker.progress.finished == (StageResult('Replan', STAGE_SUCCESS_TEXT),)
        feed(tracker, ('ClearAndReplan', 'RUNNING'), ('IsPathClear', 'SUCCESS'),
             ('ClearAndReplan', 'IDLE'))
        assert tracker.progress.finished[-1] == StageResult('ClearAndReplan', STAGE_HALTED_TEXT)
        feed(tracker, (RECOVERY_ROOT_NODE, 'SUCCESS'))
        assert tracker.progress is None

    def test_round_counts_up_on_the_same_goal(self):
        tracker = make_tracker()
        tracker.set_goal(3)
        start_round(tracker)
        feed(tracker, ('Replan', 'RUNNING'), (RECOVERY_ROOT_NODE, 'SUCCESS'),
             (RECOVERY_ROOT_NODE, 'IDLE'), ('FollowPath', 'RUNNING'))
        tracker.set_goal(3)
        start_round(tracker)
        progress = tracker.progress
        assert (progress.round, progress.step, progress.finished) == (2, 0, ())

    def test_stage_running_at_round_end_is_halted(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('Replan', 'RUNNING'), (RECOVERY_ROOT_NODE, 'SUCCESS'))
        start_round(tracker)
        assert tracker.progress.finished == ()

    def test_new_goal_restarts_count(self):
        tracker = make_tracker()
        tracker.set_goal(3)
        start_round(tracker)
        feed(tracker, (RECOVERY_ROOT_NODE, 'IDLE'))
        tracker.set_goal(4)
        start_round(tracker)
        assert tracker.progress.round == 1

    def test_goal_change_during_a_round_keeps_it_as_first(self):
        tracker = make_tracker()
        tracker.set_goal(3)
        start_round(tracker)
        feed(tracker, (RECOVERY_ROOT_NODE, 'IDLE'))
        start_round(tracker)
        tracker.set_goal(4)
        assert tracker.progress.round == 1

    def test_clear(self):
        tracker = make_tracker()
        start_round(tracker)
        feed(tracker, ('Replan', 'RUNNING'))
        tracker.clear()
        assert tracker.progress is None
        start_round(tracker)
        assert tracker.progress.round == 1


@pytest.mark.parametrize('blocked_node', sorted(PATH_BLOCKED_NODES))
class TestPathBlocked:
    def test_follows_latest_result_and_ignores_idle(self, blocked_node):
        tracker = make_tracker()
        assert not tracker.path_blocked
        feed(tracker, (blocked_node, 'SUCCESS'), (blocked_node, 'IDLE'))
        assert tracker.path_blocked
        feed(tracker, (blocked_node, 'FAILURE'), (blocked_node, 'IDLE'))
        assert not tracker.path_blocked

    def test_other_is_path_blocked_is_ignored(self, blocked_node):
        tracker = make_tracker()
        feed(tracker, ('IsPathBlocked', 'SUCCESS'))
        assert not tracker.path_blocked

    def test_cleared_when_recovery_starts(self, blocked_node):
        tracker = make_tracker()
        feed(tracker, (blocked_node, 'SUCCESS'))
        start_round(tracker)
        assert not tracker.path_blocked

    def test_cleared_when_not_driving(self, blocked_node):
        tracker = make_tracker()
        feed(tracker, (blocked_node, 'SUCCESS'))
        tracker.clear()
        assert not tracker.path_blocked
