"""アクション amcl_reseed の単体テスト。ROS2 不要 (conftest が依存をモックする)。"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from mg_waypoint_navigation.waypoint import ActionConfig
from mg_waypoint_navigation.waypoint_sequencer.actions import builtins
from mg_waypoint_navigation.waypoint_sequencer.actions.base import ActionFailed
from mg_waypoint_navigation.waypoint_sequencer.actions.builtins import (
    AMCL_GATE_SERVICE,
    GNSS_PRIMARY_SERVICE,
    NOMOTION_SERVICE,
    RESEED_SERVICE,
    AmclReseedAction,
)


class _Pose:
    """PoseWithCovarianceStamped の代わり (送った値を読む)。"""

    def __init__(self):
        position = SimpleNamespace(x=0.0, y=0.0)
        orientation = SimpleNamespace(z=0.0, w=1.0)
        self.header = SimpleNamespace(frame_id='', stamp=None)
        self.pose = SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation),
                                    covariance=[0.0] * 36)


@pytest.fixture(autouse=True)
def _messages(monkeypatch):
    monkeypatch.setattr(builtins, 'ReseedEstimator', SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw)))
    monkeypatch.setattr(builtins, 'SetBool', SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw)))
    monkeypatch.setattr(builtins, 'PoseWithCovarianceStamped', _Pose)
    monkeypatch.setattr(builtins.time, 'sleep', lambda _s: None)


def _action(supervisor=True, reseed_ok=True, gate_ok=True, pose=(1.0, 2.0, 0.0, 1.0), since_gnss=1.0,
            nomotion=0):
    endpoints = MagicMock()
    endpoints.get_client.return_value.wait_for_service.return_value = supervisor
    calls = []

    def call_service(_type, name, request, timeout_sec=5.0):
        calls.append((name, request))
        if name == RESEED_SERVICE:
            return SimpleNamespace(success=reseed_ok, message='gate disabled' if not reseed_ok else 'ok')
        if name == AMCL_GATE_SERVICE:
            return SimpleNamespace(success=gate_ok, message='')
        return SimpleNamespace(success=True, message='')

    endpoints.call_service.side_effect = call_service
    support = MagicMock()
    support.seconds_since_gnss.return_value = since_gnss
    support.map_pose.return_value = pose
    node = MagicMock()
    config = ActionConfig(type='amcl_reseed', std_xy_m=2.5, std_yaw_rad=0.3, nomotion_updates=nomotion)
    return AmclReseedAction(config, node, endpoints, reseed_support=support), endpoints, calls, node


def test_reseed_is_requested_before_amcl_on_and_gnss_primary_is_released():
    action, endpoints, calls, _ = _action()
    action.execute()
    assert [name for name, _ in calls] == [RESEED_SERVICE, AMCL_GATE_SERVICE, GNSS_PRIMARY_SERVICE]
    reseed = calls[0][1]
    assert (reseed.std_xy_m, reseed.std_yaw_rad, reseed.requester) == (2.5, 0.3, 'waypoint')
    assert calls[1][1].data is True and calls[2][1].data is False
    endpoints.get_publisher.assert_not_called()


@pytest.mark.parametrize('supervisor, reseed_ok', [(False, True), (True, False)])
def test_without_the_supervisor_gate_it_publishes_initialpose_around_the_map_pose(supervisor, reseed_ok):
    action, endpoints, calls, _ = _action(supervisor=supervisor, reseed_ok=reseed_ok)
    action.execute()
    msg = endpoints.get_publisher.return_value.publish.call_args.args[0]
    assert endpoints.get_publisher.call_args.args[1] == '/initialpose'
    assert (msg.pose.pose.position.x, msg.pose.pose.position.y) == (1.0, 2.0)
    assert msg.pose.covariance[0] == pytest.approx(2.5 ** 2)
    assert msg.pose.covariance[7] == pytest.approx(2.5 ** 2)
    assert msg.pose.covariance[35] == pytest.approx(0.3 ** 2)
    assert AMCL_GATE_SERVICE in [name for name, _ in calls]


def test_without_the_supervisor_and_without_a_pose_it_fails():
    action, _, _, _ = _action(supervisor=False, pose=None)
    with pytest.raises(ActionFailed, match='no map->base_footprint'):
        action.execute()


def test_amcl_on_failure_is_a_failure():
    action, _, _, _ = _action(gate_ok=False)
    with pytest.raises(ActionFailed, match='amcl_on failed'):
        action.execute()


def test_nomotion_updates_are_requested_after_amcl_on():
    action, _, calls, _ = _action(nomotion=3)
    action.execute()
    names = [name for name, _ in calls]
    assert names.count(NOMOTION_SERVICE) == 3
    assert names.index(NOMOTION_SERVICE) > names.index(AMCL_GATE_SERVICE)


@pytest.mark.parametrize('since, warned', [(None, True), (30.0, True), (1.0, False)])
def test_it_tells_when_gnss_was_not_received_recently(since, warned):
    action, _, _, node = _action(since_gnss=since)
    action.execute()
    logged = ' '.join(str(c) for c in node.get_logger.return_value.mock_calls)
    assert ('action.reseed_without_gnss' in logged) is warned


def test_config_round_trip_and_validation():
    config = ActionConfig.from_dict({'type': 'amcl_reseed', 'std_xy_m': 3.0, 'std_yaw_rad': 0.4, 'nomotion_updates': 2})
    config.validate()
    assert config.to_dict() == {'type': 'amcl_reseed', 'std_xy_m': 3.0, 'std_yaw_rad': 0.4, 'nomotion_updates': 2}
    default = ActionConfig.from_dict({'type': 'amcl_reseed'})
    default.validate()
    assert (default.std_xy_m, default.std_yaw_rad, default.nomotion_updates) == (2.5, 0.3, 0)
    for bad in ({'std_xy_m': 0.0}, {'std_yaw_rad': -1.0}, {'nomotion_updates': -1}, {'std_xy_m': True}):
        with pytest.raises(ValueError):
            ActionConfig.from_dict({'type': 'amcl_reseed', **bad}).validate()


def test_run_now_reports_success_and_validation_failure(monkeypatch):
    from mg_waypoint_navigation.waypoint_sequencer import action_executor

    built = []
    monkeypatch.setattr(action_executor, 'build_action', lambda config, *args: built.append(config) or MagicMock())
    executor = action_executor.ActionExecutor(MagicMock())
    ok, _ = executor.run_now(ActionConfig(type='amcl_reseed', std_xy_m=2.5, std_yaw_rad=0.3))
    assert ok and built[0].type == 'amcl_reseed'
    ok, message = executor.run_now(ActionConfig(type='amcl_reseed', std_xy_m=0.0, std_yaw_rad=0.3))
    assert not ok and 'std_xy_m' in message
    assert len(built) == 1
