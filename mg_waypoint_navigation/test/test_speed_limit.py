"""ウェイポイントで指定する速度の上限 (SpeedLimitRequester) と、set_speed_limit アクションのテスト。
ROS2 不要: conftest.py が ROS2 依存を sys.modules でモックする。
"""
from __future__ import annotations

from unittest.mock import MagicMock

import pytest

from mg_waypoint_navigation.waypoint import ActionConfig
from mg_waypoint_navigation.waypoint_sequencer.actions import build_action
from mg_waypoint_navigation.waypoint_sequencer.actions.base import ActionFailed
from mg_waypoint_navigation.waypoint_sequencer.speed_limit import SpeedLimitRequester, check_speed_limit


def _node():
    node = MagicMock()
    node.declare_parameter.side_effect = lambda name, default: MagicMock(value=default)
    return node


def _events(node, name):
    return [c for c in node.get_logger().info.call_args_list if c.args and c.args[0].startswith(f'evt={name}')]


def test_starts_without_a_limit_and_publishes_to_the_waypoint_source_of_the_arbiter():
    node = _node()
    requester = SpeedLimitRequester(node)
    assert requester.limit == 0.0
    topics = [c.args[1] for c in node.create_publisher.call_args_list]
    assert '/speed_limit/waypoint' in topics and '~/speed_limit' in topics


def test_set_keeps_the_limit_and_logs_only_changes():
    node = _node()
    requester = SpeedLimitRequester(node)
    assert requester.set(0.3, 'action') == 0.3
    assert requester.limit == 0.3
    requester.set(0.3, 'service')
    requester.set(0, 'action')
    assert requester.limit == 0.0
    changes = _events(node, 'sequencer.speed_limit_changed')
    assert len(changes) == 2
    assert 'limit=0.3' in changes[0].args[0] and 'source=action' in changes[0].args[0]


@pytest.mark.parametrize('value', [-0.1, float('nan'), float('inf'), 'slow', True, None])
def test_invalid_limits_are_rejected_and_the_limit_is_kept(value):
    requester = SpeedLimitRequester(_node())
    requester.set(0.5, 'action')
    with pytest.raises(ValueError):
        requester.set(value, 'service')
    assert requester.limit == 0.5


def test_check_speed_limit_accepts_integers():
    assert check_speed_limit(1) == 1.0


def test_action_sets_the_limit_through_the_shared_requester():
    requester = MagicMock()
    action = build_action(ActionConfig(type='set_speed_limit', speed_mps=0.4), MagicMock(), MagicMock(),
                          MagicMock(), MagicMock(), requester)
    action.execute()
    requester.set.assert_called_once_with(0.4, 'action')


def test_action_with_an_invalid_limit_fails():
    requester = MagicMock()
    requester.set.side_effect = ValueError('bad')
    action = build_action(ActionConfig(type='set_speed_limit', speed_mps=-1.0), MagicMock(), MagicMock(),
                          MagicMock(), MagicMock(), requester)
    with pytest.raises(ActionFailed):
        action.execute()
