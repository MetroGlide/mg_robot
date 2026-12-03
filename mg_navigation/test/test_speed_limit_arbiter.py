"""速度の上限の調停 (mg_navigation.speed_limit_arbiter) と、要求元・出し先のトピックの整合のテスト。"""
import os

import pytest
import yaml

from mg_navigation.speed_limit_arbiter.core import NO_SPEED_LIMIT, Combined, SpeedLimitArbiter

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))


def _yaml(*parts):
    with open(os.path.join(ROOT, *parts)) as f:
        return yaml.safe_load(f)


def test_no_limits_means_no_limit():
    assert SpeedLimitArbiter(['localization', 'waypoint']).combined() == Combined(NO_SPEED_LIMIT, ())


def test_the_smallest_limit_wins_and_names_its_holders():
    arbiter = SpeedLimitArbiter(['localization', 'waypoint'])
    arbiter.update('waypoint', 0.4)
    assert arbiter.combined() == Combined(0.4, ('waypoint',))
    arbiter.update('localization', 0.3)
    assert arbiter.combined() == Combined(0.3, ('localization',))
    arbiter.update('localization', 0.4)
    assert arbiter.combined() == Combined(0.4, ('localization', 'waypoint'))


def test_releasing_a_limit_falls_back_to_the_others():
    arbiter = SpeedLimitArbiter(['localization', 'waypoint'])
    arbiter.update('waypoint', 0.4)
    arbiter.update('localization', 0.3)
    arbiter.update('localization', 0.0)
    assert arbiter.combined() == Combined(0.4, ('waypoint',))
    arbiter.update('waypoint', -1.0)
    assert arbiter.combined() == Combined(NO_SPEED_LIMIT, ())


def test_unknown_source_is_an_error():
    with pytest.raises(KeyError):
        SpeedLimitArbiter(['waypoint']).update('other', 0.3)
    with pytest.raises(ValueError):
        SpeedLimitArbiter([])


def test_topics_connect_the_requesters_the_arbiter_and_the_controller():
    """自己位置監視とシーケンサは調停の要求元のトピックに出し、調停は controller_server の速度の上限に出す。"""
    params = _yaml('mg_navigation', 'params', 'speed_limit_arbiter.yaml')['speed_limit_arbiter']['ros__parameters']
    prefix = params['input_prefix']
    assert set(params['sources']) == {'localization', 'waypoint'}

    controller = _yaml('mg_navigation', 'params', 'nav2_params.yaml')['controller_server']['ros__parameters']
    assert params['output_topic'] == controller['speed_limit_topic']

    supervision = _yaml('mg_localization_supervisor', 'config', 'supervision.yaml')
    actuator = next(a for a in supervision['recovery']['actuators'] if a.get('name') == 'speed_limit')
    assert actuator['params']['topic'] == f'{prefix}/localization'

    with open(os.path.join(ROOT, 'mg_waypoint_navigation', 'mg_waypoint_navigation', 'waypoint_sequencer',
                           'speed_limit.py')) as f:
        assert f'"speed_limit_topic", "{prefix}/waypoint"' in f.read()


def test_every_launch_that_starts_the_controller_also_starts_the_arbiter():
    """controller_server を起動する launch は、調停も起動する (起動しないと、要求元の上限が届かない)。"""
    launch_dir = os.path.join(ROOT, 'mg_navigation', 'launch')
    starting = []
    for name in sorted(os.listdir(launch_dir)):
        if not name.endswith('.py'):
            continue
        with open(os.path.join(launch_dir, name)) as f:
            text = f.read()
        if "executable='controller_server'" in text or "plugin='nav2_controller::ControllerServer'" in text:
            starting.append(name)
            assert "executable='speed_limit_arbiter_node.py'" in text, name
    assert 'navigation_launch.py' in starting
