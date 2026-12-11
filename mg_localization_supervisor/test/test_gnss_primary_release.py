"""推定器を止めるのをやめたら、GNSS を主に使う状態を戻す対処 (actuators/gnss_primary_release.py) のテスト。"""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from localization_supervisor.core.plugins import resolve_params
from mg_localization_supervisor.actuators import gnss_primary_release
from mg_localization_supervisor.actuators.gnss_primary_release import GnssPrimaryRelease


@pytest.fixture(autouse=True)
def _set_bool(monkeypatch):
    """std_srvs/SetBool の代わり (送った値を読む)。"""
    monkeypatch.setattr(gnss_primary_release, 'SetBool', SimpleNamespace(Request=lambda data: SimpleNamespace(data=data)))


class _Future:
    def __init__(self, success=True, done=True):
        self.success = success
        self._done = done

    def done(self):
        return self._done

    def result(self):
        return SimpleNamespace(success=self.success)


def _actuator(ready=True, future=None):
    node = MagicMock()
    clock = {'t': 0.0}
    node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(nanoseconds=int(clock['t'] * 1e9))
    client = node.create_client.return_value
    client.service_is_ready.return_value = ready
    client.call_async.return_value = future or _Future()
    params = resolve_params(GnssPrimaryRelease, {'retry_sec': 2.0}, 'test')
    return GnssPrimaryRelease('gnss_primary_release', params, node), client, clock


def _step(actuator, *by):
    actuator.apply(SimpleNamespace(suspended_by=list(by)))


def test_nothing_is_sent_without_a_suspension():
    actuator, client, _ = _actuator()
    for _ in range(3):
        _step(actuator)
    client.call_async.assert_not_called()


def test_nothing_is_sent_while_suspended():
    actuator, client, _ = _actuator()
    _step(actuator)
    _step(actuator, 'waypoint')
    _step(actuator, 'waypoint')
    client.call_async.assert_not_called()


def test_false_is_sent_once_when_the_suspension_ends():
    actuator, client, _ = _actuator()
    _step(actuator, 'waypoint')
    _step(actuator)
    _step(actuator)
    _step(actuator)
    assert client.call_async.call_count == 1
    assert client.call_async.call_args.args[0].data is False


def test_unavailable_service_is_retried():
    actuator, client, clock = _actuator(ready=False)
    _step(actuator, 'waypoint')
    _step(actuator)
    client.call_async.assert_not_called()
    client.service_is_ready.return_value = True
    clock['t'] = 1.0
    _step(actuator)
    client.call_async.assert_not_called()
    clock['t'] = 2.5
    _step(actuator)
    assert client.call_async.call_count == 1


def test_failed_call_is_retried():
    actuator, client, clock = _actuator(future=_Future(success=False))
    _step(actuator, 'waypoint')
    _step(actuator)
    clock['t'] = 0.5
    _step(actuator)
    assert client.call_async.call_count == 1
    clock['t'] = 2.5
    _step(actuator)
    assert client.call_async.call_count == 2


def test_new_suspension_cancels_the_release():
    actuator, client, clock = _actuator(ready=False)
    _step(actuator, 'waypoint')
    _step(actuator)
    _step(actuator, 'waypoint')
    client.service_is_ready.return_value = True
    clock['t'] = 5.0
    _step(actuator, 'waypoint')
    client.call_async.assert_not_called()
