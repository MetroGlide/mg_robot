"""
WaypointsLoader の検証ロジックの単体テスト。
ROS2 不要: conftest.py が ROS2 依存を sys.modules でモックする。
"""
from __future__ import annotations

import sys
from types import SimpleNamespace

import pytest
import yaml

from mg_waypoint_navigation.waypoint import WaypointFileError, WaypointsLoader


def _pose(x=0.0, y=0.0):
    return {
        "position": {"x": x, "y": y, "z": 0.0},
        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    }


def _load(tmp_path, waypoints):
    path = tmp_path / "waypoints.yaml"
    path.write_text(yaml.safe_dump({"version": "2.0", "waypoints": waypoints}))
    return WaypointsLoader(str(path)).load()


def test_valid_file(tmp_path):
    wl = _load(tmp_path, [
        {"index": 1, "pose": _pose(), "on_reached_actions": [
            {"type": "service", "service": "/foo",
             "srv_module": "std_srvs.srv", "srv_class": "SetBool"},
            {"type": "set_navigation_mode", "mode": "queue_wait"},
            {"type": "set_navigation_mode", "mode": "keep_moving"},
            {"type": "set_speed_limit", "speed_mps": 0.3},
            {"type": "set_speed_limit", "speed_mps": 0},
        ]},
        {"index": 0, "pose": _pose()},
    ])
    assert [w.index for w in wl.get_all()] == [0, 1]
    actions = wl.get(1).on_reached_actions
    assert [a.speed_mps for a in actions if a.type == "set_speed_limit"] == [0.3, 0]
    assert actions[3].to_dict() == {"type": "set_speed_limit", "speed_mps": 0.3}


@pytest.mark.parametrize("action", [
    {"type": "unknown"},
    {"type": "service", "service": "/foo", "srv_module": "std_srvs.srv"},
    {"type": "service", "service": "/foo",
     "srv_module": "no_such_package.srv", "srv_class": "Foo"},
    {"type": "publish", "msg_module": "std_msgs.msg", "msg_class": "String"},
    {"type": "load_map"},
    {"type": "wait", "countdown_ms": -1},
    {"type": "set_navigation_mode", "mode": "fast"},
    {"type": "set_speed_limit"},
    {"type": "set_speed_limit", "speed_mps": -0.1},
    {"type": "set_speed_limit", "speed_mps": "slow"},
    {"type": "set_speed_limit", "speed_mps": True},
    {"type": "set_speed_limit", "speed_mps": float("nan")},
])
def test_invalid_action_is_rejected(tmp_path, action):
    with pytest.raises(ValueError, match="waypoint index 0"):
        _load(tmp_path, [
            {"index": 0, "pose": _pose(), "on_reached_actions": [action]},
        ])


class _StrictMessage:
    """ROS メッセージと同じく、未知のフィールドと型の誤りを拒否する。"""
    __slots__ = ("_data",)

    @property
    def data(self):
        return self._data

    @data.setter
    def data(self, value):
        assert isinstance(value, bool), "The 'data' field must be of type 'bool'"
        self._data = value


@pytest.mark.parametrize("fields, valid", [
    ({"data": True}, True),
    (None, True),
    ({"dat": True}, False),
    ({"data": "true"}, False),
    (["data"], False),
])
def test_message_fields_are_checked(tmp_path, monkeypatch, fields, valid):
    monkeypatch.setitem(sys.modules, "strict_msgs", SimpleNamespace(
        Msg=_StrictMessage, Srv=SimpleNamespace(Request=_StrictMessage)))
    for action in (
        {"type": "service", "service": "/foo", "srv_module": "strict_msgs",
         "srv_class": "Srv", "request": fields},
        {"type": "publish", "topic": "/foo", "msg_module": "strict_msgs",
         "msg_class": "Msg", "data": fields},
    ):
        waypoints = [
            {"index": 0, "pose": _pose(), "on_reached_actions": [action]}]
        if valid:
            _load(tmp_path, waypoints)
        else:
            with pytest.raises(WaypointFileError, match="invalid"):
                _load(tmp_path, waypoints)


@pytest.mark.parametrize("change", [
    {"pose": None},
    {"pose": {"position": {"x": 0.0}, "orientation": {"w": 1.0}}},
    {"pose": _pose(x="a")},
    {"pose": _pose(x=float("nan"))},
    {"pose": {"position": {"x": 0.0, "y": 0.0},
              "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}}},
    {"navigation": {"through_tolerance": "3 m"}},
    {"navigation": {"is_through_point": "false"}},
    {"on_reached_actions": None},
    {"on_reached_actions": [{"countdown_ms": 1}]},
])
def test_invalid_structure_is_rejected(tmp_path, change):
    with pytest.raises(WaypointFileError, match="waypoint index 0"):
        _load(tmp_path, [{"index": 0, "pose": _pose(), **change}])


def test_integer_numbers_become_floats(tmp_path):
    wl = _load(tmp_path, [{"index": 0, "pose": _pose(x=1),
                           "navigation": {"through_tolerance": 3}}])
    assert isinstance(wl.get(0).navigation.through_tolerance, float)


def test_all_errors_are_reported_with_readable_waypoints(tmp_path):
    with pytest.raises(WaypointFileError) as e:
        _load(tmp_path, [
            {"index": 0, "pose": None, "on_reached_actions": [
                {"type": "unknown"}, {"type": "load_map", "planning": "a.yaml"}]},
            {"index": 1, "pose": _pose(), "on_reached_actions": [{"type": "load_map"}]},
        ])
    assert len(e.value.errors) == 3
    assert [a.planning for a in e.value.waypoints.get(0).on_reached_actions] == ["a.yaml"]


@pytest.mark.parametrize("indices", [[0, 2], [0, 0], [1, 2]])
def test_non_contiguous_indices_are_rejected(tmp_path, indices):
    with pytest.raises(ValueError, match="indices"):
        _load(tmp_path, [{"index": i, "pose": _pose()} for i in indices])


def test_no_warnings_for_well_spaced_waypoints(tmp_path):
    wl = _load(tmp_path, [
        {"index": 0, "pose": _pose(0.0)},
        {"index": 1, "pose": _pose(10.0),
         "navigation": {"is_through_point": False}},
    ])
    assert wl.warnings == []


def test_warns_close_through_point(tmp_path):
    wl = _load(tmp_path, [
        {"index": 0, "pose": _pose(0.0)},
        {"index": 1, "pose": _pose(2.0)},
        {"index": 2, "pose": _pose(20.0),
         "navigation": {"is_through_point": False}},
    ])
    assert len(wl.warnings) == 1
    assert "waypoint 1" in wl.warnings[0]


def test_warns_through_point_with_actions_and_last(tmp_path):
    wl = _load(tmp_path, [
        {"index": 0, "pose": _pose(0.0),
         "on_reached_actions": [{"type": "amcl_reset"}]},
        {"index": 1, "pose": _pose(10.0)},
    ])
    assert any("on_reached_actions" in w for w in wl.warnings)
    assert any("last waypoint 1" in w for w in wl.warnings)
