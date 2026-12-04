"""load_map の地図の検証の単体テスト。ROS2 不要 (conftest が依存をモックする)。"""
from __future__ import annotations

import pytest
import yaml

from mg_waypoint_navigation.map_check import check_map, check_waypoint_maps
from mg_waypoint_navigation.waypoint import ActionConfig, Waypoint, WaypointList
from mg_waypoint_navigation.waypoint_sequencer.health import waypoints_health

MAP = {
    "image": "map.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0],
    "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25,
}


def _write_map(directory, **changes):
    (directory / "map.pgm").write_bytes(b"")
    path = directory / "map.yaml"
    path.write_text(yaml.safe_dump({**MAP, **changes}))
    return str(path)


def _waypoints(**maps):
    waypoints = WaypointList()
    waypoints.add(Waypoint(index=3, pose=None, on_reached_actions=[
        ActionConfig(type="wait"), ActionConfig(type="load_map", **maps)]))
    return waypoints


def test_valid_map(tmp_path):
    assert check_map(_write_map(tmp_path)) is None


@pytest.mark.parametrize("changes, message", [
    ({"image": "none.pgm"}, "image not found"),
    ({"resolution": None}, "requires resolution"),
    ({"origin": [0.0, 0.0]}, "3 elements"),
])
def test_invalid_map(tmp_path, changes, message):
    assert message in check_map(_write_map(tmp_path, **changes))


def test_path_without_extension_is_not_found(tmp_path):
    path = _write_map(tmp_path)
    assert "not found" in check_map(path[:-len(".yaml")])


def test_errors_name_the_waypoint_and_the_map(tmp_path):
    errors = check_waypoint_maps(_waypoints(
        localization=_write_map(tmp_path), planning="/none/planning.yaml"))
    assert len(errors) == 1
    assert "waypoint index 3: load_map.planning" in errors[0]


def test_map_dir_looks_up_by_file_name(tmp_path):
    _write_map(tmp_path)
    waypoints = _waypoints(planning="/robot/only/map.yaml")
    assert check_waypoint_maps(waypoints)
    assert check_waypoint_maps(waypoints, str(tmp_path)) == []


def test_health():
    assert waypoints_health("", [])[0] == "ok"
    assert waypoints_health("bad file", [])[0] == "error"
    level, _, values = waypoints_health("", ["a", "b"])
    assert level == "error"
    assert list(values.values()) == ["a", "b"]
