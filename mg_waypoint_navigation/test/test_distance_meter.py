import pytest

from mg_waypoint_navigation.waypoint_sequencer.distance_meter import DistanceMeter


def test_accumulates_path_length_including_backward():
    meter = DistanceMeter()
    for x, y in [(5.0, 5.0), (6.0, 5.0), (6.0, 6.0), (6.0, 5.5)]:
        meter.update(x, y, counting=True)
    assert meter.distance == pytest.approx(2.5)


def test_movement_while_not_counting_is_not_added_on_resume():
    meter = DistanceMeter()
    meter.update(0.0, 0.0, counting=True)
    meter.update(1.0, 0.0, counting=True)
    meter.update(2.0, 0.0, counting=False)
    meter.update(2.5, 0.0, counting=True)
    assert meter.distance == pytest.approx(1.5)


def test_position_jump_is_ignored():
    meter = DistanceMeter()
    meter.update(0.0, 0.0, counting=True)
    meter.update(100.0, 0.0, counting=True)
    meter.update(100.5, 0.0, counting=True)
    assert meter.distance == pytest.approx(0.5)


def test_reset_returns_previous_distance_and_continues():
    meter = DistanceMeter()
    meter.update(0.0, 0.0, counting=True)
    meter.update(1.0, 0.0, counting=True)
    assert meter.reset() == pytest.approx(1.0)
    assert meter.distance == 0.0
    meter.update(1.5, 0.0, counting=True)
    assert meter.distance == pytest.approx(0.5)
