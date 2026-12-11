import numpy as np
import pytest

from tools.common import pose_continuity as pc


def _straight(duration, rate=10.0, speed=0.5):
    t = np.arange(0.0, duration, 1.0 / rate)
    return np.stack([t, speed * t, np.zeros_like(t), np.zeros_like(t)], axis=1)


def test_steady_map_odom_has_no_change():
    odom_base = _straight(20.0)
    map_odom = np.array([[0.0, 1.0, 2.0, 0.1], [20.0, 1.0, 2.0, 0.1]])
    changes = pc.window_changes(map_odom, odom_base, window_sec=5.0)
    assert np.nanmax(changes.position_m) == pytest.approx(0.0, abs=1e-9)
    assert np.nanmedian(changes.speed_mps) == pytest.approx(0.5, abs=1e-6)


def test_jump_is_seen_while_it_is_in_the_window():
    odom_base = _straight(30.0)
    # 10 s に map->odom が x へ 0.8 m 跳ぶ
    map_odom = np.array([[float(t), 0.8 if t >= 10 else 0.0, 0.0, 0.0] for t in range(31)])
    changes = pc.window_changes(map_odom, odom_base, window_sec=5.0)
    during = (changes.stamps >= 10.0) & (changes.stamps < 15.0)
    after = changes.stamps >= 16.0
    assert np.all(changes.position_m[during] == pytest.approx(0.8))
    assert np.all(changes.position_m[after] == pytest.approx(0.0))
    rates = pc.exceed_rates(changes, [0.5, 1.0], threshold_rad=0.2)
    assert 0.0 < rates[0.5] < 0.5 and rates[1.0] == 0.0


def test_yaw_change_is_measured_at_the_robot_position():
    # odom の原点から遠い (x = 100 m) ので、map->odom の向きの小さな変化でも、ロボットの位置は大きく動く
    odom_base = np.array([[t, 100.0, 0.0, 0.0] for t in np.arange(0.0, 12.0, 0.1)])
    map_odom = np.array([[float(t), 0.0, 0.0, 0.01 if t >= 6 else 0.0] for t in range(13)])
    changes = pc.window_changes(map_odom, odom_base, window_sec=5.0)
    assert np.nanmax(changes.position_m) == pytest.approx(1.0, abs=0.01)
    assert np.nanmax(changes.yaw_rad) == pytest.approx(0.01, abs=1e-6)
