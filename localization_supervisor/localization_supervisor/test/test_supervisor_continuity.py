"""姿勢の連続性 (直近の窓の間に跳んでいないか) のテスト。"""
import pytest

from localization_supervisor.core.config import ConfigError, parse_config
from localization_supervisor.core.continuity import ContinuityChecker, ContinuityConfig
from localization_supervisor.core.geometry import compose
from localization_supervisor.core.status import status_view
from localization_supervisor.core.supervisor import Supervisor, make_store

from supervisor_test_helpers import Drive, pose_sample
from test_supervisor_safety import _raw

CONTINUITY = {'pose': 'gnss', 'motion': 'odom', 'window_sec': 4.0, 'threshold_m': 0.3, 'threshold_rad': 0.1}


def _feed(store, drive, t, offset=(0.0, 0.0, 0.0)):
    store.add_motion('odom', drive.motion(t))
    store.add_pose('gnss', pose_sample(t, compose(drive.map(t), offset)))
    store.add_pose('amcl', pose_sample(t, compose(drive.map(t), offset)))


def _checker_run(offsets):
    """offsets[t]: その時刻の姿勢に重ねるずれ (map->odom の変化)。各時刻の判定を返す。"""
    config = parse_config(_raw(continuity=CONTINUITY))
    store = make_store(config)
    checker = ContinuityChecker(config.continuity)
    drive = Drive()
    results = []
    for t, offset in enumerate(offsets):
        _feed(store, drive, float(t), offset)
        results.append(checker.check(store.snapshot(float(t))))
    return results


def test_steady_pose_is_continuous_once_the_window_is_covered():
    results = _checker_run([(0.0, 0.0, 0.0)] * 8)
    # 窓 (4 s) に満たない起動直後は連続としない
    assert [r.continuous for r in results[:4]] == [False] * 4
    assert all(r.continuous for r in results[4:])
    assert results[-1].jump_m == pytest.approx(0.0, abs=1e-6)


def test_jump_in_the_window_is_not_continuous_until_it_leaves_the_window():
    offsets = [(0.0, 0.0, 0.0)] * 6 + [(0.8, 0.0, 0.0)] * 8
    results = _checker_run(offsets)
    assert results[5].continuous
    # 跳んだ後、窓の中に跳ぶ前の標本が残る間は連続でない
    assert not any(r.continuous for r in results[6:10])
    assert results[6].jump_m == pytest.approx(0.8, abs=0.01)
    assert results[-1].continuous


def test_slow_drift_within_the_threshold_is_continuous():
    offsets = [(0.02 * t, 0.0, 0.0) for t in range(12)]
    results = _checker_run(offsets)
    assert all(r.continuous for r in results[4:])


def test_yaw_jump_is_not_continuous():
    offsets = [(0.0, 0.0, 0.0)] * 6 + [(0.0, 0.0, 0.3)] * 2
    results = _checker_run(offsets)
    assert results[5].continuous and not results[6].continuous


def test_stale_pose_is_not_continuous():
    config = parse_config(_raw(continuity=CONTINUITY))
    store = make_store(config)
    checker = ContinuityChecker(config.continuity)
    drive = Drive()
    for t in range(6):
        _feed(store, drive, float(t))
        checker.check(store.snapshot(float(t)))
    store.add_motion('odom', drive.motion(10.0))
    result = checker.check(store.snapshot(10.0))
    assert not result.continuous and result.jump_m == -1.0


def test_continuity_config_is_validated():
    assert parse_config(_raw(continuity=CONTINUITY)).continuity == ContinuityConfig(**{
        **CONTINUITY, 'max_age_sec': ContinuityConfig.max_age_sec})
    assert parse_config(_raw()).continuity is None
    with pytest.raises(ConfigError, match='continuity.motion'):
        parse_config(_raw(continuity={**CONTINUITY, 'motion': 'gnss'}))
    with pytest.raises(ConfigError, match='continuity'):
        parse_config(_raw(continuity={**CONTINUITY, 'unknown': 1.0}))


def test_supervisor_reports_pose_continuous_in_the_status():
    config = parse_config(_raw(continuity=CONTINUITY))
    supervisor = Supervisor(config)
    store = make_store(config)
    drive = Drive()
    views = []
    for t in range(8):
        _feed(store, drive, float(t), (0.8, 0.0, 0.0) if t >= 6 else (0.0, 0.0, 0.0))
        views.append(status_view(supervisor.step(store.snapshot(float(t))), config, ''))
    assert views[5].pose_continuous
    assert not views[6].pose_continuous


def test_without_continuity_config_the_status_is_not_continuous():
    config = parse_config(_raw())
    supervisor = Supervisor(config)
    store = make_store(config)
    drive = Drive()
    for t in range(6):
        _feed(store, drive, float(t))
        view = status_view(supervisor.step(store.snapshot(float(t))), config, '')
    assert supervisor.continuity is None and not view.pose_continuous
