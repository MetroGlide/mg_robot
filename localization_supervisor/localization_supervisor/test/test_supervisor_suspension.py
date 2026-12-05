"""推定器を外から止めている間 (設定の suspension) の、自己位置監視と AMCL 検証ゲートの扱いのテスト。

部屋の中を円を描いて走るロボット (test_supervisor_gate と同じ) で、ウェイポイントが AMCL を止めている間を
set_suspension で知らせる。
"""
import copy

import pytest

from localization_supervisor.core.config import parse_config
from localization_supervisor.core.motion_gate import GateState
from localization_supervisor.core.plugins import ConfigError
from localization_supervisor.core.state_machine import State
from localization_supervisor.core.status import status_view
from localization_supervisor.core.interfaces import MotionSample, PoseSample, Status
from localization_supervisor.core.supervisor import Supervisor, make_store
from localization_supervisor.core.suspension import SuspensionConfig, suspended_by

from supervisor_test_helpers import cov
from test_motion_gate import truth
from test_supervisor_gate import RAW, Sim

SUSPENSION = {'topic': '/gate/state', 'requesters': ['waypoint'], 'disabled_detectors': ['amcl_gnss']}


def _raw(gate=True):
    raw = copy.deepcopy(RAW)
    raw['detectors']['ekf_gnss'] = {'type': 'pose_consistency', 'sources': {'a': 'ekf', 'b': 'gnss'},
                                    'params': {'metric': 'distance', 'threshold': 1.0}}
    raw['residuals'] = {'gnss_vs_ekf': {'a': 'gnss', 'b': 'ekf', 'min_samples': 2}}
    raw['suspension'] = copy.deepcopy(SUSPENSION)
    # このロボットと同じく、補正は走りながらその場でかける
    raw['gate']['settings'] = dict(raw['gate']['settings'], hold_enabled=False)
    if not gate:
        raw['gate'] = dict(raw['gate'], enabled=False)
    return raw


def _opened(raw=None):
    sim = Sim(raw or _raw())
    sim.run(4.0)
    assert sim.supervisor.gate.state == GateState.OPEN
    sim.run(14.0)
    return sim


def _suspend(sim, by=('waypoint',)):
    sim.supervisor.set_suspension(sim.t, list(by))


def test_suspended_by_keeps_only_the_configured_requesters():
    config = SuspensionConfig('/gate/state', ['waypoint'])
    assert suspended_by(['supervisor', 'waypoint'], config) == ['waypoint']
    assert suspended_by(['supervisor'], config) == []


def test_suspension_disables_the_listed_checks_and_does_not_recover():
    """AMCL を止めている間は、AMCL がずれても異常とせず、状態は NORMAL のまま。外した判定は判定できないとして出す。"""
    sim = _opened()
    _suspend(sim)
    sim.amcl_offset = (0.0, 3.0, 0.0)
    results = sim.run(10.0)
    assert all(r.state == State.NORMAL for r in results)
    assert not any(r.directives for r in results)
    assert not sim.events('pose_reset')
    last = results[-1]
    assert last.evidences['amcl_gnss'].status == Status.UNKNOWN
    assert last.evidences['ekf_gnss'].status == Status.NORMAL
    assert last.gate.state == GateState.SUSPENDED and not last.gate.gate_open
    assert not last.trusted
    view = status_view(last, sim.config, '')
    assert view.state == State.NORMAL and view.suspended_by == ['waypoint']
    assert [e.fields['by'] for e in sim.events('estimator_suspended')] == ['waypoint']


def test_suspension_keeps_the_remaining_checks_as_notices():
    """残した判定は異常を出すが (通知)、総合は進めないので、状態は NORMAL のまま。"""
    sim = _opened()
    _suspend(sim)
    sim.ekf_offset = (0.0, 3.0, 0.0)
    results = sim.run(10.0)
    assert results[-1].evidences['ekf_gnss'].status == Status.ANOMALY
    assert any(e.fields['check'] == 'ekf_gnss' for e in sim.events('check_changed'))
    assert all(r.state == State.NORMAL for r in results)
    assert not any(r.directives for r in results)


def test_suspension_stops_learning_the_residual_scale():
    """止めている間は信頼できる周期としないので、残差の標本を増やさない (倍率は止める前の値を保つ)。"""
    sim = _opened()
    before = sim.results[-1].residuals['gnss_vs_ekf']
    assert before.count > 0
    _suspend(sim)
    results = sim.run(5.0)
    assert all(r.residuals['gnss_vs_ekf'].count <= before.count for r in results)
    assert results[-1].residuals['gnss_vs_ekf'].scale == pytest.approx(before.scale)


def test_suspension_ends_a_recovery_and_returns_to_normal():
    sim = _opened()
    sim.supervisor.machine.state = State.RECOVERING
    sim.supervisor.machine.blame = 'amcl'
    sim.supervisor._reinit_pending = True
    _suspend(sim)
    sim.run(2.0)
    assert sim.supervisor.state == State.NORMAL
    changed = sim.events('state_changed')
    assert changed and changed[-1].fields['reason'] == 'suspended'
    assert sim.events('estimator_suspended')[0].fields['state'] == 'RECOVERING'


def test_resume_relocates_by_the_gate_and_shows_the_verify_result():
    """やめたら、AMCL 検証ゲートが照合で決めて推定器と融合の結果を補正し、検証要求の結果として状態に出す。"""
    sim = _opened()
    _suspend(sim)
    sim.run(4.0)
    sim.amcl_offset = (0.0, 2.0, 0.0)
    sim.ekf_offset = (0.0, 0.4, 0.0)
    sim.run(1.0)
    sim.supervisor.set_suspension(sim.t, [])
    results = sim.run(4.0)
    assert sim.events('estimator_resumed')
    number = sim.events('gate_resumed')[0].fields['verify_id']
    view = status_view(results[-1], sim.config, '')
    assert (view.verify_id, view.verify_result) == (number, 'relocated')
    assert view.suspended_by == []
    assert any(d.kind == 'reinit' and d.targets == 'all' for r in results for d in r.directives)
    assert sim.supervisor.gate.state == GateState.OPEN
    assert results[-1].evidences['amcl_gnss'].status != Status.UNKNOWN or results[-1].in_grace


def test_other_requesters_do_not_suspend():
    sim = _opened()
    sim.supervisor.set_suspension(sim.t, [])
    sim.run(1.0)
    assert sim.supervisor.gate.state == GateState.OPEN
    assert not sim.events('estimator_suspended')


def test_suspension_without_the_gate_still_disables_checks():
    config = parse_config(_raw(gate=False))
    supervisor = Supervisor(config)
    store = make_store(config)
    results = []
    for i in range(1, 15):
        t = float(i)
        true = truth(t)
        # 止めた後は AMCL だけが 3 m ずれる
        amcl = (true[0], true[1] + (3.0 if i > 4 else 0.0), true[2])
        store.add_motion('odom', MotionSample(t, true))
        store.add_pose('amcl', PoseSample(t, amcl, cov()))
        store.add_pose('ekf', PoseSample(t, true, cov()))
        store.add_pose('gnss', PoseSample(t, (true[0], true[1], 0.0), cov(0.2)))
        if i == 4:
            supervisor.set_suspension(t, ['waypoint'])
        results.append(supervisor.step(store.snapshot(t)))
    assert results[-1].gate is None
    assert results[-1].evidences['amcl_gnss'].status == Status.UNKNOWN
    assert all(r.state == State.NORMAL for r in results)
    assert not any(r.trusted for r in results[4:])


def test_without_the_suspension_section_set_suspension_does_nothing():
    sim = _opened(copy.deepcopy(RAW))
    _suspend(sim)
    sim.run(1.0)
    assert sim.supervisor.gate.state == GateState.OPEN
    assert sim.supervisor.suspended_by == []


def test_profiles_cannot_change_the_suspension():
    with pytest.raises(ConfigError, match='suspension'):
        parse_config(_raw(), profile='p', profiles={'p': {'suspension': {'topic': '/x', 'requesters': ['y']}}})


@pytest.mark.parametrize('body, message', [
    ({'requesters': ['waypoint']}, 'suspension.topic'),
    ({'topic': '/gate/state'}, 'suspension.requesters'),
    ({'topic': '/gate/state', 'requesters': ['waypoint'], 'disabled_detectors': ['nope']}, 'unknown detector'),
    ({'topic': '/gate/state', 'requesters': ['waypoint'], 'extra': 1}, 'extra'),
])
def test_config_checks_the_suspension(body, message):
    raw = _raw()
    raw['suspension'] = body
    with pytest.raises(ConfigError, match=message):
        parse_config(raw)


def test_supervisor_builds_with_the_robot_suspension():
    config = parse_config(_raw())
    assert config.suspension.requesters == ['waypoint']
    assert Supervisor(config).suspended_by == []


def _reseed_raw():
    raw = _raw()
    raw['conduct'] = {}
    return raw


def _reseed_directives(results):
    return [d for r in results for d in r.directives if d.kind == 'reinit']


def test_reseed_while_suspended_replaces_the_resume_match():
    """止めている間の撒き直しは予約され、やめたときに照合せず、融合の結果の周りに推定器だけを撒き直して開ける。"""
    sim = _opened(_reseed_raw())
    _suspend(sim)
    sim.run(4.0)
    sim.amcl_offset = (0.0, 3.0, 0.0)
    sim.ekf_offset = (0.0, 0.5, 0.0)
    sim.run(1.0)
    ok, message = sim.supervisor.reseed_estimator(sim.t, 2.5, 0.3)
    assert ok and 'reserved' in message
    sim.run(0.5)
    assert sim.events('reseed_requested')[-1].fields['reserved'] is True
    sim.supervisor.set_suspension(sim.t, [])
    results = sim.run(1.0)
    directives = _reseed_directives(results)
    assert len(directives) == 1 and directives[0].targets == 'estimator'
    assert directives[0].candidate.cov[0, 0] == pytest.approx(2.5 ** 2)
    assert directives[0].candidate.cov[2, 2] == pytest.approx(0.3 ** 2)
    # 融合の結果は動かさず、推定器を融合の結果に合わせる
    assert sim.ekf_offset == (0.0, 0.5, 0.0)
    assert sim.amcl_offset == pytest.approx(sim.ekf_offset, abs=0.05)
    assert sim.supervisor.gate.state == GateState.OPEN
    assert sim.events('gate_resumed')[-1].fields['reseed'] is True
    assert sim.events('pose_reset')[-1].fields['how'] == 'reseed'
    assert not any(r.gate.request is not None and r.gate.request.reason == 'resume' for r in results)


def test_reseed_is_suspect_with_its_spread_until_confirmed():
    """撒き直した後は、照合で確かめるまで疑義に置き、撒き直しの広さを誤差の見込みにする。"""
    raw = _reseed_raw()
    raw['gate']['settings'] = dict(raw['gate']['settings'], confirm_distance_m=5.0)
    sim = _opened(raw)
    _suspend(sim)
    sim.run(2.0)
    sim.supervisor.reseed_estimator(sim.t, 2.5, 0.3)
    sim.supervisor.set_suspension(sim.t, [])
    results = sim.run(1.0)
    conduct = results[-1].conduct
    assert conduct.situation.value == 'suspect'
    assert conduct.possible_error_m >= 2.5
    # 開いたままの確かめ (confirm_distance_m ごと) で戻る
    sim.run(30.0)
    assert sim.events('pose_confirmed')
    assert sim.supervisor.gate.reseed_error_m is None
    assert sim.results[-1].conduct.situation.value == 'normal'


def test_reseed_while_open_is_applied_at_once():
    sim = _opened(_reseed_raw())
    sim.amcl_offset = (0.0, 2.0, 0.0)
    ok, message = sim.supervisor.reseed_estimator(sim.t, 1.0, 0.2)
    assert ok and message == 'reseeding'
    directives = _reseed_directives(sim.run(0.5))
    assert [d.targets for d in directives] == ['estimator']
    assert sim.amcl_offset == pytest.approx(sim.ekf_offset, abs=0.05)


def test_reseed_spread_is_capped():
    sim = _opened(_reseed_raw())
    sim.supervisor.reseed_estimator(sim.t, 50.0, 3.0)
    directive = _reseed_directives(sim.run(0.5))[0]
    settings = sim.supervisor.gate.settings
    assert directive.candidate.cov[0, 0] == pytest.approx(settings.reseed_max_std_m ** 2)
    assert directive.candidate.cov[2, 2] == pytest.approx(settings.reseed_max_std_yaw_rad ** 2)


def test_reseed_reservation_expires_and_the_resume_matches_as_before():
    sim = _opened(_reseed_raw())
    _suspend(sim)
    sim.run(1.0)
    sim.supervisor.reseed_estimator(sim.t, 2.5, 0.3)
    sim.run(sim.supervisor.gate.settings.reseed_expire_sec + 1.0)
    assert sim.events('reseed_dropped')[-1].fields['reason'] == 'expired'
    sim.supervisor.set_suspension(sim.t, [])
    results = sim.run(4.0)
    assert not [d for d in _reseed_directives(results) if d.targets == 'estimator']
    assert sim.events('gate_resumed')[-1].fields['verify_id'] is not None


def test_reseed_is_refused_without_the_gate_or_with_a_bad_spread():
    supervisor = Supervisor(parse_config(_raw(gate=False)))
    assert supervisor.reseed_estimator(0.0, 2.5, 0.3) == (False, 'gate disabled')
    sim = _opened(_reseed_raw())
    assert sim.supervisor.reseed_estimator(sim.t, 0.0, 0.3)[0] is False
