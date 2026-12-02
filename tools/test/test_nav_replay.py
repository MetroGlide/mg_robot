from datetime import datetime, timezone

import numpy as np
import pytest

from tools.common import nav_replay as nr

T0 = datetime(2026, 11, 29, 5, 48, 50, tzinfo=timezone.utc).timestamp()


def _write_events(path, rows):
    lines = ['time,level,source,node,event,fields']
    lines += [f'{t},INFO,bag,waypoint_sequencer_node,{e},{f}' for t, e, f in rows]
    path.write_text('\n'.join(lines) + '\n')


def test_load_goals_reads_goal_sent_in_time_order(tmp_path):
    csv_path = tmp_path / 'events.csv'
    _write_events(csv_path, [
        ('2026-11-29T14:49:10.000+09:00', 'nav.goal_sent', 'index=84 x=427.68 y=66.22 mode=normal'),
        ('2026-11-29T14:48:50.000+09:00', 'nav.goal_sent', 'index=83 x=429.88 y=83.81 mode=keep_moving'),
        ('2026-11-29T14:49:00.000+09:00', 'sequencer.waypoint_reached', 'index=83'),
    ])
    goals = nr.load_goals(str(csv_path))
    assert [g.index for g in goals] == [83, 84]
    assert goals[0].stamp == pytest.approx(T0)
    assert goals[0].mode == 'keep_moving'
    assert (goals[1].x, goals[1].y) == (427.68, 66.22)


def test_load_orientations(tmp_path):
    path = tmp_path / 'waypoint.yaml'
    path.write_text('version: "2.0"\nwaypoints:\n  - index: 3\n    pose:\n'
                    '      position: {x: 1.0, y: 2.0, z: 0.0}\n'
                    '      orientation: {x: 0.0, y: 0.0, z: 1.0, w: 0.0}\n')
    assert nr.load_orientations(str(path)) == {3: {'x': 0.0, 'y': 0.0, 'z': 1.0, 'w': 0.0}}


def _goals(*stamps):
    return [nr.Goal(s, i, 0.0, 0.0, 'normal') for i, s in enumerate(stamps)]


def test_first_goal_position_starts_from_goal_active_at_start():
    goals = _goals(10.0, 20.0, 30.0)
    assert nr.first_goal_position(goals, 25.0) == 1
    assert nr.first_goal_position(goals, 5.0) == 0


def test_due_goal_sends_only_latest_overdue_goal():
    goals = _goals(10.0, 20.0, 30.0)
    goal, sent = nr.due_goal(goals, 0, 25.0)
    assert goal.index == 1 and sent == 2
    goal, sent = nr.due_goal(goals, 2, 25.0)
    assert goal is None and sent == 2


def test_resolve_start_offset_accepts_seconds_and_iso():
    assert nr.resolve_start_offset('2420', 100.0) == 2420.0
    assert nr.resolve_start_offset('2026-11-29T14:48:50+09:00', T0 - 30.0) == pytest.approx(30.0)
    with pytest.raises(ValueError):
        nr.resolve_start_offset('2026-11-29T14:48:50', T0)
    with pytest.raises(ValueError):
        nr.resolve_start_offset('2026-11-29T14:48:50+09:00', T0 + 1.0)


def test_streaks_split_on_gap_and_clip_window():
    times = [0.0, 0.1, 0.2, 2.0, 2.1, 9.0]
    assert nr.streaks(times, 0.0, 5.0) == [(0.0, 0.2), (2.0, 2.1)]


def test_match_report_compares_with_shifted_chance():
    real = [(10.0, 11.0), (50.0, 52.0), (90.0, 90.5)]
    replay = [(10.2, 11.0), (50.1, 51.0)]
    report = nr.match_report(real, replay, tol=0.5, shifts=(-20.0, 20.0))
    assert report['match_rate'] == pytest.approx(2 / 3)
    assert report['chance_max'] == 0.0


def test_classify_cells_splits_front_side_and_support():
    cells = np.array([[1.0, 0.0], [1.5, 0.1], [0.2, 0.4], [0.2, -0.5], [3.0, 0.0]])
    points = np.array([[1.0, 0.02], [0.2, 0.42]])
    counts = nr.classify_cells(cells, points)
    assert counts['front'] == (1, 1)
    assert counts['side'] == (1, 1)
    assert nr.cause_label(counts) == 'front_seen'
    assert nr.cause_label({'front': (0, 0), 'side': (0, 2)}) == 'side_kept'
    assert nr.cause_label({'front': (0, 0), 'side': (0, 0)}) == 'none_in_regions'


def test_to_base_rotates_into_robot_frame():
    pts = np.array([[1.0, 1.0]])
    out = nr.to_base(pts, (1.0, 0.0, np.pi / 2))
    assert out[0] == pytest.approx([1.0, 0.0])
