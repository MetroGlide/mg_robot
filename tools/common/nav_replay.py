"""ナビの再生 (nav_replay.sh) のゴールの読み込みと、実機との比べ方。ROS に依存しない。

- ゴール: イベントログ (make log-events の CSV) の nav.goal_sent と、waypoint.yaml の向き
- 停止の連続: RPP の衝突の予測の警告の時刻を、間が空くまでを 1 つにまとめる
- 一致率: 実機の停止の連続のうち、再生でも重なる停止があった割合。再生の時刻をずらしたとき (偶然の一致) と並べる
- 致死セルの分け方: ロボット座標の前方・横の箱と、今のセンサの点が近くにあるか
"""
import csv
import math
from dataclasses import dataclass
from datetime import datetime
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import yaml

# RPP の衝突の予測の警告 (controller_server。制御の周期ごとに出る)
COLLISION_WARNING = 'detected collision ahead'
# 停止の連続とみなす警告の間隔の上限 [s] (制御の周期より十分長く)
STREAK_GAP_SEC = 0.6
# 致死のコスト (nav2_msgs/Costmap) と、OccupancyGrid に直した値
LETHAL_RAW = 254
LETHAL_GRID = 100


@dataclass(frozen=True)
class Goal:
    stamp: float
    index: int
    x: float
    y: float
    mode: str


def resolve_start_offset(text: str, bag_start_sec: float) -> float:
    """再生の始まりを、bag の先頭からの経過秒にする。

    text は経過秒 (例: 2420) か、タイムゾーンつきの ISO 8601 の時刻 (例: 2026-11-29T14:48:50+09:00)。
    """
    try:
        return float(text)
    except ValueError:
        pass
    when = datetime.fromisoformat(text)
    if when.tzinfo is None:
        raise ValueError(f'時刻にタイムゾーンがありません: {text}')
    offset = when.timestamp() - bag_start_sec
    if offset < 0:
        raise ValueError(f'bag の先頭より前の時刻です: {text}')
    return offset


def load_goals(events_csv: str) -> List[Goal]:
    """make log-events FORMAT=csv の nav.goal_sent を、時刻順のゴールにする。"""
    goals = []
    with open(events_csv) as f:
        for row in csv.DictReader(f):
            if row['event'] != 'nav.goal_sent':
                continue
            fields = dict(kv.split('=', 1) for kv in row['fields'].split() if '=' in kv)
            goals.append(Goal(datetime.fromisoformat(row['time']).timestamp(), int(fields['index']),
                              float(fields['x']), float(fields['y']), fields.get('mode', 'normal')))
    goals.sort(key=lambda g: g.stamp)
    return goals


def load_orientations(waypoint_yaml: str) -> Dict[int, Dict[str, float]]:
    """waypoint.yaml の index ごとの向き (四元数)。"""
    with open(waypoint_yaml) as f:
        data = yaml.safe_load(f)
    return {int(w['index']): w['pose']['orientation'] for w in data['waypoints']}


def due_goal(goals: Sequence[Goal], sent: int, now: float) -> Tuple[Optional[Goal], int]:
    """now までに送るべきゴールのうち最後のものと、次に見る位置。

    sent は送り終えたゴールの数。準備が遅れて時刻を過ぎたゴールが複数あれば、最後のものだけ送る。
    """
    due = sent
    while due < len(goals) and goals[due].stamp <= now:
        due += 1
    if due == sent:
        return None, sent
    return goals[due - 1], due


def first_goal_position(goals: Sequence[Goal], now: float) -> int:
    """再生の始まり (now) の時点で有効だったゴールの位置。それより前のゴールは送らない。"""
    earlier = [i for i, g in enumerate(goals) if g.stamp <= now]
    return earlier[-1] if earlier else 0


def streaks(times: Iterable[float], t0: float, t1: float, gap: float = STREAK_GAP_SEC) -> List[Tuple[float, float]]:
    """[t0, t1] の時刻を、間が gap 未満のものを 1 つの連続 (始まり, 終わり) にまとめる。"""
    out: List[List[float]] = []
    for t in sorted(times):
        if t < t0 or t > t1:
            continue
        if out and t - out[-1][1] < gap:
            out[-1][1] = t
        else:
            out.append([t, t])
    return [(a, b) for a, b in out]


def overlaps(a: Tuple[float, float], others: Sequence[Tuple[float, float]], tol: float, shift: float = 0.0) -> bool:
    return any(x + shift - tol <= a[1] and a[0] <= y + shift + tol for x, y in others)


def match_rate(real: Sequence[Tuple[float, float]], replay: Sequence[Tuple[float, float]], tol: float,
               shift: float = 0.0) -> float:
    """実機の停止の連続のうち、再生の停止 (shift だけずらす) と tol 以内で重なる割合。"""
    if not real:
        return float('nan')
    return sum(overlaps(r, replay, tol, shift) for r in real) / len(real)


def match_report(real: Sequence[Tuple[float, float]], replay: Sequence[Tuple[float, float]],
                 tol: float = 0.5, shifts: Sequence[float] = (-60, -40, -20, 20, 40, 60)) -> Dict[str, float]:
    """一致率と、再生の時刻をずらしたときの一致率 (偶然の一致) の範囲。"""
    chance = [match_rate(real, replay, tol, s) for s in shifts]
    return {
        'real_streaks': len(real), 'replay_streaks': len(replay),
        'match_rate': match_rate(real, replay, tol),
        'chance_min': min(chance) if chance else float('nan'),
        'chance_max': max(chance) if chance else float('nan'),
    }


def to_base(points_xy: np.ndarray, pose: Tuple[float, float, float]) -> np.ndarray:
    """odom などの座標の点を、ロボットの姿勢 (x, y, yaw) から見た座標にする。"""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx = points_xy[:, 0] - x
    dy = points_xy[:, 1] - y
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


@dataclass(frozen=True)
class CellRegions:
    """ロボット座標の前方と横の箱 [m]。横は |y| が front_half_width 以上 side_half_width 未満。"""
    front_x: Tuple[float, float] = (0.40, 2.0)
    front_half_width: float = 0.35
    side_x: Tuple[float, float] = (-0.30, 2.0)
    side_half_width: float = 0.60
    support_m: float = 0.10


def classify_cells(cells_base: np.ndarray, sensor_points_base: np.ndarray,
                   regions: CellRegions = CellRegions()) -> Dict[str, Tuple[int, int]]:
    """前方と横の致死セルを、今のセンサの点が support_m 以内にある (見えている) / ない (残っている) で数える。"""
    x, y = cells_base[:, 0], cells_base[:, 1]
    front = (x > regions.front_x[0]) & (x < regions.front_x[1]) & (np.abs(y) < regions.front_half_width)
    side = ((x > regions.side_x[0]) & (x < regions.side_x[1]) & (np.abs(y) >= regions.front_half_width)
            & (np.abs(y) < regions.side_half_width))
    out = {}
    for name, mask in (('front', front), ('side', side)):
        cells = cells_base[mask]
        if len(cells) == 0:
            out[name] = (0, 0)
            continue
        if len(sensor_points_base):
            d = np.min(np.hypot(cells[:, None, 0] - sensor_points_base[None, :, 0],
                                cells[:, None, 1] - sensor_points_base[None, :, 1]), axis=1)
        else:
            d = np.full(len(cells), np.inf)
        seen = int((d <= regions.support_m).sum())
        out[name] = (seen, len(cells) - seen)
    return out


def cause_label(counts: Dict[str, Tuple[int, int]]) -> str:
    """停止の始まりの致死セルの分け方の名前。前方を優先する。"""
    front_seen, front_kept = counts['front']
    side_seen, side_kept = counts['side']
    if front_seen:
        return 'front_seen'
    if front_kept:
        return 'front_kept'
    if side_seen:
        return 'side_seen'
    if side_kept:
        return 'side_kept'
    return 'none_in_regions'
