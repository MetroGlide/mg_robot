"""姿勢の連続性 (自己位置監視の continuity) の評価の計算 ※numpy のみ

自己位置監視は、map->odom の直近の窓の中の標本から、今の map->odom がしきい値より変わっていなければ
「連続」とする (localization_supervisor/core/continuity.py)。走行の記録の map->odom と odom->base から、
同じ量 (窓の中の変化の最大を、今のロボットの位置で測ったもの) を周期ごとに求め、しきい値を決めるのに使う。
"""
from dataclasses import dataclass
from typing import Dict, List, Sequence

import numpy as np

from tools.common import loc_metrics as lm


@dataclass
class WindowChanges:
    stamps: np.ndarray  # 周期の時刻 [s]
    position_m: np.ndarray  # 窓の中の標本からの位置の変化の最大
    yaw_rad: np.ndarray  # 同じく向き
    speed_mps: np.ndarray  # その周期のロボットの速さ (odom->base の差分)


def window_changes(map_odom: np.ndarray, odom_base: np.ndarray, window_sec: float,
                   period_sec: float = 1.0) -> WindowChanges:
    """map_odom、odom_base: (時刻, x, y, yaw) の並び (時刻の順)。周期ごとに、窓の中の map->odom の標本から
    今の map->odom への変化を、今の odom->base に当てたロボットの姿勢の差で測る。"""
    start = max(map_odom[0, 0], odom_base[0, 0]) + window_sec
    end = min(map_odom[-1, 0], odom_base[-1, 0])
    stamps = np.arange(start, end, period_sec)
    position = np.full(stamps.shape, np.nan)
    yaw = np.full(stamps.shape, np.nan)
    speed = np.full(stamps.shape, np.nan)
    mo_t = map_odom[:, 0]
    ob_idx = lm.hold_index(odom_base[:, 0], stamps)
    ob_prev = lm.hold_index(odom_base[:, 0], stamps - period_sec)
    for k, stamp in enumerate(stamps):
        latest = np.searchsorted(mo_t, stamp, side='right') - 1
        first = np.searchsorted(mo_t, stamp - window_sec, side='left')
        if latest < 0 or ob_idx[k] < 0 or first > latest:
            continue
        base = odom_base[ob_idx[k], 1:4]
        robot_now = lm.compose(map_odom[latest:latest + 1, 1:4], base[None, :])[0]
        robots = lm.compose(map_odom[first:latest + 1, 1:4], np.repeat(base[None, :], latest + 1 - first, axis=0))
        position[k] = float(np.hypot(robots[:, 0] - robot_now[0], robots[:, 1] - robot_now[1]).max())
        dyaw = np.angle(np.exp(1j * (robots[:, 2] - robot_now[2])))
        yaw[k] = float(np.abs(dyaw).max())
        if ob_prev[k] >= 0:
            prev = odom_base[ob_prev[k], 1:3]
            speed[k] = float(np.hypot(*(base[:2] - prev))) / period_sec
    return WindowChanges(stamps, position, yaw, speed)


def exceed_rates(changes: WindowChanges, thresholds_m: Sequence[float], threshold_rad: float,
                 min_speed_mps: float = 0.0) -> Dict[float, float]:
    """しきい値ごとに、連続でないとされる周期の割合 (速さが min_speed_mps 以上の周期のうち)。"""
    valid = ~np.isnan(changes.position_m) & ~np.isnan(changes.speed_mps) & (changes.speed_mps >= min_speed_mps)
    if not valid.any():
        return {t: float('nan') for t in thresholds_m}
    position = changes.position_m[valid]
    yaw = changes.yaw_rad[valid]
    return {t: float(((position > t) | (yaw > threshold_rad)).mean()) for t in thresholds_m}


def percentiles(values: np.ndarray, points: Sequence[float] = (50, 90, 95, 99, 100)) -> List[float]:
    values = values[~np.isnan(values)]
    if values.size == 0:
        return [float('nan')] * len(points)
    return [float(np.percentile(values, p)) for p in points]
