"""GNSS のドップラー速度から求める車体の向きの計算 (評価用。eval_gnss_heading.py が使う)。"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from tools.common.geo import lat_lon_to_utm
from tools.common.loc_metrics import wrap_angle

# 子午線収束角を、真北へ少し動いたときの UTM の変位から数値で求めるときの緯度の刻み [deg]
_NORTH_STEP_DEG = 1e-4


@dataclass
class HeadingGate:
    """ドップラーの向きを使う条件 (対地速度・ホイールの前進の速度の下限、旋回の角速度・申告の精度・速度の食い違いの上限、
    アンテナの車体座標の位置)。"""

    min_ground_speed_mps: float = 0.5
    min_wheel_speed_mps: float = 0.3
    max_yaw_rate_rps: float = 0.3
    max_std_rad: float = math.radians(10.0)
    lever_x: float = 0.26
    lever_y: float = -0.13
    max_speed_mismatch_mps: float = 0.3


def meridian_convergence(lat: float, lon: float, zone: int) -> float:
    """子午線収束角 [rad]: 真北から見た UTM のグリッドの北の向き (時計回りが正)。"""
    e0, n0 = lat_lon_to_utm(lat, lon, zone)
    e1, n1 = lat_lon_to_utm(lat + _NORTH_STEP_DEG, lon, zone)
    # 真北への変位がグリッドで反時計回りに γ 回って見える (= グリッドの北が時計回りに γ)
    return math.atan2(n1 - n0, e1 - e0) - math.pi / 2.0


def velocity_to_map(vel_east: float, vel_north: float, convergence: float, map_rotation: float) -> Tuple[float, float]:
    """東・北の速度を地図座標の速度に直す。"""
    angle = convergence + map_rotation
    c, s = math.cos(angle), math.sin(angle)
    return c * vel_east - s * vel_north, s * vel_east + c * vel_north


def velocity_heading(
    gate: HeadingGate, map_vx: float, map_vy: float, ground_speed: float, speed_acc: float,
    heading_acc: float, wheel_vx: Optional[float], wheel_wz: Optional[float],
) -> Tuple[str, Optional[float], float]:
    """(判定, 地図座標の車体の向き [rad], 申告から見積もる向きの精度 [rad]) を返す。"""
    if wheel_vx is None or wheel_wz is None:
        return "wheel_unknown", None, math.nan
    if ground_speed < gate.min_ground_speed_mps or wheel_vx < gate.min_wheel_speed_mps:
        return "slow", None, math.nan
    if abs(wheel_wz) > gate.max_yaw_rate_rps:
        return "turning", None, math.nan
    if gate.max_speed_mismatch_mps >= 0.0 and abs(ground_speed - wheel_vx) > gate.max_speed_mismatch_mps:
        return "speed_mismatch", None, math.nan
    reported = max(heading_acc, speed_acc / ground_speed)
    if reported > gate.max_std_rad:
        return "inaccurate", None, reported
    offset = math.atan2(wheel_wz * gate.lever_x, wheel_vx - wheel_wz * gate.lever_y)
    return "use", float(wrap_angle(math.atan2(map_vy, map_vx) - offset)), reported


def abs_error_stats(errors: np.ndarray) -> dict:
    """向きの誤差 [rad] の統計 (度で返す)。"""
    if errors.size == 0:
        return {"n": 0}
    deg = np.degrees(errors)
    absdeg = np.abs(deg)
    return {
        "n": int(deg.size),
        "mean_deg": float(np.mean(deg)),
        "median_abs_deg": float(np.median(absdeg)),
        "p95_abs_deg": float(np.percentile(absdeg, 95)),
        "max_abs_deg": float(np.max(absdeg)),
    }
