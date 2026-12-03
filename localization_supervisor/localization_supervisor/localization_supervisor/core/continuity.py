"""姿勢の連続性: 指定した姿勢が、直近の窓の間に跳んでいないか (ROS に依存しない)。

姿勢と動き (オドメトリ) が示す map->odom を標本ごとに残し、今の map->odom が、窓の中のどの標本からも
しきい値より変わっていなければ「連続」とする。動きが正しければ map->odom はゆっくりしか変わらないので、
窓の中で大きく変わっていれば、姿勢が跳んだ (補正された) ことになる。

自己位置の判定 (状態) とは別に出す。走行側は、自己位置のずれで地図の障害物に入ったときに、
その場の姿勢を信じて動いてよいか (跳んで入ったのではないか) の判断に使う。
"""
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

from .geometry import Pose2, implied_map_odom, pose_jump
from .interfaces import SnapshotLike


@dataclass
class ContinuityConfig:
    pose: str = ''
    motion: str = ''
    # 見る窓 [s]。これより前の跳びは忘れる
    window_sec: float = 10.0
    # 窓の中の標本から、今の map->odom が変わってよい量 (ロボットの位置で測る)
    threshold_m: float = 0.3
    threshold_rad: float = 0.1
    # 今の標本がこれより古ければ判定しない [s]
    max_age_sec: float = 3.0


@dataclass
class ContinuityResult:
    continuous: bool
    # 窓の中の標本からの変化の最大 (判定できないときは -1)
    jump_m: float
    jump_rad: float


class ContinuityChecker:
    def __init__(self, config: ContinuityConfig) -> None:
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._history: Deque[Tuple[float, Pose2]] = deque()
        self._last_stamp: Optional[float] = None

    def check(self, snapshot: SnapshotLike) -> ContinuityResult:
        """新しい標本を窓に足し、最新の標本の map->odom を窓の中の標本と比べる。
        標本が窓の長さに満たない間 (起動直後) と、最新の標本が古いときは、連続としない。"""
        cfg = self.config
        for sample in snapshot.pose_history(cfg.pose).samples():
            if self._last_stamp is not None and sample.stamp <= self._last_stamp:
                continue
            odom_base = snapshot.motion_at(cfg.motion, sample.stamp)
            if odom_base is None:
                continue
            self._last_stamp = sample.stamp
            self._history.append((sample.stamp, implied_map_odom(sample.pose, odom_base)))
        if not self._history:
            return ContinuityResult(False, -1.0, -1.0)
        latest_stamp, latest = self._history[-1]
        while len(self._history) >= 2 and self._history[1][0] <= latest_stamp - cfg.window_sec:
            self._history.popleft()
        odom_base = snapshot.motion_at(cfg.motion, latest_stamp)
        if odom_base is None or snapshot.stamp - latest_stamp > cfg.max_age_sec:
            return ContinuityResult(False, -1.0, -1.0)
        jump_m, jump_rad = 0.0, 0.0
        for _, map_odom in self._history:
            dpos, dyaw = pose_jump(map_odom, latest, odom_base)
            jump_m, jump_rad = max(jump_m, dpos), max(jump_rad, dyaw)
        covered = latest_stamp - self._history[0][0] >= cfg.window_sec
        continuous = covered and jump_m <= cfg.threshold_m and jump_rad <= cfg.threshold_rad
        return ContinuityResult(continuous, jump_m, jump_rad)
