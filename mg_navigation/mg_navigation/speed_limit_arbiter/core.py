"""速度の上限の調停 (ROS に依存しない)。

複数の要求元 (例: 自己位置監視の走行制約、ウェイポイントの区間の指定) が、controller_server の速度の上限
(nav2_msgs/SpeedLimit) を出す。同じトピックに直接出すと互いに上書きするので、要求元ごとに受けて、
上限のある要求元のうち最も小さい値を出す。上限は絶対値 [m/s] だけを扱い、0 は上限なしとする。
"""
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

# nav2_costmap_2d の NO_SPEED_LIMIT と同じ
NO_SPEED_LIMIT = 0.0


@dataclass(frozen=True)
class Combined:
    """調停した上限 [m/s] (0 は上限なし) と、その値を決めた要求元 (上限なしなら空)。"""
    limit: float
    holders: Tuple[str, ...]


class SpeedLimitArbiter:
    def __init__(self, sources: List[str]) -> None:
        if not sources:
            raise ValueError('at least one source is required')
        self._limits: Dict[str, float] = {name: NO_SPEED_LIMIT for name in sources}

    def update(self, source: str, limit: float) -> None:
        """要求元の上限を更新する。負の値は上限なしとして扱う。"""
        if source not in self._limits:
            raise KeyError(f'unknown source {source!r}')
        self._limits[source] = limit if limit > 0.0 else NO_SPEED_LIMIT

    def combined(self) -> Combined:
        active = {name: limit for name, limit in self._limits.items() if limit > 0.0}
        if not active:
            return Combined(NO_SPEED_LIMIT, ())
        limit = min(active.values())
        return Combined(limit, tuple(sorted(name for name, value in active.items() if value == limit)))

    def limit_of(self, source: str) -> Optional[float]:
        return self._limits.get(source)
