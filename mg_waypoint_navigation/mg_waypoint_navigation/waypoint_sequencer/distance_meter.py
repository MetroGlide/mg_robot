"""オドメトリの位置から走行距離を積算する"""
from __future__ import annotations

import threading
from math import hypot
from typing import Optional, Tuple

# 1 回の移動がこれを超えたら、走行ではなく位置の跳び (オドメトリの再起動など) とみなす [m]
_MAX_STEP_M = 3.0


class DistanceMeter:
    """リセットするまでの走行距離。更新とリセットは別のスレッドから呼ばれる。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last: Optional[Tuple[float, float]] = None
        self._distance = 0.0

    @property
    def distance(self) -> float:
        return self._distance

    def update(self, x: float, y: float, counting: bool) -> None:
        """オドメトリを受けるたびに呼ぶ。counting が False の間の移動は足さない。"""
        with self._lock:
            if counting and self._last is not None:
                step = hypot(x - self._last[0], y - self._last[1])
                if step <= _MAX_STEP_M:
                    self._distance += step
            self._last = (x, y)

    def reset(self) -> float:
        """0 に戻し、戻す前の距離を返す。"""
        with self._lock:
            before, self._distance = self._distance, 0.0
            return before
