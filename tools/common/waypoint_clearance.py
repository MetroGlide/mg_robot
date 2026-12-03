"""ウェイポイントと、計画用地図の占有セルとの距離を求める (check_waypoint_clearance.py が使う)。 ※numpy と scipy のみ

ウェイポイントの load_map アクションで計画用地図が切り替わる走行では、各ウェイポイントの位置を、
その時点で使われている計画用地図で測る (切り替えは、そのウェイポイントに着いた後に効く)。
"""
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml
from scipy import ndimage

from tools.common.map import load_map_info


@dataclass
class OccupancyDistance:
    """計画用地図の、各セルから最も近い占有セルまでの距離 [m]。"""
    distance: np.ndarray  # 行 0 が y 最大 (画像の向き)
    origin_x: float
    origin_y: float
    resolution: float

    def at(self, x: float, y: float) -> Optional[float]:
        col = int(np.floor((x - self.origin_x) / self.resolution))
        row_from_bottom = int(np.floor((y - self.origin_y) / self.resolution))
        height, width = self.distance.shape
        row = height - 1 - row_from_bottom
        if not (0 <= col < width and 0 <= row < height):
            return None
        return float(self.distance[row, col])


@dataclass
class WaypointClearance:
    index: int
    x: float
    y: float
    planning_map: str
    distance_m: Optional[float]  # 地図の外なら None


def occupied_mask(pixels: np.ndarray, occupied_thresh: float, negate: bool) -> np.ndarray:
    """map_server の trinary と同じく、画素の濃さが occupied_thresh を超えるセルを占有にする。"""
    gray = pixels if pixels.ndim == 2 else pixels[..., 0]
    gray = gray.astype(np.float64)
    occupancy = gray / 255.0 if negate else (255.0 - gray) / 255.0
    return occupancy > occupied_thresh


def load_occupancy_distance(map_yaml: str) -> OccupancyDistance:
    with open(map_yaml, encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    pixels, origin, resolution, _ = load_map_info(map_yaml)
    occupied = occupied_mask(
        pixels, float(meta.get('occupied_thresh', 0.65)), bool(int(meta.get('negate', 0))))
    distance = ndimage.distance_transform_edt(~occupied) * resolution
    return OccupancyDistance(distance, origin[0], origin[1], resolution)


def resolve_map_yaml(path: str, map_dir: str) -> str:
    """load_map の地図のパス (ロボットの上のパス、拡張子なしもある) を、手元の地図のディレクトリで解決する。"""
    name = os.path.basename(path)
    if not name.endswith('.yaml'):
        name += '.yaml'
    return os.path.join(map_dir, name)


def load_waypoints(path: str) -> List[Tuple[int, float, float, List[dict]]]:
    """ウェイポイントのファイル (version 2.0 と、ウェイポイントの並びだけの形式) から、
    (index, x, y, 着いた後のアクション) の並びを返す。"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    items = data.get('waypoints', []) if isinstance(data, dict) else data
    result = []
    for i, item in enumerate(items):
        position = item['pose']['position']
        actions = item.get('on_reached_actions') or item.get('on_reached_action') or []
        actions = [a for a in actions if isinstance(a, dict)]
        result.append((int(item.get('index', i)), float(position['x']), float(position['y']), actions))
    return result


def waypoint_clearances(waypoints: List[Tuple[int, float, float, List[dict]]],
                        first_planning_map: str, map_dir: str,
                        fallback_maps: Sequence[str] = ()) -> List[WaypointClearance]:
    """fallback_maps: その時点の地図の外にあるウェイポイントを測る、ほかの計画用地図 (並びの順に探す)。"""
    cache: Dict[str, OccupancyDistance] = {}

    def distance_map(path: str) -> OccupancyDistance:
        if path not in cache:
            cache[path] = load_occupancy_distance(path)
        return cache[path]

    current = first_planning_map
    result = []
    for index, x, y, actions in waypoints:
        used, distance = current, distance_map(current).at(x, y)
        if distance is None:
            for candidate in fallback_maps:
                distance = distance_map(candidate).at(x, y)
                if distance is not None:
                    used = candidate
                    break
        result.append(WaypointClearance(index, x, y, used, distance))
        for action in actions:
            if action.get('type') == 'load_map' and action.get('planning'):
                current = resolve_map_yaml(action['planning'], map_dir)
    return result
