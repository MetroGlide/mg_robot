"""load_map アクションの地図を map_server が読めるかを、走行前に調べる。画像は開かない。"""
from __future__ import annotations

import os
from typing import Dict, List, Optional

import yaml

from mg_waypoint_navigation.waypoint import WaypointList

# map_server が必須とするキー
_REQUIRED_KEYS = (
    "image", "resolution", "origin", "negate", "occupied_thresh", "free_thresh")


def check_map(path: str) -> Optional[str]:
    """地図の YAML の問題を返す。問題がなければ None。"""
    if not os.path.isfile(path):
        return f"map not found: {path}"
    try:
        with open(path, "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f)
    except (OSError, ValueError, yaml.YAMLError) as e:
        return f"cannot read map {path}: {e}"
    if not isinstance(raw, dict):
        return f"map is not a mapping: {path}"
    missing = [key for key in _REQUIRED_KEYS if raw.get(key) is None]
    if missing:
        return f"map {path} requires {', '.join(missing)}"
    if not isinstance(raw["origin"], list) or len(raw["origin"]) != 3:
        return f"map {path}: origin must have 3 elements"
    image = os.path.join(os.path.dirname(path), str(raw["image"]))
    if not os.path.isfile(image):
        return f"map image not found: {image} (map {path})"
    return None


def check_waypoint_maps(
    waypoints: WaypointList, map_dir: Optional[str] = None
) -> List[str]:
    """全ウェイポイントの load_map の地図の問題を列挙する。

    map_dir を渡すと、書かれたパスの代わりに、そのディレクトリの同じ名前のファイルを調べる
    (ロボットのパスで書かれたファイルを、別の PC で調べるため)。
    """
    results: Dict[str, Optional[str]] = {}
    errors = []
    for waypoint in waypoints.get_all():
        for action in waypoint.on_reached_actions:
            if action.type != "load_map":
                continue
            for name in ("localization", "planning"):
                path = getattr(action, name)
                if not path:
                    continue
                if map_dir:
                    path = os.path.join(map_dir, os.path.basename(path))
                if path not in results:
                    results[path] = check_map(path)
                if results[path]:
                    errors.append(
                        f"waypoint index {waypoint.index}: "
                        f"load_map.{name}: {results[path]}")
    return errors
