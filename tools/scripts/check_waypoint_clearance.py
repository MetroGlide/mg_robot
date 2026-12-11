#!/usr/bin/env python3
"""
check_waypoint_clearance.py

ウェイポイントの位置から、計画用地図の占有セルまでの距離を測り、指定した距離より近いものを報告する。
グローバルプランナ (NavFn) は、膨張の内接の帯 (占有から内接半径以内) を通れないセルとして扱うので、
そこに置いたウェイポイントへは経路が届かないか、終点がずれる。footprint_padding を変えるときの確かめに使う。

計画用地図の切り替え (load_map アクション) は、そのウェイポイントに着いた後から効くものとして追う。
load_map の地図のパスはロボットの上のパスなので、ファイル名だけを使い、--map-dir で解決する。
その時点の地図の外にあるウェイポイントは、--fallback-map の地図で測る (地区ごとの地図など)。

使い方:
  check_waypoint_clearance.py <waypoint.yaml> --planning-map <最初の計画用地図.yaml> --radius 0.3 \
      [--map-dir <dir>] [--fallback-map <地図.yaml> ...]
"""

import argparse
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.common.waypoint_clearance import load_waypoints, waypoint_clearances  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("waypoints", help="ウェイポイントのファイル (.yaml)")
    parser.add_argument("--planning-map", required=True, help="走行の始めに使う計画用地図 (.yaml)")
    parser.add_argument("--map-dir", default=None,
                        help="load_map の地図を探すディレクトリ (既定は --planning-map と同じ場所)")
    parser.add_argument("--radius", type=float, required=True,
                        help="これより占有に近いウェイポイントを報告する [m] (例: 内接半径)")
    parser.add_argument("--fallback-map", action="append", default=[],
                        help="その時点の地図の外にあるウェイポイントを測る、ほかの計画用地図 (.yaml)。"
                             "繰り返し指定でき、指定の順に探す")
    parser.add_argument("--all", action="store_true", help="すべてのウェイポイントの距離を出す")
    args = parser.parse_args()

    map_dir = args.map_dir or os.path.dirname(os.path.abspath(args.planning_map))
    results = waypoint_clearances(
        load_waypoints(args.waypoints), args.planning_map, map_dir, args.fallback_map)
    near = [r for r in results if r.distance_m is not None and r.distance_m < args.radius]
    outside = [r for r in results if r.distance_m is None]
    shown = results if args.all else near + outside
    for r in shown:
        distance = "地図の外" if r.distance_m is None else f"{r.distance_m:.2f} m"
        print(f"index {r.index:4d} ({r.x:8.2f}, {r.y:8.2f})  占有まで {distance}  {os.path.basename(r.planning_map)}")
    print(f"ウェイポイント {len(results)} 個のうち、占有から {args.radius:.2f} m 未満: {len(near)} 個、地図の外: {len(outside)} 個")


if __name__ == "__main__":
    main()
