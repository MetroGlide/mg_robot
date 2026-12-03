#!/usr/bin/env python3
"""
eval_pose_continuity.py

走行の記録の /tf (map->odom と odom->base) から、自己位置監視の姿勢の連続性 (continuity) と同じ量
(直近の窓の中の map->odom の標本から、今の map->odom への変化の最大を、ロボットの位置で測ったもの) を
周期ごとに求め、分布と、しきい値ごとの「連続でない」周期の割合を出す。
continuity の window_sec と threshold_m・threshold_rad を決めるのに使う (mg_localization_supervisor/README.md)。

正常な走行で連続でない割合が大きいしきい値では、地図の障害物の縁に入ったときに照合で止まる場面が増える。
小さすぎるしきい値にすると、跳んで入った自己位置を信じて縁から出ることになる。

使い方:
  eval_pose_continuity.py <bag> [--window 10] [--thresholds 0.2,0.3,0.5] [--threshold-rad 0.1] [--min-speed 0.1]
"""

import argparse
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.common.bag import read_map_odom_and_odom_base  # noqa: E402
from tools.common.pose_continuity import exceed_rates, percentiles, window_changes  # noqa: E402

POINTS = (50, 90, 95, 99, 100)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="rosbag (/tf に map->odom と odom->base があるもの)")
    parser.add_argument("--window", type=float, action="append", default=None,
                        help="窓 [s]。繰り返し指定できる (既定 10)")
    parser.add_argument("--thresholds", default="0.2,0.3,0.5,0.7,1.0", help="位置のしきい値の候補 [m] (カンマ区切り)")
    parser.add_argument("--threshold-rad", type=float, default=0.1, help="向きのしきい値 [rad]")
    parser.add_argument("--min-speed", type=float, default=0.1,
                        help="割合を数える周期の速さの下限 [m/s] (止まっている間を除く)")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_footprint")
    args = parser.parse_args()

    thresholds = [float(v) for v in args.thresholds.split(",")]
    map_odom, odom_base = read_map_odom_and_odom_base(args.bag, args.map_frame, args.odom_frame, args.base_frame)
    print(f"記録: {os.path.basename(os.path.normpath(args.bag))} "
          f"({odom_base[-1, 0] - odom_base[0, 0]:.0f} s、map->odom の標本 {len(map_odom)} 個)")
    for window in args.window or [10.0]:
        changes = window_changes(map_odom, odom_base, window)
        moving = changes.speed_mps >= args.min_speed
        print(f"\n窓 {window:.0f} s (周期 {len(changes.stamps)} 個、うち {args.min_speed} m/s 以上で走る周期 {int(moving.sum())} 個)")
        header = " / ".join(f"{p}%" for p in POINTS)
        position = percentiles(changes.position_m[moving])
        yaw = percentiles(changes.yaw_rad[moving])
        print(f"  位置の変化 [m] ({header}): " + " / ".join(f"{v:.2f}" for v in position))
        print(f"  向きの変化 [rad] ({header}): " + " / ".join(f"{v:.3f}" for v in yaw))
        rates = exceed_rates(changes, thresholds, args.threshold_rad, args.min_speed)
        print(f"  連続でない周期の割合 (向き {args.threshold_rad} rad): " +
              "、".join(f"{t:.2f} m: {r * 100:.1f}%" for t, r in rates.items()))


if __name__ == "__main__":
    main()
