#!/usr/bin/env python3
"""
eval_gnss_heading.py

記録の /navpvt のドップラー速度から車体の向きを求め (直進中だけ。後退・低速・旋回・ホイールとの速度の食い違いを除く)、
基準の向きと比べる。比べるために、同じ記録の GNSS の位置の差分の向き (直進の区間ごと) も出す。
EKF に入れることを見送った経緯は doc/ideas/gnss_doppler_heading.md。

基準は、記録の /tf の map->base (走ったときの EKF。AMCL の誤差を含む) か、slam_gnss_2d の SLAM 出力 (pose_graph.json)。
gnss_transform.yaml は、基準と同じ地図のものを渡す (位置と速度を、その地図の座標に直すため)。

例:
  python3 tools/scripts/eval_gnss_heading.py --bag <記録> --pose-bag <記録> --transform <gnss_transform.yaml>
"""

import argparse
import dataclasses
import json
import math
import os
import sys
from typing import List, Optional

import numpy as np
import yaml

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.common import gnss_heading as gh  # noqa: E402
from tools.common import loc_metrics as lm  # noqa: E402
from tools.common.bag import MessageDeserializer, open_reader, read_reference_poses  # noqa: E402
from tools.common.geo import lat_lon_to_utm  # noqa: E402

SPEED_BINS = [(0.2, 0.4), (0.4, 0.5), (0.5, 0.6), (0.6, 0.8), (0.8, 10.0)]
# 申告の向きの精度の区分 [deg] (除外の閾値を決める目安)
REPORTED_BINS_DEG = [(0, 5), (5, 10), (10, 20), (20, 45), (45, 90), (90, 1e9)]


def read_navpvt_and_odom(bag_path: str, navpvt_topic: str, odom_topic: str):
    """/navpvt (受信の時刻つき) と、/odom の速度 (時刻, vx, wz) を読む。"""
    reader = open_reader(bag_path, topics=[navpvt_topic, odom_topic])
    deserializer = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    navpvt: List[tuple] = []
    odom: List[List[float]] = []
    while reader.has_next():
        name, raw, stamp_ns = reader.read_next()
        msg = deserializer.deserialize(name, raw)
        if name == navpvt_topic:
            navpvt.append((stamp_ns * 1e-9, msg))
        else:
            odom.append([stamp_ns * 1e-9, msg.twist.twist.linear.x, msg.twist.twist.angular.z])
    return navpvt, np.array(odom) if odom else np.zeros((0, 3))


def load_transform(path: str):
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    utm = data["anchor_utm"]
    return (float(utm["easting"]), float(utm["northing"]), int(utm["zone"]),
            float(data.get("map_rotation_rad", 0.0) or 0.0))


def interp_yaw(times: np.ndarray, yaws: np.ndarray, t: float, max_gap: float) -> Optional[float]:
    i = int(np.searchsorted(times, t))
    if i <= 0 or i >= times.size or times[i] - times[i - 1] > max_gap:
        return None
    a = (t - times[i - 1]) / (times[i] - times[i - 1])
    return float(yaws[i - 1] + a * lm.wrap_angle(yaws[i] - yaws[i - 1]))


def reference_change(times: np.ndarray, yaws: np.ndarray, t: float, half_window: float) -> float:
    """時刻 t の前後 half_window の基準の向きの変化 [rad] (向きは unwrap 済み)。"""
    i0 = int(np.searchsorted(times, t - half_window))
    i1 = int(np.searchsorted(times, t + half_window)) - 1
    if i0 >= times.size or i1 <= i0:
        return math.nan
    return float(yaws[i1] - yaws[i0])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bag", required=True, help="/navpvt と /odom を含む記録")
    parser.add_argument("--transform", required=True, help="基準と同じ地図の gnss_transform.yaml")
    parser.add_argument("--pose-bag", help="基準: この記録の /tf の map->base")
    parser.add_argument("--pose-graph", help="基準: slam_gnss_2d の出力のディレクトリ")
    parser.add_argument("--navpvt-topic", default="/navpvt")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--min-ground-speed", type=float, default=0.3)
    parser.add_argument("--min-wheel-speed", type=float, default=0.2)
    parser.add_argument("--max-yaw-rate", type=float, default=0.3)
    parser.add_argument("--max-std-deg", type=float, default=45.0)
    parser.add_argument("--max-speed-mismatch", type=float, default=0.3, help="負なら比べない")
    parser.add_argument("--lever-x", type=float, default=0.26)
    parser.add_argument("--lever-y", type=float, default=-0.13)
    parser.add_argument("--baseline-m", type=float, default=10.0, help="位置の差分の向きを求める道のり")
    parser.add_argument("--start", type=float, help="評価する区間の始まり (記録の最初の測位からの経過秒)")
    parser.add_argument("--end", type=float, help="評価する区間の終わり (同上)")
    parser.add_argument("--outlier-deg", type=float, default=30.0,
                        help="基準との差がこれを超える測位を、時刻つきで outliers に並べる (基準の跳びとの切り分け用)")
    parser.add_argument("--out", help="結果の JSON の保存先")
    args = parser.parse_args()

    gate = gh.HeadingGate(args.min_ground_speed, args.min_wheel_speed, args.max_yaw_rate,
                          math.radians(args.max_std_deg), args.lever_x, args.lever_y, args.max_speed_mismatch)
    anchor_e, anchor_n, zone, map_rotation = load_transform(args.transform)
    ref_t, ref_poses, max_gap = read_reference_poses(
        args.pose_bag, args.pose_graph, args.map_frame, args.odom_frame, args.base_frame)
    order = np.argsort(ref_t)
    ref_t, ref_yaw = ref_t[order], np.unwrap(ref_poses[order, 2])
    navpvt, odom = read_navpvt_and_odom(args.bag, args.navpvt_topic, args.odom_topic)
    if navpvt and (args.start is not None or args.end is not None):
        # 区間は記録の最初の測位からの経過秒
        t0 = navpvt[0][0]
        lo = t0 + (args.start if args.start is not None else 0.0)
        hi = t0 + (args.end if args.end is not None else math.inf)
        navpvt = [(t, m) for t, m in navpvt if lo <= t <= hi]

    # 申告の精度で除外する前の向き (速度と旋回の条件だけを満たすもの) も、申告の精度ごとの実際の誤差を見るために集める
    loose_gate = dataclasses.replace(gate, max_std_rad=math.inf)
    loose = []  # (申告の精度, 基準との差, gSpeed)
    verdicts: dict = {}
    rows = []  # (時刻, 地図 x, y, ドップラーの向き, 基準の向き, gSpeed, 申告の精度)
    for t, msg in navpvt:
        if not (msg.flags & 0x01) or msg.fix_type < 2:
            verdicts["no_fix"] = verdicts.get("no_fix", 0) + 1
            continue
        lat, lon = msg.lat * 1e-7, msg.lon * 1e-7
        conv = gh.meridian_convergence(lat, lon, zone)
        vx, vy = gh.velocity_to_map(msg.vel_e / 1000.0, msg.vel_n / 1000.0, conv, map_rotation)
        wheel_vx = wheel_wz = None
        if odom.size:
            i = int(lm.hold_index(odom[:, 0], np.array([t]))[0])
            if i >= 0 and t - odom[i, 0] < 0.5:
                wheel_vx, wheel_wz = float(odom[i, 1]), float(odom[i, 2])
        verdict, yaw, reported = gh.velocity_heading(
            gate, vx, vy, msg.g_speed / 1000.0, msg.s_acc / 1000.0,
            math.radians(msg.head_acc * 1e-5), wheel_vx, wheel_wz)
        verdicts[verdict] = verdicts.get(verdict, 0) + 1
        _, loose_yaw, loose_reported = gh.velocity_heading(
            loose_gate, vx, vy, msg.g_speed / 1000.0, msg.s_acc / 1000.0,
            math.radians(msg.head_acc * 1e-5), wheel_vx, wheel_wz)
        if loose_yaw is not None:
            loose_ref = interp_yaw(ref_t, ref_yaw, t, max_gap)
            if loose_ref is not None:
                loose.append((loose_reported, float(lm.wrap_angle(loose_yaw - loose_ref)), msg.g_speed / 1000.0))
        if yaw is None:
            rows.append(None)
            continue
        ref = interp_yaw(ref_t, ref_yaw, t, max_gap)
        if ref is None:
            verdicts["no_reference"] = verdicts.get("no_reference", 0) + 1
            rows.append(None)
            continue
        e, n = lat_lon_to_utm(lat, lon, zone)
        le, ln = e - anchor_e, n - anchor_n
        c, s = math.cos(map_rotation), math.sin(map_rotation)
        rows.append((t, c * le - s * ln, s * le + c * ln, yaw, ref, msg.g_speed / 1000.0, reported))

    used = [r for r in rows if r is not None]
    doppler_err = np.array([lm.wrap_angle(r[3] - r[4]) for r in used])
    by_speed = {}
    for lo, hi in SPEED_BINS:
        sel = np.array([lo <= r[5] < hi for r in used], dtype=bool)
        by_speed[f"{lo}-{hi}"] = gh.abs_error_stats(doppler_err[sel] if sel.size else np.array([]))
    reported = np.array([r[6] for r in used])
    within = float(np.mean(np.abs(doppler_err) <= np.maximum(reported, math.radians(3.0)))) if used else math.nan

    # 位置の差分の向き: 使える測位が続く区間で、道のり baseline_m ごとに始点と終点の向きを、区間の基準の向きの平均と比べる
    diff_err = []
    run: List[tuple] = []
    for r in rows + [None]:
        if r is not None:
            run.append(r)
            path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(run[:-1], run[1:]))
            if path >= args.baseline_m and len(run) >= 2:
                a, b = run[0], run[-1]
                ref_mean = math.atan2(np.mean([math.sin(x[4]) for x in run]), np.mean([math.cos(x[4]) for x in run]))
                diff_err.append(lm.wrap_angle(math.atan2(b[2] - a[2], b[1] - a[1]) - ref_mean))
                run = [r]
            continue
        run = []
    by_reported = {}
    for lo, hi in REPORTED_BINS_DEG:
        errs = np.array([e for r, e, _ in loose if lo <= math.degrees(r) < hi])
        by_reported[f"{lo}-{hi}deg"] = gh.abs_error_stats(errs)
    loose_speed = np.array([s for _, _, s in loose])
    loose_reported_deg = np.degrees(np.array([r for r, _, _ in loose]))
    result = {
        "bag": args.bag,
        "reference": args.pose_bag or args.pose_graph,
        "verdicts": verdicts,
        "moving_straight": {
            "n": int(len(loose)),
            "ground_speed_percentiles": (np.percentile(loose_speed, [5, 50, 95]).tolist() if loose else []),
            "reported_std_deg_percentiles": (np.percentile(loose_reported_deg, [5, 25, 50, 75, 95]).tolist()
                                             if loose else []),
            "error_by_reported_std": by_reported,
        },
        "doppler_vs_reference": gh.abs_error_stats(doppler_err),
        "doppler_by_ground_speed": by_speed,
        "doppler_within_reported_or_3deg": within,
        "displacement_vs_reference": gh.abs_error_stats(np.array(diff_err)),
        "outliers": [
            {"time": r[0], "error_deg": math.degrees(e), "ground_speed": r[5],
             "reported_std_deg": math.degrees(r[6]),
             # 前後 3 s の基準の向きの変化 (大きければ、基準 (EKF) の跳びを疑う)
             "reference_change_deg": math.degrees(reference_change(ref_t, ref_yaw, r[0], 3.0))}
            for r, e in zip(used, doppler_err) if abs(e) > math.radians(args.outlier_deg)
        ],
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    main()
