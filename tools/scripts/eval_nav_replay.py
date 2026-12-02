#!/usr/bin/env python3
"""
eval_nav_replay.py

ナビの再生 (make bag-nav-replay) の結果を、実機の記録と比べる。設定の変種の再生を並べて比べることもできる。

- 停止: RPP の衝突の予測の警告 (controller_server) の連続。実機は元の bag の /rosout、再生は再生の記録の /rosout
- 一致率: 実機の停止のうち、再生でも重なる停止があった割合。再生の時刻をずらしたときの一致率 (偶然の一致) と並べる
- リカバリー: 再生の behavior_server の後退・首振り、controller_server の待ちの時間切れ・前進なしの失敗
- 停止の原因のセル: 再生の停止の始まりのローカルコストマップの致死セルを、ロボット座標の前方・横に分け、
  今のセンサの点 (LiDAR は前処理と同じ範囲・自車の箱を除く、深度の障害物点) が近くにあるかで分ける

使い方:
  eval_nav_replay.py <元の bag> <再生の出力> [<名前>=<再生の出力> ...] [--skip 20] [--scenes 4] [--output-dir DIR]

再生の出力は nav_replay.sh の OUT_DIR (output/ と replay.yaml を含む)。オープンループなので、再生の BT が実機と
分かれた後の停止 (再生だけの停止、前進なしの失敗) は、設定の良し悪しとは別に出る (tools/doc/nav_replay.md)。
"""

import argparse
import bisect
import json
import math
import os
import sys
from datetime import datetime, timedelta, timezone
from typing import Dict, List, Optional, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
from tools.common.bag import MessageDeserializer, open_reader, read_static_transform  # noqa: E402
from tools.common.nav_replay import (  # noqa: E402
    COLLISION_WARNING, LETHAL_GRID, LETHAL_RAW, CellRegions, cause_label, classify_cells, match_report,
    overlaps, streaks, to_base)

BASE_FRAME = "base_footprint"
LIDAR_TOPIC = "/scan_top_lidar"
DEPTH_TOPIC = "/obstacle_detection_3d_node/points_obstacle"
LASER_FILTER_YAML = os.path.join(REPO_ROOT, "mg_drivers", "params", "top_laser_filter.yaml")
CAUSES = ["front_seen", "front_kept", "side_seen", "side_kept", "none_in_regions"]
SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#6250d6"]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec / 1e9


class LaserFilter:
    """LiDAR の前処理 (laser_filters) のうち、コストマップに入る点を決めるもの: 近距離の下限、自車の箱、
    落とす角度の範囲 (LiDAR の座標)。再生ごとに、その再生が使った設定 (出力の top_laser_filter.yaml) を読む。"""

    def __init__(self, path: str) -> None:
        with open(path) as f:
            params = yaml.safe_load(f)["top_laser_filter"]["ros__parameters"]
        self.lower = 0.0
        self.box = None
        self.sectors: List[Tuple[float, float]] = []
        for key, item in params.items():
            if not key.startswith("filter"):
                continue
            p = item["params"]
            kind = item["type"].split("/")[-1]
            if kind == "LaserScanRangeFilter":
                self.lower = float(p["lower_threshold"])
            elif kind == "LaserScanBoxFilter" and not p.get("invert", False):
                self.box = (float(p["min_x"]), float(p["max_x"]), float(p["min_y"]), float(p["max_y"]))
            elif kind == "LaserScanAngularBoundsFilterInPlace":
                self.sectors.append((float(p["lower_angle"]), float(p["upper_angle"])))

    def points(self, angles: np.ndarray, ranges: np.ndarray, lidar_xy: np.ndarray, lidar_yaw: float) -> np.ndarray:
        ok = ranges > self.lower
        for lo, hi in self.sectors:
            ok &= ~((angles >= lo) & (angles <= hi))
        ang = angles[ok] + lidar_yaw
        x = lidar_xy[0] + ranges[ok] * np.cos(ang)
        y = lidar_xy[1] + ranges[ok] * np.sin(ang)
        if self.box is not None:
            bx0, bx1, by0, by1 = self.box
            keep = ~((x > bx0) & (x < bx1) & (y > by0) & (y < by1))
            x, y = x[keep], y[keep]
        return np.stack([x, y], axis=1)


def read_replay_range(replay_bag: str) -> Tuple[float, float]:
    meta = yaml.safe_load(open(os.path.join(replay_bag, "metadata.yaml")))["rosbag2_bagfile_information"]
    start = meta["starting_time"]["nanoseconds_since_epoch"] / 1e9
    return start, start + meta["duration"]["nanoseconds"] / 1e9


class Recorded:
    """元の bag の区間: 実機の停止の警告、odom->base、LiDAR と深度の点 (ロボット座標)。"""

    def __init__(self, bag: str, t0: float, t1: float) -> None:
        self.collisions: List[float] = []
        self.poses: List[Tuple[float, float, float, float]] = []
        # LiDAR は生のビーム (角度, 距離) で持ち、再生ごとの前処理を後で当てる
        self.scans: List[Tuple[float, np.ndarray, np.ndarray]] = []
        self.depth: List[Tuple[float, np.ndarray]] = []
        lidar = read_static_transform(bag, BASE_FRAME, "top_lrf_link")
        self.lidar_xy, self.lidar_yaw = lidar[:2, 3], math.atan2(lidar[1, 0], lidar[0, 0])
        reader = open_reader(bag, topics=["/rosout", "/tf", LIDAR_TOPIC, DEPTH_TOPIC])
        md = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
        warned = False
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            t = stamp / 1e9
            if t < t0 - 2.0 or t > t1 + 2.0:
                continue
            msg = md.deserialize(topic, data)
            if topic == "/rosout":
                if msg.name == "controller_server" and COLLISION_WARNING in msg.msg:
                    self.collisions.append(stamp_sec(msg.stamp))
            elif topic == "/tf":
                for tr in msg.transforms:
                    if tr.header.frame_id == "odom" and tr.child_frame_id == BASE_FRAME:
                        self.poses.append((stamp_sec(tr.header.stamp), tr.transform.translation.x,
                                           tr.transform.translation.y, yaw_of(tr.transform.rotation)))
            elif topic == LIDAR_TOPIC:
                r = np.asarray(msg.ranges, dtype=np.float64)
                a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
                ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 4.0))
                self.scans.append((t, a[ok], r[ok]))
            else:
                if msg.header.frame_id != BASE_FRAME:
                    if not warned:
                        print(f"警告: 深度の障害物点の座標系が {msg.header.frame_id} なので使いません", file=sys.stderr)
                        warned = True
                    continue
                pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y"), skip_nans=True)
                self.depth.append((t, np.asarray(pts, dtype=np.float64).reshape(-1, 2)))
        self.poses.sort()
        self._pose_t = [p[0] for p in self.poses]
        self._scan_t = [s[0] for s in self.scans]
        self._depth_t = [d[0] for d in self.depth]

    def pose_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        if not self.poses:
            return None
        i = min(max(bisect.bisect_left(self._pose_t, t), 0), len(self.poses) - 1)
        return self.poses[i][1:]

    def points_near(self, t: float, laser: LaserFilter, lidar_window: float = 0.15,
                    depth_window: float = 0.3) -> np.ndarray:
        """t の前後の、コストマップに入りうる点 (前処理を当てた LiDAR と、深度の障害物点)。"""
        parts = []
        i = bisect.bisect_left(self._scan_t, t - lidar_window)
        j = bisect.bisect_right(self._scan_t, t + lidar_window)
        parts.extend(laser.points(a, r, self.lidar_xy, self.lidar_yaw) for _, a, r in self.scans[i:j])
        if depth_window > 0.0:
            i = bisect.bisect_left(self._depth_t, t - depth_window)
            j = bisect.bisect_right(self._depth_t, t + depth_window)
            parts.extend(d[1] for d in self.depth[i:j])
        return np.concatenate(parts) if parts else np.zeros((0, 2))


class Replay:
    """再生の記録: 停止の警告、リカバリーの数、ローカルコストマップ。"""

    COUNTED = {
        "patience_exceeded": "Controller patience exceeded",
        "progress_failed": "Failed to make progress",
        "backup": "Running backup",
        "spin": "Running spin",
    }

    def __init__(self, name: str, out_dir: str, t0: float, t1: float) -> None:
        self.name = name
        self.out_dir = out_dir
        used = os.path.join(out_dir, "top_laser_filter.yaml")
        self.laser = LaserFilter(used if os.path.exists(used) else LASER_FILTER_YAML)
        self.collisions: List[float] = []
        self.counts = {k: 0 for k in self.COUNTED}
        self.costmaps: List[Tuple[float, float, float, float, np.ndarray, int]] = []
        reader = open_reader(os.path.join(out_dir, "output"))
        md = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            t = stamp / 1e9
            if topic == "/rosout":
                msg = md.deserialize(topic, data)
                if not t0 <= t <= t1:
                    continue
                # ログの打刻は実時間なので、記録の時刻印 (シミュレーション時刻) を使う
                if msg.name == "controller_server" and COLLISION_WARNING in msg.msg:
                    self.collisions.append(t)
                for key, text in self.COUNTED.items():
                    if text in msg.msg:
                        self.counts[key] += 1
            elif topic == "/local_costmap/costmap_raw":
                msg = md.deserialize(topic, data)
                m = msg.metadata
                grid = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(m.size_y, m.size_x)
                self.costmaps.append((t, m.origin.position.x, m.origin.position.y, m.resolution, grid, LETHAL_RAW))
            elif topic == "/local_costmap/costmap":
                msg = md.deserialize(topic, data)
                i = msg.info
                grid = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)
                self.costmaps.append((t, i.origin.position.x, i.origin.position.y, i.resolution, grid, LETHAL_GRID))
        self._cm_t = [c[0] for c in self.costmaps]

    def lethal_cells_at(self, t: float, after_sec: float = 0.6) -> Optional[np.ndarray]:
        """t の直後に配信されたコストマップ (after_sec 以内。無ければ直前) の致死セル。

        配信はコストマップの更新より間引かれているので、停止の始まりより前の版には、停止の原因のセルがまだ無いことがある。
        """
        k = bisect.bisect_left(self._cm_t, t)
        if k >= len(self.costmaps) or self._cm_t[k] - t > after_sec:
            k -= 1
        if k < 0:
            return None
        _, ox, oy, res, grid, lethal = self.costmaps[k]
        iy, ix = np.nonzero(grid >= lethal)
        return np.stack([ox + (ix + 0.5) * res, oy + (iy + 0.5) * res], axis=1)


def classify_stops(replay: Replay, recorded: Recorded, stops, real_stops, regions: CellRegions):
    out = []
    for a, b in stops:
        cells = replay.lethal_cells_at(a)
        pose = recorded.pose_at(a)
        if cells is None or pose is None:
            continue
        counts = classify_cells(to_base(cells, pose), recorded.points_near(a, replay.laser), regions)
        out.append({"start": a, "dur": b - a, "real": overlaps((a, b), real_stops, 0.5),
                    "cause": cause_label(counts), "front": counts["front"], "side": counts["side"]})
    return out


DISPLAY_TZ = timezone.utc


def parse_tz(text: str) -> timezone:
    """表示のタイムゾーン (UTC か ±HH:MM)。"""
    if text.upper() == "UTC":
        return timezone.utc
    sign = -1 if text.startswith("-") else 1
    hours, minutes = text.lstrip("+-").split(":")
    return timezone(sign * timedelta(hours=int(hours), minutes=int(minutes)))


def clock_text(t: float) -> str:
    return datetime.fromtimestamp(t, tz=DISPLAY_TZ).strftime("%H:%M:%S")


def plot_timeline(path: str, t0: float, t1: float, rows: List[Tuple[str, List[Tuple[float, float]]]]) -> None:
    fig, ax = plt.subplots(figsize=(12, 0.9 + 0.7 * len(rows)), facecolor=SURFACE)
    ax.set_facecolor(SURFACE)
    for k, (name, series) in enumerate(rows):
        y = len(rows) - 1 - k
        ax.broken_barh([((a - t0) / 60.0, max(b - a, 0.1) / 60.0) for a, b in series], (y - 0.35, 0.7),
                       facecolor=SERIES[k % len(SERIES)])
    ax.set_yticks(range(len(rows)), [name for name, _ in reversed(rows)])
    ax.set_xlim(0, (t1 - t0) / 60.0)
    ax.set_xlabel(f"minutes from {clock_text(t0)}", color=INK2, fontsize=8)
    ax.tick_params(colors=INK2, labelsize=8)
    for sp in ax.spines.values():
        sp.set_color(GRID)
    ax.set_title("Stops by RPP collision prediction (recorded vs replay)", color=INK, fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)


def plot_scenes(path: str, replay: Replay, recorded: Recorded, stops: List[Dict], footprint: np.ndarray,
                regions: CellRegions) -> None:
    fig, axes = plt.subplots(1, len(stops), figsize=(4.2 * len(stops), 5.2), facecolor=SURFACE, squeeze=False)
    for ax, stop in zip(axes[0], stops):
        t = stop["start"] + 0.5
        ax.set_facecolor(SURFACE)
        pose = recorded.pose_at(t)
        cells = replay.lethal_cells_at(t)
        if pose is not None and cells is not None:
            cb = to_base(cells, pose)
            pts = recorded.points_near(t, replay.laser)
            if len(cb) and len(pts):
                d = np.min(np.hypot(cb[:, None, 0] - pts[None, :, 0], cb[:, None, 1] - pts[None, :, 1]), axis=1)
            else:
                d = np.full(len(cb), np.inf)
            seen = d <= regions.support_m
            ax.scatter(cb[seen, 1], cb[seen, 0], s=10, marker="s", color=SERIES[0], label="lethal (sensor point near)")
            ax.scatter(cb[~seen, 1], cb[~seen, 0], s=10, marker="s", color=SERIES[1], label="lethal (kept, no point)")
            lidar = recorded.points_near(t, replay.laser, 0.05, 0.0)
            ax.scatter(lidar[:, 1], lidar[:, 0], s=2, color=INK2, label="sensor points")
        ax.plot(footprint[:, 1], footprint[:, 0], color=INK, lw=1.5, label="footprint")
        ax.set_xlim(1.5, -1.5)
        ax.set_ylim(-1.0, 3.0)
        ax.set_aspect("equal")
        ax.grid(color=GRID, lw=0.5)
        ax.tick_params(colors=INK2, labelsize=8)
        for sp in ax.spines.values():
            sp.set_color(GRID)
        ax.set_title(f"{clock_text(stop['start'])}  {stop['dur']:.1f} s  {stop['cause']}", color=INK, fontsize=9)
        ax.set_xlabel("left <- y [m] -> right", color=INK2, fontsize=8)
        ax.set_ylabel("forward x [m]", color=INK2, fontsize=8)
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=4, frameon=False, fontsize=8)
    fig.suptitle(f"Local costmap at stop start ({replay.name}, robot frame, forward up)", color=INK, fontsize=10)
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)


def footprint_of(nav2_params: str) -> np.ndarray:
    params = yaml.safe_load(open(nav2_params))
    text = params["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    pts = np.array(yaml.safe_load(text), dtype=float)
    return np.vstack([pts, pts[:1]])


def parse_replays(items: List[str]) -> List[Tuple[str, str]]:
    out = []
    for item in items:
        name, _, path = item.rpartition("=")
        out.append((name or os.path.basename(os.path.normpath(path)), path))
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="元の rosbag")
    parser.add_argument("replays", nargs="+", help="再生の出力 (nav_replay.sh の OUT_DIR)。<名前>=<dir> で名前を付けられる")
    parser.add_argument("--skip", type=float, default=20.0, help="再生の記録の先頭から除く秒数 (起動の前置き)")
    parser.add_argument("--tol", type=float, default=0.5, help="停止の重なりの許容 [s]")
    parser.add_argument("--scenes", type=int, default=4, help="図にする、実機と重なる停止の場面の数 (最初の再生。長い順)")
    parser.add_argument("--output-dir", default=None, help="出力先 (既定: 最初の再生の出力)")
    parser.add_argument("--tz", default="+09:00", help="表示のタイムゾーン (UTC か ±HH:MM)")
    args = parser.parse_args()
    global DISPLAY_TZ
    DISPLAY_TZ = parse_tz(args.tz)

    replays_in = parse_replays(args.replays)
    ranges = [read_replay_range(os.path.join(path, "output")) for _, path in replays_in]
    t0 = max(r[0] for r in ranges) + args.skip
    t1 = min(r[1] for r in ranges)
    if t1 <= t0:
        raise SystemExit("エラー: 再生の記録の時間が重なりません (--skip が長すぎるかもしれません)")
    out_dir = args.output_dir or replays_in[0][1]
    os.makedirs(out_dir, exist_ok=True)

    recorded = Recorded(args.bag, t0, t1)
    real_stops = streaks(recorded.collisions, t0, t1)
    regions = CellRegions()
    result = {"window": [t0, t1], "real": {"stops": len(real_stops),
                                           "stop_sec": sum(b - a for a, b in real_stops)}, "replays": {}}
    rows = [("recorded", real_stops)]
    first = None
    for name, path in replays_in:
        replay = Replay(name, path, t0, t1)
        stops = streaks(replay.collisions, t0, t1)
        detail = classify_stops(replay, recorded, stops, real_stops, regions)
        causes = {c: sum(d["cause"] == c for d in detail) for c in CAUSES}
        result["replays"][name] = {
            "dir": path, "stops": len(stops), "short_stops": sum(b - a < 1.0 for a, b in stops),
            "stop_sec": sum(b - a for a, b in stops), "match": match_report(real_stops, stops, args.tol),
            "counts": replay.counts, "causes": causes, "detail": detail}
        rows.append((name, stops))
        if first is None:
            first = (replay, detail, path)

    with open(os.path.join(out_dir, "eval_nav_replay.json"), "w") as f:
        json.dump(result, f, indent=1)
    plot_timeline(os.path.join(out_dir, "timeline.png"), t0, t1, rows)
    replay, detail, path = first
    picked = sorted([d for d in detail if d["real"]], key=lambda d: -d["dur"])[:args.scenes]
    if picked:
        nav2_params = os.path.join(path, "nav2_params.yaml")
        if not os.path.exists(nav2_params):
            nav2_params = os.path.join(REPO_ROOT, "mg_navigation", "params", "nav2_params.yaml")
        plot_scenes(os.path.join(out_dir, "scenes.png"), replay, recorded,
                    sorted(picked, key=lambda d: d["start"]), footprint_of(nav2_params), regions)

    lines = [f"# ナビの再生の評価 ({clock_text(t0)}〜{clock_text(t1)})", "",
             f"実機の停止: {len(real_stops)} 回、{result['real']['stop_sec']:.0f} s", "",
             "| 再生 | 停止 [回] (1 s 未満) | 停止 [s] | 実機の停止との一致率 | 偶然の一致 | 待ちの時間切れ | 前進なし | 後退 | 首振り |",
             "| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for name, r in result["replays"].items():
        m, c = r["match"], r["counts"]
        lines.append(f"| {name} | {r['stops']} ({r['short_stops']}) | {r['stop_sec']:.0f} "
                     f"| {100 * m['match_rate']:.0f} % | {100 * m['chance_min']:.0f}〜{100 * m['chance_max']:.0f} % | {c['patience_exceeded']} "
                     f"| {c['progress_failed']} | {c['backup']} | {c['spin']} |")
    lines += ["", "停止の始まりの致死セル (前方・横 × 今のセンサの点が近くにある / ない):", "",
              "| 再生 | " + " | ".join(CAUSES) + " |", "| :--- |" + " ---: |" * len(CAUSES)]
    for name, r in result["replays"].items():
        lines.append(f"| {name} | " + " | ".join(str(r["causes"][c]) for c in CAUSES) + " |")
    text = "\n".join(lines) + "\n"
    with open(os.path.join(out_dir, "eval_nav_replay.md"), "w") as f:
        f.write(text)
    print(text)
    print(f"保存しました: {out_dir}")


if __name__ == "__main__":
    main()
