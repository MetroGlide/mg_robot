#!/usr/bin/env python3
"""
eval_depth_ghost.py

深度カメラの障害物検出 (/obstacle_detection_3d_node/points_obstacle) から、誤対応らしい検出の傾向を数える。
カメラの設定を変えた記録どうしや、校正の前後を比べるのに使う (mg_drivers/doc/realsense.md)。

使い方:
  eval_depth_ghost.py <bag> [--start S --end E] [-o depth_ghost.md | --output-dir DIR | --output-to-bag-dir]

数えるもの (左右は base_footprint の y の符号):
- 一過性の検出: 検出が出てから 2 メッセージ以内 (約 0.3 s) で消えたもの。1 時間あたりの回数
- 浮いた塊: 障害物の点の塊のうち、深度画像で塊のすぐ下が奥 (床) か無効のもの。ステレオの誤対応はこれになる。
  張り出した物・差し出した手なども浮いた塊になるので、誤対応かどうかは切り抜きの画像を見て判断する
- 停止中・移動中と、深度画像の列ごとの割合

出力: 集計の markdown と、浮いた塊の切り抜きの画像 (カラー / 深度 / 赤外 (記録があれば)。同じディレクトリ)
"""

import argparse
import math
import os
import sys
from typing import Dict, List, Optional

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.common import depth_ghost as dg  # noqa: E402
from tools.common.bag import MessageDeserializer, open_reader, read_static_transforms  # noqa: E402
from tools.common.cli import add_output_args, resolve_output_path  # noqa: E402
from tools.common.geo import chain_static_transforms  # noqa: E402

DEPTH = "/camera/camera/depth/image_rect_raw"
DEPTH_INFO = "/camera/camera/depth/camera_info"
COLOR = "/camera/camera/color/image_raw"
COLOR_INFO = "/camera/camera/color/camera_info"
INFRA = "/camera/camera/infra1/image_rect_raw"
OBST = "/obstacle_detection_3d_node/points_obstacle"
ODOM = "/odom"
BASE_FRAME = "base_footprint"
SHORT_RUN = 2
COLUMN_BINS = 4
CROP = 48

def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def cloud_xyz(msg) -> np.ndarray:
    n = msg.width * msg.height
    if n == 0:
        return np.zeros((0, 3))
    fields = {f.name: f.offset for f in msg.fields}
    arr = np.frombuffer(bytes(msg.data), np.uint8).reshape(n, msg.point_step)
    return np.stack([np.frombuffer(arr[:, fields[k]:fields[k] + 4].tobytes(), np.float32) for k in "xyz"], 1)


def image(msg) -> np.ndarray:
    if msg.encoding.upper() in ("16UC1", "MONO16"):
        return np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.width).astype(np.float32) * 1e-3
    channels = 1 if msg.encoding.lower() in ("mono8", "8uc1") else 3
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, channels)
    return img[:, :, ::-1] if msg.encoding.lower().startswith("bgr") else img


def crop(img: Optional[np.ndarray], u: int, v: int) -> np.ndarray:
    shape = (2 * CROP, 2 * CROP) + (() if img is None or img.ndim == 2 else (img.shape[2],))
    out = np.zeros(shape, np.float32 if img is None or img.dtype != np.uint8 else np.uint8)
    if img is None:
        return out
    y0, x0 = v - CROP, u - CROP
    ys = slice(max(y0, 0), min(y0 + 2 * CROP, img.shape[0]))
    xs = slice(max(x0, 0), min(x0 + 2 * CROP, img.shape[1]))
    out[ys.start - y0:ys.stop - y0, xs.start - x0:xs.stop - x0] = img[ys, xs]
    return out


class Evaluator:
    def __init__(self, base_to_optical: np.ndarray, depth_to_color: Optional[np.ndarray], max_crops: int):
        self.base_to_optical = base_to_optical
        self.depth_to_color = depth_to_color
        self.max_crops = max_crops
        self.intrinsics = None
        self.color_intrinsics = None
        self.messages: List[Dict] = []
        self.clusters: List[Dict] = []
        self.crops: List[Dict] = []
        self.rng = np.random.default_rng(0)

    def add(self, t: float, moving: bool, points: np.ndarray, depth: np.ndarray,
            color: Optional[np.ndarray], infra: Optional[np.ndarray]):
        self.messages.append({"t": t, "moving": moving,
                              "left": bool((points[:, 1] > 0).any()) if len(points) else False,
                              "right": bool((points[:, 1] <= 0).any()) if len(points) else False})
        if not len(points) or self.intrinsics is None:
            return
        labels, count = dg.clusters(points)
        u_all, v_all, z_all = dg.project(points, self.base_to_optical, self.intrinsics, depth.shape)
        for k in range(1, count + 1):
            sel = labels == k
            if sel.sum() < 4:
                continue
            u, v = u_all[sel], v_all[sel]
            values = depth[v, u]
            distance = float(np.median(values[values > 0])) if (values > 0).any() else float(np.median(z_all[sel]))
            near, far, invalid = dg.below_ratios(depth, u, v, distance)
            floating = dg.is_floating(near, far, invalid)
            self.clusters.append({"t": t, "moving": moving, "floating": floating, "u": float(np.median(u)),
                                  "y": float(np.median(points[sel, 1])), "x": float(np.median(points[sel, 0])),
                                  "z_min": float(points[sel, 2].min()), "z_max": float(points[sel, 2].max()),
                                  "pixels": int(sel.sum())})
            if floating and len(self.crops) < self.max_crops * 20 and self.rng.random() < 0.5:
                uc, vc = int(np.median(u)), int(np.median(v))
                cu, cv = self.color_pixel(uc, vc, distance, color)
                mask = np.zeros(depth.shape, bool)
                mask[v, u] = True
                self.crops.append({"cluster": self.clusters[-1], "color": crop(color, cu, cv),
                                   "depth": crop(depth, uc, vc), "mask": crop(mask.astype(np.float32), uc, vc),
                                   "infra": crop(infra, uc, vc) if infra is not None else None})

    def color_pixel(self, u: int, v: int, distance: float, color: Optional[np.ndarray]):
        """深度画像の画素 (距離 distance) が写るカラー画像の画素。分からなければ (0, 0)。"""
        if color is None or self.color_intrinsics is None or self.depth_to_color is None:
            return 0, 0
        fx, fy, cx, cy = self.intrinsics
        p = np.array([(u - cx) / fx * distance, (v - cy) / fy * distance, distance])
        q = self.depth_to_color[:3, :3] @ p + self.depth_to_color[:3, 3]
        cfx, cfy, ccx, ccy = self.color_intrinsics
        return int(cfx * q[0] / q[2] + ccx), int(cfy * q[1] / q[2] + ccy)


def summarize(ev: Evaluator, duration_h: float, bag: str, width: int) -> str:
    msgs = ev.messages
    lines = [f"# 深度の誤対応らしい検出の集計", "", f"- bag: `{bag}`",
             f"- 障害物のメッセージ {len(msgs)}、長さ {duration_h * 60:.1f} 分", ""]
    lines += ["## 一過性の検出 (出てから 2 メッセージ以内で消えた検出)", "",
              "| 側 | 検出のあるメッセージ | 連続した検出 [回/h] | うち一過性 [回/h] |", "| --- | --- | --- | --- |"]
    for side, name in (("left", "左"), ("right", "右")):
        flags = np.array([m[side] for m in msgs], bool)
        runs = dg.run_lengths(flags)
        short = sum(1 for r in runs if r <= SHORT_RUN)
        lines.append(f"| {name} | {flags.mean() * 100 if len(flags) else 0:.1f}% | "
                     f"{len(runs) / max(duration_h, 1e-9):.0f} | {short / max(duration_h, 1e-9):.0f} |")
    cl = ev.clusters
    lines += ["", "## 浮いた塊 (塊のすぐ下が奥か無効。誤対応のほか、張り出した物・手なども入る)", ""]
    if not cl:
        lines.append("塊がありません。")
        return "\n".join(lines) + "\n"
    flo = np.array([c["floating"] for c in cl])
    mov = np.array([c["moving"] for c in cl])
    right = np.array([c["y"] <= 0 for c in cl])
    u = np.array([c["u"] for c in cl])
    lines += ["| 区分 | 塊 | 浮いた塊 | 割合 |", "| --- | --- | --- | --- |"]
    for name, m in (("全体", np.ones(len(cl), bool)), ("停止中", ~mov), ("移動中", mov),
                    ("左 (y>0)", ~right), ("右 (y<=0)", right)):
        lines.append(f"| {name} | {m.sum()} | {flo[m].sum()} | {flo[m].mean() * 100 if m.any() else 0:.0f}% |")
    lines += ["", "深度画像の列ごと (左から右):", "", "| 列 | 塊 | 浮いた塊の割合 |", "| --- | --- | --- |"]
    edges = np.linspace(0, width, COLUMN_BINS + 1)
    for i in range(COLUMN_BINS):
        m = (u >= edges[i]) & (u < edges[i + 1])
        lines.append(f"| {edges[i]:.0f}〜{edges[i + 1]:.0f} | {m.sum()} | "
                     f"{flo[m].mean() * 100 if m.any() else 0:.0f}% |")
    return "\n".join(lines) + "\n"


def draw_crops(ev: Evaluator, path: str, max_crops: int):
    items = ev.crops[:: max(len(ev.crops) // max_crops, 1)][:max_crops]
    if not items:
        return False
    rows = 3 if any(c["infra"] is not None for c in items) else 2
    cols = min(12, len(items))
    blocks = math.ceil(len(items) / cols)
    fig, ax = plt.subplots(rows * blocks, cols, figsize=(2 * cols, 2.1 * rows * blocks), squeeze=False)
    for i, item in enumerate(items):
        b, j = divmod(i, cols)
        c = item["cluster"]
        ax[b * rows, j].imshow(item["color"])
        ax[b * rows, j].set_title(f"t{c['t']:.0f} x{c['x']:.1f} y{c['y']:.1f}", fontsize=7)
        ax[b * rows + 1, j].imshow(item["depth"], vmin=0, vmax=4, cmap="turbo")
        ax[b * rows + 1, j].contour(item["mask"] > 0.5, levels=[0.5], colors="w", linewidths=0.8)
        ax[b * rows + 1, j].set_title(f"z {c['z_min']:.2f}-{c['z_max']:.2f}", fontsize=7)
        if rows == 3 and item["infra"] is not None:
            ax[b * rows + 2, j].imshow(item["infra"].squeeze(), cmap="gray")
            ax[b * rows + 2, j].contour(item["mask"] > 0.5, levels=[0.5], colors="r", linewidths=0.8)
    for a in ax.ravel():
        a.axis("off")
    fig.suptitle("floating clusters (top: color, middle: depth 0-4 m with cluster (white)"
                 + (", bottom: left infrared with cluster (red)" if rows == 3 else "") + ")")
    fig.tight_layout()
    fig.savefig(path, dpi=70)
    plt.close(fig)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--start", type=float, default=0.0, help="bag の先頭からの開始 [s]")
    parser.add_argument("--end", type=float, default=float("inf"), help="bag の先頭からの終了 [s]")
    parser.add_argument("--crops", type=int, default=48, help="切り抜きの数")
    add_output_args(parser, "depth_ghost.md")
    args = parser.parse_args()
    out = resolve_output_path(args.bag, "depth_ghost.md", args.output, args.output_to_bag_dir, args.output_dir)

    static = read_static_transforms(args.bag)
    reader = open_reader(args.bag, topics=[DEPTH, DEPTH_INFO, COLOR, COLOR_INFO, INFRA, OBST, ODOM])
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    de = MessageDeserializer(topics)
    ev: Optional[Evaluator] = None
    depth_by_stamp: Dict[float, np.ndarray] = {}
    infra_by_stamp: Dict[float, np.ndarray] = {}
    pending = []
    color = None
    moving = False
    t0 = t_first = t_last = None
    width = 0

    def flush(force_stamp=None):
        keep = []
        for item in pending:
            key = min(depth_by_stamp, key=lambda k: abs(k - item[0]), default=None)
            if key is not None and abs(key - item[0]) <= 0.005:
                ev.add(item[1], item[2], item[3], depth_by_stamp[key], item[4], infra_by_stamp.get(key))
            elif force_stamp is None or item[0] > force_stamp - 1.0:
                keep.append(item)
        pending[:] = keep

    while reader.has_next():
        name, raw, bag_t = reader.read_next()
        t = bag_t * 1e-9
        t0 = t if t0 is None else t0
        if t - t0 < args.start:
            continue
        if t - t0 > args.end:
            break
        msg = de.deserialize(name, raw)
        if name == ODOM:
            moving = abs(msg.twist.twist.linear.x) > 0.02 or abs(msg.twist.twist.angular.z) > 0.02
        elif name == DEPTH_INFO and ev is not None and ev.intrinsics is None:
            ev.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        elif name == COLOR_INFO and ev is not None and ev.color_intrinsics is None:
            ev.color_intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            if msg.header.frame_id in static:
                ev.depth_to_color = (np.linalg.inv(ev.base_to_optical)
                                     @ chain_static_transforms(static, BASE_FRAME, msg.header.frame_id))
        elif name == COLOR:
            color = image(msg)
        elif name == INFRA:
            infra_by_stamp[round(stamp(msg), 3)] = image(msg)
            if len(infra_by_stamp) > 10:
                infra_by_stamp.pop(next(iter(infra_by_stamp)))
        elif name == DEPTH:
            if ev is None:
                ev = Evaluator(chain_static_transforms(static, BASE_FRAME, msg.header.frame_id), None, args.crops)
            depth_by_stamp[round(stamp(msg), 3)] = image(msg)
            width = msg.width
            if len(depth_by_stamp) > 10:
                depth_by_stamp.pop(next(iter(depth_by_stamp)))
            flush(stamp(msg))
        elif name == OBST and ev is not None:
            t_first = t if t_first is None else t_first
            t_last = t
            pending.append((stamp(msg), t - t0, moving, cloud_xyz(msg), color))
            flush()
    if ev is None or t_first is None:
        raise SystemExit(f"エラー: bag に {DEPTH} と {OBST} がそろっていません。")
    text = summarize(ev, (t_last - t_first) / 3600.0, args.bag, width)
    crops_path = os.path.splitext(out)[0] + "_crops.png"
    if draw_crops(ev, crops_path, args.crops):
        text += f"\n浮いた塊の切り抜き: `{os.path.basename(crops_path)}`\n"
    with open(out, "w", encoding="utf-8") as f:
        f.write(text)
    print(text)
    print(f"保存: {out}")


if __name__ == "__main__":
    main()
