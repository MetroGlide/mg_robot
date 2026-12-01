#!/usr/bin/env python3
"""
calib_camera_ground.py

深度カメラで見た地面から、カメラの取り付け (URDF の関節の roll・pitch・z) を推定し、コンソールに出す。
URDF は書き換えない (反映するかは人が判断する)。

使い方:
  現地 (実機。平らな床に止めて、カメラのドライバが動いている状態で):
    calib_camera_ground.py [--duration 10] [--watch 2]
  bag から:
    calib_camera_ground.py --bag <bag> [--start S --end E]

- 地面は base_footprint の z = 0 の水平面とみなし、関節 (既定: top_frame_link -> camera_link_base) の
  roll・pitch・z を、地面がそうなるように解く。yaw・x・y は地面からは決まらないので今の値のまま
- 停止中 (/odom の速度が小さい) のフレームだけを使う
- --watch では、直近 --duration 秒のフレームで推定し直して、指定の間隔で出し続ける (取り付けを直しながら見る)
"""

import argparse
import math
import os
import sys
import time
from collections import deque
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import Buffer, TransformException, TransformListener

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.common import camera_ground as cg  # noqa: E402
from tools.common.bag import MessageDeserializer, open_reader  # noqa: E402
from tools.common.geo import chain_static_transforms  # noqa: E402

DEPTH_TOPIC = "/camera/camera/depth/image_rect_raw"
INFO_TOPIC = "/camera/camera/depth/camera_info"
IMU_TOPIC = "/camera/camera/imu"
ODOM_TOPIC = "/odom"
STOP_LINEAR = 0.02
STOP_ANGULAR = 0.02
# bag で、この秒数より長く動いたら停止区間を分ける
SEGMENT_SPLIT_SEC = 1.0
# 停止区間の表に出す最少のフレーム数
SEGMENT_MIN_FRAMES = 5


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--duration", type=float, default=10.0, help="集める秒数 (--watch では推定に使う直近の秒数)")
    p.add_argument("--watch", type=float, default=0.0, help="この間隔 [s] で推定を出し続ける (0 で 1 回だけ)")
    p.add_argument("--bag", help="bag から推定する")
    p.add_argument("--start", type=float, default=0.0, help="bag の先頭からの開始 [s]")
    p.add_argument("--end", type=float, default=float("inf"), help="bag の先頭からの終了 [s]")
    p.add_argument("--base-frame", default="base_footprint")
    p.add_argument("--parent-frame", default="top_frame_link", help="推定する関節の親")
    p.add_argument("--child-frame", default="camera_link_base", help="推定する関節の子")
    p.add_argument("--x-range", type=float, nargs=2, default=(0.6, 2.5), help="地面を取る前方の範囲 [m]")
    p.add_argument("--y-max", type=float, default=0.8, help="地面を取る左右の範囲 |y| [m]")
    p.add_argument("--z-tol", type=float, default=0.15, help="今の取り付けで見た地面の高さの許容 |z| [m]")
    p.add_argument("--threshold", type=float, default=0.02, help="平面に乗るとみなす距離 [m]")
    p.add_argument("--step", type=int, default=4, help="深度画像の間引き [画素]")
    p.add_argument("--max-rate", type=float, default=3.0, help="1 秒あたりに使うフレームの上限")
    p.add_argument("--ignore-odom", action="store_true", help="停止の判定をしない (/odom がない場合)")
    return p.parse_args()


def depth_image(msg) -> np.ndarray:
    if msg.encoding.upper() not in ("16UC1", "MONO16"):
        raise SystemExit(f"エラー: 深度画像の形式 {msg.encoding} には対応していません (16UC1 のみ)。")
    return np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.width).astype(np.float32) * 1e-3


def stamp_sec(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def is_stopped(twist) -> bool:
    return abs(twist.linear.x) < STOP_LINEAR and abs(twist.angular.z) < STOP_ANGULAR


def deg(v: float) -> float:
    return math.degrees(v)


def report(joint: cg.Joint, planes: List[cg.FramePlane], accel: Optional[np.ndarray], discarded: int,
           args, title: str):
    print("=" * 72)
    print(f" {title}")
    print("=" * 72)
    if not planes:
        print(" 地面を当てはめられたフレームがありません (止まっているか、前方に床が見えているかを確かめる)")
        return
    s = cg.summarize(planes)
    est = cg.solve_joint(joint, s.normal, s.offset)
    g_roll, g_pitch, g_height = cg.ground_in_base(joint.base_to_optical(), s.normal, s.offset)
    print(f" 関節: {args.parent_frame} -> {args.child_frame}")
    print(f" 使ったフレーム {s.frames}、捨てたフレーム (動いている・点が足りない) {discarded}")
    print(f" 平面に乗る点の割合 {s.inlier_ratio:.2f}、残差 {s.rms * 1000:.1f} mm、"
          f"地面の向きのばらつき (90%) {s.normal_spread_deg:.2f} 度、距離のばらつき (90%) {s.offset_spread * 1000:.1f} mm")
    print(f" 今の取り付けで見た地面: roll {deg(g_roll):+.2f} 度 (正 = 左が高い)、"
          f"pitch {deg(g_pitch):+.2f} 度 (正 = 前が高い)、原点の真下の高さ {g_height * 1000:+.1f} mm")
    print("")
    print(f" {'':8s} {'今の値':>12s} {'推定':>12s} {'差':>12s}")
    for name, now, new in (("roll", joint.rpy[0], est.roll), ("pitch", joint.rpy[1], est.pitch)):
        print(f" {name:8s} {deg(now):+11.3f}° {deg(new):+11.3f}° {deg(new - now):+11.3f}°")
    print(f" {'z':8s} {joint.xyz[2]:+11.4f}m {est.z:+11.4f}m {(est.z - joint.xyz[2]) * 1000:+10.1f}mm")
    print(f" (yaw {deg(joint.rpy[2]):+.3f}°、x {joint.xyz[0]:+.4f} m、y {joint.xyz[1]:+.4f} m は"
          "地面からは決まらないので今の値のまま)")
    print("")
    print(" xacro に書く値の例 (mg_description/urdf/mg_description.urdf.xacro の realsense_d435i):")
    print(f'   xyz="{joint.xyz[0]:.3f} {joint.xyz[1]:.3f} {est.z:.3f}" '
          f'rpy="{est.roll:.4f} {est.pitch:.4f} {joint.rpy[2]:.4f}"')
    if accel is not None:
        new_bo = joint.base_to_optical(est.roll, est.pitch, est.z)
        up = new_bo[:3, :3].T @ np.array([0.0, 0.0, 1.0])
        d_pitch, d_roll = cg.gravity_tilt(accel, up)
        print("")
        print(f" 参考: カメラ内蔵 IMU の重力と、推定した取り付けの差 (床が水平なら 0 に近い。IMU は未校正なので目安): "
              f"前後 {deg(d_pitch):+.2f} 度、左右 {deg(d_roll):+.2f} 度")
    warnings = cg.warnings_for(s)
    if warnings:
        print("")
        for w in warnings:
            print(f" 警告: {w}")
    print("=" * 72, flush=True)


class LiveCollector(Node):
    def __init__(self, args):
        super().__init__("calib_camera_ground")
        self.args = args
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.intrinsics: Optional[Tuple[float, float, float, float]] = None
        self.joint: Optional[cg.Joint] = None
        self.base_to_optical: Optional[np.ndarray] = None
        self.optical_frame: Optional[str] = None
        self.stopped: Optional[bool] = None
        self.planes: deque = deque()
        self.discarded: deque = deque()
        self.accel: deque = deque(maxlen=400)
        self.last_used = 0.0
        self.depth_count = 0
        self.create_subscription(CameraInfo, INFO_TOPIC, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, DEPTH_TOPIC, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        self.create_subscription(Imu, IMU_TOPIC, self.on_imu, qos_profile_sensor_data)

    def lookup(self, parent: str, child: str) -> np.ndarray:
        t = self.tf_buffer.lookup_transform(parent, child, Time()).transform
        q, p = t.rotation, t.translation
        return cg.transform(cg.quaternion_matrix(q.x, q.y, q.z, q.w), (p.x, p.y, p.z))

    def resolve_tf(self) -> Optional[str]:
        """TF から取り付けを組み立てる。足りなければ理由を返す。"""
        a = self.args
        try:
            self.joint = cg.Joint.from_transform(
                self.lookup(a.base_frame, a.parent_frame), self.lookup(a.parent_frame, a.child_frame),
                self.lookup(a.child_frame, self.optical_frame))
        except TransformException as e:
            return str(e)
        self.base_to_optical = self.joint.base_to_optical()
        return None

    def on_info(self, msg: CameraInfo):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_odom(self, msg: Odometry):
        self.stopped = is_stopped(msg.twist.twist)

    def on_imu(self, msg: Imu):
        a = msg.linear_acceleration
        if self.stopped is not False:
            self.accel.append((a.x, a.y, a.z))

    def on_depth(self, msg: Image):
        self.depth_count += 1
        self.optical_frame = msg.header.frame_id
        if self.intrinsics is None or self.base_to_optical is None:
            return
        now = time.monotonic()
        if now - self.last_used < 1.0 / self.args.max_rate:
            return
        self.last_used = now
        if self.stopped is False or (self.stopped is None and not self.args.ignore_odom):
            self.discarded.append(now)
            return
        a = self.args
        plane = cg.frame_plane(now, depth_image(msg), self.intrinsics, self.base_to_optical,
                               tuple(a.x_range), a.y_max, a.z_tol, a.threshold, a.step)
        if plane is None:
            self.discarded.append(now)
        else:
            self.planes.append(plane)

    def window(self, seconds: float):
        limit = time.monotonic() - seconds
        while self.planes and self.planes[0].stamp < limit:
            self.planes.popleft()
        while self.discarded and self.discarded[0] < limit:
            self.discarded.popleft()
        return list(self.planes), len(self.discarded)

    def mean_accel(self) -> Optional[np.ndarray]:
        return np.median(np.array(self.accel), axis=0) if len(self.accel) > 20 else None


def spin_for(node: Node, seconds: float, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if until is not None and until():
            return True
    return False


def run_live(args):
    rclpy.init()
    node = LiveCollector(args)
    try:
        if not spin_for(node, 5.0, lambda: node.intrinsics is not None and node.optical_frame is not None):
            missing = []
            if node.depth_count == 0:
                missing.append(f"{DEPTH_TOPIC} が来ない")
            if node.intrinsics is None:
                missing.append(f"{INFO_TOPIC} が来ない")
            raise SystemExit("エラー: " + "、".join(missing) + "。カメラのドライバが動いているかを確かめる。")
        reason = None
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            reason = node.resolve_tf()
            if reason is None:
                break
            spin_for(node, 0.2)
        if reason is not None:
            raise SystemExit(f"エラー: TF から取り付けを組み立てられません: {reason}")
        spin_for(node, 2.0, lambda: node.stopped is not None)
        if node.stopped is None:
            if not args.ignore_odom:
                raise SystemExit(f"エラー: {ODOM_TOPIC} が来ないので、止まっているか判定できません。"
                                 "止まっていることを確かめて --ignore-odom を付ける。")
            print(f"注意: {ODOM_TOPIC} がないので、停止の判定をせずに使います。", flush=True)
        elif not node.stopped:
            print("注意: ロボットが動いています。止まっている間のフレームだけを使います。", flush=True)
        print(f"{args.duration:.0f} 秒集めます (動かさないでください)...", flush=True)
        spin_for(node, args.duration)
        planes, discarded = node.window(args.duration)
        report(node.joint, planes, node.mean_accel(), discarded, args, "カメラの取り付けの推定 (現地)")
        while args.watch > 0:
            spin_for(node, args.watch)
            planes, discarded = node.window(args.duration)
            report(node.joint, planes, node.mean_accel(), discarded, args,
                   f"カメラの取り付けの推定 (直近 {args.duration:.0f} 秒、Ctrl+C で終了)")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def read_static(bag: str) -> Dict[str, Tuple[str, np.ndarray]]:
    reader = open_reader(bag, topics=["/tf_static"])
    de = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    static: Dict[str, Tuple[str, np.ndarray]] = {}
    while reader.has_next():
        name, raw, _ = reader.read_next()
        for tf in de.deserialize(name, raw).transforms:
            q, p = tf.transform.rotation, tf.transform.translation
            static[tf.child_frame_id] = (
                tf.header.frame_id, cg.transform(cg.quaternion_matrix(q.x, q.y, q.z, q.w), (p.x, p.y, p.z)))
    return static


def run_bag(args):
    static = read_static(args.bag)
    reader = open_reader(args.bag, topics=[DEPTH_TOPIC, INFO_TOPIC, ODOM_TOPIC, IMU_TOPIC])
    de = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    t0 = None
    intrinsics = None
    joint = None
    base_to_optical = None
    stopped = None
    moving_since = None
    last_used = -1.0
    # 停止区間ごとに分ける
    segments: List[List[cg.FramePlane]] = [[]]
    accels: List[List[Tuple[float, float, float]]] = [[]]
    discarded = 0
    while reader.has_next():
        name, raw, bag_t = reader.read_next()
        t = bag_t * 1e-9
        t0 = t if t0 is None else t0
        if t - t0 < args.start:
            continue
        if t - t0 > args.end:
            break
        msg = de.deserialize(name, raw)
        if name == ODOM_TOPIC:
            stopped = is_stopped(msg.twist.twist)
            if stopped:
                moving_since = None
            elif moving_since is None:
                moving_since = t
            elif t - moving_since > SEGMENT_SPLIT_SEC and segments[-1]:
                segments.append([])
                accels.append([])
        elif name == INFO_TOPIC:
            intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        elif name == IMU_TOPIC:
            if stopped:
                a = msg.linear_acceleration
                accels[-1].append((a.x, a.y, a.z))
        elif name == DEPTH_TOPIC:
            if joint is None:
                joint = cg.Joint.from_transform(
                    chain_static_transforms(static, args.base_frame, args.parent_frame),
                    chain_static_transforms(static, args.parent_frame, args.child_frame),
                    chain_static_transforms(static, args.child_frame, msg.header.frame_id))
                base_to_optical = joint.base_to_optical()
            if intrinsics is None or t - last_used < 1.0 / args.max_rate:
                continue
            last_used = t
            if not (stopped or args.ignore_odom):
                continue
            plane = cg.frame_plane(t - t0, depth_image(msg), intrinsics, base_to_optical,
                                   tuple(args.x_range), args.y_max, args.z_tol, args.threshold, args.step)
            if plane is None:
                discarded += 1
            else:
                segments[-1].append(plane)
    if joint is None:
        raise SystemExit(f"エラー: bag に {DEPTH_TOPIC} がありません。")
    segments = [s for s in segments if s]
    shown = [seg for seg in segments if len(seg) >= SEGMENT_MIN_FRAMES]
    print(f" 停止区間ごと ({SEGMENT_MIN_FRAMES} フレーム以上の {len(shown)} 区間 / 全 {len(segments)} 区間。"
          "区間の開始 [s]、フレーム数、今の取り付けで見た地面の roll・pitch [度]、高さ [mm]):")
    for seg in shown:
        s = cg.summarize(seg)
        r, p, h = cg.ground_in_base(base_to_optical, s.normal, s.offset)
        print(f"   {seg[0].stamp:8.1f} s  {s.frames:4d}  roll {deg(r):+.2f}  pitch {deg(p):+.2f}  "
              f"高さ {h * 1000:+.1f}  平面に乗る点 {s.inlier_ratio:.2f}")
    planes = [p for seg in segments for p in seg]
    all_accel = [a for seg in accels for a in seg]
    accel = np.median(np.array(all_accel), axis=0) if len(all_accel) > 20 else None
    report(joint, planes, accel, discarded, args,
           f"カメラの取り付けの推定 (bag: {os.path.basename(args.bag.rstrip('/'))})")


def main():
    args = parse_args()
    if args.bag:
        run_bag(args)
    else:
        run_live(args)


if __name__ == "__main__":
    main()
