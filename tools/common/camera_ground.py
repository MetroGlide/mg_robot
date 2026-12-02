"""深度カメラで見た地面から、カメラの取り付け (関節の roll・pitch・z) を推定する計算。

座標系:
- base: base_footprint (地面が z = 0 の水平面になる前提)
- 光学座標: 深度画像の座標 (x 右、y 下、z 前)
- 関節: parent -> child (例: top_frame_link -> camera_link_base)。base -> parent と child -> 光学座標は固定とみなす

平面は n . p + d = 0 (n は単位ベクトル) で表す。
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares

# 推定の結果を信頼してよいかの目安
MIN_FRAMES = 10
MAX_NORMAL_SPREAD_DEG = 0.5
MIN_INLIER_RATIO = 0.6


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """四元数の回転行列 (3x3)。"""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF の rpy (固定軸 x, y, z の順) の回転行列。R = Rz(yaw) Ry(pitch) Rx(roll)。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_rpy(rot: np.ndarray) -> Tuple[float, float, float]:
    """回転行列を URDF の rpy に分ける (pitch は ±90 度未満とする)。"""
    pitch = math.asin(max(-1.0, min(1.0, -rot[2, 0])))
    roll = math.atan2(rot[2, 1], rot[2, 2])
    yaw = math.atan2(rot[1, 0], rot[0, 0])
    return roll, pitch, yaw


def transform(rot: np.ndarray, xyz: Sequence[float]) -> np.ndarray:
    """回転行列と並進から 4x4 の同次変換を作る。"""
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = xyz
    return t


@dataclass
class Joint:
    """推定する関節 (parent -> child) と、その前後の固定の変換。"""
    base_to_parent: np.ndarray
    xyz: Tuple[float, float, float]
    rpy: Tuple[float, float, float]
    child_to_optical: np.ndarray

    @classmethod
    def from_transform(cls, base_to_parent: np.ndarray, joint: np.ndarray,
                       child_to_optical: np.ndarray) -> "Joint":
        return cls(base_to_parent, tuple(joint[:3, 3]), matrix_rpy(joint[:3, :3]), child_to_optical)

    def base_to_optical(self, roll: Optional[float] = None, pitch: Optional[float] = None,
                        z: Optional[float] = None) -> np.ndarray:
        r = self.rpy[0] if roll is None else roll
        p = self.rpy[1] if pitch is None else pitch
        xyz = (self.xyz[0], self.xyz[1], self.xyz[2] if z is None else z)
        joint = transform(rpy_matrix(r, p, self.rpy[2]), xyz)
        return self.base_to_parent @ joint @ self.child_to_optical


@dataclass
class FramePlane:
    """1 フレームの地面の平面 (光学座標)。"""
    stamp: float
    normal: np.ndarray
    offset: float
    inlier_ratio: float
    rms: float
    n_points: int


def depth_points(depth: np.ndarray, fx: float, fy: float, cx: float, cy: float,
                 step: int = 4) -> np.ndarray:
    """深度画像 [m] (0 は無効) を、間引いて光学座標の点 (N x 3) にする。"""
    sub = depth[::step, ::step]
    vv, uu = np.mgrid[0:depth.shape[0]:step, 0:depth.shape[1]:step]
    valid = sub > 0
    z = sub[valid]
    return np.stack([(uu[valid] - cx) / fx * z, (vv[valid] - cy) / fy * z, z], axis=1)


def select_ground(points: np.ndarray, base_to_optical: np.ndarray, x_range: Tuple[float, float],
                  y_max: float, z_tol: float) -> np.ndarray:
    """今の取り付けで base に移した点のうち、地面を取る範囲 (前方 x、左右 |y|、高さ |z|) に入る点の印。"""
    pb = points @ base_to_optical[:3, :3].T + base_to_optical[:3, 3]
    return ((pb[:, 0] >= x_range[0]) & (pb[:, 0] <= x_range[1]) & (np.abs(pb[:, 1]) <= y_max)
            & (np.abs(pb[:, 2]) <= z_tol))


def fit_plane(points: np.ndarray, threshold: float, iterations: int = 200,
              rng: Optional[np.random.Generator] = None) -> Tuple[np.ndarray, float, np.ndarray]:
    """RANSAC で平面を当てはめ、平面に乗る点で最小二乗に直す。(法線, 距離, 平面に乗る点の印) を返す。"""
    rng = np.random.default_rng(0) if rng is None else rng
    best = np.zeros(len(points), bool)
    for _ in range(iterations):
        sample = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        inliers = np.abs(points @ normal - normal @ sample[0]) < threshold
        if inliers.sum() > best.sum():
            best = inliers
    centroid = points[best].mean(axis=0)
    _, _, vt = np.linalg.svd(points[best] - centroid)
    normal = vt[2]
    offset = -float(normal @ centroid)
    inliers = np.abs(points @ normal + offset) < threshold
    return normal, offset, inliers


def frame_plane(stamp: float, depth: np.ndarray, intrinsics: Tuple[float, float, float, float],
                base_to_optical: np.ndarray, x_range: Tuple[float, float], y_max: float, z_tol: float,
                threshold: float, step: int = 4, min_points: int = 200) -> Optional[FramePlane]:
    """1 フレームの地面の平面を求める。点が足りなければ None。"""
    points = depth_points(depth, *intrinsics, step=step)
    ground = points[select_ground(points, base_to_optical, x_range, y_max, z_tol)]
    if len(ground) < min_points:
        return None
    normal, offset, inliers = fit_plane(ground, threshold)
    # base で上を向く法線にそろえる
    if (base_to_optical[:3, :3] @ normal)[2] < 0:
        normal, offset = -normal, -offset
    residual = ground[inliers] @ normal + offset
    return FramePlane(stamp, normal, offset, float(inliers.mean()),
                      float(np.sqrt(np.mean(residual ** 2))), int(len(ground)))


@dataclass
class PlaneSummary:
    """フレームの平面の中央値と、ばらつき。"""
    normal: np.ndarray
    offset: float
    frames: int
    normal_spread_deg: float
    offset_spread: float
    inlier_ratio: float
    rms: float


def summarize(planes: List[FramePlane]) -> PlaneSummary:
    normals = np.array([p.normal for p in planes])
    normal = np.median(normals, axis=0)
    normal /= np.linalg.norm(normal)
    offsets = np.array([p.offset for p in planes])
    angles = np.degrees(np.arccos(np.clip(normals @ normal, -1.0, 1.0)))
    return PlaneSummary(normal, float(np.median(offsets)), len(planes),
                        float(np.percentile(angles, 90)) if len(angles) else float("nan"),
                        float(np.percentile(np.abs(offsets - np.median(offsets)), 90)),
                        float(np.median([p.inlier_ratio for p in planes])),
                        float(np.median([p.rms for p in planes])))


def ground_in_base(base_to_optical: np.ndarray, normal: np.ndarray,
                   offset: float) -> Tuple[float, float, float]:
    """光学座標の平面を base で見た傾き (roll, pitch [rad]) と、原点の真下の地面の高さ [m]。

    roll は左 (+y) が高いと正、pitch は前 (+x) が高いと正。
    """
    rot = base_to_optical[:3, :3]
    nb = rot @ normal
    db = offset - nb @ base_to_optical[:3, 3]
    roll = math.atan2(-nb[1], nb[2])
    pitch = math.atan2(-nb[0], nb[2])
    return roll, pitch, -db / nb[2]


@dataclass
class JointEstimate:
    roll: float
    pitch: float
    z: float
    cost: float


def solve_joint(joint: Joint, normal: np.ndarray, offset: float) -> JointEstimate:
    """地面が base の z = 0 で水平になる、関節の roll・pitch・z を解く (yaw・x・y は今の値のまま)。"""
    def residual(v):
        bo = joint.base_to_optical(v[0], v[1], v[2])
        nb = bo[:3, :3] @ normal
        db = offset - nb @ bo[:3, 3]
        return [nb[0], nb[1], db]

    x0 = [joint.rpy[0], joint.rpy[1], joint.xyz[2]]
    result = least_squares(residual, x0, xtol=1e-12, ftol=1e-12)
    return JointEstimate(float(result.x[0]), float(result.x[1]), float(result.x[2]), float(result.cost))


def warnings_for(summary: PlaneSummary) -> List[str]:
    """推定を信頼してよいかの目安で、外れたものを挙げる。"""
    out = []
    if summary.frames < MIN_FRAMES:
        out.append(f"使えたフレームが少ない ({summary.frames} < {MIN_FRAMES})")
    if summary.normal_spread_deg > MAX_NORMAL_SPREAD_DEG:
        out.append(f"フレームの間で地面の向きがばらつく (90% 点 {summary.normal_spread_deg:.2f} 度 > "
                   f"{MAX_NORMAL_SPREAD_DEG} 度)。揺れている・物が写っている可能性")
    if summary.inlier_ratio < MIN_INLIER_RATIO:
        out.append(f"平面に乗る点の割合が低い ({summary.inlier_ratio:.2f} < {MIN_INLIER_RATIO})。"
                   "床が平らでない・物が写っている可能性。範囲 (--x-range, --y-max) を狭める")
    return out


def gravity_tilt(accel: np.ndarray, up_optical: np.ndarray) -> Tuple[float, float]:
    """加速度 (静止時は上向き) と、取り付けから求めた上向きの、光学座標での傾きの差 (前後, 左右 [rad])。

    前後は光学 x 軸まわり、左右は光学 z 軸まわりの角度の差。IMU の軸は光学座標と同じ向きとみなす。
    """
    def angles(v):
        return math.atan2(v[2], -v[1]), math.atan2(v[0], -v[1])
    a = angles(accel / np.linalg.norm(accel))
    u = angles(up_optical)
    return a[0] - u[0], a[1] - u[1]
