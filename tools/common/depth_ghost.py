"""深度の障害物検出の、誤対応らしい検出 (浮いた塊) と一過性の検出を数えるための計算。

浮いた塊: 障害物の点の塊を深度画像に投影し、塊の各列の下端のすぐ下の画素を見る。実在の物が床に
立っていれば、すぐ下も同じくらいの距離に見える。すぐ下が奥 (床) か無効なら「浮いている」とする。
ただし、張り出した物・差し出した手なども浮いた塊になるので、誤対応かどうかの判定には使わない
(場所・時間の傾向を数える目安)。
"""

from typing import List, Tuple

import numpy as np
from scipy import ndimage

# 塊の下端から見る画素の範囲 [行]
BELOW_ROWS = (3, 13)
# 同じ距離とみなす割合、奥とみなす倍率
NEAR_RATIO = 0.2
FAR_FACTOR = 1.25


def clusters(points: np.ndarray, grid: float = 0.05) -> Tuple[np.ndarray, int]:
    """base の点 (N x 3) を x-y の格子でまとめ、隣の格子 (斜めを含む) をつないだ塊の番号 (1 から) を返す。"""
    gx = np.floor(points[:, 0] / grid).astype(int)
    gy = np.floor(points[:, 1] / grid).astype(int)
    gx -= gx.min()
    gy -= gy.min()
    occ = np.zeros((gx.max() + 1, gy.max() + 1), bool)
    occ[gx, gy] = True
    labels, count = ndimage.label(occ, structure=np.ones((3, 3), bool))
    return labels[gx, gy], count


def project(points: np.ndarray, base_to_optical: np.ndarray, intrinsics: Tuple[float, float, float, float],
            shape: Tuple[int, int]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """base の点を深度画像の画素 (列 u, 行 v) と、光学座標の z (前方の距離) に移す。"""
    optical_to_base_rot = base_to_optical[:3, :3]
    p = (points - base_to_optical[:3, 3]) @ optical_to_base_rot
    fx, fy, cx, cy = intrinsics
    z = np.maximum(p[:, 2], 1e-6)
    u = np.clip(np.round(fx * p[:, 0] / z + cx).astype(int), 0, shape[1] - 1)
    v = np.clip(np.round(fy * p[:, 1] / z + cy).astype(int), 0, shape[0] - 1)
    return u, v, p[:, 2]


def below_ratios(depth: np.ndarray, u: np.ndarray, v: np.ndarray, distance: float) -> Tuple[float, float, float]:
    """塊の各列の下端のすぐ下の画素のうち、同じ距離 / 奥 / 無効 の割合。"""
    values = []
    for col in np.unique(u):
        bottom = v[u == col].max()
        values.append(depth[min(bottom + BELOW_ROWS[0], depth.shape[0]):
                            min(bottom + BELOW_ROWS[1], depth.shape[0]), col])
    below = np.concatenate(values) if values else np.zeros(0)
    if len(below) == 0:
        return 0.0, 0.0, 1.0
    near = ((below > 0) & (np.abs(below - distance) <= NEAR_RATIO * distance)).mean()
    far = (below > FAR_FACTOR * distance).mean()
    invalid = (below == 0).mean()
    return float(near), float(far), float(invalid)


def is_floating(near: float, far: float, invalid: float) -> bool:
    """塊のすぐ下に同じ距離の面がほとんどなく、奥 (床) か無効が大半なら浮いている。"""
    return far + invalid > 0.7 and near < 0.3


def run_lengths(flags: np.ndarray) -> List[int]:
    """真が続いた長さの一覧。"""
    out = []
    count = 0
    for f in flags:
        if f:
            count += 1
        elif count:
            out.append(count)
            count = 0
    if count:
        out.append(count)
    return out
