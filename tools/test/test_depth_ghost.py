import numpy as np

from tools.common import camera_ground as cg
from tools.common import depth_ghost as dg

INTRINSICS = (419.0, 419.0, 423.8, 239.4)
SHAPE = (480, 848)


def _base_to_optical():
    return (cg.transform(np.eye(3), (0.23, 0.0, 0.60))
            @ cg.transform(cg.rpy_matrix(0.0, 0.27, 0.0), (0.02, 0.0, -0.23))
            @ cg.transform(cg.quaternion_matrix(0.5, -0.5, 0.5, -0.5), (0.0, 0.0, 0.0)))


def _floor_depth(bo):
    fx, fy, cx, cy = INTRINSICS
    vv, uu = np.mgrid[0:SHAPE[0], 0:SHAPE[1]]
    rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones(SHAPE)], axis=-1) @ bo[:3, :3].T
    depth = np.where(rays[..., 2] < -1e-6, -bo[2, 3] / np.minimum(rays[..., 2], -1e-6), 0.0)
    depth[depth > 8.0] = 0.0
    return depth


def test_clusters_join_neighbours_and_split_distant_points():
    points = np.array([[1.0, 0.0, 0.2], [1.04, 0.04, 0.2], [2.0, 1.0, 0.2]])
    labels, count = dg.clusters(points)
    assert count == 2
    assert labels[0] == labels[1] != labels[2]


def test_project_round_trips_depth_pixels():
    bo = _base_to_optical()
    fx, fy, cx, cy = INTRINSICS
    u, v, z = 600, 200, 1.5
    p_opt = np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])
    p_base = bo[:3, :3] @ p_opt + bo[:3, 3]
    pu, pv, pz = dg.project(p_base[None, :], bo, INTRINSICS, SHAPE)
    assert (pu[0], pv[0]) == (u, v)
    assert abs(pz[0] - z) < 1e-9


def test_a_box_standing_on_the_floor_is_supported():
    # 床に立つ箱の前面 (光学座標で一定の距離の面)。下端のすぐ下は床で、距離がほぼ同じ
    bo = _base_to_optical()
    depth = _floor_depth(bo)
    face_rows = slice(150, 215)
    floor_at_bottom = depth[215, 600]
    depth[face_rows, 580:620] = floor_at_bottom
    vv, uu = np.mgrid[face_rows, 580:620]
    near, far, invalid = dg.below_ratios(depth, uu.ravel(), vv.ravel(), floor_at_bottom)
    assert not dg.is_floating(near, far, invalid)


def test_a_patch_closer_than_the_floor_behind_it_is_floating():
    # 2.7 m 先の床の画素が 0.9 m と測られた塊 (ステレオの誤対応)。すぐ下は奥の床
    bo = _base_to_optical()
    depth = _floor_depth(bo)
    rows, cols = slice(180, 195), slice(640, 680)
    depth[rows, cols] = 0.9
    vv, uu = np.mgrid[rows, cols]
    near, far, invalid = dg.below_ratios(depth, uu.ravel(), vv.ravel(), 0.9)
    assert dg.is_floating(near, far, invalid)


def test_run_lengths():
    assert dg.run_lengths(np.array([0, 1, 1, 0, 1, 0, 0, 1, 1, 1], bool)) == [2, 1, 3]
    assert dg.run_lengths(np.zeros(3, bool)) == []
