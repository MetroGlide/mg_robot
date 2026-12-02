import math

import numpy as np
import pytest

from tools.common import camera_ground as cg

# 実機の深度のカメラの内部パラメータ (848 x 480)
INTRINSICS = (419.0, 419.0, 423.8, 239.4)
SIZE = (480, 848)


def _joint(roll, pitch, z):
    base_to_parent = cg.transform(np.eye(3), (0.23, 0.0, 0.60))
    child_to_optical = (cg.transform(np.eye(3), (0.011, 0.018, 0.013))
                        @ cg.transform(cg.quaternion_matrix(0.5, -0.5, 0.5, -0.5), (0.0, 0.0, 0.0)))
    return cg.Joint(base_to_parent, (0.02, 0.0, z), (roll, pitch, 0.0), child_to_optical)


def _render_ground(joint, noise=0.0, ground_z=0.0, rng=None):
    """base の z = ground_z の水平面を、joint の取り付けの深度カメラで見た深度画像。"""
    bo = joint.base_to_optical()
    fx, fy, cx, cy = INTRINSICS
    vv, uu = np.mgrid[0:SIZE[0], 0:SIZE[1]]
    rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones(SIZE)], axis=-1)
    dz = rays @ bo[:3, :3].T
    depth = np.where(dz[..., 2] < -1e-6, (ground_z - bo[2, 3]) / np.minimum(dz[..., 2], -1e-6), 0.0)
    depth[(depth < 0.2) | (depth > 6.0)] = 0.0
    if noise and rng is not None:
        depth = np.where(depth > 0, depth + rng.normal(0.0, noise, depth.shape) * depth, 0.0)
    return depth


def _estimate(true_joint, nominal, frames=12, noise=0.002, **kwargs):
    rng = np.random.default_rng(1)
    planes = []
    for i in range(frames):
        depth = _render_ground(true_joint, noise=noise, rng=rng, **kwargs)
        plane = cg.frame_plane(float(i), depth, INTRINSICS, nominal.base_to_optical(),
                               (0.6, 2.5), 0.8, 0.15, 0.02)
        assert plane is not None
        planes.append(plane)
    return cg.summarize(planes)


def test_rpy_round_trip():
    for rpy in [(0.0, 0.27, 0.0), (-0.03, 0.25, 0.1), (0.02, -0.4, -1.0)]:
        assert np.allclose(cg.matrix_rpy(cg.rpy_matrix(*rpy)), rpy)


def test_quaternion_matches_rpy():
    pitch = 0.27
    q = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    assert np.allclose(cg.quaternion_matrix(*q), cg.rpy_matrix(0.0, pitch, 0.0))


def test_recovers_the_true_mounting():
    nominal = _joint(0.0, 0.27, -0.23)
    true = _joint(math.radians(-1.5), 0.27 - math.radians(1.6), -0.20)
    summary = _estimate(true, nominal)
    est = cg.solve_joint(nominal, summary.normal, summary.offset)
    assert math.degrees(abs(est.roll - true.rpy[0])) < 0.05
    assert math.degrees(abs(est.pitch - true.rpy[1])) < 0.05
    assert abs(est.z - true.xyz[2]) < 0.003
    assert not cg.warnings_for(summary)


def test_ground_in_base_reports_the_tilt_seen_with_the_nominal_mounting():
    # 本当の取り付けが roll -1.5 度 (カメラの左が下がる) だと、今の取り付けで見た地面は、左が高く見える。
    # カメラは下を向いているので、地面の傾きは取り付けの roll より少し小さく見える
    nominal = _joint(0.0, 0.27, -0.23)
    true = _joint(math.radians(-1.5), 0.27, -0.23)
    summary = _estimate(true, nominal, noise=0.0, frames=1)
    roll, pitch, height = cg.ground_in_base(nominal.base_to_optical(), summary.normal, summary.offset)
    assert math.degrees(roll) == pytest.approx(1.5, abs=0.1)
    assert math.degrees(pitch) == pytest.approx(0.0, abs=0.05)


def test_no_change_when_the_mounting_is_right():
    nominal = _joint(0.0, 0.27, -0.23)
    summary = _estimate(nominal, nominal)
    est = cg.solve_joint(nominal, summary.normal, summary.offset)
    assert math.degrees(abs(est.roll)) < 0.05
    assert math.degrees(abs(est.pitch - 0.27)) < 0.05
    assert abs(est.z + 0.23) < 0.003


def test_objects_on_the_floor_are_not_fitted():
    # 床の上の箱 (高さ 0.1 m) が写っても、平面は床に当てはまる
    nominal = _joint(0.0, 0.27, -0.23)
    floor = _render_ground(nominal)
    box = _render_ground(nominal, ground_z=0.1)
    depth = floor.copy()
    depth[:, 600:700] = box[:, 600:700]
    plane = cg.frame_plane(0.0, depth, INTRINSICS, nominal.base_to_optical(), (0.6, 2.5), 0.8, 0.15, 0.02)
    roll, pitch, height = cg.ground_in_base(nominal.base_to_optical(), plane.normal, plane.offset)
    assert abs(height) < 0.005
    assert math.degrees(abs(roll)) < 0.05


def test_warns_when_frames_are_few_or_noisy():
    nominal = _joint(0.0, 0.27, -0.23)
    summary = _estimate(nominal, nominal, frames=3)
    assert any("フレームが少ない" in w for w in cg.warnings_for(summary))


def test_gravity_tilt_is_zero_when_the_accel_matches_the_mounting():
    nominal = _joint(0.0, 0.27, -0.23)
    up = nominal.base_to_optical()[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    assert np.allclose(cg.gravity_tilt(up * 9.8, up), (0.0, 0.0), atol=1e-9)
