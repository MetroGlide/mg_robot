"""monitor・spawn 確認・respawn 収束確認の単体テスト。"""
from __future__ import annotations

import math
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from fakes import FakeBackend, FakeRobot, make_context
from sim_scenario_test.builtin.actions import RespawnSpec, SpawnSpec, respawn, spawn
from sim_scenario_test.builtin.monitors import (
    BtNodeMonitor,
    BtNodeSpec,
    MinScanRangeMonitor,
    MinScanRangeSpec,
    NoDiagnosticErrorsMonitor,
    NoDiagnosticErrorsSpec,
)
from sim_scenario_test.engine.result import ResultStatus
from sim_scenario_test.errors import ScenarioError
from sim_scenario_test.geometry import Pose, PoseSpec


def _bt_msg(*events):
    return SimpleNamespace(event_log=[
        SimpleNamespace(node_name=n, current_status=s) for n, s in events])


@pytest.mark.parametrize("expect, events, status", [
    ("occurs", [("BackUp", "RUNNING")], ResultStatus.PASSED),
    ("occurs", [("BackUp", "SUCCESS")], ResultStatus.FAILED),
    ("never", [], ResultStatus.PASSED),
    ("never", [("Wait", "RUNNING"), ("BackUp", "RUNNING")], ResultStatus.FAILED),
])
def test_bt_node_monitor(expect, events, status):
    monitor = BtNodeMonitor(MagicMock(), BtNodeSpec(node="BackUp", expect=expect))
    monitor._callback(_bt_msg(*events))
    assert monitor.result().status == status


def _scan(*ranges):
    return SimpleNamespace(ranges=list(ranges), range_min=0.05, range_max=10.0)


def test_min_scan_range_monitor():
    monitor = MinScanRangeMonitor(MagicMock(), MinScanRangeSpec(min_range=0.2))
    assert monitor.result().status == ResultStatus.ERROR
    monitor._callback(_scan(float("inf"), 1.0, 0.01))
    monitor._callback(_scan(0.5))
    assert monitor.result().status == ResultStatus.PASSED
    monitor._callback(_scan(0.1))
    result = monitor.result()
    assert result.status == ResultStatus.FAILED and "0.10" in result.message


def _diag(*items):
    return SimpleNamespace(status=[
        SimpleNamespace(name=n, level=lv, message="bad") for n, lv in items])


def test_diagnostics_monitor():
    monitor = NoDiagnosticErrorsMonitor(MagicMock(), NoDiagnosticErrorsSpec(names=["lidar"]))
    monitor._callback(_diag(("gps", 2), ("lidar", 1)))
    assert monitor.result().status == ResultStatus.PASSED
    monitor._callback(_diag(("lidar", 2)))
    assert monitor.result().status == ResultStatus.FAILED


def test_monitor_stop_destroys_subscription():
    ctx = MagicMock()
    monitor = BtNodeMonitor(ctx, BtNodeSpec(node="x"))
    monitor.start()
    monitor.stop()
    ctx.node.destroy_subscription.assert_called_once()


def _scenario_ctx(backend=None, robot=None):
    from sim_scenario_test.loader import parse_scenario
    from sim_scenario_test.registry import DEFAULT_REGISTRY
    scenario = parse_scenario({
        "version": "2.0", "name": "t", "world": "w",
        "obstacles": {"box": {"model": {"type": "primitive", "shape": "box"}}},
        "run": {"fake_goals": {}},
    }, "t", DEFAULT_REGISTRY)
    return make_context(scenario, backend=backend, robot=robot)


def test_spawn_verifies_entity_exists(monkeypatch):
    class GhostBackend(FakeBackend):
        def entity_exists(self, name):
            return False

    ctx = _scenario_ctx(GhostBackend())
    monkeypatch.setattr("sim_scenario_test.builtin.actions.time.sleep", lambda s: None)
    times = iter(range(0, 1000, 3))
    monkeypatch.setattr("sim_scenario_test.builtin.actions.time.monotonic", lambda: next(times))
    with pytest.raises(ScenarioError, match="does not exist"):
        spawn(ctx, SpawnSpec("box", PoseSpec()), threading.Event())


def test_respawn_waits_for_convergence():
    robot = FakeRobot(Pose(5.0, 5.0))
    ctx = _scenario_ctx(robot=robot)
    spec = RespawnSpec(pose=PoseSpec(x=0.0), settle_sec=0.0, converge_timeout_sec=1.0)
    with pytest.raises(ScenarioError, match="did not converge"):
        respawn(ctx, spec, threading.Event())
    robot.pose = Pose(0.2, 0.0)
    respawn(ctx, spec, threading.Event())
    ctx.nav2.clear_costmaps.assert_called()


# ---------------------------------------------------------------------------
# P5: move_obstacle / jitter / robot_travelled / call_set_bool
# ---------------------------------------------------------------------------

def test_move_obstacle_interpolates_and_ends_at_target():
    from sim_scenario_test.builtin.actions import MoveObstacleSpec, move_obstacle
    backend = FakeBackend()
    ctx = _scenario_ctx(backend)
    spawn(ctx, SpawnSpec("box", PoseSpec(x=0.0, y=0.0)), threading.Event())
    # FakeClock は実時間の 10 倍速: 2 m を 5 m/s (実 0.04 s) で移動
    move_obstacle(ctx, MoveObstacleSpec("box", PoseSpec(x=2.0, y=0.0), speed=5.0, rate_hz=200.0),
                  threading.Event())
    poses = [c[2] for c in backend.calls if c[0] == "set_pose"]
    assert poses[-1].x == pytest.approx(2.0)
    assert all(a.x <= b.x for a, b in zip(poses, poses[1:]))
    assert ctx.entity_poses["box"].x == pytest.approx(2.0)


def test_move_obstacle_requires_spawned_entity():
    from sim_scenario_test.builtin.actions import MoveObstacleSpec, move_obstacle
    with pytest.raises(ScenarioError, match="not been spawned"):
        move_obstacle(_scenario_ctx(), MoveObstacleSpec("box", PoseSpec()), threading.Event())


def test_move_obstacle_can_be_interrupted():
    from sim_scenario_test.builtin.actions import MoveObstacleSpec, move_obstacle
    backend = FakeBackend()
    ctx = _scenario_ctx(backend)
    spawn(ctx, SpawnSpec("box", PoseSpec()), threading.Event())
    stop = threading.Event()
    stop.set()
    move_obstacle(ctx, MoveObstacleSpec("box", PoseSpec(x=100.0), speed=0.1), stop)
    assert len([c for c in backend.calls if c[0] == "set_pose"]) == 1


def test_spawn_jitter_is_reproducible():
    def spawn_x(seed):
        backend = FakeBackend()
        ctx = _scenario_ctx(backend)
        ctx.rng.seed(seed)
        spawn(ctx, SpawnSpec("box", PoseSpec(x=1.0), jitter=0.5), threading.Event())
        return [c[2] for c in backend.calls if c[0] == "spawn"][0].x

    assert spawn_x(1) == spawn_x(1)
    assert spawn_x(1) != spawn_x(2)
    assert 0.5 <= spawn_x(1) <= 1.5


def test_teleport_jitter_is_reproducible():
    from sim_scenario_test.builtin.actions import TeleportSpec, teleport

    def teleport_x(seed):
        backend = FakeBackend()
        ctx = _scenario_ctx(backend)
        ctx.rng.seed(seed)
        teleport(ctx, TeleportSpec(PoseSpec(x=1.0), entity="box", jitter=0.5), threading.Event())
        return [c[2] for c in backend.calls if c[0] == "set_pose"][0].x

    assert teleport_x(1) == teleport_x(1)
    assert teleport_x(1) != teleport_x(2)
    assert 0.5 <= teleport_x(1) <= 1.5


def test_robot_travelled_accumulates_path_length():
    from sim_scenario_test.builtin.triggers import RobotTravelled, RobotTravelledSpec
    robot = FakeRobot(Pose(0.0, 0.0))
    trigger = RobotTravelled(_scenario_ctx(robot=robot), RobotTravelledSpec(distance=2.0))
    assert not trigger.poll()
    robot.pose = Pose(1.0, 0.0)
    assert not trigger.poll()
    robot.pose = Pose(1.0, 1.5)
    assert trigger.poll()


def test_call_set_bool(monkeypatch):
    from sim_scenario_test.builtin import actions
    ctx = _scenario_ctx()
    calls = []

    def fake_call(node, client, request, timeout):
        calls.append(request.data)
        return SimpleNamespace(success=True, message="")

    monkeypatch.setattr(actions, "call_service", fake_call)
    monkeypatch.setattr(actions, "SetBool", MagicMock())
    actions.call_set_bool(ctx, actions.CallSetBoolSpec("/x", False), threading.Event())
    ctx.node.create_client.assert_called_once()
    assert calls == [False]


# ---------------------------------------------------------------------------
# 回帰テスト用の monitor / expectation
# ---------------------------------------------------------------------------

def _odom(vx, vy=0.0, wz=0.0):
    return SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(
        linear=SimpleNamespace(x=vx, y=vy), angular=SimpleNamespace(z=wz))))


def test_topic_received_counts_matching_messages():
    from sim_scenario_test.builtin.monitors import TopicReceivedMonitor, TopicReceivedSpec
    monitor = TopicReceivedMonitor(
        MagicMock(), TopicReceivedSpec(topic="/m", data="hello", min_count=2))
    monitor._callback(SimpleNamespace(data="other"))
    monitor._callback(SimpleNamespace(data="hello"))
    assert monitor.result().status == ResultStatus.FAILED
    monitor._callback(SimpleNamespace(data="hello"))
    assert monitor.result().status == ResultStatus.PASSED


def test_topic_received_never():
    from sim_scenario_test.builtin.monitors import TopicReceivedMonitor, TopicReceivedSpec
    monitor = TopicReceivedMonitor(MagicMock(), TopicReceivedSpec(topic="/m", expect="never"))
    assert monitor.result().status == ResultStatus.PASSED
    monitor._callback(SimpleNamespace(data="x"))
    assert monitor.result().status == ResultStatus.FAILED


def test_max_speed_monitor():
    from sim_scenario_test.builtin.monitors import MaxSpeedMonitor, MaxSpeedSpec
    monitor = MaxSpeedMonitor(MagicMock(), MaxSpeedSpec(limit=1.0))
    assert monitor.result().status == ResultStatus.ERROR
    monitor._callback(_odom(0.8, 0.0))
    assert monitor.result().status == ResultStatus.PASSED
    monitor._callback(_odom(0.9, 0.9))
    assert monitor.result().status == ResultStatus.FAILED


def test_max_speed_monitor_only_counts_inside_window():
    from sim_scenario_test.builtin.monitors import MaxSpeedMonitor, MaxSpeedSpec
    ctx = _scenario_ctx()
    monitor = MaxSpeedMonitor(ctx, MaxSpeedSpec(limit=0.3, from_goal_started=1, until_goal_reached=2))
    monitor._callback(_odom(0.6))                    # 区間の前: 数えない
    assert monitor.result().status == ResultStatus.ERROR
    ctx.events.emit("goal_started", index=1)
    monitor._callback(_odom(0.25))
    assert monitor.result().status == ResultStatus.PASSED
    ctx.events.emit("goal_reached", index=2)         # 区間の後: 数えない
    monitor._callback(_odom(0.6))
    assert monitor.result().status == ResultStatus.PASSED
    ctx.events.emit("goal_started", index=3)
    monitor._callback(_odom(0.6))
    assert monitor.result().status == ResultStatus.PASSED


def test_max_stop_duration_only_counts_inside_window():
    from sim_scenario_test.builtin.monitors import MaxStopDurationMonitor, MaxStopDurationSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    spec = MaxStopDurationSpec(max_stop_sec=1.0, until_goal_reached=1)
    monitor = MaxStopDurationMonitor(ctx, spec)
    monitor._callback(_odom(0.0))                    # 区間の外: 数えない
    assert monitor.result().status == ResultStatus.ERROR
    ctx.events.emit("goal_started", index=0)
    for t, v in ((0.0, 0.5), (1.0, 0.0), (2.5, 0.0), (3.0, 0.5)):
        clock["t"] = t
        monitor._callback(_odom(v))
    result = monitor.result()
    assert result.status == ResultStatus.FAILED and "1.5" in result.message
    ctx.events.emit("goal_reached", index=1)         # 区間の終わり以降の停止は数えない
    clock["t"] = 10.0
    monitor._callback(_odom(0.0))
    clock["t"] = 20.0
    monitor._callback(_odom(0.0))
    assert "1.5" in monitor.result().message


def test_final_pose_error_expectation():
    from sim_scenario_test.builtin.expectations import FinalPoseErrorSpec, final_pose_error
    from sim_scenario_test.engine.result import Outcome
    ctx = _scenario_ctx(robot=FakeRobot(Pose(4.9, 2.1)))
    assert final_pose_error(ctx, FinalPoseErrorSpec(5.0, 2.0, 0.3), Outcome()).status \
        == ResultStatus.PASSED
    assert final_pose_error(ctx, FinalPoseErrorSpec(6.0, 2.0, 0.3), Outcome()).status \
        == ResultStatus.FAILED


def test_min_stop_duration_requires_a_real_stop():
    from sim_scenario_test.builtin.monitors import MaxStopDurationMonitor, MaxStopDurationSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    monitor = MaxStopDurationMonitor(
        ctx, MaxStopDurationSpec(min_stop_sec=3.0, until_goal_reached=1))
    ctx.events.emit("goal_started", index=0)
    for t, v in ((0.0, 0.5), (1.0, 0.0), (2.0, 0.0), (3.0, 0.5)):
        clock["t"] = t
        monitor._callback(_odom(v))
    assert monitor.result().status == ResultStatus.FAILED       # 停止は 1 秒だけ
    for t, v in ((4.0, 0.0), (8.0, 0.0), (9.0, 0.5)):
        clock["t"] = t
        monitor._callback(_odom(v))
    assert monitor.result().status == ResultStatus.PASSED       # 4 秒の停止


def test_max_stop_duration_starts_after_timeline_entry():
    from sim_scenario_test.builtin.monitors import MaxStopDurationMonitor, MaxStopDurationSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    monitor = MaxStopDurationMonitor(
        ctx, MaxStopDurationSpec(max_stop_sec=2.0, after_timeline="appear"))
    ctx.events.emit("goal_started", index=0)
    for t, v in ((0.0, 0.0), (5.0, 0.0)):                # 発火前の停止は数えない
        clock["t"] = t
        monitor._callback(_odom(v))
    assert monitor.result().status == ResultStatus.ERROR
    ctx.events.emit("timeline_fired", entry="appear")
    for t, v in ((6.0, 0.0), (7.0, 0.0), (7.5, 0.5)):
        clock["t"] = t
        monitor._callback(_odom(v))
    result = monitor.result()
    assert result.status == ResultStatus.PASSED and "1.0" in result.message


def test_max_stop_duration_can_count_turning_as_motion():
    from sim_scenario_test.builtin.monitors import MaxStopDurationMonitor, MaxStopDurationSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    linear_only = MaxStopDurationMonitor(ctx, MaxStopDurationSpec())
    with_turning = MaxStopDurationMonitor(ctx, MaxStopDurationSpec(include_turning=True))
    ctx.events.emit("goal_started", index=0)
    # 1 秒止まってから、その場で 3 秒回り、走り出す
    for t, vx, wz in ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.1, 0.0, 0.5), (4.0, 0.0, 0.5),
                      (4.5, 0.5, 0.0)):
        clock["t"] = t
        linear_only._callback(_odom(vx, wz=wz))
        with_turning._callback(_odom(vx, wz=wz))
    assert "longest stop 4.0" in linear_only.result().message
    assert "longest stop 1.0" in with_turning.result().message


# ---------------------------------------------------------------------------
# obstacle_clearance
# ---------------------------------------------------------------------------

def _odom_twist(linear=0.0, angular=0.0):
    return SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(
        linear=SimpleNamespace(x=linear, y=0.0), angular=SimpleNamespace(z=angular))))


def _clearance_ctx(robot=None):
    from sim_scenario_test.loader import parse_scenario
    from sim_scenario_test.registry import DEFAULT_REGISTRY
    scenario = parse_scenario({
        "version": "2.0", "name": "t", "world": "w",
        "obstacles": {
            "ped": {"model": {"type": "primitive", "shape": "cylinder",
                              "size": {"radius": 0.25, "length": 1.7}}},
            "fuel": {"model": {"type": "fuel", "uri": "Owner/models/Cone"}},
        },
        "run": {"fake_goals": {}},
    }, "t", DEFAULT_REGISTRY)
    ctx = make_context(scenario, robot=robot or FakeRobot(Pose(0.0, 0.0)))
    ctx.profile.robot.footprint = [[0.4, 0.3], [0.4, -0.3], [-0.2, -0.3], [-0.2, 0.3]]
    return ctx


def _clearance_monitor(ctx, min_clearance=0.0, obstacles=("ped",), require_within=None):
    from sim_scenario_test.builtin.monitors import (
        ObstacleClearanceMonitor, ObstacleClearanceSpec)
    return ObstacleClearanceMonitor(
        ctx, ObstacleClearanceSpec(
            obstacles=list(obstacles), min_clearance=min_clearance,
            require_within=require_within))


def test_obstacle_clearance_ignores_obstacle_walking_into_robot():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx)
    assert monitor.result().status == ResultStatus.ERROR
    for y in (1.5, 1.0, 0.5, 0.0):  # 歩行者だけが動いて、停止中のロボットへ重なる
        ctx.entity_poses["ped"] = Pose(0.0, y)
        monitor._callback(_odom_twist())
    result = monitor.result()
    assert result.status == ResultStatus.PASSED
    assert "never approached" in result.message and "0.00" in result.message


def test_obstacle_clearance_fails_when_robot_drives_into_obstacle():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx)
    ctx.entity_poses["ped"] = Pose(1.0, 0.0)  # 前端から 0.35
    monitor._callback(_odom_twist(0.5))
    robot.pose = Pose(0.2, 0.0)  # 前端から 0.15
    monitor._callback(_odom_twist(0.5))
    assert monitor.result().status == ResultStatus.PASSED
    robot.pose = Pose(0.6, 0.0)  # 前端から -0.25 (重なり)
    monitor._callback(_odom_twist(0.5))
    result = monitor.result()
    assert result.status == ResultStatus.FAILED and "0.00" in result.message


def test_obstacle_clearance_ignores_pose_jitter_while_stopped():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx)
    ctx.entity_poses["ped"] = Pose(1.0, 0.0)  # 前端から 0.35
    monitor._callback(_odom_twist())
    robot.pose = Pose(0.34, 0.0)  # 自己位置推定の揺れで前へ 0.34m。オドメトリは停止のまま
    monitor._callback(_odom_twist())
    assert monitor.result().status == ResultStatus.PASSED


def test_obstacle_clearance_ignores_robot_moving_away():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx)
    ctx.entity_poses["ped"] = Pose(0.0, 0.5)  # 側面と重なる
    monitor._callback(_odom_twist())
    robot.pose = Pose(-0.5, 0.0)  # ロボットが離れていく
    monitor._callback(_odom_twist(-0.5))
    assert monitor.result().status == ResultStatus.PASSED


def test_obstacle_clearance_can_use_the_true_robot_pose():
    from sim_scenario_test.builtin.monitors import (
        ObstacleClearanceMonitor, ObstacleClearanceSpec)
    # 自己位置推定は障害物へ突っ込んだと思っているが、真の姿勢は動いていない
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    entity = ctx.profile.sim.robot_entity
    ctx.backend.true_poses[entity] = Pose(0.0, 0.0)
    tf_monitor = _clearance_monitor(ctx)
    sim_monitor = ObstacleClearanceMonitor(
        ctx, ObstacleClearanceSpec(obstacles=["ped"], pose_source="sim"))
    ctx.entity_poses["ped"] = Pose(1.0, 0.0)
    for monitor in (tf_monitor, sim_monitor):
        monitor._callback(_odom_twist(0.5))
    robot.pose = Pose(0.6, 0.0)
    for monitor in (tf_monitor, sim_monitor):
        monitor._callback(_odom_twist(0.5))
    assert tf_monitor.result().status == ResultStatus.FAILED
    assert sim_monitor.result().status == ResultStatus.PASSED
    # 真の姿勢が障害物へ突っ込めば FAILED
    ctx.backend.true_poses[entity] = Pose(0.6, 0.0)
    sim_monitor._callback(_odom_twist(0.5))
    assert sim_monitor.result().status == ResultStatus.FAILED


def test_robot_near_can_use_the_true_robot_pose():
    from sim_scenario_test.builtin.triggers import RobotNear, RobotNearSpec
    # 自己位置推定は目標の近くにいると思っているが、真の姿勢は離れている
    robot = FakeRobot(Pose(5.0, 0.0))
    ctx = _clearance_ctx(robot)
    entity = ctx.profile.sim.robot_entity
    ctx.backend.true_poses[entity] = Pose(0.0, 0.0)
    by_tf = RobotNear(ctx, RobotNearSpec(x=5.0, y=0.0, radius=1.0))
    by_sim = RobotNear(ctx, RobotNearSpec(x=5.0, y=0.0, radius=1.0, pose_source="sim"))
    assert by_tf.poll() and not by_sim.poll()
    ctx.backend.true_poses[entity] = Pose(4.5, 0.0)
    assert by_sim.poll()


def test_obstacle_clearance_true_pose_needs_backend_support():
    from sim_scenario_test.builtin.monitors import (
        ObstacleClearanceMonitor, ObstacleClearanceSpec)
    from sim_scenario_test.sim.base import SimulationBackend

    class NoPoseBackend(FakeBackend):
        entity_pose = SimulationBackend.entity_pose

    ctx = _clearance_ctx()
    ctx.backend = NoPoseBackend()
    with pytest.raises(ScenarioError, match="does not provide entity poses"):
        ObstacleClearanceMonitor(
            ctx, ObstacleClearanceSpec(obstacles=["ped"], pose_source="sim"))


def test_obstacle_clearance_counts_rotation_toward_obstacle():
    robot = FakeRobot(Pose(0.0, 0.0, 0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx, min_clearance=0.1)
    ctx.entity_poses["ped"] = Pose(0.0, 0.7)  # 左側面から 0.15。左へ旋回すると前端の角が近づく
    monitor._callback(_odom_twist())
    robot.pose = Pose(0.0, 0.0, 0.0, 0.5)
    monitor._callback(_odom_twist(angular=0.5))
    assert monitor.result().status == ResultStatus.FAILED


def test_obstacle_clearance_require_within_fails_when_obstacle_never_came_close():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx, require_within=1.0)
    ctx.entity_poses["ped"] = Pose(0.0, 3.0)  # 側面から 2.75 m 以上離れたまま
    monitor._callback(_odom_twist(0.5))
    robot.pose = Pose(1.0, 0.0)
    monitor._callback(_odom_twist(0.5))
    result = monitor.result()
    assert result.status == ResultStatus.FAILED and "never came within" in result.message


def test_obstacle_clearance_require_within_counts_obstacle_side_motion():
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _clearance_ctx(robot)
    monitor = _clearance_monitor(ctx, require_within=1.0)
    for y in (3.0, 1.0):  # 歩行者だけが近づく (ロボットは停止中)
        ctx.entity_poses["ped"] = Pose(0.0, y)
        monitor._callback(_odom_twist())
    assert monitor.result().status == ResultStatus.PASSED


def test_obstacle_clearance_requires_footprint_and_known_shape():
    from sim_scenario_test.builtin.monitors import (
        ObstacleClearanceMonitor, ObstacleClearanceSpec)
    from sim_scenario_test.errors import ScenarioValidationError
    ctx = _clearance_ctx()
    with pytest.raises(ScenarioValidationError, match="no known shape"):
        ObstacleClearanceMonitor(ctx, ObstacleClearanceSpec(obstacles=["fuel"]))
    ObstacleClearanceMonitor(ctx, ObstacleClearanceSpec(obstacles=["fuel"], radius=0.2))
    ctx.profile.robot.footprint = []
    with pytest.raises(ScenarioValidationError, match="footprint"):
        ObstacleClearanceMonitor(ctx, ObstacleClearanceSpec(obstacles=["ped"]))


def test_resume_within_measures_from_the_timeline_entry():
    from sim_scenario_test.builtin.monitors import ResumeWithinMonitor, ResumeWithinSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    monitor = ResumeWithinMonitor(
        ctx, ResumeWithinSpec(after_timeline="wall_removed", max_sec=2.0))
    assert monitor.result().status == ResultStatus.ERROR
    monitor._callback(_odom(0.5))                    # 発火前の走行は数えない
    clock["t"] = 10.0
    ctx.events.emit("timeline_fired", entry="wall_removed")
    monitor._callback(_odom(0.0))
    assert monitor.result().status == ResultStatus.FAILED
    clock["t"] = 10.2
    monitor._callback(_odom(0.3))                    # 一瞬だけの速度は走り出しとみなさない
    clock["t"] = 10.4
    monitor._callback(_odom(0.0))
    clock["t"] = 11.5
    monitor._callback(_odom(0.3))
    clock["t"] = 12.0
    monitor._callback(_odom(0.3))
    result = monitor.result()
    assert result.status == ResultStatus.PASSED and "1.5" in result.message


def test_resume_within_fails_when_too_slow():
    from sim_scenario_test.builtin.monitors import ResumeWithinMonitor, ResumeWithinSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    monitor = ResumeWithinMonitor(
        ctx, ResumeWithinSpec(after_timeline="wall_removed", max_sec=2.0))
    ctx.events.emit("timeline_fired", entry="wall_removed")
    clock["t"] = 3.0
    monitor._callback(_odom(0.3))
    clock["t"] = 3.5
    monitor._callback(_odom(0.3))
    assert monitor.result().status == ResultStatus.FAILED


def test_resume_within_can_count_turning_as_motion():
    from sim_scenario_test.builtin.monitors import ResumeWithinMonitor, ResumeWithinSpec
    ctx = _scenario_ctx()
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    spec = ResumeWithinSpec(after_timeline="wall_removed", max_sec=2.0)
    linear_only = ResumeWithinMonitor(ctx, spec)
    with_turning = ResumeWithinMonitor(
        ctx, ResumeWithinSpec(after_timeline="wall_removed", max_sec=2.0, include_turning=True))
    ctx.events.emit("timeline_fired", entry="wall_removed")
    for t, vx, wz in ((1.0, 0.0, 0.5), (1.6, 0.0, 0.5), (3.0, 0.3, 0.0), (3.6, 0.3, 0.0)):
        clock["t"] = t
        linear_only._callback(_odom(vx, wz=wz))
        with_turning._callback(_odom(vx, wz=wz))
    # その場で 1.0 s 後に回り始め、3.0 s 後に進み始めた
    result = linear_only.result()
    assert result.status == ResultStatus.FAILED and "started turning 1.0" in result.message
    result = with_turning.result()
    assert result.status == ResultStatus.PASSED and "moved 1.0" in result.message


def test_all_of_trigger_fires_after_each_has_fired_once():
    from sim_scenario_test.builtin.triggers import AllOf, AllOfSpec
    states = {"a": False, "b": False}

    def call(name):
        entry = SimpleNamespace(impl=lambda ctx, spec: SimpleNamespace(poll=lambda: states[name]))
        return SimpleNamespace(entry=entry, spec=None)

    trigger = AllOf(MagicMock(), AllOfSpec(triggers=[call("a"), call("b")]))
    states["a"] = True
    assert not trigger.poll()
    # a はもう成立しなくても、一度成立したので数える
    states["a"], states["b"] = False, True
    assert trigger.poll()


def test_bt_node_trigger_fires_on_matching_status():
    from sim_scenario_test.builtin.triggers import BtNodeTrigger, BtNodeTriggerSpec
    ctx = MagicMock()
    trigger = BtNodeTrigger(ctx, BtNodeTriggerSpec(node="Spin"))
    callback = ctx.node.create_subscription.call_args[0][2]
    callback(_bt_msg(("Spin", "IDLE"), ("BackUp", "RUNNING")))
    assert not trigger.poll()
    callback(_bt_msg(("Spin", "RUNNING")))
    assert trigger.poll()


def test_pose_error_monitor_measures_distance_travelled_while_deviated():
    from sim_scenario_test.builtin.monitors import PoseErrorMonitor, PoseErrorSpec
    backend = FakeBackend()
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _scenario_ctx(backend, robot)
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    backend.true_poses["robot"] = Pose(0.0, 0.0)
    monitor = PoseErrorMonitor(ctx, PoseErrorSpec(deviation_m=1.0, max_deviated_distance_m=1.5))
    assert monitor.result().status == ResultStatus.ERROR
    # 真の姿勢は x 方向に 1 m/s で進み、推定は 2 s 目から y に 2 m ずれる
    for t in range(6):
        clock["t"] = float(t)
        backend.true_poses["robot"] = Pose(float(t), 0.0)
        robot.pose = Pose(float(t), 2.0 if t >= 2 else 0.0)
        monitor._callback(None)
    result = monitor.result()
    # ずれた標本 (2〜5 s) までの区間を数える: 1〜5 s の 4 区間 (4 m)
    assert result.status == ResultStatus.FAILED
    assert "max error 2.00 m" in result.message and "travelled 4.00 m while deviated" in result.message
    assert "deviated 4.0 s" in result.message


def test_pose_error_monitor_limits_deviated_time_while_stationary():
    from sim_scenario_test.builtin.monitors import PoseErrorMonitor, PoseErrorSpec
    backend = FakeBackend()
    robot = FakeRobot(Pose(0.0, 0.0))
    ctx = _scenario_ctx(backend, robot)
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    backend.true_poses["robot"] = Pose(0.0, 0.0)
    monitor = PoseErrorMonitor(ctx, PoseErrorSpec(
        deviation_m=1.0, max_deviated_distance_m=1.0, max_deviated_sec=3.0))
    # 真の姿勢は動かず、推定は 1 s 目から y に 2 m ずれたまま
    for t in range(6):
        clock["t"] = float(t)
        robot.pose = Pose(0.0, 2.0 if t >= 1 else 0.0)
        monitor._callback(None)
    result = monitor.result()
    # 走った距離は 0 で距離の上限は超えないが、ずれた標本 (1〜5 s) までの 5 区間が上限を超える
    assert result.status == ResultStatus.FAILED
    assert "deviated 5.0 s (limit 3.0)" in result.message
    assert "travelled 0.00 m while deviated" in result.message


def test_reached_all_fails_when_the_robot_is_far_from_the_estimate_at_the_end():
    from sim_scenario_test.builtin.expectations import ReachedAllSpec, reached_all
    from sim_scenario_test.engine.result import Outcome
    backend = FakeBackend()
    robot = FakeRobot(Pose(5.0, 0.0))
    ctx = _scenario_ctx(backend, robot)
    # 推定の上では着いたが、真の姿勢は止まったまま (障害物に当たって車輪だけ回る)
    backend.true_poses["robot"] = Pose(0.0, 0.0)
    result = reached_all(ctx, ReachedAllSpec(), Outcome(9, 9))
    assert result.status == ResultStatus.FAILED and "5.00 m away" in result.message
    backend.true_poses["robot"] = Pose(4.5, 0.0)
    assert reached_all(ctx, ReachedAllSpec(), Outcome(9, 9)).status == ResultStatus.PASSED
    backend.true_poses["robot"] = Pose(0.0, 0.0)
    assert reached_all(ctx, ReachedAllSpec(max_end_error_m=None), Outcome(9, 9)).status == ResultStatus.PASSED
    assert reached_all(ctx, ReachedAllSpec(), Outcome(9, 8)).status == ResultStatus.FAILED


def test_pose_error_monitor_skips_samples_within_interval():
    from sim_scenario_test.builtin.monitors import PoseErrorMonitor, PoseErrorSpec
    backend = FakeBackend()
    ctx = _scenario_ctx(backend, FakeRobot(Pose(0.0, 0.5)))
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    backend.true_poses["robot"] = Pose()
    monitor = PoseErrorMonitor(ctx, PoseErrorSpec(sample_sec=1.0, max_error_m=0.4))
    monitor._callback(None)
    clock["t"] = 0.5
    ctx.poses.robot.pose = Pose(0.0, 3.0)
    monitor._callback(None)
    # 間隔の内側の標本は比べない
    result = monitor.result()
    assert result.status == ResultStatus.FAILED and "max error 0.50 m" in result.message


def _pose_msg():
    return SimpleNamespace(
        header=SimpleNamespace(),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
            covariance=[0.0] * 36))


def test_localization_drift_sends_truth_plus_growing_offset(monkeypatch):
    from sim_scenario_test.builtin.actions import DriftRate, LocalizationDriftSpec, localization_drift
    monkeypatch.setattr("sim_scenario_test.builtin.actions.PoseWithCovarianceStamped", _pose_msg)
    backend = FakeBackend()
    ctx = _scenario_ctx(backend)
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    ctx.clock.sleep = lambda sec, stop=None: clock.__setitem__("t", clock["t"] + sec)
    backend.true_poses["robot"] = Pose(1.0, 2.0, 0.0, 0.0)
    pub = MagicMock()
    ctx.extensions["localization_drift:/initialpose"] = pub
    localization_drift(
        ctx, LocalizationDriftSpec(rate=DriftRate(y=0.1, yaw=0.01), duration_sec=3.0), threading.Event())
    sent = [c.args[0] for c in pub.publish.call_args_list]
    # 0, 1, 2, 3 s 目に送り、ずれは経過時間に比例する (真の姿勢は変えない)
    assert [round(m.pose.pose.position.y, 6) for m in sent] == [2.0, 2.1, 2.2, 2.3]
    assert all(m.pose.pose.position.x == pytest.approx(1.0) for m in sent)
    assert sent[-1].pose.pose.orientation.z == pytest.approx(math.sin(0.03 / 2.0))
    assert not [c for c in backend.calls if c[0] == "set_pose"]


def test_localization_spread_sends_once_with_wide_covariance(monkeypatch):
    from sim_scenario_test.builtin.actions import LocalizationSpreadSpec, PoseOffset, localization_spread
    monkeypatch.setattr("sim_scenario_test.builtin.actions.PoseWithCovarianceStamped", _pose_msg)
    backend = FakeBackend()
    ctx = _scenario_ctx(backend)
    backend.true_poses["robot"] = Pose(1.0, 2.0, 0.0, 0.0)
    pub = MagicMock()
    ctx.extensions["localization_spread:/initialpose"] = pub
    localization_spread(ctx, LocalizationSpreadSpec(
        offset=PoseOffset(x=2.0, yaw=0.2), sigma=PoseOffset(2.0, 0.5, 0.1)), threading.Event())
    (msg,) = [c.args[0] for c in pub.publish.call_args_list]
    assert (msg.pose.pose.position.x, msg.pose.pose.position.y) == pytest.approx((3.0, 2.0))
    assert msg.pose.pose.orientation.z == pytest.approx(math.sin(0.1))
    assert [msg.pose.covariance[i] for i in (0, 7, 35)] == pytest.approx([4.0, 0.25, 0.01])
    assert not [c for c in backend.calls if c[0] == "set_pose"]


def _grid():
    from types import SimpleNamespace
    # 原点 (0, 0)、解像度 0.1 m、20x20 セル。x 1.0〜2.0 m を占有にする
    data = [100 if 10 <= col < 20 else 0 for _ in range(20) for col in range(20)]
    origin = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))
    return SimpleNamespace(info=SimpleNamespace(resolution=0.1, width=20, height=20, origin=origin), data=data)


def _map_overlap(**kwargs):
    from sim_scenario_test.builtin.monitors import MapOverlapMonitor, MapOverlapSpec
    backend = FakeBackend()
    robot = FakeRobot(Pose(0.5, 1.0))
    ctx = _scenario_ctx(backend, robot)
    clock = {"t": 0.0}
    ctx.clock.now = lambda: clock["t"]
    backend.true_poses["robot"] = Pose(0.5, 1.0)
    ctx.profile.robot.footprint = [[0.1, 0.1], [0.1, -0.1], [-0.1, -0.1], [-0.1, 0.1]]
    monitor = MapOverlapMonitor(ctx, MapOverlapSpec(**kwargs))
    monitor._on_map(_grid())
    return monitor, clock, robot


def test_map_overlap_measures_apparent_overlap_and_requires_it():
    monitor, clock, robot = _map_overlap(require_overlap=True, max_overlap_sec=5.0)
    clock["t"] = 1.0
    monitor._callback(None)
    assert monitor.result().status == ResultStatus.ERROR     # 起きていない
    robot.pose = Pose(1.5, 1.0)
    for t in (2.0, 4.0):
        clock["t"] = t
        monitor._callback(None)
    robot.pose = Pose(0.5, 1.0)
    clock["t"] = 5.0
    monitor._callback(None)
    result = monitor.result()
    assert result.status == ResultStatus.PASSED and "1 time(s), longest 3.0 s" in result.message


def test_map_overlap_fails_when_overlap_remains_at_end():
    monitor, clock, robot = _map_overlap()
    robot.pose = Pose(1.5, 1.0)
    clock["t"] = 1.0
    monitor._callback(None)
    assert monitor.result().status == ResultStatus.FAILED
