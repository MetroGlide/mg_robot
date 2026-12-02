import math

from tools.common import gnss_heading as gh
from tools.common.geo import lat_lon_to_utm


def test_convergence_matches_utm_displacement():
    # 54 区の中央子午線 (東経 141 度) の西では、グリッドの北は真北から反時計回り (負)
    gamma = gh.meridian_convergence(35.7, 139.7, 54)
    assert gamma < -0.5 * math.pi / 180.0
    vx, vy = gh.velocity_to_map(0.0, 1.0, gamma, 0.0)
    e0, n0 = lat_lon_to_utm(35.7, 139.7, 54)
    e1, n1 = lat_lon_to_utm(35.7001, 139.7, 54)
    assert math.isclose(math.atan2(vy, vx), math.atan2(n1 - n0, e1 - e0), abs_tol=1e-6)


def test_velocity_heading_gates_and_lever_arm():
    gate = gh.HeadingGate(lever_x=0.5, lever_y=0.0)
    assert gh.velocity_heading(gate, 1.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0)[0] == "slow"
    assert gh.velocity_heading(gate, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0)[0] == "turning"
    assert gh.velocity_heading(gate, 1.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0)[0] == "inaccurate"
    assert gh.velocity_heading(gate, 1.0, 0.0, 1.0, 0.0, 0.0, None, None)[0] == "wheel_unknown"
    assert gh.velocity_heading(gate, 1.0, 0.0, 1.5, 0.0, 0.0, 1.0, 0.0)[0] == "speed_mismatch"
    verdict, yaw, _ = gh.velocity_heading(gate, 1.0, 0.1, 1.0, 0.0, 0.0, 1.0, 0.2)
    assert verdict == "use"
    assert math.isclose(yaw, 0.0, abs_tol=1e-12)
