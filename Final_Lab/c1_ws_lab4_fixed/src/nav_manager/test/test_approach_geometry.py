import math

import pytest

from nav_manager.approach_geometry import follow_command, standoff_goal


def test_straight_ahead_no_offset():
    x, y, yaw, travel = standoff_goal(1.0, 0.0, 0.0, 0.0, 0.2)
    assert (round(x, 6), round(y, 6), round(yaw, 6)) == (0.8, 0.0, 0.0)
    assert abs(travel - 0.8) < 1e-9


def test_arm_offset_forward():
    x, y, yaw, _ = standoff_goal(1.0, 0.0, 0.1, 0.0, 0.2)
    assert abs(x - 0.8) < 1e-9 and abs(y) < 1e-9


def test_left_of_robot_turns_left_and_arm_lands_behind_can():
    x, y, yaw, _ = standoff_goal(0.0, 1.0, 0.1, 0.0, 0.2)
    assert abs(yaw - math.pi / 2) < 1e-9
    # facing +y, arm base 0.1 ahead of the origin, can 0.2 beyond that
    assert abs(x - 0.1) < 1e-9 and abs(y - 0.7) < 1e-9
    armY = y + 0.1
    assert abs((1.0 - armY) - 0.2) < 1e-9


def test_can_on_arm_base():
    assert standoff_goal(0.0, 0.0, 0.0, 0.0, 0.2) is None


def test_handover_point_stops_short_and_stays_in_reach():
    from nav_manager.approach_geometry import handover_point
    limits = ((0.31, 0.37), (0.12, 0.32))
    assert handover_point(0.41, 0.0, 0.25, 0.05, *limits) == pytest.approx((0.36, 0.0, 0.25))
    assert handover_point(0.60, 0.0, 0.50, 0.05, *limits) == pytest.approx((0.37, 0.0, 0.32))
    assert handover_point(0.25, 0.0, 0.25, 0.05, *limits) is None


def drive_sim(x, y, standoff, steps=600, dt=0.1):
    """Kinematic car, target at (x, y) from the arm base; returns (status, range, bearing deg)."""
    px = py = th = 0.0
    for i in range(steps):
        dx, dy = x - px, y - py
        c, s = math.cos(th), math.sin(th)
        rx, ry = c * dx + s * dy, -s * dx + c * dy
        status, v, w = follow_command(rx, ry, standoff)
        if status != 'drive':
            return status, math.hypot(rx, ry), math.degrees(math.atan2(ry, rx))
        px, py, th = px + v * c * dt, py + v * s * dt, th + w * dt
    return 'timeout', 0.0, 0.0


@pytest.mark.parametrize('x,y', [(0.8, 0.0), (0.8, 0.12), (0.8, -0.2), (0.6, 0.1), (0.5, -0.1)])
def test_follow_arrives_in_arm_reach_and_facing_the_target(x, y):
    status, distance, bearing = drive_sim(x, y, 0.32)
    assert status == 'arrived'
    assert 0.28 <= distance <= 0.34
    assert abs(bearing) < 12


def test_follow_goes_straight_when_aligned():
    status, speed, turn = follow_command(0.8, 0.01, 0.32)
    assert status == 'drive' and turn == 0.0 and speed >= 0.07


def test_follow_never_turns_tighter_than_the_limit():
    _, speed, turn = follow_command(0.5, 0.2, 0.32)
    assert abs(turn) <= speed / 0.40 + 1e-9


def test_follow_backs_up_straight_when_too_close():
    assert follow_command(0.20, 0.0, 0.32) == ('drive', -0.07, 0.0)


def test_follow_refuses_when_far_off_heading():
    assert follow_command(0.3, 0.5, 0.32)[0] == 'failed'
