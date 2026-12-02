import math

from nav_manager.approach_geometry import standoff_goal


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
