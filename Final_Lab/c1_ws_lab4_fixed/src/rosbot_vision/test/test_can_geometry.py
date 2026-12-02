import numpy as np

from rosbot_vision.depthUtils import (camera_to_arm_scan, pulse_to_yaw,
                                      yaw_to_pulse)


def test_pulse_yaw_roundtrip():
    assert yaw_to_pulse(0) == 500
    assert yaw_to_pulse(90) == 875
    assert yaw_to_pulse(-90) == 125
    assert abs(pulse_to_yaw(875) - 90) < 0.1


def test_level_camera_straight_ahead():
    # 1 m straight ahead of the camera, level, no offset -> 1 m along arm x
    p = camera_to_arm_scan([0, 0, 1.0], [0, 0, 0], 0, 0)
    assert np.allclose(p, [1, 0, 0])


def test_camera_x_right_is_arm_negative_y():
    p = camera_to_arm_scan([0.2, 0, 1.0], [0, 0, 0], 0, 0)
    assert np.allclose(p, [1, -0.2, 0])


def test_tilted_down_sees_lower_points():
    # on the optical axis of a camera tilted 45 deg down: lands below and forward
    p = camera_to_arm_scan([0, 0, 1.0], [0, 0, 0.25], 45, 0)
    assert p[0] > 0 and p[2] < 0.25
    assert np.isclose(p[0], np.cos(np.deg2rad(45))) and np.isclose(p[2], 0.25 - np.sin(np.deg2rad(45)))


def test_yaw_rotates_toward_left():
    p = camera_to_arm_scan([0, 0, 1.0], [0, 0, 0], 0, 90)
    assert np.allclose(p, [0, 1, 0], atol=1e-9)
