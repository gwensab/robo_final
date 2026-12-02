import numpy as np

def median_depth(depth, u, v, half=3):
    h, w = depth.shape[:2]
    u = int(round(u))
    v = int(round(v))

    patch = depth[max(v - half, 0):min(v + half + 1, h),
                    max(u - half, 0):min(u + half + 1, w)]

    valid = patch[patch>2]
    if valid.size == 0:
        return None

    return float(np.median(valid))

def deproject(u, v, z, fx, fy, cx, cy):
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return x, y, z


def camera_to_arm(point, translation, rpyDeg):

    r, p, y = np.deg2rad(rpyDeg)
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    rot = rz @ ry @ rx
    return rot @ np.asarray(point, dtype=float) + np.asarray(translation, dtype=float)


# Joint 1 (base yaw) servo: pulse 500 is straight ahead, 120 degrees per 500 pulses.
# Positive yaw turns toward +y (left) in the arm base frame, matching inverseKinematics.
PULSES_PER_DEG = 500.0 / 120.0


def yaw_to_pulse(yawDeg):
    return int(round(500 + yawDeg * PULSES_PER_DEG))


def pulse_to_yaw(pulse):
    return (pulse - 500) / PULSES_PER_DEG


def camera_to_arm_scan(point, translation, pitchDownDeg, yawDeg):
    """Camera optical frame (x right, y down, z forward) -> arm base frame
    (x forward, y left, z up) for a camera looking forward and tilted down by
    pitchDownDeg, mounted at `translation` (arm frame, base yaw = 0), after the
    arm base has rotated by yawDeg."""
    # optical -> arm axes for a camera looking level along +x
    level = np.array([[0.0, 0.0, 1.0],
                      [-1.0, 0.0, 0.0],
                      [0.0, -1.0, 0.0]])
    p = np.deg2rad(pitchDownDeg)
    # tilting the camera down about the arm y axis
    tilt = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    y = np.deg2rad(yawDeg)
    yaw = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    atYawZero = tilt @ level @ np.asarray(point, dtype=float) + np.asarray(translation, dtype=float)
    return yaw @ atYawZero
