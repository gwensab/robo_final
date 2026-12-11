import numpy as np

# Robot link lengths (meters)
l0 = 0.05 + 0.0654868 + 0.0338648 + 0.0772047
l1 = 0.130
l2 = 0.130
l3 = 0.055
# Wrist (link5) to the middle of the finger pads, from the jetrover URDF (the fingertip is 0.117).
# The IK target is where the pads close, i.e. the can centre.
tool_link = 0.0866


def solveIK(x, y, z, roll, pitch, vert):
    jointAngles = [0.0] * 5

    # Convert orientation to radians
    roll_rad = np.deg2rad(roll)
    pitch_rad = np.deg2rad(pitch)

    # Joint 1: base rotation
    jointAngles[0] = np.arctan2(y, x)

    # Position relative to shoulder
    h = z - l0
    r = np.sqrt(x**2 + y**2)

    # Find wrist center by removing tool offset
    tool_length = l3 + tool_link

    rw = r - tool_length * np.cos(pitch_rad)
    hw = h - tool_length * np.sin(pitch_rad)

    # Distance from shoulder to wrist center
    d = np.sqrt(rw**2 + hw**2)

    # Check geometric reachability
    if d > l1 + l2 or d < abs(l1 - l2):
        print(
            f"Unreachable target: d={d:.4f} m, "
            f"maximum={l1 + l2:.4f} m"
        )
        return None

    # Elbow angle: law of cosines
    cosTheta2 = (
        d**2 - l1**2 - l2**2
    ) / (2 * l1 * l2)

    cosTheta2 = np.clip(cosTheta2, -1.0, 1.0)

    theta2 = vert * np.arccos(cosTheta2)

    # Shoulder angle relative to horizontal
    alpha = np.arctan2(hw, rw)

    theta1 = alpha - np.arctan2(
        l2 * np.sin(theta2),
        l1 + l2 * np.cos(theta2)
    )

    # Joint 3: elbow
    jointAngles[2] = theta2

    # Joint 4: wrist pitch
    # IMPORTANT: Calculate using the geometric shoulder angle
    # BEFORE applying the servo's 90-degree offset.
    jointAngles[3] = pitch_rad - theta1 - theta2

    # Joint 2: shoulder
    # Convert geometric shoulder angle to servo reference.
    # This matches the other group's working implementation.
    jointAngles[1] = theta1 - np.pi / 2

    # Joint 5: wrist roll
    jointAngles[4] = roll_rad

    # Convert all joint angles to degrees
    return np.rad2deg(jointAngles)

