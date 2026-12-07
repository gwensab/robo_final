import math


def handover_point(px, py, pz, gap, reach_limits, height_limits):
    """Where the gripper goes to offer the can to a glove at (px, py, pz), arm frame.

    Stops `gap` short of the glove, keeping the distance and height inside what a
    level gripper can reach. Returns (x, y, z), or None if the glove is so close
    that even the shortest reach would push into it.
    """
    d = math.hypot(px, py)
    if d < reach_limits[0]:
        return None
    reach = min(max(d - gap, reach_limits[0]), reach_limits[1])
    z = min(max(pz, height_limits[0]), height_limits[1])
    return px * reach / d, py * reach / d, z


def standoff_goal(px, py, arm_x, arm_y, standoff):
    """Where to park so the can ends up `standoff` metres straight ahead of the arm base.

    (px, py): can position in the arm base frame, as the scan reports it.
    (arm_x, arm_y): arm base position in base_link; both frames share axes.
    standoff: wanted distance from the arm base to the can on arrival, metres.

    Everything is expressed in the robot's current base_link frame. Returns
    (x, y, yaw, travel) for the base_link pose to drive to, where travel is how
    far the arm base has to move, or None if the can is on top of the arm base.
    """
    d = math.hypot(px, py)
    if d < 1e-6:
        return None
    yaw = math.atan2(py, px)
    c, s = math.cos(yaw), math.sin(yaw)
    # arm base target: the can (in base_link) pulled back toward the robot by standoff
    ax = arm_x + px - standoff * c
    ay = arm_y + py - standoff * s
    # robot origin is the arm base target minus the arm offset rotated by the final heading
    rx = ax - (c * arm_x - s * arm_y)
    ry = ay - (s * arm_x + c * arm_y)
    return rx, ry, yaw, d - standoff
