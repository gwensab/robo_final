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


def follow_command(x, y, standoff, tolerance=0.02, too_close=0.05, max_speed=0.10,
                   min_speed=0.07, min_radius=0.40, max_bearing_deg=25.0,
                   deadband_deg=2.0, lookahead=0.60):
    """One step of the final approach: steer toward the target at a gentle, steady pace.

    (x, y): target relative to the arm base, base_link axes (x ahead, y left).
    standoff: wanted distance from the arm base to the target, metres.

    Returns (status, speed, turn_rate). status is 'arrived', 'drive', or 'failed'
    (target too far off to the side for a car-steered base to line up on).
    Steering is pure pursuit toward the target with a long lookahead, so it curves
    in smoothly, ignores a couple of degrees of error, and never turns tighter than
    min_radius. The speed never drops below min_speed, so the wheels keep moving.
    """
    d = math.hypot(x, y)
    bearing = math.atan2(y, x)
    error = d - standoff
    if abs(math.degrees(bearing)) > max_bearing_deg:
        return 'failed', 0.0, 0.0
    if -too_close <= error <= tolerance:
        return 'arrived', 0.0, 0.0
    if error < -too_close:
        return 'drive', -min_speed, 0.0        # overshot: back straight up
    speed = min(max_speed, max(min_speed, error))
    if abs(math.degrees(bearing)) < deadband_deg:
        return 'drive', speed, 0.0
    curvature = 2.0 * math.sin(bearing) / max(d, lookahead)
    curvature = min(max(curvature, -1.0 / min_radius), 1.0 / min_radius)
    return 'drive', speed, speed * curvature


def turn_command(bearing, direction, travelled, segments, speed=0.08, min_radius=0.40,
                 segment=0.30, align_deg=15.0, max_segments=6):
    """One step of a three-point (K) turn that points the base at a target.

    bearing: direction of the target from the heading, radians (+ is left).
    direction: +1 driving forward, -1 reversing. travelled: metres driven in this
    segment. segments: segments started so far.

    Steering stays toward the target's side in both directions, so the heading keeps
    turning the same way while the base rocks forward and back about `segment` metres.
    Returns (status, direction, travelled, segments, speed, turn_rate); status is
    'aligned' (done), 'turn' (keep going; if direction changed, pause before moving)
    or 'failed' (too many segments).
    """
    if abs(math.degrees(bearing)) <= align_deg:
        return 'aligned', direction, travelled, segments, 0.0, 0.0
    if travelled >= segment:
        direction, travelled, segments = -direction, 0.0, segments + 1
    if segments > max_segments:
        return 'failed', direction, travelled, segments, 0.0, 0.0
    turn = math.copysign(speed / min_radius, bearing)
    return 'turn', direction, travelled, segments, direction * speed, turn
