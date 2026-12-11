"""Forward kinematics from the jetrover URDF, checked against rosbot_arm solveIK.

Run from the workspace root:  python tools/fk_check.py
Frame: x forward of the joint-1 axis (radius r), z up from the floor (base_footprint).
"""
import contextlib
import io
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(ROOT, 'src/jetrover_description/urdf')
sys.path.insert(0, os.path.join(ROOT, 'src/rosbot_arm'))
from rosbot_arm import inverseKinematics as K  # noqa: E402

BASE_Z = 0.05 + 0.0654867643253843          # base_footprint -> base_link (car_acker.urdf.xacro)


def joint_z(path, name):
    for j in ET.parse(os.path.join(URDF, path)).getroot().iter('joint'):
        if j.get('name') == name:
            return float(j.find('origin').get('xyz').split()[2])
    raise KeyError(name)


Z1 = joint_z('connect.urdf.xacro', 'joint1')            # base_link -> joint 1
Z2 = joint_z('arm.urdf.xacro', 'joint2')
L1 = joint_z('arm.urdf.xacro', 'joint3')
L2 = joint_z('arm.urdf.xacro', 'joint4')
L3 = joint_z('arm.urdf.xacro', 'servo_joint2')          # joint 4 axis -> link5 origin
EE = joint_z('arm.urdf.xacro', 'end_effector_joint')    # link5 -> end_effector_link
GR = joint_z('arm.urdf.xacro', 'gripper_joint')         # link5 -> gripper_link
FIN = (joint_z('gripper.urdf.xacro', 'l_in_joint')
       + joint_z('gripper.urdf.xacro', 'l_out_joint'))  # gripper_link -> finger-out frame
# finger-out mesh z extent (from l_out_link.STL): -0.024 .. 0.0363
TIP = GR + FIN + 0.0363                                  # link5 -> very end of the finger
PAD = GR + FIN + (-0.024 + 0.0363) / 2                   # link5 -> middle of the finger-out
SHOULDER_Z = BASE_Z + Z1 + Z2

TOOLS = {'end_effector_link': EE, 'finger pad centre': PAD, 'finger tip': TIP}


def fk(q2, q3, q4, tool):
    """Planar FK, URDF joint angles in rad (+ = tilt forward about +y). Returns (r, z) of the
    point `tool` metres past link5 along the tool axis."""
    s = np.array([0.0, SHOULDER_Z])
    a = q2
    s = s + L1 * np.array([np.sin(a), np.cos(a)])
    a += q3
    s = s + L2 * np.array([np.sin(a), np.cos(a)])
    a += q4
    return s + (L3 + tool) * np.array([np.sin(a), np.cos(a)])


def ik_to_urdf(angles_deg, sign):
    a = np.deg2rad(angles_deg)
    return sign * a[1], sign * a[2], sign * a[3]


def solve(r, z, pitch, vert):
    with contextlib.redirect_stdout(io.StringIO()):
        return K.solveIK(r, 0.0, z, 0.0, pitch, vert)


def pulses(a):
    return [500 + x * 500 / 120 for x in a]


MIN = [0, 125, 0, 0, 0]
MAX = [1000, 775, 1000, 1000, 1000]


def feasible(r, z, pitch):
    for vert in (1, -1):
        a = solve(r, z, pitch, vert)
        if a is not None and all(lo <= p <= hi for p, lo, hi in zip(pulses(a), MIN, MAX)):
            return a
    return None


def window(z, pitch, **kw):
    rs = [r for r in np.arange(0.05, 0.55, 0.005) if feasible(r, z, pitch) is not None]
    return (min(rs), max(rs)) if rs else None


if __name__ == '__main__':
    print(f'URDF: shoulder height {SHOULDER_Z:.4f} m (IK l0 {K.l0:.4f}), l1 {L1:.4f} l2 {L2:.4f} '
          f'(IK {K.l1}), l3 {L3:.4f} (IK {K.l3})')
    print('Tool lengths past link5 (IK uses l3+tool_link = %.4f from joint 4; tool_link=%.3f):'
          % (K.l3 + K.tool_link, K.tool_link))
    for n, v in TOOLS.items():
        print(f'   {n:18} {v:.4f}')

    print('\n1) FK of the IK solution at the IK tool length: does it land on the target?')
    for sign in (-1, +1):
        errs = []
        for pitch in (-25, -45, 0):
            for z in (0.10, 0.16, 0.22):
                for r in (0.30, 0.35, 0.40):
                    a = feasible(r, z, pitch)
                    if a is None:
                        continue
                    p = fk(*ik_to_urdf(a, sign), K.tool_link)
                    errs.append(np.hypot(p[0] - r, p[1] - z))
        print(f'   URDF joint angle = {sign:+d} * IK angle: max error {max(errs)*1000:.2f} mm over '
              f'{len(errs)} poses')

    print('\n2) Where does the IK actually put each part of the gripper? (target r, z at IK tool length)')
    print('   pitch  target(r,z)    ' + '   '.join(f'{n:>20}' for n in TOOLS))
    for pitch in (-25, -45):
        for r, z in ((0.35, 0.16), (0.40, 0.16)):
            a = feasible(r, z, pitch)
            if a is None:
                print(f'   {pitch:4}   ({r:.2f},{z:.2f})   infeasible')
                continue
            q = ik_to_urdf(a, -1)
            pts = [fk(*q, t) for t in TOOLS.values()]
            print(f'   {pitch:4}   ({r:.2f},{z:.2f})   '
                  + '   '.join(f'({p[0]:.3f},{p[1]:.3f})'.rjust(20) for p in pts))

    print('\n3) Reachable radius at pitch -25, joint-2 clamp as in ik_node (target = tool tip point)')
    for z in (0.05, 0.10, 0.16, 0.22):
        print(f'   z={z:.2f}: ', window(z, -25))
