"""The nav stand-off distances must sit inside the window the arm IK can reach."""
import contextlib
import io
import os
import re

import numpy as np
import pytest

from rosbot_arm import inverseKinematics as ik

SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
YAML = os.path.join(SRC, 'nav_manager', 'config', 'approach.yaml')
# Servo pulse limits from ik_node.py
LOW = [0, 125, 0, 0, 0]
HIGH = [1000, 775, 1000, 1000, 1000]


def reachable(r, z, pitch=-25.0):
    for vert in (1, -1):
        with contextlib.redirect_stdout(io.StringIO()):
            angles = ik.solveIK(r, 0.0, z, 0.0, pitch, vert)
        if angles is None:
            continue
        pulses = [500 + a * 500 / 120 for a in angles]
        if all(lo <= p <= hi for p, lo, hi in zip(pulses, LOW, HIGH)):
            return True
    return False


def yaml_value(name):
    with open(YAML) as f:
        return float(re.search(rf'^\s*{name}:\s*([0-9.]+)', f.read(), re.M).group(1))


def test_tool_link_is_the_pad_centre_not_the_fingertip():
    assert ik.tool_link == pytest.approx(0.0866, abs=0.005)


@pytest.mark.skipif(not os.path.exists(YAML), reason='nav_manager not in this workspace')
def test_grasp_contact_and_pregrasp_are_reachable_with_margin():
    standoff = yaml_value('grasp_standoff')
    for dr in (-0.03, 0.0, 0.03):                     # +-3 cm of range error
        assert reachable(standoff + dr, 0.16)
    assert reachable(standoff - 0.05 - 0.02, 0.16)    # side_approach pre-grasp, +-2 cm


def test_grasp_window_matches_the_documented_numbers():
    rs = [r for r in np.arange(0.05, 0.55, 0.005) if reachable(r, 0.16)]
    assert min(rs) == pytest.approx(0.26, abs=0.011)
    assert max(rs) == pytest.approx(0.385, abs=0.011)


@pytest.mark.skipif(not os.path.exists(YAML), reason='nav_manager not in this workspace')
def test_handover_reach_default_is_reachable_across_the_glove_heights():
    for r in (0.28, 0.34):
        for z in (0.12, 0.22, 0.32):
            assert reachable(r, z) or r > 0.335 and z == 0.32
