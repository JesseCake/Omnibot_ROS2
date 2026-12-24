"""python3 -m pytest test/test_motion_check.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from motion_check import MotionCheck  # noqa: E402


def room(x, y, yaw):
    """What a 90 degree lidar at (x, y, yaw) sees of a 3 x 2 m room."""
    a = np.radians(np.linspace(-45, 45, 180)) + yaw
    c, s = np.cos(a), np.sin(a)
    with np.errstate(divide="ignore"):
        r = np.minimum(np.where(c > 0, (3 - x) / c, -x / c), np.where(s > 0, (2 - y) / s, -y / s))
    r = r + np.random.default_rng(int(x * 1000)).normal(0, 0.004, r.shape)
    return np.c_[r * np.cos(a - yaw), r * np.sin(a - yaw)]


def drive(told, wheels, really, seconds=8.0):
    """told, wheels, really: (m/s, rad/s). First time a problem shows, and what."""
    m, x, xw, yaw, yaw_w = MotionCheck(), 0.5, 0.5, 0.0, 0.0
    for i in range(int(seconds * 50)):
        t = i / 50
        x, xw = x + really[0] / 50, xw + wheels[0] / 50
        yaw, yaw_w = yaw + really[1] / 50, yaw_w + wheels[1] / 50
        m.on_fused(xw, 1.0, yaw)
        m.on_wheels(t, *wheels, yaw_w)
        if i % 5 == 0:
            m.on_cmd(t, *told)
        if i % 6 == 0:
            m.on_scan(t, room(x, 0.8, yaw))
        if m.problem(t):
            return m.problem(t), t
    return None, None


def test_normal_driving_and_turning_are_fine():
    assert drive((0.09, 0), (0.09, 0), (0.09, 0))[0] is None
    # Skid steering: the wheels turn a good deal further than the body
    assert drive((0, 0.4), (0, 0.4), (0, 0.25))[0] is None


def test_standing_still_when_told_to_is_fine():
    assert drive((0, 0), (0, 0), (0, 0))[0] is None


def test_wheels_that_do_not_turn():
    for told in ((0.09, 0), (-0.03, 0), (0, 0.4)):
        what, when = drive(told, (0, 0), (0, 0))
        assert what == "stuck" and when < 5


def test_slipping_forwards():
    what, when = drive((0.09, 0), (0.09, 0), (0.0, 0))
    assert what == "slipping" and when < 5


def test_slipping_while_turning():
    what, when = drive((0, 0.4), (0, 0.4), (0, 0.02))
    assert what == "slipping" and when < 5
    assert math.isfinite(when)
