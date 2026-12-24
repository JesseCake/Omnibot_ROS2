"""The recovery logic of careful(), with a pretend robot in a real doorway: no ROS moves."""
import math, sys, types
from pathlib import Path
import numpy as np, pytest
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools")); sys.path.insert(0, str(Path(__file__).resolve().parent))
F = pytest.importorskip("frontier_explorer")
import tight_fit as fit
from test_tight_fit import doorway


def robot(room, pose, refusals):
    """An Explorer whose Nav2 refuses the first few forward drives."""
    x = F.Explorer.__new__(F.Explorer)
    x.at, x.backed, x.refuse, x.there, x.no_turns = tuple(pose), [], refusals, False, 0
    x.motion = types.SimpleNamespace(reset=lambda: None, problem=lambda t: None)
    x.lidar_ok, x.spin, x.pose = (lambda: True), (lambda s: None), (lambda: x.at)
    x.close_room = x.room = lambda: room

    def turn(a):
        if x.no_turns:
            x.no_turns -= 1
            return False
        x.at = (x.at[0], x.at[1], x.at[2] + a)
        return True

    def drive(d):
        if d > 0 and x.refuse:
            x.refuse -= 1
            return False
        x.at = tuple(fit.straight(x.at, d)[-1])
        return True

    def back_up(d, speed=0):
        x.backed.append(round(d, 2))
        return drive(-d)
    x.turn, x.straight, x.back_up = turn, (lambda d: drive(d) if d > 0 else back_up(-d)), back_up
    return x


def test_backs_up_further_each_time_and_gets_through():
    x = robot(doorway(0.5), (-0.5, 0, 0), 3)
    assert x.careful([(0.7, 0.0)])
    assert x.backed[:3] == [0.1, 0.2, 0.3] and x.at[0] > 0.5


def test_backs_up_when_there_is_no_way_on():
    x = robot(doorway(0.3), (-0.4, 0, 0), 0)
    assert not x.careful([(0.7, 0.0)])
    assert x.backed == [0.1, 0.2, 0.3, 0.4]


def test_backs_up_when_a_turn_is_stopped():
    x = robot(doorway(0.5), (-0.6, 0.1, math.radians(60)), 0)
    x.no_turns = 2
    assert x.careful([(0.7, 0.0)])
    assert x.backed[:2] == [0.1, 0.2]
