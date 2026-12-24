"""python3 -m pytest test/test_tight_fit.py"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from tight_fit import (  # noqa: E402
    Room, SAFE, best_stands, moves, straight, tight_spot, turn_round, turning)

CORNERS = [(0.31, 0.1725), (0.31, -0.1725), (0.16, -0.1725), (0.16, -0.15),
           (-0.10, -0.15), (-0.10, 0.15), (0.16, 0.15), (0.16, 0.1725)]


def cells(x0, x1, y0, y1):
    return [(x, y) for x in np.arange(x0, x1, 0.05) for y in np.arange(y0, y1, 0.05)]


def doorway(width):
    """A wall across x = 0 with a gap round y = 0, and an open door beyond it on the right."""
    h = width / 2
    return Room(cells(0, 0.05, h, 1.5) + cells(0, 0.05, -1.5, -h) + cells(0, 0.6, -h - 0.05, -h), CORNERS)


def test_clearance():
    room = Room([(1.0, 0.0)], CORNERS)
    assert room.clearance([(0, 0, 0)])[0] == pytest.approx(0.69)
    assert room.clearance([(0.8, 0, 0)])[0] == 0
    # Not a disc: beside him there is more room than ahead
    assert room.clearance([(1.0, 0.3, 0)])[0] == pytest.approx(0.15)


def test_stand_has_room():
    room = Room(cells(-1, 1, 0.5, 0.55), CORNERS)
    stands = best_stands(room, np.array(cells(-0.3, 0.3, -0.5, 0.4)), (0, 0.6), np.radians(np.arange(0, 360, 15)), 0)
    assert stands and room.clearance([stands[0]])[0] > 0.15


def test_tight_spot_on_a_path():
    path = [tuple(p) for p in straight((-1, 0, 0), 2)]
    assert abs(tight_spot(doorway(0.45), path)[0]) < 0.4
    assert tight_spot(doorway(1.2), path) is None


def test_turning_round():
    assert turn_round(Room([], CORNERS), (0, 0, 0), (0.65, 0.5))[1] == 0.65
    # Something just to the left: his long front has to swing round to the right
    assert turn_round(Room([(0.1, 0.30)], CORNERS), (0, 0, 0), (0.65,))[0] == -1
    assert turn_round(doorway(0.5), (0, 0, 0), (0.65, 0.5)) is None


def test_newer_marks_replace_nearby_old_ones():
    room = Room([(1.0, 0.0), (2.0, 0.0)], CORNERS)
    room.add_to(np.array([(1.05, 0.0)]), 0.12)
    assert sorted(map(tuple, room.blocked)) == [(1.05, 0.0), (2.0, 0.0)]


def test_quick_version_agrees():
    rng = np.random.default_rng(1)
    room = doorway(0.5)
    poses = np.c_[rng.uniform(-0.8, 0.8, 500), rng.uniform(-0.6, 0.6, 500), rng.uniform(-3.1, 3.1, 500)]
    slow, quick = room.clearance(poses), room.near(0, 0, 2.0).clearance(poses)
    close = slow < 0.015        # touching or nearly: it may call these 0
    assert np.abs(slow - quick)[~close].max() < 0.005
    assert quick[close].max() < SAFE            # never calls a blocked place clear


@pytest.mark.parametrize("seed", range(6))
def test_gets_through_with_sloppy_moves(seed):
    """Through a 46 cm door from an awkward start, with turns and drives a bit out."""
    rng = np.random.default_rng(seed)
    room, p = doorway(0.46), (-0.7, 0.3, math.radians(rng.uniform(-180, 180)))
    for _ in range(14):
        way = moves(room, p, [(0.7, 0.1)])
        assert way is not None
        if not way:
            break
        yaw, d, _ = way[0]
        turned = (p[0], p[1], yaw + math.radians(rng.uniform(-2, 2)))
        while abs(d) > 0.04 and room.clearance(straight(turned, d)).min() < 0.02:
            d *= 0.8     # Nav2 stops him before touching anything
        p = tuple(straight(turned, d)[-1])
        assert room.clearance([p])[0] > 0.01
    assert p[0] > 0.5


def test_no_way_through_a_narrower_door():
    assert moves(doorway(0.38), (-0.7, 0, 0), [(0.7, 0.0)], limit=8000) is None


def test_backs_out_of_a_dead_end():
    room = Room(cells(-0.4, 0.45, 0.24, 0.25) + cells(-0.4, 0.45, -0.25, -0.24) + cells(0.45, 0.5, -0.25, 0.25), CORNERS)
    way = moves(room, (0, 0, 0), [(-1.2, 0.0)])
    assert way[0][1] < 0


def test_already_there():
    assert moves(doorway(0.5), (0.7, 0, 0), [(0.7, 0.1)]) == []


def test_gets_off_a_wrong_mark():
    """A cell under his edge can't be real: it mustn't stop him leaving."""
    room = Room([(-0.05, -0.145)], CORNERS)
    assert moves(room, (0, 0, 0), [(1.0, 0.0)])[-1][1] > 0.7


def test_finds_another_line_when_refused():
    """Nav2 rounds to whole cells and can refuse a line that's clear."""
    room, start = doorway(0.55), (-0.4, 0, 0)
    assert abs(moves(room, start, [(0.7, 0.0)])[0][0]) < 0.02
    way = moves(room, start, [(0.7, 0.0)], refused=[start])
    assert way and (abs(way[0][0]) > math.radians(2) or way[0][1] < 0)
