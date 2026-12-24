"""Notice when Tommy is told to move but doesn't: wheels not turning (motor
battery asleep, or something jammed), or wheels turning on the spot (slipping,
for example against the edge of a rug).

Plain Python and numpy, no ROS, so it can be tested on recordings. Feed it
commands, wheel odometry, the fused position and lidar scans as they arrive,
then ask problem().
"""
import math
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

# Wheels not turning
STUCK_SECONDS = 4.0    # told to move for this long...
STUCK_SHARE = 0.25     # ...and the wheels did less than this share of it
HALF_TRACK = 0.092     # m, wheel to middle: turns a turning speed into wheel speed

# Slipping while driving straight or in a curve
STEP = 0.10            # m by the wheels between the two scans compared
STEP_SECONDS = 4.0     # the older scan is at most this old
SLIP_SHARE = 0.3       # the lidar saw less than this share of the wheels' movement
CLEARER = 0.010        # m: how much better "hardly moved" must fit than "moved"
GOOD_FIT = 0.015       # m: and it must fit this well
SLIP_SECONDS = 1.5     # and keep being so for this long

# Slipping while turning on the spot
TURN_STEP = math.radians(30)  # by the wheels
TURN_SHARE = 0.25             # the gyro saw less than this share of it


def turned(a, b):
    return math.remainder(b - a, 2 * math.pi)


class MotionCheck:
    def __init__(self):
        self.reset()

    def reset(self):
        """Forget the past: call at the start of a drive."""
        self.cmds = deque()    # (time, forward m/s, turn rad/s)
        self.wheels = deque()  # (time, forward m/s, turn rad/s) as measured
        self.fused = None      # latest (x, y, yaw): wheels for distance, gyro for heading
        self.turns = deque()   # (time, wheels' heading, fused heading), unwrapped
        self.scans = deque()   # (time, points, fused position)
        self.slip_since = None
        self.last_share = None  # for testing: share of the last step the lidar saw

    @staticmethod
    def trim(q, now, seconds):
        while q and now - q[0][0] > seconds:
            q.popleft()

    def on_cmd(self, t, v, w):
        self.cmds.append((t, v, w))
        self.trim(self.cmds, t, STUCK_SECONDS + 1)

    def on_wheels(self, t, v, w, yaw):
        self.wheels.append((t, v, w))
        self.trim(self.wheels, t, STUCK_SECONDS + 1)
        if self.fused is not None:
            if self.turns:
                _, a, b = self.turns[-1]
                self.turns.append((t, a + turned(a, yaw), b + turned(b, self.fused[2])))
            else:
                self.turns.append((t, yaw, self.fused[2]))
            self.trim(self.turns, t, STEP_SECONDS)

    def on_fused(self, x, y, yaw):
        self.fused = (x, y, yaw)

    def on_scan(self, t, points):
        """points: (n, 2), metres, in the robot's frame."""
        if self.fused is None or len(points) < 30:
            return
        self.scans.append((t, points, self.fused))
        self.trim(self.scans, t, STEP_SECONDS)
        share = self.seen_share()
        if share is not None:
            self.last_share = share
            if share >= SLIP_SHARE:
                self.slip_since = None
            elif self.slip_since is None:
                self.slip_since = t
        elif self.slip_since is not None and t - self.slip_since > STEP_SECONDS:
            self.slip_since = None

    def seen_share(self):
        """How much of the wheels' last STEP the lidar agrees with: 1 all of it,
        0 none. None if it can't tell, such as between two long flat walls."""
        _, new, (x1, y1, h1) = self.scans[-1]
        for _, old, (x0, y0, h0) in reversed(self.scans):
            if math.hypot(x1 - x0, y1 - y0) >= STEP:
                break
        else:
            return None
        # The movement in the older scan's frame
        c, s = math.cos(h0), math.sin(h0)
        d = np.array([c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0)])
        c, s = math.cos(h1 - h0), math.sin(h1 - h0)
        aligned = new @ np.array([[c, s], [-s, c]])
        tree = cKDTree(old)
        shares = np.arange(0.0, 1.31, 0.1)
        # Points with no match nearby (newly seen) count as 10 cm off at most
        off = np.array([np.minimum(tree.query(aligned + f * d)[0], 0.10).mean() for f in shares])
        best = int(off.argmin())
        moved = off[9:12].min()   # "moved about as far as the wheels say"
        if shares[best] >= SLIP_SHARE:
            return float(shares[best])
        if off[best] < GOOD_FIT and moved - off[best] > CLEARER:
            return float(shares[best])
        return None

    def stuck(self, now):
        cmds = [c for c in self.cmds if now - c[0] <= STUCK_SECONDS]
        if len(cmds) < 10 or now - cmds[-1][0] > 0.5 or now - cmds[0][0] < STUCK_SECONDS - 0.5:
            return False
        def effort(q):
            return np.mean([abs(v) + abs(w) * HALF_TRACK for _, v, w in q]) if q else 0.0
        if min(abs(v) + abs(w) * HALF_TRACK for _, v, w in cmds) < 0.01:
            return False   # part of the time it was told to stand still
        return effort([q for q in self.wheels if now - q[0] <= STUCK_SECONDS]) < STUCK_SHARE * effort(cmds)

    def spinning_in_place(self):
        if len(self.turns) < 2:
            return False
        wheels = self.turns[-1][1] - self.turns[0][1]
        body = self.turns[-1][2] - self.turns[0][2]
        return abs(wheels) > TURN_STEP and abs(body) < TURN_SHARE * abs(wheels)

    def problem(self, now):
        """None, "stuck" (wheels not turning) or "slipping"."""
        if self.stuck(now):
            return "stuck"
        if self.spinning_in_place():
            return "slipping"
        if self.slip_since is not None and now - self.slip_since >= SLIP_SECONDS:
            return "slipping"
        return None
