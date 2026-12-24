"""Where Tommy's real outline fits, and how to get him straight through a gap.

Plain geometry, no ROS: frontier_explorer.py hands in the planner's costmap and
does the driving. Distances in metres, angles in radians, poses (x, y, yaw) of
the turning point in the map frame.

Nav2's planner finds ways through a doorway a few cm wider than Tommy, but its
paths curve into them, and following one he arrives a few cm or degrees off,
which is more than there is to spare. So for a tight gap:
  gap_line()  finds the straight line through it with the most room each side
  line_up()   finds the turn, short drive and turn that put him on that line
The caller makes ONE move, looks where he really ended up, and asks again.
"""
import heapq
import math

import numpy as np
from scipy.spatial import cKDTree

SAFE = 0.025         # m from his outline to the middle of a blocked 5 cm cell: just reaching its edge
TIGHT = 0.06        # m: a planned path with less room than this needs lining up for
WIDE = 0.08         # m each side: a gap with more than this doesn't need lining up for


class Room:
    """The blocked cells of a costmap, and how far an outline is from them."""

    def __init__(self, blocked, corners):
        """blocked: (n, 2) middles of blocked cells. corners: the outline's (x, y)."""
        self.blocked = np.asarray(blocked, float).reshape(-1, 2)
        self.a = np.asarray(corners, float)
        self.b = np.roll(self.a, -1, axis=0)

    @classmethod
    def from_costmap(cls, costmap, corners, lethal=254):
        grid, res, ox, oy = costmap
        r, c = np.nonzero(grid == lethal)
        return cls(np.c_[ox + (c + 0.5) * res, oy + (r + 0.5) * res], corners)

    def add_to(self, cells, apart):
        """Use these blocked cells, keeping only the old ones further than apart from
        any of them."""
        if len(cells):
            old = self.blocked[cKDTree(cells).query(self.blocked)[0] > apart] if len(self.blocked) else self.blocked
            self.blocked = np.r_[cells, old]

    def without(self, pose, close=0.01):
        """Leaves out blocked cells he's standing on: as he's there, they aren't."""
        room = Room.__new__(Room)
        room.a, room.b, room.blocked = self.a, self.b, self.blocked
        if len(self.blocked):
            by = np.hypot(*(self.blocked - np.asarray(pose[:2])).T) < 0.5
            on = [i for i in np.nonzero(by)[0] if Room.clearance(self.only(self.blocked[i]), [pose])[0] < close]
            room.blocked = np.delete(self.blocked, on, 0)
        return room

    def only(self, point):
        """Tommy's outline with a single blocked cell."""
        room = Room.__new__(Room)
        room.a, room.b, room.blocked = self.a, self.b, np.array([point])
        return room

    def near(self, x, y, radius):
        """The same, only within radius of (x, y), and much quicker to search with."""
        return Nearby(self, x, y, radius)

    def clearance(self, poses):
        """For each (x, y, yaw): m from the outline to the nearest blocked cell,
        0 if one is inside it."""
        poses = np.asarray(poses, float).reshape(-1, 3)
        if not len(self.blocked):
            return np.full(len(poses), 9.0)
        out = np.empty(len(poses))
        edge = self.b - self.a
        for i in range(0, len(poses), 400):   # in lots, to keep the arrays small
            p = poses[i:i + 400]
            d = self.blocked[None] - p[:, None, :2]
            c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
            q = np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], -1)
            best = np.full(q.shape[:2], np.inf)
            inside = np.zeros(q.shape[:2], bool)
            for a, b, e in zip(self.a, self.b, edge):
                w = q - a
                t = np.clip((w @ e) / (e @ e), 0, 1)
                best = np.minimum(best, np.hypot(w[..., 0] - t * e[0], w[..., 1] - t * e[1]))
                crosses = (a[1] > q[..., 1]) != (b[1] > q[..., 1])
                if e[1]:
                    inside ^= crosses & (q[..., 0] < e[0] * (q[..., 1] - a[1]) / e[1] + a[0])
            out[i:i + 400] = np.where(inside, 0, best).min(1)
        return out


class Nearby(Room):
    """Part of a Room, with the distance to the nearest blocked cell worked out
    beforehand on a 2 cm grid. Good to a few mm, and hundreds of times quicker,
    which lining up needs: it tries tens of thousands of poses."""

    GRID = 0.02

    def __init__(self, room, x, y, radius):
        self.a, self.b = room.a, room.b
        self.blocked = room.blocked[np.hypot(*(room.blocked - (x, y)).T) < radius]
        self.x0, self.y0 = x - radius, y - radius
        n = int(2 * radius / self.GRID) + 2
        if len(self.blocked):
            gx, gy = np.meshgrid(self.x0 + np.arange(n) * self.GRID, self.y0 + np.arange(n) * self.GRID)
            self.field = cKDTree(self.blocked).query(np.c_[gx.ravel(), gy.ravel()])[0].reshape(n, n)
        else:
            self.field = np.full((n, n), 9.0)
        # Points along the outline, and inside it to notice cells it covers whole
        self.edge = np.vstack([a + (b - a) * t for a, b in zip(self.a, self.b)
                               for t in np.linspace(0, 1, max(2, int(math.dist(a, b) / 0.02) + 1))[:-1, None]])
        lo, hi = self.a.min(0), self.a.max(0)
        inside = np.stack(np.meshgrid(np.arange(lo[0] + 0.025, hi[0], 0.05), np.arange(lo[1] + 0.025, hi[1], 0.05)),
                          -1).reshape(-1, 2)
        here = Room.__new__(Room)
        here.a, here.b, here.blocked = self.a, self.b, inside
        cover = [Room.clearance(here.only(p), [(0, 0, 0)])[0] == 0 for p in inside]
        self.inside = inside[cover]

    def look(self, poses, points):
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        u = (poses[:, :1] + c * points[:, 0] - s * points[:, 1] - self.x0) / self.GRID
        v = (poses[:, 1:2] + s * points[:, 0] + c * points[:, 1] - self.y0) / self.GRID
        top = self.field.shape[0] - 2
        u, v = np.clip(u, 0, top), np.clip(v, 0, top)
        i, j = u.astype(int), v.astype(int)
        u, v = u - i, v - j
        f = self.field
        return ((1 - v) * ((1 - u) * f[j, i] + u * f[j, i + 1])
                + v * ((1 - u) * f[j + 1, i] + u * f[j + 1, i + 1])).min(1)

    def clearance(self, poses):
        poses = np.asarray(poses, float).reshape(-1, 3)
        return np.where(self.look(poses, self.inside) < 0.036, 0, self.look(poses, self.edge))


def straight(pose, distance, step=0.04):
    """Poses along a straight drive (negative: backwards)."""
    n = max(2, int(abs(distance) / step) + 1)
    d = np.linspace(0, distance, n)
    return np.c_[pose[0] + d * math.cos(pose[2]), pose[1] + d * math.sin(pose[2]), np.full(n, pose[2])]


def turning(pose, yaw, step=math.radians(5)):
    """Poses through a turn on the spot to yaw, the short way."""
    turn = math.remainder(yaw - pose[2], 2 * math.pi)
    n = max(2, int(abs(turn) / step) + 1)
    return np.c_[np.full(n, pose[0]), np.full(n, pose[1]), pose[2] + np.linspace(0, turn, n)]


def best_stands(room, cells, target, headings, view, count=2):
    """The best places among cells (n, 2) to see target from: the most room round
    the outline (more than 20 cm is no better), then the closest. Poses."""
    if not len(cells):
        return []
    poses = []
    for x, y in cells:
        far = math.dist((x, y), target)
        want = math.atan2(target[1] - y, target[0] - x) if far > 0.2 else view
        near = sorted(headings, key=lambda h: abs(math.remainder(h - want, 2 * math.pi)))[:3]
        poses += [(x, y, h) for h in near]
    poses = np.array(poses)
    space = room.clearance(poses)
    away = np.hypot(*(poses[:, :2] - target).T)
    score = np.minimum(space, 0.20) - 0.1 * away
    chosen = []
    for i in np.argsort(-score):
        if space[i] < SAFE or len(chosen) == count:
            break
        if all(math.dist(poses[i, :2], c[:2]) > 0.2 for c in chosen):
            chosen.append(tuple(poses[i]))
    return chosen


def tight_spot(room, path):
    """The first really tight place on a planned path, or None."""
    space = room.clearance(path)
    low = np.nonzero(space < TIGHT)[0]
    if not len(low):
        return None
    end = low[0]
    while end + 1 < len(space) and space[end + 1] < TIGHT:
        end += 1
    return tuple(path[low[0] + int(np.argmin(space[low[0]:end + 1]))])


def moves(room, pose, targets, near_enough=0.15, limit=45000, refused=()):
    """The way from pose to within near_enough of any of targets (x, y) using only
    what he does accurately: turns on the spot, straight drives and backing up.
    For places too tight or awkward for Nav2's planner, and it takes doors straight.

    refused: poses Nav2 wouldn't drive on from, so that line isn't tried again there.

    Returns [(yaw, distance, room), ...]: turn to yaw, drive distance (negative:
    back), and the least room he has on the way. [] if he's there, None if no way.
    An A* search on 2.5 cm and 3 degrees (6 can't always line up with a door),
    pulled hard towards the target to keep it quick. It dislikes getting closer than WIDE to
    things, backing up (he can't see behind) and many separate moves."""
    targets = np.asarray(targets, float).reshape(-1, 2)
    away = np.hypot(*(targets - pose[:2]).T)
    reach = min(4.5, away.max() / 2 + 1.5) if len(targets) == 1 else 4.5
    middle = (targets[0] + pose[:2]) / 2 if len(targets) == 1 and away[0] < 6 else np.array(pose[:2])
    near = room.without(pose).near(middle[0], middle[1], reach)
    turn, step = math.radians(3), 0.05

    def key(p):
        return (round(p[0] / 0.025), round(p[1] / 0.025),
                round(math.remainder(p[2], 2 * math.pi) / turn) % 120)

    def left(p):
        return max(0.0, float(np.hypot(targets[:, 0] - p[0], targets[:, 1] - p[1]).min()) - near_enough)

    start = tuple(float(v) for v in pose)
    cost, came, done = {key(start): 0.0}, {}, set()
    queue, count, end = [(left(start), 0, 0.0, start, None)], 0, None
    while queue and len(done) < limit:
        _, _, so_far, p, how = heapq.heappop(queue)
        at = key(p)
        if at in done:
            continue
        done.add(at)
        if left(p) == 0:
            end = p
            break
        c, s = step * math.cos(p[2]), step * math.sin(p[2])
        options = [("turn", (p[0], p[1], p[2] + turn), 0.01), ("turn", (p[0], p[1], p[2] - turn), 0.01),
                   ("ahead", (p[0] + c, p[1] + s, p[2]), step), ("back", (p[0] - c, p[1] - s, p[2]), 2 * step)]
        here, *space = near.clearance([p] + [q for _, q, _ in options])
        for (name, q, price), gap in zip(options, space):
            # Already too close to something? Then only what gains room
            if (gap < SAFE and gap < here + 0.001) or max(abs(q[0] - middle[0]), abs(q[1] - middle[1])) > reach - 0.4:
                continue
            if name == "ahead" and any(math.dist(p[:2], r[:2]) < 0.08 and abs(
                    math.remainder(p[2] - r[2], 2 * math.pi)) < math.radians(2) for r in refused):
                continue
            new = so_far + price + 0.06 * (name != how) + 2 * step * max(0.0, WIDE - gap) / WIDE
            to = key(q)
            if to not in done and new < cost.get(to, math.inf):
                count += 1
                cost[to], came[to] = new, (p, how, name, q)
                heapq.heappush(queue, (new + 2 * left(q), count, new, q, name))
    if end is None:
        return None
    steps, p = [], end
    while key(p) in came and key(p) != key(start):
        before, _, name, q = came[key(p)]
        steps.append((name, before, q))
        p = before
    legs = []     # [yaw, distance, poses]
    last = None
    for name, a, b in reversed(steps):
        if name == "turn":
            if last != "turn":
                legs.append([b[2], 0.0, [a]])
            legs[-1][0] = b[2]
        else:
            if not legs or last not in (name, "turn"):
                legs.append([b[2], 0.0, [a]])
            legs[-1][1] += step if name == "ahead" else -step
        legs[-1][2].append(b)
        last = name
    return [(yaw, distance, float(near.clearance(poses).min())) for yaw, distance, poses in legs]


def turn_round(room, pose, distances):
    """For reversing over an edge he slips on: which way to turn right round
    (+1 left, -1 right) and how far he can then reverse, the first of distances
    that is clear. None if there isn't the room."""
    near = room.near(pose[0], pose[1], 1.6)
    sides = [(near.clearance(np.c_[np.full(37, pose[0]), np.full(37, pose[1]),
                                   pose[2] + side * np.linspace(0, math.pi, 37)]).min(), side) for side in (1, -1)]
    space, side = max(sides)
    if space < SAFE:
        return None
    for d in distances:
        if near.clearance(straight((pose[0], pose[1], pose[2] + math.pi), -d)).min() >= SAFE:
            return side, d
    return None
