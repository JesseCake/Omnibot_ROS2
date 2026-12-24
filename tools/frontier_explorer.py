#!/usr/bin/env python3
"""Map the house by driving to the edges of what's been mapped so far.

Run in mapping mode (ros2 launch tommy bringup_launch.py mapping:=true):

    python3 tools/frontier_explorer.py                # explore, then save config/house_map.*
    python3 tools/frontier_explorer.py --dry-run      # show what it would choose, don't move
    python3 tools/frontier_explorer.py --minutes 10 --name studio_test
    python3 tools/frontier_explorer.py --save-only    # just save the map built so far

How it decides where to go
--------------------------
This is frontier exploration, the method of explore_lite (m-explore-ros2,
BSD licence), reworked for Tommy:

1. Frontiers. A frontier cell is an unknown map cell next to free space the
   robot can get to. Touching frontier cells are grouped into one frontier
   (an open doorway, the unseen end of a room...). Gaps shorter than
   --min-frontier are ignored.
   Walls only seen from afar count too: every wall has to be seen from within
   --near metres. A glimpse across a room fills in the map, but misses
   doorways and low detail, so he goes about a metre from it and faces it.
2. Scoring. Each frontier costs its distance from the robot, measured
   through free space (not in a straight line, so a frontier behind a wall
   doesn't look close), minus its length (bigger gaps reveal more). Cheapest
   first.
3. Where to stand. Not the middle of the frontier, which is often a spot he
   barely fits: of the places near it that can see it, the one with the most
   room round Tommy's real outline (tray and all, it's not a disc), facing it,
   as the lidar only sees a 90 degree wedge ahead (tight_fit.py).
4. Can it get there? The planner (Smac State Lattice: curves and turns on the
   spot, forward only) is asked for a path to the best two such places. If
   neither plans, the frontier is passed over for now and the next one is
   tried. If there's no way to any of them, the planner's old marks are
   cleared, then Tommy backs up a little, looking again each time before
   giving up. Unreachable goals never reach the navigator, so no long retries.
5. Driving there is Nav2's job (navigate_to_pose). This watches: if the
   frontier gets mapped on the way it moves on to the next; if the robot
   makes no progress for --progress-seconds, or the goal takes longer than
   --goal-seconds, it gives up on that frontier.
6. Is it really moving? motion_check.py compares what the wheels are told,
   what they do, and what the lidar and gyro see. If the wheels don't turn
   (motor battery asleep, or a jam) it stops, saves the map and says so: it
   never pushes. If they slip driving forwards, such as against a rug edge, it
   backs off, turns right round and reverses over it, driven wheels first. With
   no room for that, or slipping in a turn, it backs off, turns a little and
   tries again. After SLIP_TRIES it gives up on that frontier.

7. Tight gaps. If the planned path has under 6 cm to spare somewhere, such as
   at the bedroom door, he stops short of it, lines up with small
   collision-checked moves (Nav2's own), looking again after each one, and
   drives straight through. Nav2 then does the rest of the way.

A place he couldn't reach gets a second go once everything else is done.

It finishes when no frontiers are left, after --minutes, or on Ctrl-C, and
then saves the map. If the lidar stops sending scans it stops the robot and
saves what it has.

Frontiers are found on, and the saved map is, slam_toolbox's map (/map).
To carry on mapping later from a saved map, start the bringup with
continue_map:=~/ros2_ws/src/Tommy/config/NAME and start_pose:=x,y,yaw.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import time
from collections import deque
from dataclasses import dataclass

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap, GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

import tight_fit as fit  # tools/tight_fit.py, beside this file
from motion_check import MotionCheck  # and tools/motion_check.py

CONFIG = os.path.expanduser("~/ros2_ws/src/Tommy/config")
VIEW_RADIUS = 1.0               # m around a frontier to see which way the unknown lies
STAND_TRIES = 2                 # places to stand tried per frontier before giving up on it
REACH = 0.6                     # m: stand within this of a frontier's middle
BLACKLIST_RADIUS = 0.25         # m: a frontier this close to a blacklisted one is skipped too
GONE_RADIUS = 0.5               # m: no frontier cell this near the goal's frontier means it's mapped
PROGRESS = 0.1                  # m closer to the goal that counts as progress
SUCCEEDED = 4                   # action status
BACKUP = 0.15                   # m straight back when the robot doesn't fit where it stands
BACKUP_SPEED = 0.03             # m/s
BACKUP_TRIES = 2                # in a row, before giving up as stuck
# Wheels slipping on the spot (see motion_check.py)
SLIP_TRIES = 2        # more goes at the same frontier
SLIP_BACKUP = 0.10    # m
SLIP_TURN = math.radians(20)
EDGE_BACK = 0.15                    # m back from an edge before turning right round
EDGE_OVER = (0.65, 0.55, 0.45)      # m to reverse over it, the longest that's clear
EDGE_SPEED = 0.06                   # m/s
# Lining up for narrow gaps (see tight_fit.py)
RECOVER_BACK = (0.10, 0.20, 0.30, 0.40)  # m to back up when stuck in a tight place, further each time
CAREFUL_MOVES = 16                  # turn-and-drives allowed for one tight stretch
GAP_SPEED = 0.06                    # m/s
OVERSHOOT = math.radians(2.5)       # Spin goes about 3 degrees too far: ask for this much less
# Walls only seen from afar (see find_far_walls)
STAND = (0.6, 1.1)      # m from the wall to look at it from
WALL_PIECE = 0.75       # m: a long wall is done this much either side at a time
SEEN_SLACK = 0.15       # m: a wall cell this near something seen close up counts as seen
CLEAR = (0.40, 0.25)    # m from any wall to stand, the first if possible
FAILURES = 2            # goes at a place before giving up on it for good


@dataclass
class Frontier:
    x: float          # centroid, map frame
    y: float
    length: float     # m (number of cells x resolution)
    distance: float   # m through free space from the robot
    view: float       # which way the unknown lies from it (radians)
    wall: tuple = None  # (x, y) of the wall to look at; None for a real frontier

    @property
    def key(self):
        return self.wall or (self.x, self.y)

    @property
    def cost(self):
        return self.distance - self.length


# --- the robot's shape and the planner's headings, from the config files -----

def load_footprint():
    """The corners of Tommy's footprint as the global costmap has it (the planner
    checks paths with that one)."""
    with open(os.path.join(CONFIG, "global_costmap_params.yaml")) as f:
        params = yaml.safe_load(f)["global_costmap"]["global_costmap"]["ros__parameters"]
    return yaml.safe_load(params["footprint"])


def load_headings():
    """The headings the State Lattice planner can end a path on. A goal at any
    other heading is rounded to one of these, so use them directly."""
    with open(os.path.join(CONFIG, "planner_lattice_mapping.yaml")) as f:
        lattice = yaml.safe_load(f)["planner_server"]["ros__parameters"]["GridBased"]["lattice_filepath"]
    with open(lattice) as f:
        return json.load(f)["lattice_metadata"]["heading_angles"]


# --- finding frontiers -------------------------------------------------------

def flood(msg, robot_xy):
    """The map as a grid [row=y, col=x], and the distance in cells through free
    space from the robot to each cell (inf: can't get there). The distances are
    None if there is no free space by the robot."""
    info = msg.info
    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
    grid = np.array(msg.data, np.int8).reshape(info.height, info.width)  # [row=y, col=x]
    free = grid == 0

    # Start from the free cell nearest the robot (it may stand on a cell the
    # map hasn't marked free yet, e.g. right after starting).
    rc, cc = int((robot_xy[1] - oy) / res), int((robot_xy[0] - ox) / res)
    ys, xs = np.nonzero(free)
    if len(ys) == 0:
        return grid, None
    nearest = np.argmin((ys - rc) ** 2 + (xs - cc) ** 2)
    if math.hypot(ys[nearest] - rc, xs[nearest] - cc) * res > 0.5:
        return grid, None  # nowhere near any free space: the map isn't around the robot yet
    start = (ys[nearest], xs[nearest])

    # Distance through free space from the robot to every free cell it can
    # get to: a breadth-first flood, 8 neighbours, diagonals a step of 1.41.
    # (A small apartment is under 100k cells: well under a second.)
    dist = np.full(grid.shape, np.inf)
    dist[start] = 0.0
    queue = deque([start])
    steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    h, w = grid.shape
    while queue:
        r, c = queue.popleft()
        d = dist[r, c]
        for dr, dc, step in steps:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and free[nr, nc] and d + step < dist[nr, nc]:
                dist[nr, nc] = d + step
                queue.append((nr, nc))
    return grid, dist


def find_frontiers(msg, robot_xy, min_length):
    """Frontiers on an OccupancyGrid, nearest-and-biggest first.

    Free cells are 0, walls 100, unknown -1 (slam_toolbox writes only those).
    """
    grid, dist = flood(msg, robot_xy)
    if dist is None:
        return []
    res, ox, oy = msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y
    unknown, reached = grid == -1, np.isfinite(dist)
    h, w = grid.shape

    # Frontier cells: unknown, with a reached free cell straight above, below,
    # left or right. Each gets the distance of its nearest such neighbour.
    near = np.full(grid.shape, np.inf)
    padded = np.pad(np.where(reached, dist, np.inf), 1, constant_values=np.inf)
    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        near = np.minimum(near, padded[1 + dr:h + 1 + dr, 1 + dc:w + 1 + dc])
    cells = unknown & np.isfinite(near)

    # Group touching frontier cells (diagonals count) into frontiers
    labels, count = ndimage.label(cells, structure=np.ones((3, 3)))
    if count == 0:
        return []
    index = np.arange(1, count + 1)
    sizes = ndimage.sum(cells, labels, index)
    centres = ndimage.center_of_mass(cells, labels, index)
    nearest_d = ndimage.minimum(near, labels, index)

    frontiers = []
    view_r = int(VIEW_RADIUS / res)
    for size, (r, c), d in zip(sizes, centres, nearest_d):
        if size * res < min_length:
            continue
        # Which way the unknown lies: the average direction to the unknown
        # cells within VIEW_RADIUS of the frontier's centre
        r0, c0 = int(round(r)), int(round(c))
        win = unknown[max(0, r0 - view_r):r0 + view_r + 1, max(0, c0 - view_r):c0 + view_r + 1]
        wr, wc = np.nonzero(win)
        dy = wr + max(0, r0 - view_r) - r0
        dx = wc + max(0, c0 - view_r) - c0
        inside = dx ** 2 + dy ** 2 <= view_r ** 2
        view = math.atan2(dy[inside].sum(), dx[inside].sum()) if inside.any() else 0.0
        frontiers.append(Frontier(x=ox + (c + 0.5) * res, y=oy + (r + 0.5) * res,
                                  length=size * res, distance=d * res, view=view))
    return sorted(frontiers, key=lambda f: f.cost)


def find_far_walls(msg, robot_xy, seen, min_length):
    """Stretches of wall never seen from close up, as places to look at them
    from. seen: (n, 2) points the lidar hit from close up, map frame."""
    grid, dist = flood(msg, robot_xy)
    if dist is None:
        return []
    res, ox, oy = msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y
    h, w = grid.shape
    wall, reached = grid > 65, np.isfinite(dist)

    close = np.ones(grid.shape, bool)   # False where something was seen close up
    if len(seen):
        c, r = np.floor((seen - (ox, oy)) / res).astype(int).T
        on = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        close[r[on], c[on]] = False
    seen_near = ndimage.distance_transform_edt(close) * res <= SEEN_SLACK if len(seen) else np.zeros_like(wall)
    # Only the faces of walls that border floor he can get to
    far = wall & ~seen_near & ndimage.binary_dilation(reached, np.ones((3, 3)))
    # Gaps of a cell or two don't split a wall
    labels, count = ndimage.label(ndimage.binary_dilation(far, np.ones((3, 3))), np.ones((3, 3)))
    clear = ndimage.distance_transform_edt(~wall) * res
    # Walls can have gaps of a cell on the map, so thicken them; nor see through unknown
    blocked = ndimage.binary_dilation(wall, np.ones((3, 3))) | (grid == -1)
    rows, cols = np.nonzero(reached)

    found = []
    for k in range(1, count + 1):
        fr, fc = np.nonzero(far & (labels == k))
        left = np.ones(len(fr), bool)
        while left.sum() * res >= min_length:
            # One piece of it: around the first cell left
            a = np.argmax(left)
            piece = left & (np.hypot(fr - fr[a], fc - fc[a]) * res <= WALL_PIECE)
            left &= ~piece
            if piece.sum() * res < min_length:
                continue
            m = np.argmin((fr - fr[piece].mean()) ** 2 + (fc - fc[piece].mean()) ** 2 + 1e9 * ~piece)
            tr, tc = fr[m], fc[m]
            away = np.hypot(rows - tr, cols - tc) * res
            for need in CLEAR:
                ok = np.nonzero((away >= STAND[0]) & (away <= STAND[1]) & (clear[rows, cols] >= need))[0]
                ok = [n for n in ok[np.argsort(dist[rows[ok], cols[ok]])][:400] if in_view(blocked, rows[n], cols[n], tr, tc)]
                if ok:
                    n = ok[0]
                    found.append(Frontier(
                        x=ox + (cols[n] + 0.5) * res, y=oy + (rows[n] + 0.5) * res,
                        length=min_length, distance=dist[rows[n], cols[n]] * res,
                        view=math.atan2(tr - rows[n], tc - cols[n]),
                        wall=(ox + (tc + 0.5) * res, oy + (tr + 0.5) * res)))
                    break
    return sorted(found, key=lambda f: f.cost)


def in_view(blocked, r0, c0, r1, c1):
    """True if the straight line between two cells crosses nothing blocked, bar
    the last 15 cm (the wall being looked at)."""
    n = int(max(abs(r1 - r0), abs(c1 - c0)))
    t = np.arange(1, max(1, n - 3)) / max(n, 1)
    return not blocked[np.round(r0 + t * (r1 - r0)).astype(int), np.round(c0 + t * (c1 - c0)).astype(int)].any()


# --- the explorer ------------------------------------------------------------

def yaw_of(q):
    return 2 * math.atan2(q.z, q.w)


class WheelsStuck(Exception):
    """Told to move, but the wheels don't turn."""


class LidarLost(Exception):
    pass


class StartBlocked(Exception):
    """The planner says the robot doesn't fit where it stands ("Start
    occupied"): it checks that before searching at all, so no frontier can
    be judged from here. Not the frontiers' fault: never blacklist for this."""


class Explorer:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("frontier_explorer")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.node.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), latched)
        self.last_scan = 0.0
        self.node.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.motion = MotionCheck()
        self.lidar_mount = None   # rotation and position on the robot
        self.slip_turn = SLIP_TURN
        self.slipped_ahead = False
        self.there = False
        self.node.create_subscription(
            Twist, "cmd_vel", lambda m: self.motion.on_cmd(time.time(), m.linear.x, m.angular.z), 10)
        self.node.create_subscription(Odometry, "odom", self.on_wheels, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "odometry/filtered", self.on_fused, qos_profile_sensor_data)
        self.cmd = self.node.create_publisher(Twist, "cmd_vel", 10)
        self.planner = ActionClient(self.node, ComputePathToPose, "compute_path_to_pose")
        self.nav = ActionClient(self.node, NavigateToPose, "navigate_to_pose")
        self.spinner = ActionClient(self.node, Spin, "spin")
        self.backer = ActionClient(self.node, BackUp, "backup")
        self.driver = ActionClient(self.node, DriveOnHeading, "drive_on_heading")
        self.costmap_srv = self.node.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.local_srv = self.node.create_client(GetCostmap, "/local_costmap/get_costmap")
        self.clear_client = self.node.create_client(ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.footprint = load_footprint()
        self.headings = load_headings()
        self.skipped = 0     # frontiers with no way there at the last choice
        self.blacklist = []  # (x, y) of frontiers given up on or already visited
        self.failed = {}     # (x, y): times not reached. Tried again last of all
        self.seen = set()    # 5 cm squares of the map the lidar hit from close up

    # --- ROS plumbing ---

    def on_wheels(self, m):
        v = m.twist.twist
        self.motion.on_wheels(time.time(), v.linear.x, v.angular.z, yaw_of(m.pose.pose.orientation))

    def on_fused(self, m):
        p = m.pose.pose
        self.motion.on_fused(p.position.x, p.position.y, yaw_of(p.orientation))

    def on_scan(self, m):
        self.last_scan = time.time()
        if self.lidar_mount is None:
            if not self.tf.can_transform("base_link", m.header.frame_id, rclpy.time.Time()):
                return
            t = self.tf.lookup_transform("base_link", m.header.frame_id, rclpy.time.Time()).transform
            q = t.rotation
            self.lidar_mount = (np.array([[1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w)],
                                          [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2)]]),
                                np.array([t.translation.x, t.translation.y]))
        r = np.array(m.ranges)
        angle = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < 4.0)
        turn, move = self.lidar_mount
        points = np.c_[r[ok] * np.cos(angle[ok]), r[ok] * np.sin(angle[ok])] @ turn.T + move
        self.motion.on_scan(time.time(), points)
        if self.tf.can_transform("map", "base_link", rclpy.time.Time()):
            x, y, yaw = self.pose()
            near = points[np.hypot(*(points - move).T) <= self.args.near]
            c, s = math.cos(yaw), math.sin(yaw)
            on_map = near @ np.array([[c, s], [-s, c]]) + (x, y)
            self.seen.update(map(tuple, np.floor(on_map / 0.05).astype(int).tolist()))

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def lidar_ok(self):
        return time.time() - self.last_scan < 2.0

    def pose(self):
        end = time.time() + 3  # just started, the position may not have arrived yet
        while not self.tf.can_transform("map", "base_link", rclpy.time.Time()) and time.time() < end:
            self.spin(0.1)
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    @staticmethod
    def pose_msg(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        return future.result() if future.done() else None

    # --- choosing a goal ---

    def costmap(self, client=None):
        """The planner's costmap (the global costmap), as a grid and its origin."""
        client = client or self.costmap_srv
        if not client.wait_for_service(timeout_sec=2):
            return None
        reply = self.wait(client.call_async(GetCostmap.Request()), 10)
        if reply is None:
            return None
        m = reply.map.metadata
        grid = np.array(reply.map.data, np.uint8).reshape(m.size_y, m.size_x)
        return grid, m.resolution, m.origin.position.x, m.origin.position.y

    def room(self):
        """What's blocked on the planner's costmap, with Tommy's outline to try in it."""
        costmap = self.costmap()
        return None if costmap is None else fit.Room.from_costmap(costmap, self.footprint)

    def close_room(self):
        """The same for careful moves close to things: the local costmap, as that's
        the one Nav2 checks its moves on and the two differ by a few cm, plus
        whatever only the planner's has (walls not seen lately)."""
        room, costmap = self.room(), self.costmap(self.local_srv)
        if room is None or costmap is None or not self.tf.can_transform("map", "odom", rclpy.time.Time()):
            return room
        local = fit.Room.from_costmap(costmap, self.footprint)
        t = self.tf.lookup_transform("map", "odom", rclpy.time.Time()).transform
        c, s = math.cos(yaw_of(t.rotation)), math.sin(yaw_of(t.rotation))
        cells = local.blocked @ np.array([[c, s], [-s, c]]) + (t.translation.x, t.translation.y)
        # Only what he's close to and looking at, or right beside: the rest is left over
        # from earlier, and has slid from the map by up to 20 cm since
        x, y, yaw = self.pose()
        away = np.hypot(cells[:, 0] - x, cells[:, 1] - y)
        off = np.arctan2(cells[:, 1] - y, cells[:, 0] - x) - yaw
        ahead = np.abs((off + np.pi) % (2 * np.pi) - np.pi) < math.radians(45)
        cells = cells[(away < 0.45) | (ahead & (away < 0.9))]
        room.add_to(cells, 0.25)   # the two can drift this far apart while he looks elsewhere
        return room

    def path_to(self, x, y, yaw):
        """The planner's path from the robot to (x, y, yaw) as poses, or None.
        Raises StartBlocked if it won't plan from where the robot stands."""
        if not self.planner.wait_for_server(timeout_sec=2):
            return None
        goal = ComputePathToPose.Goal(goal=self.pose_msg(x, y, yaw), use_start=False, planner_id="GridBased")
        handle = self.wait(self.planner.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            return None
        result = self.wait(handle.get_result_async(), 10)
        if result is None:
            return None
        if result.result.error_code == ComputePathToPose.Result.START_OCCUPIED:
            raise StartBlocked()
        path = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in result.result.path.poses]
        return path if result.status == SUCCEEDED and path else None

    def stand_for(self, f, room, floor):
        """The pose to look at f from: the spot near it with the most room round
        Tommy's outline that has a way there. None if there isn't one (prints why).
        floor: (n, 2) places the robot can get to, and what blocks the view."""
        cells, blocked, info = floor
        target = f.wall or (f.x, f.y)
        near, far = STAND if f.wall else (0.0, REACH)
        away = np.hypot(*(cells - target).T)
        cells = cells[(away >= near) & (away <= far)]
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y

        def cell(x, y):
            return int((y - oy) / res), int((x - ox) / res)

        cells = np.array([c for c in cells if in_view(blocked, *cell(*c), *cell(*target))]).reshape(-1, 2)
        stands = fit.best_stands(room.near(*target, far + 0.6), cells, target, self.headings, f.view, STAND_TRIES)
        if not stands:
            print("    nowhere to stand that fits and sees it")
            return None
        for stand in stands:
            if self.path_to(*stand):
                return stand
        print("    can't plan a way there")
        return None

    def floor(self):
        """Where the robot can get to on the map, as (n, 2) points; the cells that
        block the view (walls, thickened as they can have gaps, and unknown)."""
        x, y, _ = self.pose()
        grid, dist = flood(self.map, (x, y))
        info = self.map.info
        r, c = np.nonzero(np.isfinite(dist)) if dist is not None else (np.array([], int),) * 2
        cells = np.c_[info.origin.position.x + (c + 0.5) * info.resolution,
                      info.origin.position.y + (r + 0.5) * info.resolution]
        return cells, ndimage.binary_dilation(grid > 65, np.ones((3, 3))) | (grid == -1), info

    def blacklisted(self, f):
        return any(math.dist(f.key, b) < BLACKLIST_RADIUS for b in self.blacklist)

    def failures(self, f):
        return max([n for k, n in self.failed.items() if math.dist(f.key, k) < BLACKLIST_RADIUS], default=0)

    def seen_points(self):
        return (np.array(sorted(self.seen), float).reshape(-1, 2) + 0.5) * 0.05

    def frontiers(self):
        if self.map is None:
            return []
        x, y, _ = self.pose()
        return [f for f in find_frontiers(self.map, (x, y), self.args.min_frontier) if not self.blacklisted(f)]

    def places(self):
        """Frontiers and walls to look at more closely, cheapest first, with those
        that already failed once after all the others."""
        found = self.frontiers()
        if self.map is not None and self.args.near > 0:
            x, y, _ = self.pose()
            found += [f for f in find_far_walls(self.map, (x, y), self.seen_points(), self.args.min_frontier)
                      if not self.blacklisted(f)]
        return sorted(found, key=lambda f: (self.failures(f), f.cost))

    def choose(self):
        """The cheapest frontier the robot can reach, with the pose to see it from,
        or (None, None) if there are none. Ones with no way there from here are
        only passed over, not blacklisted: there may be one from the next place.
        self.skipped counts them."""
        self.skipped = 0
        room = self.room()
        if room is None:
            print("  no global costmap: is Nav2 running?")
            return None, None
        floor = self.floor()
        for f in self.places():
            what = f"look closer at the wall by ({f.wall[0]:.2f}, {f.wall[1]:.2f})" if f.wall else f"{f.length:.1f} m long"
            print(f"  {'place' if f.wall else 'frontier'} ({f.x:.2f}, {f.y:.2f}): {what}, {f.distance:.1f} m away")
            stand = self.stand_for(f, room, floor)
            if stand is not None:
                return f, stand
            self.skipped += 1
        return None, None

    # --- moving ---

    def look_around(self):
        """One slow turn on the spot (Nav2's Spin, collision-checked), so the map
        surrounds the robot: the lidar only sees ahead."""
        print("looking around")
        goal = Spin.Goal(target_yaw=2 * math.pi)
        goal.time_allowance.sec = 60
        handle = self.wait(self.spinner.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            print("  couldn't turn here")
            return
        future = handle.get_result_async()
        self.motion.reset()
        end = time.time() + 65
        while not future.done() and time.time() < end:
            self.spin(0.2)
            if self.motion.problem(time.time()) == "stuck":
                self.wait(handle.cancel_goal_async(), 3)
                self.cmd.publish(Twist())
                raise WheelsStuck()
        result = future.result() if future.done() else None
        if result is None or result.status != SUCCEEDED:
            print("  couldn't turn all the way round (not enough room?)")

    def clear_marks(self):
        """Wipe the planner's costmap (Nav2's own service). Stray lidar marks
        the lidar hasn't looked back over stay there and can shut a doorway;
        walls come straight back from SLAM's map."""
        print("  clearing the planner's old marks")
        if not self.clear_client.wait_for_service(timeout_sec=2.0):
            return False
        done = self.wait(self.clear_client.call_async(ClearEntireCostmap.Request()), 5)
        self.spin(2)  # let the map and the current scan fill it in again
        return done is not None

    def back_up(self, distance=BACKUP, speed=BACKUP_SPEED):
        """Nav2's BackUp: straight back, the way the robot came or into space the
        lidar has just seen, collision-checked."""
        print(f"  backing up {distance*100:.0f} cm")
        goal = BackUp.Goal(speed=speed)
        goal.target.x = distance
        ok = self.move(self.backer, goal, distance / speed + 5)
        if not ok:
            print("  couldn't back up (something behind?)")
        return ok

    def reverse_over(self):
        """Slipping against an edge, such as a rug's: his driven wheels are at the
        back, so forwards the loose castor has to be pushed up it. Back off, turn
        right round and reverse over it, so the driven wheels climb first. False
        if there isn't room to turn or it didn't work."""
        self.back_up(EDGE_BACK)
        self.spin(0.6)
        room = self.close_room()
        plan = room and fit.turn_round(room, self.pose(), EDGE_OVER)
        if not plan:
            print("  no room to turn right round here")
            return False
        side, distance = plan
        print(f"  turning right round to reverse {distance * 100:.0f} cm over it")
        if not self.turn(side * (math.pi - OVERSHOOT)):
            print("  turn stopped")
            return False
        self.spin(0.6)
        room = self.close_room()
        if room is None or room.clearance(fit.straight(self.pose(), -distance)).min() < fit.SAFE:
            print("  not clear behind after turning")
            return False
        return self.back_up(distance, EDGE_SPEED)

    def move(self, client, goal, seconds):
        """Run one of Nav2's moves to its end, watching the wheels. Cancels it if they
        slip or stick, or if this is interrupted. True if it finished."""
        goal.time_allowance.sec = int(seconds)
        handle = self.wait(client.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            return False
        future = handle.get_result_async()
        self.motion.reset()
        end = time.time() + seconds + 2
        try:
            while not future.done() and time.time() < end:
                self.spin(0.1)
                problem = self.motion.problem(time.time())
                if problem == "stuck":
                    raise WheelsStuck()
                if problem:
                    self.slipped_ahead = isinstance(goal, DriveOnHeading.Goal)
                    print("    wheels slipping")
                    return False
        finally:
            if not future.done():
                self.wait(handle.cancel_goal_async(), 3)
                self.cmd.publish(Twist())
        return future.done() and future.result().status == SUCCEEDED

    def turn(self, angle):
        """Nav2's Spin, collision-checked. True if it turned."""
        return self.move(self.spinner, Spin.Goal(target_yaw=angle), 25)

    def straight(self, distance):
        """Nav2's DriveOnHeading (or BackUp), collision-checked. True if it got there."""
        if distance < 0:
            return self.back_up(-distance)
        goal = DriveOnHeading.Goal(speed=GAP_SPEED)
        goal.target.x = distance
        return self.move(self.driver, goal, distance / GAP_SPEED + 6)

    def careful_move(self, yaw, distance):
        """Turn to yaw, look, then drive distance if it's still clear. True if done."""
        turn = math.remainder(yaw - self.pose()[2], 2 * math.pi)
        print(f"    turn {math.degrees(turn):+.0f} deg, drive {distance * 100:+.0f} cm")
        if abs(turn) > math.radians(2):
            if not self.turn(math.copysign(max(abs(turn) - OVERSHOOT, math.radians(1)), turn)):
                print("    turn stopped")
                return False
        if distance == 0:
            return True
        self.spin(0.8)      # see what's ahead now
        room = self.close_room()
        # A little less than was planned for, or it can go on refusing its own plans.
        # Nav2 checks the drive itself too.
        pose = self.pose()
        if room is None or room.without(pose).clearance(fit.straight(pose, distance)).min() < fit.SAFE - 0.005:
            print("    not clear after turning, looking again")
            return False
        if not self.straight(distance):
            print("    drive stopped")
            return False
        return True

    def careful(self, targets, stand=None):
        """Go to one of targets (x, y) in turns and straight drives, working the way
        out again after each. Given stand, hands over to Nav2 as soon as its planner
        has a way there with room to spare. True once there or handed over."""
        ask, slips, turned, refused, stuck = False, 0, 0.0, [], 0
        for _ in range(CAREFUL_MOVES):
            if not self.lidar_ok():
                raise LidarLost()
            self.spin(0.6)
            if ask and self.easy(stand):
                return True
            room = self.close_room()
            way = room and fit.moves(room, self.pose(), targets, refused=refused)
            if way is None and refused:
                refused = []
                way = room and fit.moves(room, self.pose(), targets)
            if way is None and stuck < len(RECOVER_BACK) and self.recover(stuck):
                stuck += 1
                turned = 0.0
                continue
            if way is None and abs(turned) > math.radians(5):
                # Turned into a corner, going by what he sees now: undo it
                print("    no way on from here, turning back")
                self.turn(-turned + math.copysign(OVERSHOOT, turned))
                turned = 0.0
                continue
            if way is None:
                print("    no way through in turns and straight drives either")
                return False
            if not way:
                if stand is not None and not self.easy(stand):
                    self.finish(stand[2])
                    self.there = True      # as near as he'll get, no need for Nav2
                return True
            yaw, distance, _ = way[0]
            self.slipped_ahead = False
            before, at = self.pose()[2], self.pose()[:2]
            done = self.careful_move(yaw, distance)
            turned = math.remainder(self.pose()[2] - before, 2 * math.pi) if math.dist(at, self.pose()[:2]) < 0.08 else 0.0
            if done and distance > 0.25:
                stuck = 0       # getting somewhere
            now = self.pose()
            if not done and not self.slipped_ahead and math.dist(at, now[:2]) < 0.04:
                # Nav2 stopped the turn, or won't start the drive. It draws his
                # outline on whole 5 cm cells, so it can clip one he'd really miss:
                # step back, and take another line
                if distance > 0 and abs(math.remainder(now[2] - yaw, 2 * math.pi)) < math.radians(5):
                    refused.append(now)
                if stuck < len(RECOVER_BACK):
                    self.recover(stuck)
                    stuck += 1
            if self.slipped_ahead:
                slips += 1
                if slips > SLIP_TRIES:
                    return False
                if not self.reverse_over():
                    self.back_up(SLIP_BACKUP)
            # Out of the tight part: Nav2 may be able to do the rest
            ask = stand is not None and done and all(space >= fit.WIDE for _, _, space in way[1:])
        print("    still not there")
        return False

    def recover(self, times):
        """Stuck in a tight place: back up the way he came, further each time, as
        far as that's clear, to look and try again from there. True if he moved."""
        room, pose = self.close_room(), self.pose()
        if room is None:
            return False
        for back in reversed(RECOVER_BACK[:times + 1]):
            if room.without(pose).clearance(fit.straight(pose, -back)).min() >= fit.SAFE:
                self.back_up(back)
                now = self.pose()
                return math.dist(pose[:2], now[:2]) > 0.03
        print("    can't back up from here")
        return False

    def finish(self, yaw):
        """Turn to face yaw, whichever way round is clear, if either is."""
        room, (x, y, now) = self.close_room(), self.pose()
        turn = math.remainder(yaw - now, 2 * math.pi)
        for angle in (turn, turn - math.copysign(2 * math.pi, turn)):
            n = max(2, int(abs(angle) / math.radians(5)))
            swing = [(x, y, now + angle * k / n) for k in range(n + 1)]
            if room and abs(turn) > math.radians(8) and room.clearance(swing).min() >= fit.SAFE:
                self.turn(math.copysign(abs(angle) - OVERSHOOT, angle))
                return

    def easy(self, stand):
        """True if the planner has a way to stand with nothing tight on it."""
        try:
            path, room = self.path_to(*stand), self.room()
        except StartBlocked:
            return False
        return bool(path) and room is not None and fit.tight_spot(room, path) is None

    def squeeze(self):
        """The planner has no way to anywhere: go carefully to the nearest of what's left."""
        targets = [f.wall or (f.x, f.y) for f in self.places()]
        if not targets:
            return False
        print("  trying turns and straight drives")
        room = self.close_room()
        way = room and fit.moves(room, self.pose(), targets, 0.5)
        if not way:
            print("    no way like that either")
            return False
        # Just past the tight part, then the planner gets another go
        for yaw, distance, space in way[:CAREFUL_MOVES]:
            if not self.careful_move(yaw, distance):
                return False
            if space >= fit.WIDE and distance > 0.2:
                break
        return True

    def tight_gaps(self, stand):
        """Take any really tight stretch on the way to stand carefully, instead of on
        the planner's curve. False if he couldn't get through."""
        try:
            path = self.path_to(*stand)
        except StartBlocked:
            path = None     # such as part way through a door
        room = self.room()
        if room is None:
            return True     # leave it to the navigator
        if path:
            spot = fit.tight_spot(room, path)
            if spot is None:
                return True
            print(f"  tight at ({spot[0]:.2f}, {spot[1]:.2f}) on the way: going carefully")
            # Nav2 can do the first part, to a stretch before it
            x, y, _ = self.pose()
            early = [p for p in path[:path.index(spot)] if math.dist(p[:2], spot[:2]) > 0.9]
            if early and math.dist(early[-1][:2], (x, y)) > 0.5:
                p = early[-1]
                if self.drive(Frontier(p[0], p[1], 0, 0, 0), p, watch=False) == "slipping":
                    return False
        else:
            print("  the planner has no way there: trying turns and straight drives")
        return self.careful([stand[:2]], stand)

    def go(self, f, stand):
        """Drive to frontier f. If the wheels slip driving forwards, turn right round
        and reverse over whatever it is. If there's no room for that, or they slip
        turning, back off, turn a little (the other way each time) and try again."""
        for tries_left in range(SLIP_TRIES, -1, -1):
            self.there = False
            if not self.tight_gaps(stand):
                return False
            if self.there:
                return True
            outcome = self.drive(f, stand)
            if outcome != "slipping":
                return outcome
            x, y, _ = self.pose()
            print(f"  wheels slipping on the spot at ({x:.2f}, {y:.2f})")
            if tries_left == 0:
                break
            if self.slipped_ahead and self.reverse_over():
                continue
            self.back_up(SLIP_BACKUP)
            self.turn(self.slip_turn)
            self.slip_turn = -self.slip_turn
        print("  still slipping, giving up on it")
        return False

    def still_there(self, target):
        """True while some frontier is left near the one being driven to, or the
        wall being driven to hasn't been seen from close up."""
        if target.wall:
            seen = self.seen_points()
            return not len(seen) or np.hypot(*(seen - target.wall).T).min() > SEEN_SLACK
        return any(math.hypot(f.x - target.x, f.y - target.y) < GONE_RADIUS for f in self.frontiers())

    def drive(self, f, stand, watch=True):
        """Drive to stand, to see frontier f, with Nav2 (watch=False: go all the way
        even if f gets mapped). True if it arrived or the frontier got
        mapped on the way; False if it gave up; "slipping" if the wheels turn
        but the robot doesn't move. Raises WheelsStuck if they don't turn."""
        goal = NavigateToPose.Goal(pose=self.pose_msg(*stand))
        handle = self.wait(self.nav.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            print("  the navigator refused the goal")
            return False
        result = handle.get_result_async()
        start = last_check = time.time()
        best, best_time = math.inf, start
        self.motion.reset()
        try:
            while not result.done():
                self.spin(0.2)
                if not self.lidar_ok():
                    raise LidarLost()
                now = time.time()
                problem = self.motion.problem(now)
                if problem == "stuck":
                    raise WheelsStuck()
                if problem == "slipping":
                    self.slipped_ahead = not self.motion.spinning_in_place()
                    return "slipping"
                x, y, _ = self.pose()
                d = math.hypot(stand[0] - x, stand[1] - y)
                if d < best - PROGRESS:
                    best, best_time = d, now
                if now - best_time > self.args.progress_seconds:
                    print(f"  no progress for {self.args.progress_seconds:.0f} s, giving up on it")
                    return False
                if now - start > self.args.goal_seconds:
                    print("  taking too long, giving up on it")
                    return False
                if watch and now - last_check > 3:
                    last_check = now
                    if not self.still_there(f):
                        print("  mapped it on the way: on to the next")
                        return True
        finally:
            if not result.done():
                cancel = handle.cancel_goal_async()
                self.wait(cancel, 3)
                self.cmd.publish(Twist())
        if result.result().status == SUCCEEDED:
            return True
        print("  the navigator couldn't get there")
        return False

    # --- saving ---

    def save(self):
        """Save slam_toolbox's map as config/NAME.yaml/.pgm for Nav2's map_server,
        plus slam_toolbox's own copy (NAME.posegraph/.data) to carry on from
        later (bringup continue_map:=...), and the walls seen close up."""
        if self.args.goto:
            return   # only driving somewhere: leave the saved maps alone
        base = os.path.join(CONFIG, self.args.name)
        print(f"saving the map as {base}.yaml/.pgm")
        self.spin(2.5)  # the latest map
        m = self.map
        g = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)[::-1]
        img = np.full(g.shape, 205, np.uint8)  # unknown
        img[g == 0] = 254
        img[g > 65] = 0
        with open(base + ".pgm", "wb") as fh:
            fh.write(b"P5\n%d %d\n255\n" % (g.shape[1], g.shape[0]) + img.tobytes())
        o = m.info.origin.position
        with open(base + ".yaml", "w") as fh:
            fh.write(f"image: {os.path.basename(base)}.pgm\nmode: trinary\nresolution: {m.info.resolution:.3f}\n"
                     f"origin: [{o.x:.3f}, {o.y:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
        np.save(base + "_seen.npy", self.seen_points())   # for --seen
        subprocess.run(["ros2", "service", "call",
                        "/slam_toolbox/serialize_map",
                        "slam_toolbox/srv/SerializePoseGraph", f"{{filename: '{base}'}}"],
                       check=False, stdout=subprocess.DEVNULL)

    # --- the main loop ---

    def dry_run(self):
        """Every frontier, and the goal it would get, without moving."""
        x, y, yaw = self.pose()
        print(f"robot at ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg")
        room, floor = self.room(), self.floor()
        found = self.places()
        print(f"{len(found)} frontiers and walls to look at")
        for f in found:
            print(f"  {'wall' if f.wall else 'frontier'} ({f.x:.2f}, {f.y:.2f}): {f.length:.1f} m long, {f.distance:.1f} m away, "
                  f"cost {f.cost:.1f}, unknown lies at {math.degrees(f.view):.0f} deg")
            try:
                stand = self.stand_for(f, room, floor)
            except StartBlocked:
                print("    the planner says the robot doesn't fit where it stands: can't judge frontiers from here")
                return
            if stand is not None:
                print(f"    goal: ({stand[0]:.2f}, {stand[1]:.2f}) facing {math.degrees(stand[2]):.0f} deg, "
                      f"{room.clearance([stand])[0] * 100:.0f} cm clear")

    def run(self):
        self.spin(2)  # let the map, scans and position arrive
        end = time.time() + 15  # longer when the Pi is busy, such as just after launch
        while self.map is None and time.time() < end:
            self.spin(0.5)
        if self.map is None:
            print("no map: is mapping mode running?")
            return
        if self.args.dry_run:
            self.dry_run()
            return
        if self.args.save_only:
            self.save()
            return
        if self.args.goto:
            x, y, yaw = (float(v) for v in self.args.goto.split(","))
            there = self.go(Frontier(x, y, 0, 0, 0, wall=(99.0, 99.0)), (x, y, math.radians(yaw)))
            x, y, yaw = self.pose()
            print(f"{'arrived' if there else 'did not get there'}: at ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg")
            return
        if not self.args.no_look:
            self.look_around()
        end = time.time() + self.args.minutes * 60
        backups, squeezed, cleared = 0, 0, False
        while time.time() < end:
            try:
                f, stand = self.choose()
                why = "there's no way to any frontier from here"
            except StartBlocked:
                f, why = None, "the planner says the robot doesn't fit where it stands"
                self.skipped = max(self.skipped, 1)
            if f is None and self.skipped:
                # First wipe stray marks. Then it's often just too close to
                # something, such as nose to a wall: back off the way it came
                # and look again before giving up.
                if not cleared:
                    cleared = True
                    print(f"  {why}")
                    if self.clear_marks():
                        continue
                if squeezed < 2:
                    squeezed += 1
                    print(f"  {why}")
                    if self.squeeze():
                        continue
                backups += 1
                if backups <= BACKUP_TRIES:
                    print(f"  {why}")
                    if self.back_up():
                        continue
                print(f"STOPPING, map not finished: {why}. Frontiers left: {self.skipped} or more")
                break
            if f is None:
                print("no frontiers left to try: every one was visited or given up on")
                break
            backups, squeezed, cleared = 0, 0, False
            print(f"going to ({stand[0]:.2f}, {stand[1]:.2f}) facing {math.degrees(stand[2]):.0f} deg")
            if not self.go(f, stand):
                self.failed[f.key] = self.failures(f) + 1
                # A stray mark may have been in the way: whatever is really
                # there gets marked again as soon as the lidar sees it
                self.clear_marks()
                if self.failed[f.key] < FAILURES:
                    print("  leaving it for later")
                    continue
            # Reached or given up, don't choose this one again (explore_lite's
            # blacklist_reached: a frontier the lidar can't clear, e.g. glass,
            # would otherwise be picked over and over)
            self.blacklist.append(f.key)
        else:
            print(f"{self.args.minutes:.0f} minutes are up")
        self.save()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="house_map", help="saved as config/NAME.yaml (default house_map)")
    ap.add_argument("--minutes", type=float, default=30, help="stop after this long (default 30)")
    ap.add_argument("--goal-seconds", type=float, default=120, help="give up on a goal after this (default 120)")
    ap.add_argument("--progress-seconds", type=float, default=30,
                    help="give up on a goal after this long without getting closer (default 30)")
    ap.add_argument("--min-frontier", type=float, default=0.5, help="ignore gaps shorter than this, m (default 0.5)")
    ap.add_argument("--near", type=float, default=1.5,
                    help="every wall must be seen from within this, m (default 1.5; 0 turns it off)")
    ap.add_argument("--seen", help="when carrying on a map: its config/NAME_seen.npy, the walls already seen close up")
    ap.add_argument("--no-look", action="store_true", help="skip the turn on the spot at the start")
    ap.add_argument("--dry-run", action="store_true", help="show every frontier and its goal, don't move")
    ap.add_argument("--goto", metavar="X,Y,DEG", help="just drive there, lining up with tight gaps; saves nothing")
    ap.add_argument("--save-only", action="store_true", help="just save the map built so far")
    args = ap.parse_args()
    # Keep ROS running on Ctrl-C until the goal is cancelled and the wheels
    # stopped. Set the handlers outright: started in the background, a shell
    # would have set Ctrl-C to be ignored. SIGTERM (plain kill) stops it too.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    ex = Explorer(args)
    if args.seen:
        done = np.load(os.path.expanduser(args.seen))
        ex.seen.update(map(tuple, np.floor(done / 0.05).astype(int).tolist()))
    try:
        ex.run()
    except KeyboardInterrupt:
        print("stopped")
        ex.cmd.publish(Twist())
        if not args.dry_run and not args.save_only and not args.goto and ex.map is not None:
            ex.save()
    except WheelsStuck:
        ex.cmd.publish(Twist())
        print("STOPPED: told to move but the wheels aren't turning. Wake or charge the motor\n"
              "battery, and check nothing is jammed. Saving what was mapped.")
        ex.save()
    except LidarLost:
        print("STOPPED: the lidar stopped sending scans. Saving what was mapped.")
        ex.cmd.publish(Twist())
        ex.save()
    finally:
        ex.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
