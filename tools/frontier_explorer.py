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
2. Scoring. Each frontier costs its distance from the robot, measured
   through free space (not in a straight line, so a frontier behind a wall
   doesn't look close), minus its length (bigger gaps reveal more). Cheapest
   first.
3. Goal heading. The lidar only sees a 90 degree wedge ahead, so the robot
   must arrive facing the unknown side of the frontier: of the planner's 16
   headings, only those within 45 degrees of it count, and only where
   Tommy's footprint (tray and all, it's not a disc) clears every wall.
4. Can it get there? The planner (Smac State Lattice: straight runs and turns
   on the spot, forward only) is asked for a path at each of those headings,
   closest first. The first that plans is the goal. If none does, the
   frontier is passed over for now and the next one is tried. If there's no
   way to any of them, the planner's old marks are cleared, then Tommy backs
   up a little, looking again each time before giving up. Unreachable goals never reach the navigator, so no long retries.
5. Driving there is Nav2's job (navigate_to_pose). This watches: if the
   frontier gets mapped on the way it moves on to the next; if the robot
   makes no progress for --progress-seconds, or the goal takes longer than
   --goal-seconds, it gives up on that frontier.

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
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap, GetCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

CONFIG = os.path.expanduser("~/ros2_ws/src/Tommy/config")
VIEW_OFFSET = math.radians(45)  # goal heading within this of the unknown: half the lidar's view
VIEW_RADIUS = 1.0               # m around a frontier to see which way the unknown lies
HEADING_TRIES = 4               # plans tried per frontier before giving up on it
BLACKLIST_RADIUS = 0.25         # m: a frontier this close to a blacklisted one is skipped too
GONE_RADIUS = 0.5               # m: no frontier cell this near the goal's frontier means it's mapped
PROGRESS = 0.1                  # m closer to the goal that counts as progress
LETHAL = 254                    # costmap value of a wall (Nav2's LETHAL_OBSTACLE)
SUCCEEDED = 4                   # action status
BACKUP = 0.15                   # m straight back when the robot doesn't fit where it stands
BACKUP_SPEED = 0.03             # m/s
BACKUP_TRIES = 2                # in a row, before giving up as stuck


@dataclass
class Frontier:
    x: float          # centroid, map frame
    y: float
    length: float     # m (number of cells x resolution)
    distance: float   # m through free space from the robot
    view: float       # which way the unknown lies from it (radians)

    @property
    def cost(self):
        return self.distance - self.length


# --- the robot's shape and the planner's headings, from the config files -----

def load_footprint():
    """Tommy's footprint as the global costmap has it (the planner checks
    paths with that one), as points every 2.5 cm round its outline."""
    with open(os.path.join(CONFIG, "global_costmap_params.yaml")) as f:
        params = yaml.safe_load(f)["global_costmap"]["global_costmap"]["ros__parameters"]
    corners = yaml.safe_load(params["footprint"])
    outline = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        steps = max(1, math.ceil(math.hypot(bx - ax, by - ay) / 0.025))
        outline += [(ax + (bx - ax) * k / steps, ay + (by - ay) * k / steps) for k in range(steps)]
    return np.array(outline)


def load_headings():
    """The headings the State Lattice planner can end a path on. A goal at any
    other heading is rounded to one of these, so use them directly."""
    with open(os.path.join(CONFIG, "planner_lattice_mapping.yaml")) as f:
        lattice = yaml.safe_load(f)["planner_server"]["ros__parameters"]["GridBased"]["lattice_filepath"]
    with open(lattice) as f:
        return json.load(f)["lattice_metadata"]["heading_angles"]


# --- finding frontiers -------------------------------------------------------

def find_frontiers(msg, robot_xy, min_length):
    """Frontiers on an OccupancyGrid, nearest-and-biggest first.

    Free cells are 0, walls 100, unknown -1 (slam_toolbox writes only those).
    """
    info = msg.info
    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
    grid = np.array(msg.data, np.int8).reshape(info.height, info.width)  # [row=y, col=x]
    free, unknown = grid == 0, grid == -1

    # Start from the free cell nearest the robot (it may stand on a cell the
    # map hasn't marked free yet, e.g. right after starting).
    rc, cc = int((robot_xy[1] - oy) / res), int((robot_xy[0] - ox) / res)
    ys, xs = np.nonzero(free)
    if len(ys) == 0:
        return []
    nearest = np.argmin((ys - rc) ** 2 + (xs - cc) ** 2)
    if math.hypot(ys[nearest] - rc, xs[nearest] - cc) * res > 0.5:
        return []  # nowhere near any free space: the map isn't around the robot yet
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
    reached = np.isfinite(dist)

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


# --- the explorer ------------------------------------------------------------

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
        self.node.create_subscription(LaserScan, "scan", lambda m: setattr(self, "last_scan", time.time()),
                                      qos_profile_sensor_data)
        self.cmd = self.node.create_publisher(Twist, "cmd_vel", 10)
        self.planner = ActionClient(self.node, ComputePathToPose, "compute_path_to_pose")
        self.nav = ActionClient(self.node, NavigateToPose, "navigate_to_pose")
        self.spinner = ActionClient(self.node, Spin, "spin")
        self.backer = ActionClient(self.node, BackUp, "backup")
        self.costmap_srv = self.node.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.clear_client = self.node.create_client(ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.footprint = load_footprint()
        self.headings = load_headings()
        self.skipped = 0     # frontiers with no way there at the last choice
        self.blacklist = []  # (x, y) of frontiers given up on or already visited

    # --- ROS plumbing ---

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

    def costmap(self):
        """The planner's costmap (the global costmap), as a grid and its origin."""
        if not self.costmap_srv.wait_for_service(timeout_sec=2):
            return None
        reply = self.wait(self.costmap_srv.call_async(GetCostmap.Request()), 10)
        if reply is None:
            return None
        m = reply.map.metadata
        grid = np.array(reply.map.data, np.uint8).reshape(m.size_y, m.size_x)
        return grid, m.resolution, m.origin.position.x, m.origin.position.y

    def fits(self, costmap, x, y, yaw):
        """True if Tommy's outline at (x, y, yaw) touches no wall. Unknown cells
        don't count: the planner may plan through them too (allow_unknown)."""
        grid, res, ox, oy = costmap
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * self.footprint[:, 0] - s * self.footprint[:, 1]
        py = y + s * self.footprint[:, 0] + c * self.footprint[:, 1]
        cols, rows = ((px - ox) / res).astype(int), ((py - oy) / res).astype(int)
        on = (rows >= 0) & (rows < grid.shape[0]) & (cols >= 0) & (cols < grid.shape[1])
        return not (grid[rows[on], cols[on]] == LETHAL).any()

    def plans(self, x, y, yaw):
        """True if the planner finds a path from the robot to (x, y, yaw).
        Raises StartBlocked if it won't plan from where the robot stands."""
        if not self.planner.wait_for_server(timeout_sec=2):
            return False
        goal = ComputePathToPose.Goal(goal=self.pose_msg(x, y, yaw), use_start=False, planner_id="GridBased")
        handle = self.wait(self.planner.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            return False
        result = self.wait(handle.get_result_async(), 10)
        if result is None:
            return False
        if result.result.error_code == ComputePathToPose.Result.START_OCCUPIED:
            raise StartBlocked()
        return result.status == SUCCEEDED and len(result.result.path.poses) > 0

    def heading_for(self, f, costmap):
        """A heading the robot can arrive at frontier f with, facing its
        unknown side, or None. Prints why not."""
        candidates = sorted(
            (abs(math.remainder(h - f.view, 2 * math.pi)), h) for h in self.headings
            if abs(math.remainder(h - f.view, 2 * math.pi)) <= VIEW_OFFSET + 1e-6)
        fitting = [h for _, h in candidates if self.fits(costmap, f.x, f.y, h)]
        if not fitting:
            print(f"    no room facing the unknown ({math.degrees(f.view):.0f} deg) at ({f.x:.2f}, {f.y:.2f})")
            return None
        for h in fitting[:HEADING_TRIES]:
            if self.plans(f.x, f.y, h):
                return h
        print(f"    can't plan a way to ({f.x:.2f}, {f.y:.2f}) facing the unknown")
        return None

    def blacklisted(self, f):
        return any(math.hypot(f.x - bx, f.y - by) < BLACKLIST_RADIUS for bx, by in self.blacklist)

    def frontiers(self):
        if self.map is None:
            return []
        x, y, _ = self.pose()
        return [f for f in find_frontiers(self.map, (x, y), self.args.min_frontier) if not self.blacklisted(f)]

    def choose(self):
        """The cheapest frontier the robot can reach facing it, with its heading,
        or (None, None) if there are none. Ones with no way there from here are
        only passed over, not blacklisted: there may be one from the next place.
        self.skipped counts them."""
        self.skipped = 0
        costmap = self.costmap()
        if costmap is None:
            print("  no global costmap: is Nav2 running?")
            return None, None
        for f in self.frontiers():
            print(f"  frontier ({f.x:.2f}, {f.y:.2f}): {f.length:.1f} m long, {f.distance:.1f} m away")
            heading = self.heading_for(f, costmap)
            if heading is not None:
                return f, heading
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
        result = self.wait(handle.get_result_async(), 65)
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

    def back_up(self):
        """Nav2's BackUp: straight back BACKUP at BACKUP_SPEED, the way the
        robot came (its lidar saw that a moment ago), collision-checked."""
        print(f"  backing up {BACKUP*100:.0f} cm")
        goal = BackUp.Goal(speed=BACKUP_SPEED)
        goal.target.x = BACKUP
        goal.time_allowance.sec = int(BACKUP / BACKUP_SPEED) + 5
        handle = self.wait(self.backer.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            return False
        result = self.wait(handle.get_result_async(), goal.time_allowance.sec + 2)
        ok = result is not None and result.status == SUCCEEDED
        if not ok:
            print("  couldn't back up (something behind?)")
        return ok

    def still_there(self, target):
        """True while some frontier is left near the one being driven to."""
        return any(math.hypot(f.x - target.x, f.y - target.y) < GONE_RADIUS for f in self.frontiers())

    def go(self, f, heading):
        """Drive to frontier f with Nav2. True if it arrived or the frontier got
        mapped on the way; False if it gave up."""
        goal = NavigateToPose.Goal(pose=self.pose_msg(f.x, f.y, heading))
        handle = self.wait(self.nav.send_goal_async(goal), 5)
        if handle is None or not handle.accepted:
            print("  the navigator refused the goal")
            return False
        result = handle.get_result_async()
        start = last_check = time.time()
        best, best_time = math.inf, start
        try:
            while not result.done():
                self.spin(0.2)
                if not self.lidar_ok():
                    raise LidarLost()
                now = time.time()
                x, y, _ = self.pose()
                d = math.hypot(f.x - x, f.y - y)
                if d < best - PROGRESS:
                    best, best_time = d, now
                if now - best_time > self.args.progress_seconds:
                    print(f"  no progress for {self.args.progress_seconds:.0f} s, giving up on it")
                    return False
                if now - start > self.args.goal_seconds:
                    print("  taking too long, giving up on it")
                    return False
                if now - last_check > 3:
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
        later (bringup continue_map:=...)."""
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
        subprocess.run(["ros2", "service", "call",
                        "/slam_toolbox/serialize_map",
                        "slam_toolbox/srv/SerializePoseGraph", f"{{filename: '{base}'}}"],
                       check=False, stdout=subprocess.DEVNULL)

    # --- the main loop ---

    def dry_run(self):
        """Every frontier, and the goal it would get, without moving."""
        x, y, yaw = self.pose()
        print(f"robot at ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg")
        costmap = self.costmap()
        found = self.frontiers()
        print(f"{len(found)} frontiers")
        for f in found:
            print(f"  frontier ({f.x:.2f}, {f.y:.2f}): {f.length:.1f} m long, {f.distance:.1f} m away, "
                  f"cost {f.cost:.1f}, unknown lies at {math.degrees(f.view):.0f} deg")
            try:
                heading = self.heading_for(f, costmap)
            except StartBlocked:
                print("    the planner says the robot doesn't fit where it stands: can't judge frontiers from here")
                return
            if heading is not None:
                print(f"    goal: ({f.x:.2f}, {f.y:.2f}) facing {math.degrees(heading):.1f} deg")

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
        if not self.args.no_look:
            self.look_around()
        end = time.time() + self.args.minutes * 60
        backups, cleared = 0, False
        while time.time() < end:
            try:
                f, heading = self.choose()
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
            backups, cleared = 0, False
            print(f"going to ({f.x:.2f}, {f.y:.2f}) facing {math.degrees(heading):.0f} deg")
            self.go(f, heading)
            # Reached or given up, don't choose this one again (explore_lite's
            # blacklist_reached: a frontier the lidar can't clear, e.g. glass,
            # would otherwise be picked over and over)
            self.blacklist.append((f.x, f.y))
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
    ap.add_argument("--no-look", action="store_true", help="skip the turn on the spot at the start")
    ap.add_argument("--dry-run", action="store_true", help="show every frontier and its goal, don't move")
    ap.add_argument("--save-only", action="store_true", help="just save the map built so far")
    args = ap.parse_args()
    # Keep ROS running on Ctrl-C until the goal is cancelled and the wheels
    # stopped. Set the handlers outright: started in the background, a shell
    # would have set Ctrl-C to be ignored. SIGTERM (plain kill) stops it too.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    ex = Explorer(args)
    try:
        ex.run()
    except KeyboardInterrupt:
        print("stopped")
        ex.cmd.publish(Twist())
        if not args.dry_run and not args.save_only and ex.map is not None:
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
