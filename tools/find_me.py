#!/usr/bin/env python3
"""Find the robot on the saved map: turn once on the spot, then match what the
lidar saw against the whole map.

Needs /scan, /imu, /odom and the motors running. Nothing else may be driving.

  find_me.py              turn, match, and report
  find_me.py --publish    also send the position to /initialpose if it is clear
  find_me.py --replay F   match a saved scan again, without moving

The turn stops early if something is inside the circle the body sweeps, or if
the wheels turn but the robot doesn't. The lidar can't see low, high or behind,
so watch it.
"""
import argparse, math, os, sys, time
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

LIDAR_X = 0.15            # m ahead of the driven wheels
SWEEP_R = 0.355 + 0.03    # m, the tray's front corners plus a margin
VIEW = math.radians(60)   # the case hides the rest
MIN_R, MAX_R = 0.15, 6.0
DEFAULT_MAP = os.path.expanduser("~/ros2_ws/src/Tommy/config/apartment_map.yaml")


class Map:
    def __init__(self, path):
        info = yaml.safe_load(open(path))
        img = np.asarray(Image.open(os.path.join(os.path.dirname(path), info["image"])).convert("L")).astype(float)
        p = (img if info["negate"] else 255 - img) / 255
        p = p[::-1]  # row 0 at the bottom, like the map frame
        self.occ, self.free = p > info["occupied_thresh"], p < info["free_thresh"]
        self.res, self.ox, self.oy = info["resolution"], info["origin"][0], info["origin"][1]
        self.dist = np.pad(distance_transform_edt(~self.occ) * self.res, 1, constant_values=9.0)

    def cells(self, x, y):
        return np.floor((x - self.ox) / self.res).astype(int), np.floor((y - self.oy) / self.res).astype(int)

    def distance(self, x, y):
        c, r = self.cells(x, y)
        h, w = self.occ.shape
        return self.dist[np.clip(r, -1, h) + 1, np.clip(c, -1, w) + 1]


def thin(pts, size):
    _, i = np.unique(np.floor(pts / size).astype(int), axis=0, return_index=True)
    return pts[np.sort(i)]


def score(m, pts, x, y, th, sigma):
    """Mean closeness of the points to walls, for arrays of poses. 1 = perfect."""
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    d = m.distance(x[:, None] + c * pts[:, 0] - s * pts[:, 1], y[:, None] + s * pts[:, 0] + c * pts[:, 1])
    return np.exp(-0.5 * (d / sigma) ** 2).mean(axis=1)


def seen_through(m, pts, x, y, th):
    """Fraction of points the robot could only see by looking through a wall."""
    c, s = math.cos(th), math.sin(th)
    ex, ey = x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]
    n = np.hypot(ex - x, ey - y)
    f = np.linspace(0, 1, 120)[None, :] * np.maximum(1 - 0.25 / np.maximum(n, 0.26), 0)[:, None]
    cc, rr = m.cells(x + f * (ex - x)[:, None], y + f * (ey - y)[:, None])
    h, w = m.occ.shape
    ok = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
    return (m.occ[np.clip(rr, 0, h - 1), np.clip(cc, 0, w - 1)] & ok).any(axis=1).mean()


def match(m, pts, top=40):
    """Search the whole map. Returns distinct (score, x, y, heading), best first."""
    coarse = thin(pts, 0.15)
    rr, cc = np.nonzero(m.free & (m.dist[1:-1, 1:-1] > 0.10))
    keep = (rr % 2 == 0) & (cc % 2 == 0)
    gx, gy = m.ox + (cc[keep] + 0.5) * m.res, m.oy + (rr[keep] + 0.5) * m.res
    found = []
    for th in np.radians(np.arange(0, 360, 4)):
        v = np.concatenate([score(m, coarse, gx[i:i + 2000], gy[i:i + 2000], np.full(len(gx[i:i + 2000]), th), 0.15)
                            for i in range(0, len(gx), 2000)])
        for i in np.argsort(v)[-top:]:
            found.append((v[i], gx[i], gy[i], th))
    found.sort(reverse=True)

    distinct = []
    for f in found:
        if all(math.hypot(f[1] - d[1], f[2] - d[2]) > 0.3 or abs(wrap(f[3] - d[3])) > 0.3 for d in distinct):
            distinct.append(f)
        if len(distinct) >= top:
            break
    fine, out = thin(pts, 0.05), []
    for _, x, y, th in distinct:
        for step, turn, sigma in ((0.05, 2.0, 0.10), (0.02, 0.7, 0.07), (0.01, 0.25, 0.07)):
            dx, dy, dt = np.meshgrid(np.arange(-3, 4) * step, np.arange(-3, 4) * step, np.radians(np.arange(-3, 4) * turn))
            px, py, pt = x + dx.ravel(), y + dy.ravel(), th + dt.ravel()
            v = score(m, fine, px, py, pt, sigma)
            i = v.argmax()
            x, y, th = px[i], py[i], pt[i]
        out.append((v[i] * (1 - seen_through(m, fine, x, y, th)), x, y, wrap(th)))
    out.sort(reverse=True)
    final = []
    for f in out:
        if all(math.hypot(f[1] - d[1], f[2] - d[2]) > 0.3 or abs(wrap(f[3] - d[3])) > 0.3 for d in final):
            final.append(f)
    return final


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def base_points(ranges, angles):
    """Lidar readings as points around the driven wheels. The lidar is mounted
    upside down and backwards, so its 180 degrees is the robot's front."""
    ok = np.isfinite(ranges) & (ranges > MIN_R) & (ranges < MAX_R) & (np.abs(np.abs(angles) - math.pi) < VIEW)
    return np.stack([LIDAR_X - ranges * np.cos(angles), ranges * np.sin(angles)], 1), ok


def assemble(scans, imu, forward):
    """Join the scans using the gyro heading at the moment of each reading.
    The view straddles the ends of the array, so timing matters."""
    t, yaw = np.array(imu).T
    out = []
    for stamp, period, angles, ranges in scans:
        p, ok = base_points(ranges, angles)
        f = np.arange(len(ranges)) / len(ranges)
        when = stamp + period * (f if forward else 1 - f)
        ok &= (when >= t[0]) & (when <= t[-1])
        a = np.interp(when[ok], t, yaw)
        c, s = np.cos(a), np.sin(a)
        out.append(np.stack([c * p[ok, 0] - s * p[ok, 1], s * p[ok, 0] + c * p[ok, 1]], 1))
    return np.concatenate(out)


def solve(m, scans, imu, args):
    best = None
    for forward in (True, False):
        raw = assemble(scans, imu, forward)
        # Drop one-off readings: keep 5 cm squares hit at least three times
        cell, inv, count = np.unique(np.floor(raw / 0.05).astype(int), axis=0, return_inverse=True, return_counts=True)
        pts = thin(raw[count[inv.ravel()] >= 3], 0.05)
        res = match(m, pts)
        print(f"beam order {'forward' if forward else 'reverse'}: {len(pts)} points, best {res[0][0]:.3f}")
        if best is None or res[0][0] > best[1][0][0]:
            best = (pts, res)
    pts, res = best
    for v, x, y, th in res[:4]:
        print(f"  match {v:.3f}  x {x:+.2f}  y {y:+.2f}  heading at start {math.degrees(th):+.0f} deg")
    clear = res[0][0] > 0.5 and (len(res) < 2 or res[1][0] < 0.85 * res[0][0])
    print("CLEAR match" if clear else "NOT a clear match")
    if args.image:
        draw(m, pts, res[0], args.image)
    return res[0], clear


def draw(m, pts, pose, path):
    k = 4
    img = np.full(m.occ.shape + (3,), 128, np.uint8)
    img[m.free], img[m.occ] = 255, 0
    img = img.repeat(k, 0).repeat(k, 1)
    _, x, y, th = pose
    c, s = math.cos(th), math.sin(th)

    def dot(px, py, colour, r):
        u, v = int((px - m.ox) / m.res * k), int((py - m.oy) / m.res * k)
        img[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1] = colour
    for p in pts:
        dot(x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], (230, 0, 0), 1)
    for d in np.linspace(0, 0.4, 20):
        dot(x + c * d, y + s * d, (0, 0, 230), 1)
    dot(x, y, (0, 0, 230), 4)
    Image.fromarray(img[::-1]).save(path)


def drive(args):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    rclpy.init()
    node = rclpy.create_node("find_me")
    st = dict(yaw=0.0, wheels=0.0, last=None, wy=None, t_imu=0, t_odom=0, t_scan=0, close=None, z=[])
    imu, scans, bias, keep = [], [], [0.0], [False]
    secs = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_imu(msg):
        t, z = secs(msg.header), msg.angular_velocity.z
        if st["last"] is not None:
            st["yaw"] += (z - bias[0]) * (t - st["last"])
        st["last"], st["t_imu"] = t, time.time()
        st["z"].append(z)
        imu.append((t, st["yaw"]))

    def on_odom(msg):
        q = msg.pose.pose.orientation
        y = 2 * math.atan2(q.z, q.w)
        if st["wy"] is not None:
            st["wheels"] += wrap(y - st["wy"])
        st["wy"], st["t_odom"] = y, time.time()

    def on_scan(msg):
        r = np.array(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        p, ok = base_points(r, a)
        near = ok & (np.hypot(p[:, 0], p[:, 1]) < SWEEP_R)
        st["close"] = p[near].mean(axis=0) if near.sum() >= 2 else None
        st["t_scan"] = time.time()
        if keep[0]:
            scans.append((secs(msg.header), msg.scan_time, a, r))

    node.create_subscription(Imu, "imu", on_imu, 50)
    node.create_subscription(Odometry, "odom", on_odom, 50)
    node.create_subscription(LaserScan, "scan", on_scan, qos_profile_sensor_data)
    pub = node.create_publisher(Twist, "cmd_vel", 10)
    others = [0]  # drive commands from anything else, such as a Nav2 goal
    node.create_subscription(Twist, "cmd_vel", lambda m: others.__setitem__(0, others[0] + 1), 10)

    def spin(s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    from std_srvs.srv import Empty
    wake = node.create_client(Empty, "lidar/wake")
    if wake.wait_for_service(2.0):  # the lidar sleeps when idle
        rclpy.spin_until_future_complete(node, wake.call_async(Empty.Request()), timeout_sec=15)
    spin(4)
    if not (st["t_imu"] and st["t_odom"] and st["t_scan"]):
        raise SystemExit("Not moving: need /imu, /odom and /scan")
    # Nav2 holds publishers on cmd_vel even when idle, so look for commands
    motors = [i for i in node.get_subscriptions_info_by_topic("cmd_vel")
              if i.node_name not in (node.get_name(), "lidar_gate")]
    if not motors:
        raise SystemExit("Not moving: nothing is listening to cmd_vel (no motors)")
    if others[0]:
        raise SystemExit("Not moving: something else is sending drive commands")
    st["z"].clear()
    spin(1.5)
    bias[0] = float(np.mean(st["z"]))
    st["yaw"] = st["wheels"] = 0.0
    imu.clear()
    keep[0] = True
    spin(0.6)

    history, why, sent, began = [], "full turn", 0, time.time()
    way = -1 if args.right else 1
    while abs(st["yaw"]) < math.radians(365):
        now = time.time()
        history.append((now, st["yaw"], st["wheels"]))
        while now - history[0][0] > 1.0:
            history.pop(0)
        turned, wheels = abs(st["yaw"] - history[0][1]), abs(st["wheels"] - history[0][2])
        if st["close"] is not None:
            why = "something close, at %.2f m ahead, %.2f m left" % tuple(st["close"])
        # Skid steering slips on carpet (about 0.7 there); a jam turns almost nothing
        elif wheels > math.radians(10) and turned < args.slip * wheels:
            why = "wheels turning but the robot isn't: touching something?"
        elif now - min(st["t_imu"], st["t_odom"]) > 0.4 or now - st["t_scan"] > 0.6:
            why = "a sensor stopped"
        elif now - began > 30:
            why = "took too long"
        else:
            if now - sent > 0.05:
                t = Twist()
                t.angular.z = way * args.speed
                pub.publish(t)
                sent = now
            rclpy.spin_once(node, timeout_sec=0.01)
            continue
        break
    pub.publish(Twist())
    spin(1.2)
    keep[0] = False
    print(f"turned {math.degrees(st['yaw']):.0f} deg (wheels say {math.degrees(st['wheels']):.0f}), stopped: {why}; {len(scans)} scans")
    np.savez_compressed(args.save, imu=np.array(imu), n=len(scans), **{f"a{i}": s[2] for i, s in enumerate(scans)},
                        **{f"r{i}": s[3] for i, s in enumerate(scans)}, t=[s[0] for s in scans], p=[s[1] for s in scans])

    def publish(pose):
        pub_pose = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
        end = time.time() + 5
        while pub_pose.get_subscription_count() < 1 and time.time() < end:
            spin(0.1)
        _, x, y, th = pose
        th += st["yaw"]
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[35] = 0.01
        msg.pose.covariance = cov
        pub_pose.publish(msg)
        spin(0.5)
        print("sent to /initialpose")
    return scans, imu, st["yaw"], publish


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--publish", action="store_true")
    ap.add_argument("--replay")
    ap.add_argument("--scan-only", action="store_true", help="turn and save, match later with --replay")
    ap.add_argument("--right", action="store_true", help="turn right instead of left")
    ap.add_argument("--speed", type=float, default=0.4, help="rad/s")
    ap.add_argument("--slip", type=float, default=0.35,
                    help="stop if the robot turns less than this share of what the wheels turn")
    ap.add_argument("--save", default="find_me.npz")
    ap.add_argument("--image", default="find_me.png")
    args = ap.parse_args()
    m = Map(args.map)
    if args.replay:
        z = np.load(args.replay)
        scans = [(z["t"][i], z["p"][i], z[f"a{i}"], z[f"r{i}"]) for i in range(int(z["n"]))]
        imu, end, publish = [tuple(v) for v in z["imu"]], float(z["imu"][-1][1]), None
    else:
        scans, imu, end, publish = drive(args)
        if args.scan_only:
            return
    if abs(end) < math.radians(90):
        raise SystemExit("Turned too little to match safely")
    pose, clear = solve(m, scans, imu, args)
    print(f"now at x {pose[1]:+.2f}  y {pose[2]:+.2f}  heading {math.degrees(wrap(pose[3] + end)):+.0f} deg")
    if args.publish and clear and publish:
        publish(pose)
    sys.exit(0 if clear else 2)


if __name__ == "__main__":
    main()
