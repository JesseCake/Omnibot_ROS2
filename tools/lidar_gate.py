#!/usr/bin/env python3
"""Stop the lidar when the robot has been idle for a few seconds.

/lidar/wake spins it up and answers only once fresh scans and a fresh map
position have arrived. The navigation tree calls it before every goal. If the
lidar doesn't recover there is no answer, so the goal fails without driving.

While the lidar is asleep AMCL is silent, so this repeats its last map->odom
transform. Nav2 rejects goals if that goes stale.
"""
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "backup", "drive_on_heading")
WAKE_HOLD = 12.0   # s, time to start using the lidar after asking for it
FRESH_SCANS = 5


class LidarGate(Node):
    def __init__(self):
        super().__init__("lidar_gate")
        self.idle_after = self.declare_parameter("idle_seconds", 5.0).value
        self.asleep = False
        self.woken = self.last_order = time.monotonic()
        self.woken_ros = self.get_clock().now()
        self.awake_until = time.monotonic() + WAKE_HOLD
        self.scans, self.last_scan = 0, 0.0
        self.map_odom, self.position_fresh = None, False
        self.active, self.ready = {}, None
        group = ReentrantCallbackGroup()
        self.tf = TransformBroadcaster(self)
        self.starter = self.create_client(Empty, "start_motor", callback_group=group)
        self.stopper = self.create_client(Empty, "stop_motor", callback_group=group)
        self.create_service(Empty, "lidar/wake", self.on_wake, callback_group=group)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "tf", self.on_tf, 50)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(PoseWithCovarianceStamped, "initialpose", lambda m: self.wake(), 1)
        for a in ACTIONS:
            self.create_subscription(GoalStatusArray, f"{a}/_action/status",
                                     lambda m, a=a: self.on_status(a, m), qos_profile_action_status_default)
        self.create_timer(0.1, self.tick)

    def keep_awake(self, seconds):
        self.awake_until = max(self.awake_until, time.monotonic() + seconds)
        if self.asleep:
            self.get_logger().info("Waking the lidar")
            self.asleep = False
            self.scans, self.position_fresh = 0, False
            self.woken, self.woken_ros = time.monotonic(), self.get_clock().now()
            self.order(self.starter)

    def wake(self):
        self.keep_awake(WAKE_HOLD)

    def order(self, client):
        self.last_order = time.monotonic()
        if client.service_is_ready():
            client.call_async(Empty.Request())

    def is_ready(self):
        return (not self.asleep and self.scans >= FRESH_SCANS and self.position_fresh
                and time.monotonic() - self.last_scan < 0.5)

    async def on_wake(self, request, response):
        self.wake()
        if not self.is_ready():
            if self.ready is None or self.ready.done():
                self.ready = Future()
            await self.ready
        return response

    def on_status(self, action, msg):
        self.active[action] = any(s.status in (1, 2, 3) for s in msg.status_list)
        if self.active[action]:
            self.keep_awake(self.idle_after)

    def on_cmd(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.keep_awake(self.idle_after)

    def on_scan(self, msg):
        self.last_scan = time.monotonic()
        if Time.from_msg(msg.header.stamp) > self.woken_ros:
            self.scans += 1

    def on_tf(self, msg):
        for t in msg.transforms:
            # AMCL dates its transform 1 s ahead; the repeats below are not
            if (t.header.frame_id == "map" and t.child_frame_id == "odom" and not self.asleep
                    and Time.from_msg(t.header.stamp) > self.woken_ros + Duration(seconds=0.6)
                    and Time.from_msg(t.header.stamp) > self.get_clock().now() + Duration(seconds=0.4)):
                self.map_odom, self.position_fresh = t, True

    def tick(self):
        now = time.monotonic()
        if any(self.active.values()):
            self.awake_until = max(self.awake_until, now + self.idle_after)
        if self.is_ready() and self.ready is not None and not self.ready.done():
            self.get_logger().info(f"Lidar ready after {now - self.woken:.1f} s")
            self.ready.set_result(True)
        if not self.asleep and now > self.awake_until and self.is_ready():
            self.get_logger().info("Idle, stopping the lidar")
            self.asleep = True
            self.order(self.stopper)
        elif now - self.last_order > 5:
            if self.asleep and now - self.last_scan < 1:
                self.order(self.stopper)
            elif not self.asleep and now - self.last_scan > 5:
                self.order(self.starter)
        # Only while deliberately asleep or just waking, so a lidar that fails
        # during a drive still stops it.
        if self.map_odom is not None and (self.asleep or (not self.position_fresh and now - self.woken < 10)):
            self.map_odom.header.stamp = (self.get_clock().now() + Duration(seconds=0.2)).to_msg()
            self.tf.sendTransform(self.map_odom)


def main():
    rclpy.init()
    node = LidarGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
