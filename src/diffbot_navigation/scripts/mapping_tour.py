#!/usr/bin/env python3
"""Drive a fixed waypoint tour of the room so the map is the same every run.

    ros2 run diffbot_navigation mapping_tour.py --ros-args -p use_sim_time:=true

A simple go-to-point controller on /ekf/odom: turn in place toward the waypoint, then
drive while steering. This is test tooling for mapping, not the Phase 5 controller.
Waypoints are in the odom frame, which equals the world frame because the robot spawns
at the origin facing +x.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

# Route through room.world, keeping >= 0.5 m from every obstacle:
# north-west corner, back past the start, through the gap south of the partition
# (x = 1.5, y in [-0.5, 4]) into the east side, and back to the start to close the loop.
WAYPOINTS = [
    (-2.5, 2.5),
    (-2.5, -0.8),
    (0.0, -1.2),
    (1.5, -1.3),
    (3.0, -1.0),
    (3.2, 1.2),
    (3.0, -1.0),
    (1.5, -1.3),
    (0.0, -1.0),
    (0.0, 0.0),
]

GOAL_TOL = 0.15        # m
TURN_IN_PLACE = 0.4    # rad: heading error above which we stop and rotate
MAX_V = 0.3            # m/s
MAX_W = 0.8            # rad/s
K_W = 1.5              # steering gain


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MappingTour(Node):
    def __init__(self):
        super().__init__('mapping_tour')
        self.pose = None
        self.idx = 0
        self.done = False
        self.create_subscription(Odometry, 'ekf/odom', self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_timer(0.05, self.step)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def step(self):
        if self.done or self.pose is None:
            return
        x, y, th = self.pose
        gx, gy = WAYPOINTS[self.idx]
        dist = math.hypot(gx - x, gy - y)
        cmd = Twist()
        if dist < GOAL_TOL:
            self.get_logger().info(f'reached waypoint {self.idx + 1}/{len(WAYPOINTS)} ({gx}, {gy})')
            self.idx += 1
            if self.idx == len(WAYPOINTS):
                self.done = True
            self.cmd_pub.publish(cmd)  # stop briefly between waypoints
            return
        err = wrap(math.atan2(gy - y, gx - x) - th)
        cmd.angular.z = max(-MAX_W, min(MAX_W, K_W * err))
        if abs(err) < TURN_IN_PLACE:
            cmd.linear.x = min(MAX_V, 0.8 * dist)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = MappingTour()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.cmd_pub.publish(Twist())
        node.get_logger().info('tour complete')
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
