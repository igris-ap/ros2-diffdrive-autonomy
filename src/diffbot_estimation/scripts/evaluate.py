#!/usr/bin/env python3
"""Drive a figure-8 and compare raw wheel odometry vs the EKF against ground truth.

Run with the sim already up:
    ros2 run diffbot_estimation evaluate.py --ros-args -p use_sim_time:=true -p laps:=2

Writes a plot (default ./ekf_eval.png) and prints error metrics.
"""
import math

import matplotlib
matplotlib.use('Agg')  # write a file; no display needed
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Evaluator(Node):
    def __init__(self):
        super().__init__('ekf_evaluator')
        self.speed = self.declare_parameter('speed', 0.4).value      # m/s
        self.radius = self.declare_parameter('radius', 1.0).value    # m, each loop of the 8
        self.laps = self.declare_parameter('laps', 2).value
        self.out = self.declare_parameter('output', 'ekf_eval.png').value

        # name -> list of (t, x, y, yaw)
        self.data = {'ground_truth': [], 'odom': [], 'ekf': []}
        for topic, key in [('ground_truth', 'ground_truth'), ('odom', 'odom'),
                           ('ekf/odom', 'ekf')]:
            self.create_subscription(Odometry, topic, lambda m, k=key: self.record(k, m), 50)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.start_time = None
        self.done = False
        self.create_timer(0.05, self.drive)

    def record(self, key, msg):
        t = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        p = msg.pose.pose
        self.data[key].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

    def drive(self):
        if self.done:
            return
        if not all(self.data.values()):
            self.get_logger().info('waiting for /ground_truth, /odom, /ekf/odom ...',
                                   throttle_duration_sec=2.0)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info(f'driving {self.laps} figure-8 lap(s)')
        w = self.speed / self.radius
        loop_time = 2.0 * math.pi / w
        elapsed = now - self.start_time
        cmd = Twist()
        if elapsed < 2 * loop_time * self.laps:
            cmd.linear.x = self.speed
            # CCW loop then CW loop = one figure-8 through the start point.
            cmd.angular.z = w if int(elapsed // loop_time) % 2 == 0 else -w
        else:
            self.done = True
        self.cmd_pub.publish(cmd)


def to_start_frame(gt):
    """Express world-frame ground truth relative to the robot's starting pose (= odom frame)."""
    t, x, y, th = gt.T
    c, s = math.cos(th[0]), math.sin(th[0])
    dx, dy = x - x[0], y - y[0]
    return np.column_stack([t, c * dx + s * dy, -s * dx + c * dy, th - th[0]])


def errors(est, gt):
    """Position and yaw error of an estimate vs ground truth interpolated at its timestamps."""
    t = est[:, 0]
    mask = (t >= gt[0, 0]) & (t <= gt[-1, 0])
    est, t = est[mask], t[mask]
    gx = np.interp(t, gt[:, 0], gt[:, 1])
    gy = np.interp(t, gt[:, 0], gt[:, 2])
    gth = np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))
    pos_err = np.hypot(est[:, 1] - gx, est[:, 2] - gy)
    yaw_err = np.angle(np.exp(1j * (est[:, 3] - gth)))  # wrapped to [-pi, pi]
    return t, pos_err, yaw_err


def main():
    rclpy.init()
    node = Evaluator()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        # One more second of data with the robot stopped.
        end = node.get_clock().now().nanoseconds * 1e-9 + 1.0
        while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    t0 = node.start_time
    if t0 is None:
        print('No run recorded.')
        return
    # Keep only the driven run, from the moment driving started.
    arr = {k: np.array([r for r in v if r[0] >= t0]) for k, v in node.data.items()}
    gt = to_start_frame(arr['ground_truth'])

    print(f"\n{'estimate':<10}{'pos RMSE [m]':>14}{'final pos err [m]':>20}{'final yaw err [deg]':>22}")
    results = {}
    for key, label in [('odom', 'wheel odom'), ('ekf', 'EKF')]:
        t, pe, ye = errors(arr[key], gt)
        results[key] = (t, pe, ye)
        print(f'{label:<10}{np.sqrt(np.mean(pe ** 2)):>14.3f}{pe[-1]:>20.3f}'
              f'{math.degrees(ye[-1]):>22.2f}')

    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(16, 5))
    ax1.plot(gt[:, 1], gt[:, 2], 'k-', lw=2, label='ground truth')
    ax1.plot(arr['odom'][:, 1], arr['odom'][:, 2], 'r--', label='wheel odom')
    ax1.plot(arr['ekf'][:, 1], arr['ekf'][:, 2], 'b-', label='EKF (wheels + gyro)')
    ax1.set_aspect('equal')
    ax1.set_title('Trajectory (odom frame)')
    ax1.set_xlabel('x [m]')
    ax1.set_ylabel('y [m]')
    ax1.legend()
    for key, style, label in [('odom', 'r--', 'wheel odom'), ('ekf', 'b-', 'EKF')]:
        t, pe, ye = results[key]
        ax2.plot(t - t0, pe, style, label=label)
        ax3.plot(t - t0, np.degrees(ye), style, label=label)
    ax2.set_title('Position error')
    ax2.set_xlabel('time [s]')
    ax2.set_ylabel('[m]')
    ax2.legend()
    ax3.set_title('Yaw error')
    ax3.set_xlabel('time [s]')
    ax3.set_ylabel('[deg]')
    ax3.legend()
    fig.tight_layout()
    fig.savefig(node.out, dpi=120)
    print(f'\nplot saved to {node.out}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
