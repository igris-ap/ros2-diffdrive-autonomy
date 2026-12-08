"""End-to-end launch test: sim + EKF + SLAM + planner + controller.

Sends goals and checks, against Gazebo ground truth (not the robot's own estimate):
  * the planner publishes a plan,
  * the robot settles within tolerance of the goal,
  * the robot centre never comes within the robot radius of a real obstacle.
Also checks that a goal in seen-free space but inside a wall's inflation zone is rejected.

The test maps the room first with mapping_tour.py, as a user would. Right after launch the
SLAM map only covers ~1 m around the robot: one 360-ray scan is too sparse for a 5 cm grid
farther out, and slam_toolbox only adds scans after the robot has driven a while.

Run with: colcon test --packages-select diffbot_navigation
"""
import math
import os
import subprocess
import time
import unittest

# Isolation: a sim you have open on your desktop must not talk to the one under test.
# Set before rclpy / launch start; launch copies os.environ into every process it runs.
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['GAZEBO_MASTER_URI'] = 'http://localhost:11387'

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry, Path  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

ROBOT_RADIUS = 0.335      # rear chassis corner from base_link (URDF)
GOAL_TOLERANCE = 0.20     # controller tolerance 0.10 + cell snapping + map-vs-world offset
STARTUP_TIMEOUT = 60.0    # s, wall clock
DRIVE_TIMEOUT = 60.0      # s, wall clock (sim runs at ~1x real time)
TOUR_TIMEOUT = 200.0      # s, mapping_tour.py normally takes ~100 s

# True obstacle geometry from diffbot_description/worlds/room.world:
# (cx, cy, half_x, half_y, yaw) boxes, plus cylinder_1 at (-2, -2) r = 0.3.
BOXES = [(0, 4, 4.1, .1, 0), (0, -4, 4.1, .1, 0), (4, 0, .1, 4.1, 0), (-4, 0, .1, 4.1, 0),
         (1.5, 1.75, .1, 2.25, 0), (2, -2, .3, .3, .4), (2.5, 2, .5, .2, 0)]


def clearance(x, y):
    """Distance from a point to the nearest true obstacle surface."""
    best = math.hypot(x + 2.0, y + 2.0) - 0.3
    for cx, cy, hx, hy, yaw in BOXES:
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx, ly = c * (x - cx) - s * (y - cy), s * (x - cx) + c * (y - cy)
        best = min(best, math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0)))
    return best


@pytest.mark.launch_test
def generate_test_description():
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('diffbot_navigation'), 'launch', 'navigation.launch.py')),
        launch_arguments={'gui': 'false', 'rviz': 'false'}.items(),
    )
    return LaunchDescription([nav, launch_testing.actions.ReadyToTest()])


class TestNavigation(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('navigation_test')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        cls.plan = None
        cls.truth = None
        cls.node.create_subscription(Path, 'plan', lambda m: setattr(cls, 'plan', m), latched)
        cls.node.create_subscription(Odometry, 'ground_truth',
                                     lambda m: setattr(cls, 'truth', m), 50)
        cls.goal_pub = cls.node.create_publisher(PoseStamped, 'goal_pose', 10)
        cls.map = None
        cls.node.create_subscription(OccupancyGrid, 'map', lambda m: setattr(cls, 'map', m), latched)
        cls.costmap = None
        cls.node.create_subscription(OccupancyGrid, 'planner/costmap',
                                     lambda m: setattr(cls, 'costmap', m), latched)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def send_goal(self, x, y):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def plan_ends_at(self, x, y):
        p = type(self).plan
        if p is None or not p.poses:
            return False
        end = p.poses[-1].pose.position
        return math.hypot(end.x - x, end.y - y) < 0.1

    @staticmethod
    def cell_value(grid, x, y):
        if grid is None:
            return None
        cx = int((x - grid.info.origin.position.x) / grid.info.resolution)
        cy = int((y - grid.info.origin.position.y) / grid.info.resolution)
        if not (0 <= cx < grid.info.width and 0 <= cy < grid.info.height):
            return None
        return grid.data[cy * grid.info.width + cx]

    def goal_is_plannable(self, x, y):
        return self.cell_value(type(self).costmap, x, y) == 0

    def plan_length(self):
        pts = [(p.pose.position.x, p.pose.position.y) for p in type(self).plan.poses]
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))

    def drive_to(self, gx, gy):
        """Send a goal; return (final true error, min true clearance, plan length, straight dist)."""
        t = type(self).truth
        start_dist = math.hypot(t.pose.pose.position.x - gx, t.pose.pose.position.y - gy)
        self.assertGreater(start_dist, 1.0, 'test setup: robot already near the goal, drive '
                           'would pass without moving')
        # SLAM needs time to see the area; fail with a precise message if it never does.
        self.assertTrue(self.spin_until(lambda: self.goal_is_plannable(gx, gy), 20.0),
                        f'goal ({gx}, {gy}) never became free in /planner/costmap '
                        '(unknown space or inflation)')
        self.send_goal(gx, gy)
        self.assertTrue(self.spin_until(lambda: self.plan_ends_at(gx, gy), 10.0),
                        f'no plan to ({gx}, {gy})')
        plan_len = self.plan_length()
        min_clear = float('inf')
        still_since = None
        end = time.time() + DRIVE_TIMEOUT
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            t = type(self).truth
            x, y = t.pose.pose.position.x, t.pose.pose.position.y
            min_clear = min(min_clear, clearance(x, y))
            speed = math.hypot(t.twist.twist.linear.x, t.twist.twist.linear.y)
            if math.hypot(x - gx, y - gy) < GOAL_TOLERANCE and speed < 0.01:
                still_since = still_since or time.time()
                if time.time() - still_since > 1.0:
                    return math.hypot(x - gx, y - gy), min_clear, plan_len, start_dist
            else:
                still_since = None
        self.fail(f'robot did not settle at ({gx}, {gy}) within {DRIVE_TIMEOUT} s; '
                  f'last true position ({x:.2f}, {y:.2f})')

    # unittest runs tests in alphabetical order; the numbers fix the sequence.
    def test_1_stack_comes_up(self):
        ok = self.spin_until(lambda: type(self).truth is not None and type(self).costmap is not None,
                             STARTUP_TIMEOUT)
        self.assertTrue(ok, 'no /ground_truth or /planner/costmap: stack did not start')

    def test_2_mapping_tour(self):
        result = subprocess.run(
            ['ros2', 'run', 'diffbot_navigation', 'mapping_tour.py',
             '--ros-args', '-p', 'use_sim_time:=true'],
            capture_output=True, text=True, timeout=TOUR_TIMEOUT)  # inherits isolated env
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertIn('tour complete', result.stdout + result.stderr)
        self.spin_until(lambda: False, 4.0)  # let slam_toolbox publish the final map (2 s period)

    def test_3_rejects_goal_too_close_to_wall(self):
        # 0.2 m from the west wall: free in the map, but inside the 0.45 m inflation zone.
        gx, gy = -3.7, 0.0
        self.assertEqual(self.cell_value(type(self).map, gx, gy), 0,
                         'test setup: goal cell should be mapped as free')
        before = type(self).plan
        self.send_goal(gx, gy)
        self.spin_until(lambda: False, 3.0)
        # assertTrue, not assertIs: assertIs prints the full repr of both Path messages.
        self.assertTrue(type(self).plan is before, 'planner published a plan into the inflation zone')
        t = type(self).truth
        self.assertLess(math.hypot(t.twist.twist.linear.x, t.twist.twist.linear.y), 0.01,
                        'robot moved after an impossible goal')

    def test_4_drives_around_partition(self):
        # East of the partition: the straight line is blocked, the plan must go around its end.
        err, clear, plan_len, straight = self.drive_to(3.2, 1.2)
        self.assertGreater(plan_len, straight + 0.5, 'plan did not detour around the partition')
        self.assertLess(err, GOAL_TOLERANCE)
        self.assertGreater(clear, ROBOT_RADIUS, 'robot came within its radius of an obstacle')

    def test_5_drives_to_southwest(self):
        err, clear, _, _ = self.drive_to(-2.5, -3.0)
        self.assertLess(err, GOAL_TOLERANCE)
        self.assertGreater(clear, ROBOT_RADIUS, 'robot came within its radius of an obstacle')

    def test_6_returns_home(self):
        err, clear, _, _ = self.drive_to(0.0, 0.0)
        self.assertLess(err, GOAL_TOLERANCE)
        self.assertGreater(clear, ROBOT_RADIUS, 'robot came within its radius of an obstacle')
