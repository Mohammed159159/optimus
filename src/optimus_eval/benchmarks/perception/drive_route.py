"""Drive the Task-2 route with REAL motion (cmd_vel), not teleports.

Why: the world model uses /odometry/filtered from the EKF (wheels + IMU).  A teleport is
invisible to the EKF, so the world model can only be tested while the robot really drives.

This script is a TEST HARNESS standing in for the planner + controller (not built yet):
it steers along a fixed route using Gazebo's true pose (/ground_truth/odom), publishes on
/cmd_vel_teleop and keeps the e-stop released, so T2 is not needed.

Route (world frame): right lane -> switch left before the box (x 2.0..3.5) -> left lane ->
switch right before the bag (x 6.0..7.5) -> right lane to the end (x = 10.4).
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

SPEED = 0.30          # m/s
LOOKAHEAD = 0.45      # pure-pursuit lookahead [m]
X_END = 10.4          # stop here (tape ends at x = 10)


def route_y(x):
    """Smooth lane-change route: 0 = right lane centre, +0.40 = left lane centre."""
    def blend(a, b):
        if x <= a:
            return 0.0
        if x >= b:
            return 1.0
        return 0.5 - 0.5 * math.cos(math.pi * (x - a) / (b - a))
    return 0.40 * blend(2.0, 3.5) - 0.40 * blend(6.0, 7.5)


class RouteDriver(Node):
    """Pure-pursuit follower of route_y(x) on the ground-truth pose."""

    def __init__(self, name='drive_route'):
        super().__init__(name)
        self.gt = None                       # (x, y, yaw) true pose
        self.done = False
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop_active', 10)
        self.create_timer(0.05, self._control)

    def _gt_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.gt = (p.x, p.y, yaw)

    def _control(self):
        self.estop_pub.publish(Bool(data=False))
        cmd = Twist()
        if self.gt is not None and not self.done:
            x, y, yaw = self.gt
            if x >= X_END:
                self.done = True
            else:
                tx = x + LOOKAHEAD
                ty = route_y(tx)
                dx, dy = tx - x, ty - y
                # target in the robot frame -> pure-pursuit curvature
                lx = math.cos(yaw) * dx + math.sin(yaw) * dy
                ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
                curv = 2.0 * ly / (lx * lx + ly * ly)
                cmd.linear.x = SPEED
                cmd.angular.z = max(-1.5, min(1.5, SPEED * curv))
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = RouteDriver()
    last_print = -1.0
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.gt and node.gt[0] - last_print >= 0.5:
                last_print = node.gt[0]
                print(f'x={node.gt[0]:5.2f}  y={node.gt[1]:+.3f}  '
                      f'yaw={math.degrees(node.gt[2]):+5.1f} deg')
                sys.stdout.flush()
        for _ in range(10):                       # make sure the robot is stopped
            node.cmd_pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
