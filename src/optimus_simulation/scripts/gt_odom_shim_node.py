#!/usr/bin/env python3
# Copyright 2026 Optimus Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Ground-truth odometry shim for dev L3 benches (estimation stand-in).

Relays Gazebo's ``/ground_truth/odom`` onto ``/odometry/filtered`` so down-
stream nodes (planning, control) can be exercised before ``optimus_estimation``
is implemented.  Enable with ``odom_source:=ground_truth`` in ``sim_bringup``.

This is a development stand-in for ``robot_localization``. Do NOT deploy it.
"""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


class GtOdomShimNode(Node):
    """Relay /ground_truth/odom -> /odometry/filtered."""

    def __init__(self) -> None:
        super().__init__('gt_odom_shim_node')

        self.declare_parameter('input_topic', '/ground_truth/odom')
        self.declare_parameter('output_topic', '/odometry/filtered')

        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)

        reliable = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        best_effort = QoSProfile(
            depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST)

        self._pub = self.create_publisher(Odometry, out_topic, reliable)
        self.create_subscription(Odometry, in_topic, self._cb, best_effort)
        self._count = 0
        self.get_logger().warn(
            'GT ODOM SHIM (dev-only, estimation stand-in): %s -> %s'
            % (in_topic, out_topic))

    def _cb(self, msg: Odometry) -> None:
        self._pub.publish(msg)
        self._count += 1
        if self._count == 50:
            self.get_logger().info('relayed 50 ground-truth odometry messages')


def main(args=None) -> None:
    """Run gt_odom_shim_node."""
    rclpy.init(args=args)
    node = GtOdomShimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
