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

"""Thin ROS 2 wrapper node for depth-based obstacle perception."""

from optimus_interfaces.msg import ObstacleArray
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


class ObstacleDetectorNode(Node):
    """Subscribe to depth Image + CameraInfo and publish /perception/obstacles."""

    def __init__(self) -> None:
        """Declare parameters, instantiate detector backend, and wire pubs/subs."""
        super().__init__('obstacle_detector_node')

        self.declare_parameter('obstacle_algo', 'depth_roi')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('min_range_m', 0.25)
        self.declare_parameter('max_range_m', 4.00)

        self._obstacle_algo = str(self.get_parameter('obstacle_algo').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_info = None

        # TODO(perception): Instantiate concrete ObstacleDetectorBase from self._obstacle_algo
        # ('depth_roi' | 'virtual_scan').

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._obs_pub = self.create_publisher(
            ObstacleArray, '/perception/obstacles', reliable_qos
        )

        # Always use SensorDataQoS on camera depth stream
        self._info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data
        )
        self._depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self._depth_cb, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'obstacle_detector_node skeleton ready (obstacle_algo={self._obstacle_algo})'
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        """Cache camera intrinsics."""
        self._camera_info = msg

    def _depth_cb(self, msg: Image) -> None:
        """Convert 32FC1 depth Image, run ObstacleDetectorBase, and publish ObstacleArray."""
        # TODO(perception): Convert 32FC1 depth via cv_bridge, filter NaN/Inf, run detector,
        # and convert DetectedObstacle items to optimus_interfaces/Obstacle messages.
        out = ObstacleArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._base_frame
        self._obs_pub.publish(out)


def main(args=None) -> None:
    """Entry point for obstacle_detector_node."""
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
