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

"""Thin ROS 2 wrapper node for lane perception."""

from optimus_interfaces.msg import LaneState
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


class LaneDetectorNode(Node):
    """Subscribe to RGB + CameraInfo and publish /perception/lane_state."""

    def __init__(self) -> None:
        """Declare parameters, instantiate detector backend, and wire pubs/subs."""
        super().__init__('lane_detector_node')

        self.declare_parameter('lane_algo', 'ipm_sliding_window')
        self.declare_parameter('lane_width', 0.40)
        self.declare_parameter('base_frame', 'base_footprint')

        self._lane_algo = str(self.get_parameter('lane_algo').value)
        self._lane_width = float(self.get_parameter('lane_width').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_info = None

        # TODO(perception): Instantiate concrete LaneDetectorBase from self._lane_algo
        # ('threshold_centroid' | 'ipm_sliding_window') + cv_bridge.CvBridge().

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._lane_pub = self.create_publisher(LaneState, '/perception/lane_state', reliable_qos)
        self._debug_pub = self.create_publisher(
            Image, '/perception/debug_image', qos_profile_sensor_data
        )

        # Always use SensorDataQoS on camera topics (compatible with both sim and real drivers)
        self._info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data
        )
        self._image_sub = self.create_subscription(
            Image, '/camera/image_raw', self._image_cb, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'lane_detector_node skeleton ready (lane_algo={self._lane_algo})'
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        """Cache camera intrinsics."""
        self._camera_info = msg

    def _image_cb(self, msg: Image) -> None:
        """Convert Image -> OpenCV, run LaneDetectorBase, and publish LaneState."""
        # TODO(perception): Convert msg with cv_bridge, run detector.detect(), populate LaneState
        # and publish annotated /perception/debug_image.
        out = LaneState()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._base_frame
        out.lane_width = self._lane_width
        out.confidence = 0.0
        self._lane_pub.publish(out)


def main(args=None) -> None:
    """Entry point for lane_detector_node."""
    rclpy.init(args=args)
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
