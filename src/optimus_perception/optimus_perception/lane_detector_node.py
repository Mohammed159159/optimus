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

from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from optimus_interfaces.msg import LaneState
from optimus_perception.core.threshold_centroid import ThresholdCentroidDetector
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
        # Camera mount pose relative to base_footprint (must match optimus.urdf.xacro)
        self.declare_parameter('camera_x', 0.292)
        self.declare_parameter('camera_y', 0.0325)
        self.declare_parameter('camera_z', 0.153)
        self.declare_parameter('camera_pitch_deg', 18.0)
        # Detector tuning
        self.declare_parameter('roi_top_frac', 0.45)
        self.declare_parameter('roi_bottom_frac', 0.85)
        self.declare_parameter('dark_threshold', 100)
        self.declare_parameter('min_lane_points', 10)

        self._lane_algo = str(self.get_parameter('lane_algo').value)
        self._lane_width = float(self.get_parameter('lane_width').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_info = None
        self._bridge = CvBridge()

        if self._lane_algo != 'threshold_centroid':
            self.get_logger().warn(
                f"lane_algo '{self._lane_algo}' is not implemented yet; "
                "falling back to 'threshold_centroid'"
            )
            self._lane_algo = 'threshold_centroid'
        self._detector = ThresholdCentroidDetector(
            lane_width=self._lane_width,
            camera_x=float(self.get_parameter('camera_x').value),
            camera_y=float(self.get_parameter('camera_y').value),
            camera_z=float(self.get_parameter('camera_z').value),
            camera_pitch_deg=float(self.get_parameter('camera_pitch_deg').value),
            roi_top_frac=float(self.get_parameter('roi_top_frac').value),
            roi_bottom_frac=float(self.get_parameter('roi_bottom_frac').value),
            dark_threshold=int(self.get_parameter('dark_threshold').value),
            min_points=int(self.get_parameter('min_lane_points').value),
        )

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
            f'lane_detector_node ready (lane_algo={self._lane_algo})'
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        """Cache camera intrinsics."""
        self._camera_info = msg

    def _image_cb(self, msg: Image) -> None:
        """Convert Image -> OpenCV, run LaneDetectorBase, and publish LaneState."""
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f'cv_bridge conversion failed: {exc}', throttle_duration_sec=2.0
            )
            return

        intrinsics = None
        if self._camera_info is not None and self._camera_info.k[0] > 0.0:
            k = self._camera_info.k
            intrinsics = {'fx': k[0], 'fy': k[4], 'cx': k[2], 'cy': k[5]}

        result, debug = self._detector.detect(bgr, intrinsics)

        out = LaneState()
        out.header.stamp = msg.header.stamp          # keep the camera stamp for TF lookups
        out.header.frame_id = self._base_frame
        out.lateral_error = float(result.lateral_error)
        out.heading_error = float(result.heading_error)
        out.lane_width = float(result.lane_width)
        out.confidence = float(result.confidence)
        out.left_detected = bool(result.left_detected)
        out.right_detected = bool(result.right_detected)
        out.tape_offsets_y = [float(y) for y in result.tape_offsets_y]
        out.centerline = [Point(x=float(x), y=float(y), z=0.0) for x, y in result.centerline]
        out.tape_points = [Point(x=float(x), y=float(y), z=0.0)
                           for tape in result.tape_points for x, y in tape]
        out.tape_sizes = [len(tape) for tape in result.tape_points]
        self._lane_pub.publish(out)

        if debug is not None and self._debug_pub.get_subscription_count() > 0:
            dbg_msg = self._bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)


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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()