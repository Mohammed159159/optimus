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

from cv_bridge import CvBridge
import numpy as np
from optimus_interfaces.msg import Obstacle, ObstacleArray
from optimus_perception.core.depth_roi import DepthRoiDetector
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
        # Camera mount pose relative to base_footprint (must match optimus.urdf.xacro)
        self.declare_parameter('camera_x', 0.292)
        self.declare_parameter('camera_y', 0.0325)
        self.declare_parameter('camera_z', 0.153)
        self.declare_parameter('camera_pitch_deg', 18.0)
        # Detector tuning
        self.declare_parameter('z_min_m', 0.03)
        self.declare_parameter('z_max_m', 0.60)
        self.declare_parameter('corridor_half_width_m', 0.65)
        self.declare_parameter('default_length_m', 0.30)
        self.declare_parameter('min_cells', 4)

        self._obstacle_algo = str(self.get_parameter('obstacle_algo').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_info = None
        self._bridge = CvBridge()

        if self._obstacle_algo != 'depth_roi':
            self.get_logger().warn(
                f"obstacle_algo '{self._obstacle_algo}' is not implemented yet; "
                "falling back to 'depth_roi'"
            )
            self._obstacle_algo = 'depth_roi'
        self._detector = DepthRoiDetector(
            min_range=float(self.get_parameter('min_range_m').value),
            max_range=float(self.get_parameter('max_range_m').value),
            camera_x=float(self.get_parameter('camera_x').value),
            camera_y=float(self.get_parameter('camera_y').value),
            camera_z=float(self.get_parameter('camera_z').value),
            camera_pitch_deg=float(self.get_parameter('camera_pitch_deg').value),
            z_min=float(self.get_parameter('z_min_m').value),
            z_max=float(self.get_parameter('z_max_m').value),
            corridor_half_width=float(self.get_parameter('corridor_half_width_m').value),
            default_length=float(self.get_parameter('default_length_m').value),
            min_cells=int(self.get_parameter('min_cells').value),
        )

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._obs_pub = self.create_publisher(
            ObstacleArray, '/perception/obstacles', reliable_qos
        )
        self._debug_pub = self.create_publisher(
            Image, '/perception/obstacle_debug_image', qos_profile_sensor_data
        )

        # Always use SensorDataQoS on camera depth stream
        self._info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data
        )
        self._depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self._depth_cb, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'obstacle_detector_node ready (obstacle_algo={self._obstacle_algo})'
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        """Cache camera intrinsics."""
        self._camera_info = msg

    def _depth_cb(self, msg: Image) -> None:
        """Convert depth Image to metres, run the detector, and publish ObstacleArray."""
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f'cv_bridge conversion failed: {exc}', throttle_duration_sec=2.0
            )
            return
        if msg.encoding == '16UC1':                   # e.g. RealSense: millimetres, 0 = no data
            depth = depth.astype(np.float32) / 1000.0
            depth[depth <= 0.0] = np.nan
        else:                                         # 32FC1 (Gazebo): already metres
            depth = depth.astype(np.float32)

        intrinsics = None
        if self._camera_info is not None and self._camera_info.k[0] > 0.0:
            k = self._camera_info.k
            intrinsics = {'fx': k[0], 'fy': k[4], 'cx': k[2], 'cy': k[5]}

        detections = self._detector.detect(depth, intrinsics)

        out = ObstacleArray()
        out.header.stamp = msg.header.stamp          # keep the camera stamp for TF lookups
        out.header.frame_id = self._base_frame
        for det in detections:
            ob = Obstacle()
            ob.id = 0                                # raw per-frame detection (no tracking)
            ob.x_front = float(det.x_front)
            ob.y_center = float(det.y_center)
            ob.width = float(det.width)
            ob.length = float(det.length)
            ob.height = float(det.height)
            ob.min_distance = float(det.min_distance)
            ob.confidence = float(det.confidence)
            ob.lane_id = Obstacle.LANE_UNKNOWN       # assigned later by world_model_node
            ob.confirmed = False                     # set later by world_model_node
            out.obstacles.append(ob)
        self._obs_pub.publish(out)

        if self._debug_pub.get_subscription_count() > 0:
            dbg = self._detector.draw_debug(depth, detections)
            dbg_msg = self._bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)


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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()