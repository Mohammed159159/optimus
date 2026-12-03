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

"""Thin ROS 2 wrapper node for the Option B structured local world model."""

from nav_msgs.msg import Odometry
from optimus_interfaces.msg import EnvironmentState, LaneState, ObstacleArray
from optimus_perception.core.local_world_model import LocalWorldModel
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
import tf2_ros
from visualization_msgs.msg import MarkerArray


class WorldModelNode(Node):
    """Fuse /odometry/filtered, /perception/lane_state, and /perception/obstacles."""

    def __init__(self) -> None:
        """Initialize TF2 buffer, LocalWorldModel core, publishers, and reset service."""
        super().__init__('world_model_node')

        self.declare_parameter('num_lanes', 1)
        self.declare_parameter('lane_width', 0.40)
        self.declare_parameter('publish_rate_hz', 20.0)

        num_lanes = int(self.get_parameter('num_lanes').value)
        lane_width = float(self.get_parameter('lane_width').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)

        self._core = LocalWorldModel(num_lanes=num_lanes, lane_width=lane_width)
        self._latest_odom = None
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        env_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._env_pub = self.create_publisher(EnvironmentState, '/environment/state', env_qos)
        self._markers_pub = self.create_publisher(MarkerArray, '/environment/markers', env_qos)

        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, odom_qos
        )
        self._lane_sub = self.create_subscription(
            LaneState, '/perception/lane_state', self._lane_cb, env_qos
        )
        self._obs_sub = self.create_subscription(
            ObstacleArray, '/perception/obstacles', self._obs_cb, env_qos
        )
        self._reset_srv = self.create_service(Trigger, '/world_model/reset', self._reset_cb)
        self._timer = self.create_timer(1.0 / rate_hz, self._publish_loop)

        self.get_logger().info(
            f'world_model_node skeleton ready (num_lanes={num_lanes}, lane_width={lane_width})'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        """Update longitudinal track progress from EKF odometry."""
        self._latest_odom = msg
        p = msg.pose.pose.position
        self._core.update_odom(p.x, p.y, 0.0)

    def _lane_cb(self, msg: LaneState) -> None:
        """Update vision-anchored track frame using timestamp-matched TF."""
        # TODO(world_model): Lookup odom -> base_footprint at msg.header.stamp (never Time(0))
        # using self._tf_buffer.lookup_transform(), then call self._core.update_lane(...).
        _ = msg

    def _obs_cb(self, msg: ObstacleArray) -> None:
        """Transform base_footprint obstacles into odom and update persistent tracks."""
        # TODO(world_model): Lookup odom -> base_footprint at msg.header.stamp, convert
        # Obstacle[] to DetectedObstacle[], and call self._core.update_obstacles(...).
        _ = msg

    def _publish_loop(self) -> None:
        """Publish /environment/state and /environment/markers at fixed rate."""
        snap = self._core.snapshot
        env_msg = EnvironmentState()
        env_msg.header.stamp = self.get_clock().now().to_msg()
        env_msg.header.frame_id = 'odom'
        env_msg.track_y_offset = snap.track_y_offset
        env_msg.track_heading = snap.track_heading
        env_msg.progress_s = snap.progress_s
        env_msg.num_lanes = snap.num_lanes
        env_msg.lane_width = snap.lane_width
        env_msg.lane_confidence = snap.lane_confidence
        env_msg.left_tape_detected = snap.left_tape_detected
        env_msg.right_tape_detected = snap.right_tape_detected
        env_msg.tape_lost_frames = snap.tape_lost_frames
        env_msg.right_lane_blocked = snap.right_lane_blocked
        env_msg.left_lane_blocked = snap.left_lane_blocked
        self._env_pub.publish(env_msg)

        # TODO(world_model): Populate MarkerArray (tape LINE_STRIPs, free/blocked lane strips,
        # confirmed obstacle CUBEs + keep-out wireframes, finish line) on /environment/markers.
        self._markers_pub.publish(MarkerArray())

    def _reset_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Snapshot run-local origin and clear tracked obstacles/counters."""
        if self._latest_odom is not None:
            p = self._latest_odom.pose.pose.position
            self._core.reset(p.x, p.y, 0.0)
        else:
            self._core.reset()
        response.success = True
        response.message = 'World model reset'
        return response


def main(args=None) -> None:
    """Entry point for world_model_node."""
    rclpy.init(args=args)
    node = WorldModelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
