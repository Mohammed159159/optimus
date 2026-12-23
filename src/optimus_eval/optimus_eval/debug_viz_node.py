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

"""Live subsystem debug metrics & RViz2 MarkerArray visualizer node."""

from collections import deque
import math
from typing import Deque, List, Optional, Tuple

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from optimus_eval.metrics import (
    compute_estimation_error,
    compute_gt_lane_error,
    compute_tracking_error,
    evaluate_trajectory_horizon,
    TASK2_GT_OBSTACLES,
    TrajPoint,
    wrap_to_pi,
)
from optimus_interfaces.msg import LaneState, LocalTrajectory
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    qos_profile_sensor_data,
    ReliabilityPolicy,
)
from std_msgs.msg import ColorRGBA, Float64
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw [rad] from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _rgba(r: float, g: float, b: float, a: float) -> ColorRGBA:
    return ColorRGBA(r=r, g=g, b=b, a=a)


def _pt(x: float, y: float, z: float = 0.0) -> Point:
    return Point(x=x, y=y, z=z)


class DebugVizNode(Node):
    """Publish live Control/Planning/Perception error metrics and /eval/debug_markers."""

    def __init__(self) -> None:
        """Declare parameters, subscriptions, publishers, reset service, and timer."""
        super().__init__('debug_viz_node')

        self.declare_parameter('task', 2)
        self.declare_parameter('robot_width', 0.306)
        self.declare_parameter('safety_margin', 0.02)
        self.declare_parameter('lane_width', 0.40)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('max_trail_points', 1000)

        self._task = int(self.get_parameter('task').value)
        self._robot_width = float(self.get_parameter('robot_width').value)
        self._safety_margin = float(self.get_parameter('safety_margin').value)
        self._lane_width = float(self.get_parameter('lane_width').value)
        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        max_trail = max(10, int(self.get_parameter('max_trail_points').value))

        self._gt_pose: Optional[Tuple[float, float, float]] = None
        self._est_pose: Optional[Tuple[float, float, float]] = None
        self._traj_points: List[TrajPoint] = []
        self._lane_state: Optional[LaneState] = None
        self._trail: Deque[Point] = deque(maxlen=max_trail)
        self._est_trail: Deque[Point] = deque(maxlen=max_trail)

        reliable_5 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        reliable_10 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._ey_pub = self.create_publisher(Float64, '/eval/tracking_error_y', reliable_5)
        self._epsi_pub = self.create_publisher(Float64, '/eval/tracking_error_psi', reliable_5)
        self._kappa_pub = self.create_publisher(
            Float64, '/eval/planning_peak_curvature', reliable_5
        )
        self._margin_pub = self.create_publisher(
            Float64, '/eval/planning_min_corridor_margin', reliable_5
        )
        self._lane_ey_pub = self.create_publisher(
            Float64, '/eval/perception_lane_err_y', reliable_5
        )
        self._lane_epsi_pub = self.create_publisher(
            Float64, '/eval/perception_lane_err_psi', reliable_5
        )
        self._est_xy_pub = self.create_publisher(Float64, '/eval/estimation_err_xy', reliable_5)
        self._est_yaw_pub = self.create_publisher(Float64, '/eval/estimation_err_yaw', reliable_5)
        self._markers_pub = self.create_publisher(MarkerArray, '/eval/debug_markers', reliable_5)

        self.create_subscription(
            Odometry, '/ground_truth/odom', self._odom_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, '/odometry/filtered', self._est_odom_cb, reliable_10
        )
        self.create_subscription(
            LocalTrajectory, '/planning/trajectory', self._traj_cb, reliable_5
        )
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, reliable_5)
        self.create_service(Trigger, '/eval/debug_reset', self._reset_cb)
        self.create_timer(1.0 / rate_hz, self._tick_cb)

        self.get_logger().info(f'debug_viz_node ready (task={self._task}, rate={rate_hz:.1f}Hz)')

    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = _yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self._gt_pose = (float(pos.x), float(pos.y), yaw)
        if not self._trail or math.hypot(
            pos.x - self._trail[-1].x, pos.y - self._trail[-1].y
        ) >= 0.03:
            self._trail.append(_pt(float(pos.x), float(pos.y), 0.02))

    def _est_odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = _yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self._est_pose = (float(pos.x), float(pos.y), yaw)
        if not self._est_trail or math.hypot(
            pos.x - self._est_trail[-1].x, pos.y - self._est_trail[-1].y
        ) >= 0.03:
            self._est_trail.append(_pt(float(pos.x), float(pos.y), 0.025))

    def _traj_cb(self, msg: LocalTrajectory) -> None:
        self._traj_points = [
            TrajPoint(
                x=float(p.x),
                y=float(p.y),
                theta=float(p.theta),
                v=float(p.v),
                omega=float(p.omega),
                curvature=float(p.curvature),
                left_bound=float(p.left_bound),
                right_bound=float(p.right_bound),
                t_from_start=float(p.t_from_start),
            )
            for p in msg.points
        ]

    def _lane_cb(self, msg: LaneState) -> None:
        self._lane_state = msg

    def _reset_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._gt_pose = None
        self._est_pose = None
        self._traj_points = []
        self._lane_state = None
        self._trail.clear()
        self._est_trail.clear()
        res.success = True
        res.message = 'Debug visualizer state cleared'
        return res

    def _tick_cb(self) -> None:
        now = self.get_clock().now().to_msg()
        markers: List[Marker] = []

        # 1. Control tracking error & arrow
        err_sample = None
        if self._gt_pose is not None and self._traj_points:
            err_sample = compute_tracking_error(
                self._gt_pose[0], self._gt_pose[1], self._gt_pose[2], self._traj_points
            )
            if err_sample is not None:
                self._ey_pub.publish(Float64(data=err_sample.e_y))
                self._epsi_pub.publish(Float64(data=err_sample.e_psi))

        arrow = Marker()
        arrow.header.stamp = now
        arrow.header.frame_id = 'odom'
        arrow.ns = 'tracking_error'
        arrow.id = 0
        arrow.type = Marker.ARROW
        if err_sample is not None and self._gt_pose is not None:
            arrow.action = Marker.ADD
            arrow.points = [
                _pt(self._gt_pose[0], self._gt_pose[1], 0.08),
                _pt(err_sample.nearest_x, err_sample.nearest_y, 0.08),
            ]
            arrow.scale.x = 0.015
            arrow.scale.y = 0.035
            arrow.scale.z = 0.04
            abs_ey = abs(err_sample.e_y)
            if abs_ey < 0.03:
                arrow.color = _rgba(0.1, 0.9, 0.2, 0.95)
            elif abs_ey < 0.06:
                arrow.color = _rgba(0.95, 0.8, 0.1, 0.95)
            else:
                arrow.color = _rgba(0.95, 0.15, 0.15, 0.95)
        else:
            arrow.action = Marker.DELETE
        markers.append(arrow)

        # 2. Planning horizon metrics & corridor boundary strips
        horizon = evaluate_trajectory_horizon(
            self._traj_points, robot_width=self._robot_width, safety_margin=self._safety_margin
        )
        if horizon.num_points > 0:
            self._kappa_pub.publish(Float64(data=horizon.peak_abs_curvature))
            self._margin_pub.publish(Float64(data=horizon.min_corridor_margin_m))

        for side_id, sign, field_name in ((0, 1.0, 'left_bound'), (1, -1.0, 'right_bound')):
            strip = Marker()
            strip.header.stamp = now
            strip.header.frame_id = 'odom'
            strip.ns = 'corridor_bounds'
            strip.id = side_id
            strip.type = Marker.LINE_STRIP
            if len(self._traj_points) >= 2:
                strip.action = Marker.ADD
                strip.scale.x = 0.02
                strip.color = _rgba(0.15, 0.75, 0.95, 0.85)
                strip.points = [
                    _pt(
                        p.x - sign * math.sin(p.theta) * getattr(p, field_name),
                        p.y + sign * math.cos(p.theta) * getattr(p, field_name),
                        0.03,
                    )
                    for p in self._traj_points
                ]
            else:
                strip.action = Marker.DELETE
            markers.append(strip)

        # 3. Perception lane error
        if self._gt_pose is not None and self._lane_state is not None:
            gt_lat, gt_head, _ = compute_gt_lane_error(
                self._gt_pose[0],
                self._gt_pose[1],
                self._gt_pose[2],
                task=self._task,
                lane_width=self._lane_width,
            )
            self._lane_ey_pub.publish(Float64(data=float(self._lane_state.lateral_error) - gt_lat))
            self._lane_epsi_pub.publish(
                Float64(data=wrap_to_pi(float(self._lane_state.heading_error) - gt_head))
            )

        # 4. GT trail
        trail_m = Marker()
        trail_m.header.stamp = now
        trail_m.header.frame_id = 'odom'
        trail_m.ns = 'gt_trail'
        trail_m.id = 0
        trail_m.type = Marker.LINE_STRIP
        if len(self._trail) >= 2:
            trail_m.action = Marker.ADD
            trail_m.scale.x = 0.025
            trail_m.color = _rgba(1.0, 0.65, 0.0, 0.85)
            trail_m.points = list(self._trail)
        else:
            trail_m.action = Marker.DELETE
        markers.append(trail_m)

        # 4b. Estimation error & filtered odometry trail
        est_err = None
        if self._gt_pose is not None and self._est_pose is not None:
            est_err = compute_estimation_error(
                self._est_pose[0],
                self._est_pose[1],
                self._est_pose[2],
                self._gt_pose[0],
                self._gt_pose[1],
                self._gt_pose[2],
            )
            self._est_xy_pub.publish(Float64(data=est_err.err_xy))
            self._est_yaw_pub.publish(Float64(data=est_err.err_yaw))

        est_arrow = Marker()
        est_arrow.header.stamp = now
        est_arrow.header.frame_id = 'odom'
        est_arrow.ns = 'estimation_error'
        est_arrow.id = 0
        est_arrow.type = Marker.ARROW
        if est_err is not None and self._gt_pose is not None and self._est_pose is not None:
            est_arrow.action = Marker.ADD
            est_arrow.points = [
                _pt(self._gt_pose[0], self._gt_pose[1], 0.10),
                _pt(self._est_pose[0], self._est_pose[1], 0.10),
            ]
            est_arrow.scale.x = 0.015
            est_arrow.scale.y = 0.035
            est_arrow.scale.z = 0.04
            est_arrow.color = _rgba(0.2, 0.85, 1.0, 0.95)
        else:
            est_arrow.action = Marker.DELETE
        markers.append(est_arrow)

        est_trail_m = Marker()
        est_trail_m.header.stamp = now
        est_trail_m.header.frame_id = 'odom'
        est_trail_m.ns = 'est_trail'
        est_trail_m.id = 0
        est_trail_m.type = Marker.LINE_STRIP
        if len(self._est_trail) >= 2:
            est_trail_m.action = Marker.ADD
            est_trail_m.scale.x = 0.025
            est_trail_m.color = _rgba(0.1, 0.6, 1.0, 0.85)
            est_trail_m.points = list(self._est_trail)
        else:
            est_trail_m.action = Marker.DELETE
        markers.append(est_trail_m)

        # 5. Task 2 GT obstacle boxes
        for idx, obs in enumerate(TASK2_GT_OBSTACLES):
            cube = Marker()
            cube.header.stamp = now
            cube.header.frame_id = 'odom'
            cube.ns = 'gt_obstacles'
            cube.id = idx
            cube.type = Marker.CUBE
            if self._task == 2:
                cube.action = Marker.ADD
                cube.pose.position.x = obs.x_front + 0.5 * obs.length
                cube.pose.position.y = obs.y_center
                cube.pose.position.z = 0.15
                cube.pose.orientation.w = 1.0
                cube.scale.x = obs.length
                cube.scale.y = obs.width
                cube.scale.z = 0.30
                cube.color = _rgba(0.95, 0.25, 0.25, 0.40)
            else:
                cube.action = Marker.DELETE
            markers.append(cube)

        self._markers_pub.publish(MarkerArray(markers=markers))


def main(args=None) -> None:
    """Run debug_viz_node."""
    rclpy.init(args=args)
    node = DebugVizNode()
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
