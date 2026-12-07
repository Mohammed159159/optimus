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

"""
Gazebo-only mock trajectory publisher for Control L3 testing (dev_mode:=control_only).

Publishes a static /planning/trajectory (and /mission/status) in odom and exposes
/mission/start, /mission/stop, and /mission/reset so Control can tune tracking and
speed presets end-to-end without Planning or Perception.
"""

import math
from typing import List

from optimus_interfaces.msg import LocalTrajectory, MissionStatus, TrajectoryPoint
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def _quintic_s(s: float) -> float:
    """Evaluate unitless quintic smoothstep 10*s^3 - 15*s^4 + 6*s^5 on [0, 1]."""
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


def _quintic_ds(s: float) -> float:
    """First derivative of _quintic_s."""
    return 30.0 * s * s * (1.0 - 2.0 * s + s * s)


def _quintic_dds(s: float) -> float:
    """Second derivative of _quintic_s."""
    return 60.0 * s * (1.0 - 3.0 * s + 2.0 * s * s)


def _build_task1_points(target_speed: float, ds: float = 0.10) -> List[TrajectoryPoint]:
    """Generate a straight 10.5 m right-lane centerline along y=0 in odom."""
    points: List[TrajectoryPoint] = []
    n_steps = int(round(10.5 / ds)) + 1
    for i in range(n_steps):
        x = i * ds
        pt = TrajectoryPoint()
        pt.x = x
        pt.y = 0.0
        pt.theta = 0.0
        pt.v = target_speed
        pt.omega = 0.0
        pt.curvature = 0.0
        pt.left_bound = 0.20
        pt.right_bound = 0.20
        pt.t_from_start = x / max(target_speed, 0.05)
        points.append(pt)
    return points


def _build_task2_points(target_speed: float, ds: float = 0.10) -> List[TrajectoryPoint]:
    """Generate a smooth 10.5 m Task 2 double S-curve trajectory in odom."""
    points: List[TrajectoryPoint] = []
    n_steps = int(round(10.5 / ds)) + 1
    lane_w = 0.40
    t_accum = 0.0
    prev_x = 0.0
    prev_y = 0.0

    for i in range(n_steps):
        x = i * ds
        if 2.0 <= x <= 3.6:
            length = 1.6
            s = (x - 2.0) / length
            y = lane_w * _quintic_s(s)
            dy = (lane_w / length) * _quintic_ds(s)
            ddy = (lane_w / (length * length)) * _quintic_dds(s)
        elif 3.6 < x < 6.0:
            y, dy, ddy = lane_w, 0.0, 0.0
        elif 6.0 <= x <= 7.6:
            length = 1.6
            s = (x - 6.0) / length
            y = lane_w * (1.0 - _quintic_s(s))
            dy = -(lane_w / length) * _quintic_ds(s)
            ddy = -(lane_w / (length * length)) * _quintic_dds(s)
        else:
            y, dy, ddy = 0.0, 0.0, 0.0

        theta = math.atan2(dy, 1.0)
        denom = (1.0 + dy * dy) ** 1.5
        curvature = ddy / max(denom, 1e-6)
        if i > 0:
            step_len = math.hypot(x - prev_x, y - prev_y)
            t_accum += step_len / max(target_speed, 0.05)
        prev_x, prev_y = x, y

        pt = TrajectoryPoint()
        pt.x = x
        pt.y = y
        pt.theta = theta
        pt.v = target_speed
        pt.omega = target_speed * curvature
        pt.curvature = curvature
        pt.left_bound = 0.60 - y
        pt.right_bound = y + 0.20
        pt.t_from_start = t_accum
        points.append(pt)
    return points


class MockTrajectoryNode(Node):
    """Temporary dev mock publishing LocalTrajectory & MissionStatus for Control."""

    def __init__(self) -> None:
        """Initialize parameters, mock trajectories, services, and 20 Hz timer."""
        super().__init__('mock_trajectory_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('target_speed', 0.6)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('release_estop', True)

        self._task = int(self.get_parameter('task').value)
        self._target_speed = float(self.get_parameter('target_speed').value)
        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self._release_estop = bool(self.get_parameter('release_estop').value)

        self._running = False
        self._state = MissionStatus.STATE_READY
        self._start_time_ns: int | None = None
        self._points = (
            _build_task2_points(self._target_speed)
            if self._task == 2
            else _build_task1_points(self._target_speed)
        )

        traj_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        estop_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._traj_pub = self.create_publisher(
            LocalTrajectory, '/planning/trajectory', traj_qos
        )
        self._status_pub = self.create_publisher(MissionStatus, '/mission/status', status_qos)
        self._estop_pub = self.create_publisher(Bool, '/safety/estop_active', estop_qos)

        self.create_service(Trigger, '/mission/start', self._start_cb)
        self.create_service(Trigger, '/mission/stop', self._stop_cb)
        self.create_service(Trigger, '/mission/reset', self._reset_cb)

        self.create_timer(1.0 / rate_hz, self._tick_cb)
        self.get_logger().info(
            f'mock_trajectory_node armed in READY (task={self._task}, '
            f'v={self._target_speed:.2f} m/s) — dev_mode:=control_only'
        )

    def _start_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._running = True
        self._state = MissionStatus.STATE_FOLLOW_RIGHT
        self._start_time_ns = self.get_clock().now().nanoseconds
        res.success = True
        res.message = 'Mock trajectory started'
        self.get_logger().info('Mock mission started.')
        return res

    def _stop_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._running = False
        self._state = MissionStatus.STATE_STOPPED
        res.success = True
        res.message = 'Mock trajectory stopped'
        self.get_logger().info('Mock mission stopped.')
        return res

    def _reset_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._running = False
        self._state = MissionStatus.STATE_READY
        self._start_time_ns = None
        res.success = True
        res.message = 'Mock trajectory reset to READY'
        self.get_logger().info('Mock mission reset to READY.')
        return res

    def _tick_cb(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        traj = LocalTrajectory()
        traj.header.stamp = now_msg
        traj.header.frame_id = 'odom'
        if self._running:
            traj.mode = LocalTrajectory.MODE_LANE_KEEP
            traj.target_speed = self._target_speed
            traj.points = self._points
        else:
            traj.mode = LocalTrajectory.MODE_STOP
            traj.target_speed = 0.0
            traj.points = []
        self._traj_pub.publish(traj)
        if self._release_estop:
            self._estop_pub.publish(Bool(data=False))

        status = MissionStatus()
        status.header.stamp = now_msg
        status.header.frame_id = 'odom'
        status.state = self._state
        status.task_mode = MissionStatus.TASK_2 if self._task == 2 else MissionStatus.TASK_1
        if self._running and self._start_time_ns is not None:
            status.elapsed_time_s = max(
                0.0, (self.get_clock().now().nanoseconds - self._start_time_ns) * 1e-9
            )
        else:
            status.elapsed_time_s = 0.0
        status.progress_s = 0.0
        status.ready_for_start = self._state == MissionStatus.STATE_READY
        status.status_message = f'mock_trajectory_node (task={self._task})'
        self._status_pub.publish(status)


def main(args=None) -> None:
    """Run mock_trajectory_node."""
    rclpy.init(args=args)
    node = MockTrajectoryNode()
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
