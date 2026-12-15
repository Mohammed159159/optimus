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
Dev-only observer/verifier for the Estimation L3 bench.

Compares ``/odometry/filtered`` against ``/ground_truth/odom`` during a
scripted run, verifies ``odom -> base_footprint`` TF and non-zero covariances,
stops the robot near ``x = 9.5 m``, tests ``/set_pose`` reset to ``(0, 0, 0)``,
and emits a single machine-greppable verdict line::

    L3 ESTIMATION VERDICT: PASS estimator=ekf_rl task=2 samples=...

``scripts/run_l3_estimation.sh --verify`` watches for that line.
"""

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import SetPose
from std_srvs.srv import Trigger
import tf2_ros


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class L3EstimationVerifierNode(Node):
    """Compare /odometry/filtered against /ground_truth/odom and verify /set_pose."""

    def __init__(self) -> None:
        super().__init__('l3_estimation_verifier_node')

        self.declare_parameter('task', 2)
        self.declare_parameter('estimator', 'ekf_rl')
        self.declare_parameter('finish_x_m', 9.5)
        self.declare_parameter('timeout_s', 90.0)
        self.declare_parameter('max_rmse_xy_m', 0.15)
        self.declare_parameter('max_rmse_yaw_rad', 0.15)
        self.declare_parameter('min_samples', 50)
        self.declare_parameter('set_pose_tol_xy_m', 0.15)
        self.declare_parameter('set_pose_tol_yaw_rad', 0.15)

        self._task = int(self.get_parameter('task').value)
        self._estimator = str(self.get_parameter('estimator').value)
        self._finish_x = float(self.get_parameter('finish_x_m').value)
        self._timeout_s = float(self.get_parameter('timeout_s').value)
        self._max_rmse_xy = float(self.get_parameter('max_rmse_xy_m').value)
        self._max_rmse_yaw = float(self.get_parameter('max_rmse_yaw_rad').value)
        self._min_samples = int(self.get_parameter('min_samples').value)
        self._tol_xy = float(self.get_parameter('set_pose_tol_xy_m').value)
        self._tol_yaw = float(self.get_parameter('set_pose_tol_yaw_rad').value)

        reliable = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        best_effort = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._stop_client = self.create_client(Trigger, '/mission/stop')
        self._set_pose_client = self.create_client(SetPose, '/set_pose')

        self._gt_pose = None
        self._latest_est = None
        self._samples = 0
        self._sq_xy_sum = 0.0
        self._sq_yaw_sum = 0.0
        self._max_xy = 0.0
        self._max_yaw = 0.0
        self._tf_ok = False
        self._cov_ok = True
        self._cov_seen = False

        # Phases: 'running' -> 'stopping' -> 'resetting' -> 'done'
        self._phase = 'running'
        self._phase_mono = time.monotonic()
        self._started_mono = time.monotonic()
        self._stop_called = False
        self._set_pose_called = False
        self._set_pose_ok = False

        self.create_subscription(
            Odometry, '/ground_truth/odom', self._gt_cb, best_effort)
        self.create_subscription(
            Odometry, '/odometry/filtered', self._est_cb, reliable)

        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self._tick, clock=wall_clock)

        self.get_logger().info(
            'L3 ESTIMATION VERIFIER: task=%d estimator=%s finish_x=%.2fm'
            % (self._task, self._estimator, self._finish_x))

    def _gt_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self._gt_pose = (p.x, p.y, yaw)

    def _est_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self._latest_est = (p.x, p.y, yaw)

        if self._phase != 'running':
            return

        # Verify finite state and non-zero diagonal covariances on x, y, yaw, vx, vyaw.
        vals = (
            p.x, p.y, yaw,
            msg.twist.twist.linear.x, msg.twist.twist.angular.z,
        )
        diag_covs = (
            msg.pose.covariance[0],
            msg.pose.covariance[7],
            msg.pose.covariance[35],
            msg.twist.covariance[0],
            msg.twist.covariance[35],
        )
        finite_ok = all(math.isfinite(v) for v in vals)
        nz_cov_ok = all(math.isfinite(c) and c > 0.0 for c in diag_covs)
        self._cov_seen = True
        if not (finite_ok and nz_cov_ok):
            self._cov_ok = False

        if self._gt_pose is None:
            return

        gx, gy, gyaw = self._gt_pose
        err_xy = math.hypot(p.x - gx, p.y - gy)
        err_yaw = abs(_wrap_pi(yaw - gyaw))
        self._samples += 1
        self._sq_xy_sum += err_xy * err_xy
        self._sq_yaw_sum += err_yaw * err_yaw
        self._max_xy = max(self._max_xy, err_xy)
        self._max_yaw = max(self._max_yaw, err_yaw)

        if not self._tf_ok:
            try:
                if self._tf_buffer.can_transform(
                    'odom', 'base_footprint', rclpy.time.Time()
                ):
                    self._tf_ok = True
            except tf2_ros.TransformException:
                pass

    def _tick(self) -> None:
        if self._phase == 'done':
            return

        now_mono = time.monotonic()
        if now_mono - self._started_mono >= self._timeout_s:
            self._emit_verdict(reason='timeout')
            return

        if self._phase == 'running':
            if self._gt_pose is not None and self._gt_pose[0] >= self._finish_x:
                self._phase = 'stopping'
                self._phase_mono = now_mono
                self.get_logger().info(
                    'Reached x=%.2fm (samples=%d); stopping robot before /set_pose check.'
                    % (self._gt_pose[0], self._samples))
                if not self._stop_called and self._stop_client.service_is_ready():
                    self._stop_called = True
                    self._stop_client.call_async(Trigger.Request())
            return

        if self._phase == 'stopping':
            if not self._stop_called and self._stop_client.service_is_ready():
                self._stop_called = True
                self._stop_client.call_async(Trigger.Request())
            # Allow 0.5 s wall time for mock_controller_node to decelerate to 0.
            if now_mono - self._phase_mono >= 0.5:
                self._phase = 'resetting'
                self._phase_mono = now_mono
            return

        if self._phase == 'resetting':
            if not self._set_pose_called:
                if self._set_pose_client.service_is_ready():
                    self._set_pose_called = True
                    req = SetPose.Request()
                    req.pose.header.frame_id = 'odom'
                    req.pose.pose.pose.orientation.w = 1.0
                    self._set_pose_client.call_async(req)
                elif now_mono - self._phase_mono >= 2.0:
                    self._set_pose_ok = False
                    self._emit_verdict(reason='/set_pose service unavailable')
                return

            if self._latest_est is not None and now_mono - self._phase_mono >= 0.25:
                ex, ey, eyaw = self._latest_est
                if abs(ex) <= self._tol_xy and abs(ey) <= self._tol_xy and (
                    abs(_wrap_pi(eyaw)) <= self._tol_yaw
                ):
                    self._set_pose_ok = True
                    self._emit_verdict(reason='FINISH')
                    return

            if now_mono - self._phase_mono >= 2.5:
                self._set_pose_ok = False
                self._emit_verdict(reason='/set_pose reset did not converge')

    def _emit_verdict(self, reason: str) -> None:
        if self._phase == 'done':
            return
        self._phase = 'done'

        rmse_xy = math.sqrt(self._sq_xy_sum / self._samples) if self._samples > 0 else 999.0
        rmse_yaw = math.sqrt(self._sq_yaw_sum / self._samples) if self._samples > 0 else 999.0
        cov_ok = self._cov_seen and self._cov_ok

        passed = (
            reason == 'FINISH'
            and self._samples >= self._min_samples
            and self._tf_ok
            and cov_ok
            and self._set_pose_ok
            and rmse_xy <= self._max_rmse_xy
            and rmse_yaw <= self._max_rmse_yaw
        )
        verdict = 'PASS' if passed else 'FAIL'
        print(
            'L3 ESTIMATION VERDICT: %s estimator=%s task=%d samples=%d '
            'rmse_xy=%.4fm max_xy=%.4fm rmse_yaw=%.4frad max_yaw=%.4frad '
            'tf_ok=%s cov_ok=%s set_pose_ok=%s reason=%s'
            % (
                verdict, self._estimator, self._task, self._samples,
                rmse_xy, self._max_xy, rmse_yaw, self._max_yaw,
                self._tf_ok, cov_ok, self._set_pose_ok, reason,
            ),
            flush=True,
        )


def main(args=None) -> None:
    """Run l3_estimation_verifier_node."""
    rclpy.init(args=args)
    node = L3EstimationVerifierNode()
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
