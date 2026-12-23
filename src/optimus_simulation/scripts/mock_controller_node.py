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

"""Mock controller for isolated Gazebo L3 benches (dev-only).

Consumes the planner contract (``/planning/trajectory``) and drives the robot
through ``/cmd_vel_teleop`` so a real subsystem can be exercised in a closed
loop while the real motion controller is still a skeleton.

* ``points`` non-empty  -> pure-pursuit reference tracking (e.g. control /
  estimation benches fed by ``mock_trajectory_node``).
* ``points`` empty      -> mode-driven lane reference (planning bench: the FSM
  emits LANE_KEEP / SWITCH_LEFT / SWITCH_RIGHT / FINISH).
* Optional ``auto_start`` calls ``/mission/start`` as soon as the planner
  reports ``ready_for_start``.
* Holds ``/safety/estop_active`` false so ``twist_mux`` stays unlocked.

This is a development stand-in for ``optimus_control``. Do NOT deploy it.
"""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from optimus_interfaces.msg import LocalTrajectory, MissionStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _quintic(s: float) -> float:
    """Unitless quintic smoothstep on [0, 1] (zero vel/accel at both ends)."""
    s = _clamp(s, 0.0, 1.0)
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


class MockControllerNode(Node):
    """Dev-only planner-to-actuator bridge."""

    def __init__(self) -> None:
        super().__init__('mock_controller_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('cruise_speed', 0.50)
        self.declare_parameter('lane_width', 0.40)
        # switch_length_m > 0 forces a fixed S-curve length; <= 0 mirrors the
        # planner's L_switch = clamp(v * switch_time_s, min, max) at switch start.
        self.declare_parameter('switch_length_m', 0.0)
        self.declare_parameter('switch_time_s', 1.5)
        self.declare_parameter('switch_length_min_m', 1.20)
        self.declare_parameter('switch_length_max_m', 1.80)
        self.declare_parameter('lookahead_m', 0.50)
        self.declare_parameter('max_accel_mps2', 1.0)
        self.declare_parameter('max_angular_rps', 1.2)
        self.declare_parameter('heading_gain', 1.6)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('pose_topic', '/ground_truth/odom')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('auto_start_settle_s', 2.0)
        self.declare_parameter('release_estop', True)

        self._task = int(self.get_parameter('task').value)
        self._cruise = float(self.get_parameter('cruise_speed').value)
        self._lane_width = float(self.get_parameter('lane_width').value)
        self._switch_len_fixed = float(self.get_parameter('switch_length_m').value)
        self._switch_time_s = max(0.1, float(self.get_parameter('switch_time_s').value))
        self._switch_len_min = max(0.2, float(
            self.get_parameter('switch_length_min_m').value))
        self._switch_len_max = max(self._switch_len_min, float(
            self.get_parameter('switch_length_max_m').value))
        # Effective length of the active segment (set when a switch begins).
        self._switch_len = self._switch_len_min
        self._lookahead = max(0.1, float(self.get_parameter('lookahead_m').value))
        self._max_accel = max(0.05, float(self.get_parameter('max_accel_mps2').value))
        self._max_w = max(0.1, float(self.get_parameter('max_angular_rps').value))
        self._k_heading = float(self.get_parameter('heading_gain').value)
        self._rate = max(1.0, float(self.get_parameter('control_rate_hz').value))
        pose_topic = str(self.get_parameter('pose_topic').value)
        self._auto_start = bool(self.get_parameter('auto_start').value)
        self._auto_start_settle = max(
            0.0, float(self.get_parameter('auto_start_settle_s').value))
        self._release_estop = bool(self.get_parameter('release_estop').value)

        reliable = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        best_effort = QoSProfile(
            depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST)

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_teleop', reliable)
        self._estop_pub = self.create_publisher(Bool, '/safety/estop_active', reliable)
        self.create_subscription(Odometry, pose_topic, self._odom_cb, best_effort)
        self.create_subscription(
            LocalTrajectory, '/planning/trajectory', self._traj_cb, reliable)
        self.create_subscription(
            MissionStatus, '/mission/status', self._status_cb, reliable)
        self._start_client = self.create_client(Trigger, '/mission/start')

        # Pose / reference state
        self._have_pose = False
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._speed = 0.0
        self._ref_y = None            # initialized from the first pose
        self._target_lane_y = 0.0     # right lane
        self._seg_active = False
        self._seg_start_s = 0.0
        self._seg_y0 = 0.0
        self._seg_y1 = 0.0

        # Planner command state
        self._mode = None
        self._target_speed = 0.0
        self._points = []
        self._status = None
        self._v_cmd = 0.0
        self._start_requested = False
        self._ready_since = None

        self.create_timer(1.0 / self._rate, self._tick)
        self.get_logger().warn(
            'MOCK CONTROLLER (dev-only): %s -> /cmd_vel_teleop, estop_release=%s, '
            'auto_start=%s, task=%d'
            % (pose_topic, self._release_estop, self._auto_start, self._task))

    # ------------------------------------------------------------------ inputs
    def _odom_cb(self, msg: Odometry) -> None:
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        self._speed = abs(msg.twist.twist.linear.x)
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not self._have_pose:
            self._have_pose = True
            self._ref_y = self._y
            self.get_logger().info(
                'first pose received (x=%.2f y=%.2f); lane reference armed'
                % (self._x, self._y))

    def _traj_cb(self, msg: LocalTrajectory) -> None:
        self._mode = msg.mode
        self._target_speed = msg.target_speed
        self._points = list(msg.points)
        self._update_lane_target(msg.mode)

    def _status_cb(self, msg: MissionStatus) -> None:
        self._status = msg

    # ------------------------------------------------------------- references
    def _s(self) -> float:
        return self._x

    def _update_lane_target(self, mode: int) -> None:
        if self._ref_y is None:
            return
        desired = self._target_lane_y
        if mode == LocalTrajectory.MODE_SWITCH_LEFT:
            desired = self._lane_width
        elif mode == LocalTrajectory.MODE_SWITCH_RIGHT:
            desired = 0.0
        # LANE_KEEP / FINISH / STOP keep the current target.
        if abs(desired - self._target_lane_y) < 1e-9:
            return
        # Capture the *current* reference before retargeting, so an interrupted
        # switch resumes from where the robot actually is (no step/oscillation).
        current_y = self._ref_y_at(self._s())
        self._target_lane_y = desired
        self._seg_active = True
        self._seg_start_s = self._s()
        # Match the planner's switch length so the S-curve finishes with margin
        # before the obstacle (planner triggers at L_switch + trigger_margin_m).
        if self._switch_len_fixed > 0.0:
            self._switch_len = self._switch_len_fixed
        else:
            self._switch_len = _clamp(
                self._speed * self._switch_time_s,
                self._switch_len_min, self._switch_len_max)
        self._seg_y0 = current_y
        self._ref_y = current_y
        self._seg_y1 = desired
        self.get_logger().info(
            'lane reference %.2f -> %.2f over %.2f m (v=%.2f)'
            % (self._seg_y0, self._seg_y1, self._switch_len, self._speed))

    def _ref_y_at(self, s: float) -> float:
        if not self._seg_active:
            return self._target_lane_y
        t = (s - self._seg_start_s) / self._switch_len
        if t >= 1.0:
            return self._seg_y1
        if t <= 0.0:
            return self._seg_y0
        return self._seg_y0 + (self._seg_y1 - self._seg_y0) * _quintic(t)

    # ------------------------------------------------------------------ output
    def _tick(self) -> None:
        if self._release_estop:
            self._estop_pub.publish(Bool(data=False))

        if not self._have_pose:
            return

        # Advance/close the active lane-change segment.
        if self._seg_active and self._s() >= self._seg_start_s + self._switch_len:
            self._ref_y = self._seg_y1
            self._seg_active = False

        self._maybe_auto_start()

        stop_modes = (LocalTrajectory.MODE_STOP, LocalTrajectory.MODE_FINISH,
                      LocalTrajectory.MODE_SEARCH)
        if self._mode is None:
            v_target = 0.0
        elif self._mode in stop_modes:
            v_target = 0.0
        elif self._target_speed > 0.0:
            v_target = min(self._cruise, self._target_speed)
        else:
            v_target = 0.0

        # Rate-limit linear speed so starts/stops are not step inputs.
        dt = 1.0 / self._rate
        dv = _clamp(v_target - self._v_cmd, -self._max_accel * dt, self._max_accel * dt)
        self._v_cmd = _clamp(self._v_cmd + dv, 0.0, self._cruise)

        omega = 0.0
        if self._points:
            omega = self._pure_pursuit_omega()
        else:
            omega = self._lane_omega()

        cmd = Twist()
        if self._v_cmd > 1e-3:
            cmd.linear.x = self._v_cmd
            cmd.angular.z = _clamp(omega, -self._max_w, self._max_w)
        self._cmd_pub.publish(cmd)

    def _maybe_auto_start(self) -> None:
        if not self._auto_start or self._start_requested or self._status is None:
            return
        if not self._status.ready_for_start:
            self._ready_since = None
            return
        # Wait for inputs/Gazebo clock to settle before starting so a startup
        # transient cannot trip the planner's sticky input-timeout ERROR.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._ready_since is None:
            self._ready_since = now
            return
        if now - self._ready_since < self._auto_start_settle:
            return
        self._start_requested = True
        if not self._start_client.service_is_ready():
            self._start_requested = False
            return
        future = self._start_client.call_async(Trigger.Request())
        future.add_done_callback(self._start_done)

    def _start_done(self, future) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                'auto-start: success=%s "%s"' % (res.success, res.message))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn('auto-start failed: %s' % exc)
            self._start_requested = False

    def _lane_omega(self) -> float:
        y_ref_ahead = self._ref_y_at(self._s() + self._lookahead)
        desired_heading = math.atan2(y_ref_ahead - self._y, self._lookahead)
        return self._k_heading * _wrap(desired_heading - self._yaw)

    def _pure_pursuit_omega(self) -> float:
        closest_idx = min(
            range(len(self._points)),
            key=lambda i: math.hypot(
                self._points[i].x - self._x, self._points[i].y - self._y
            ),
        )
        target = self._points[-1]
        for pt in self._points[closest_idx:]:
            if math.hypot(pt.x - self._x, pt.y - self._y) >= self._lookahead:
                target = pt
                break
        desired_heading = math.atan2(target.y - self._y, target.x - self._x)
        return self._k_heading * _wrap(desired_heading - self._yaw)


def main(args=None) -> None:
    """Run mock_controller_node."""
    rclpy.init(args=args)
    node = MockControllerNode()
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
