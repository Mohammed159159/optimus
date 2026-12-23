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

"""ROS 2 wrapper node for the Option A ground-truth simulation evaluator."""

import math

from nav_msgs.msg import Odometry
from optimus_eval.evaluator import EvaluatorConfig, SimulationEvaluatorCore
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    qos_profile_sensor_data,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, Float64, Int32
from std_srvs.srv import Trigger


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw [rad] from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class SimEvaluatorNode(Node):
    """Evaluate /ground_truth/odom for tape touches, collisions, and finish."""

    def __init__(self) -> None:
        """Initialize parameters, pure evaluator core, publishers, and services."""
        super().__init__('sim_evaluator_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('footprint_mode', 'wheels')
        self.declare_parameter('wheel_separation', 0.273)
        self.declare_parameter('wheel_width', 0.033)
        self.declare_parameter('wheel_radius', 0.0418)
        self.declare_parameter('chassis_length', 0.371)
        self.declare_parameter('chassis_width', 0.228)
        self.declare_parameter('chassis_center_x', 0.109)
        self.declare_parameter('caster_x', 0.2088)
        self.declare_parameter('caster_y', 0.083)
        self.declare_parameter('caster_radius', 0.0105)
        self.declare_parameter('tape_width', 0.020)
        self.declare_parameter('tape_x_min', -0.50)
        self.declare_parameter('tape_x_max', 10.50)
        self.declare_parameter('finish_x', 10.00)
        self.declare_parameter('motion_start_x', 0.020)
        self.declare_parameter('tape_clear_threshold_m', 0.005)
        self.declare_parameter('tape_clear_ticks', 3)
        self.declare_parameter('obstacle_clear_threshold_m', 0.010)
        self.declare_parameter('obstacle_clear_ticks', 3)

        config = EvaluatorConfig(
            task=int(self.get_parameter('task').value),
            footprint_mode=str(self.get_parameter('footprint_mode').value),
            wheel_separation=float(self.get_parameter('wheel_separation').value),
            wheel_width=float(self.get_parameter('wheel_width').value),
            wheel_radius=float(self.get_parameter('wheel_radius').value),
            chassis_length=float(self.get_parameter('chassis_length').value),
            chassis_width=float(self.get_parameter('chassis_width').value),
            chassis_center_x=float(self.get_parameter('chassis_center_x').value),
            caster_x=float(self.get_parameter('caster_x').value),
            caster_y=float(self.get_parameter('caster_y').value),
            caster_radius=float(self.get_parameter('caster_radius').value),
            tape_width=float(self.get_parameter('tape_width').value),
            tape_x_min=float(self.get_parameter('tape_x_min').value),
            tape_x_max=float(self.get_parameter('tape_x_max').value),
            finish_x=float(self.get_parameter('finish_x').value),
            motion_start_x=float(self.get_parameter('motion_start_x').value),
            tape_clear_threshold_m=float(self.get_parameter('tape_clear_threshold_m').value),
            tape_clear_ticks=int(self.get_parameter('tape_clear_ticks').value),
            obstacle_clear_threshold_m=float(
                self.get_parameter('obstacle_clear_threshold_m').value
            ),
            obstacle_clear_ticks=int(self.get_parameter('obstacle_clear_ticks').value),
        )
        self._core = SimulationEvaluatorCore(config)
        self._scorecard_logged = False

        eval_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._tape_pub = self.create_publisher(Int32, '/eval/tape_touches', eval_qos)
        self._center_tape_pub = self.create_publisher(
            Int32, '/eval/center_tape_touches', eval_qos
        )
        self._obs_pub = self.create_publisher(Int32, '/eval/obstacle_collisions', eval_qos)
        self._finished_pub = self.create_publisher(Bool, '/eval/finished', eval_qos)
        self._tape_clr_pub = self.create_publisher(Float64, '/eval/min_tape_clearance', eval_qos)
        self._obs_clr_pub = self.create_publisher(
            Float64, '/eval/min_obstacle_clearance', eval_qos
        )
        self._elapsed_pub = self.create_publisher(Float64, '/eval/elapsed_time', eval_qos)

        self._odom_sub = self.create_subscription(
            Odometry,
            '/ground_truth/odom',
            self._odom_callback,
            qos_profile_sensor_data,
        )
        self._reset_srv = self.create_service(Trigger, '/eval/reset', self._reset_callback)

        self.get_logger().info(
            f'sim_evaluator_node ready (task={config.task}, '
            f'footprint_mode={config.footprint_mode}, finish_x={config.finish_x:.2f}m)'
        )

    def _odom_callback(self, msg: Odometry) -> None:
        """Process ground-truth odometry and publish rising-edge evaluation metrics."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = _yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            sim_time_s = self.get_clock().now().nanoseconds * 1e-9
        else:
            sim_time_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9

        snap = self._core.step(pos.x, pos.y, yaw, sim_time_s)

        for tape_name in snap.new_outer_tape_events:
            self.get_logger().warn(
                f'TAPE TOUCH #{snap.tape_touches} ({tape_name}) at '
                f'x={pos.x:.2f}m, y={pos.y:.3f}m'
            )
        for tape_name in snap.new_center_tape_events:
            self.get_logger().info(
                f'Center tape crossed ({tape_name}) #{snap.center_tape_touches} at '
                f'x={pos.x:.2f}m'
            )
        for obs_name in snap.new_obstacle_events:
            self.get_logger().warn(
                f'OBSTACLE COLLISION #{snap.obstacle_collisions} ({obs_name}) at '
                f'x={pos.x:.2f}m, y={pos.y:.3f}m'
            )

        if snap.newly_finished:
            self.get_logger().info(
                f'FINISH LINE CROSSED (nose) at t={snap.elapsed_time_s:.3f}s!'
            )
        if snap.full_cleared and not self._scorecard_logged:
            self._scorecard_logged = True
            penalty = snap.tape_touches // 3
            obs_clr = self._core.min_obstacle_clearance_overall
            obs_str = f'{obs_clr:.3f}m' if math.isfinite(obs_clr) else 'N/A'
            self.get_logger().info(
                f'[SCORECARD] task={self._core.config.task} | '
                f'nose_time={snap.nose_cross_time_s:.3f}s | '
                f'full_clear_time={snap.full_clear_time_s:.3f}s | '
                f'outer_tape_touches={snap.tape_touches} (penalty=-{penalty}) | '
                f'center_crosses={snap.center_tape_touches} | '
                f'collisions={snap.obstacle_collisions} | '
                f'min_tape_clr={self._core.min_tape_clearance_overall:.3f}m | '
                f'min_obs_clr={obs_str}'
            )

        self._tape_pub.publish(Int32(data=snap.tape_touches))
        self._center_tape_pub.publish(Int32(data=snap.center_tape_touches))
        self._obs_pub.publish(Int32(data=snap.obstacle_collisions))
        self._finished_pub.publish(Bool(data=snap.finished))
        self._tape_clr_pub.publish(Float64(data=snap.min_tape_clearance))
        self._elapsed_pub.publish(Float64(data=snap.elapsed_time_s))
        if math.isfinite(snap.min_obstacle_clearance):
            self._obs_clr_pub.publish(Float64(data=snap.min_obstacle_clearance))

    def _reset_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Reset evaluator counters and latches for the next timed run."""
        self._core.reset()
        self._scorecard_logged = False
        response.success = True
        response.message = 'Simulation evaluator reset'
        self.get_logger().info('Evaluator counters reset.')
        return response


def main(args=None) -> None:
    """Run sim_evaluator_node."""
    rclpy.init(args=args)
    node = SimEvaluatorNode()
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
