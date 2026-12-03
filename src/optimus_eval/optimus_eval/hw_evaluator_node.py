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

"""Milestone 2 hardware evaluator skeleton node (no /ground_truth/odom)."""

from nav_msgs.msg import Odometry
from optimus_eval.evaluator import EvaluatorConfig, SimulationEvaluatorCore
from optimus_interfaces.msg import EnvironmentState, MissionStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger


class HwEvaluatorNode(Node):
    """
    Milestone 2 hardware run evaluator skeleton.

    Unlike sim_evaluator_node (which compares /ground_truth/odom against exact
    SDF tape/obstacle coordinates), physical hardware has no /ground_truth/odom.
    Instead, this node uses optimus_eval.evaluator timing/geometry helpers with
    /odometry/filtered, /environment/state, and /mission/status to log:
      - Elapsed run timing and finish status
      - Peak speed / lateral acceleration profiles
      - Estimated tracking error and perceived tape clearance

    TODO(milestone2 — docs/design/v2/hardware_and_deferred.md):
    1. Wire /odometry/filtered + /environment/state callbacks to compute
       estimated speed/accel profiles and perceived corridor clearances.
    2. Track MissionStatus state transitions to latch run start and finish times.
    """

    def __init__(self) -> None:
        """Initialize subscriptions, /eval/* publishers, and /eval/reset service."""
        super().__init__('hw_evaluator_node')

        self.declare_parameter('task', 1)
        task = int(self.get_parameter('task').value)
        self._core = SimulationEvaluatorCore(EvaluatorConfig(task=task))
        self._latest_env: EnvironmentState | None = None
        self._latest_status: MissionStatus | None = None

        eval_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._elapsed_pub = self.create_publisher(Float64, '/eval/elapsed_time', eval_qos)
        self._finished_pub = self.create_publisher(Bool, '/eval/finished', eval_qos)

        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(EnvironmentState, '/environment/state', self._env_cb, 10)
        self.create_subscription(MissionStatus, '/mission/status', self._status_cb, status_qos)
        self.create_service(Trigger, '/eval/reset', self._reset_cb)

        self.get_logger().info(f'hw_evaluator_node skeleton ready (task={task})')

    def _odom_cb(self, msg: Odometry) -> None:
        """Record latest filtered odometry (TODO: speed/accel & estimated clearance)."""
        _ = msg
        # TODO(milestone2): Publish run timing + estimated clearance via self._core / env.
        self._elapsed_pub.publish(Float64(data=0.0))
        self._finished_pub.publish(Bool(data=False))

    def _env_cb(self, msg: EnvironmentState) -> None:
        """Store latest EnvironmentState snapshot."""
        self._latest_env = msg

    def _status_cb(self, msg: MissionStatus) -> None:
        """Store latest MissionStatus."""
        self._latest_status = msg

    def _reset_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Reset run timing and metrics between physical runs."""
        self._core.reset()
        response.success = True
        response.message = 'Hardware evaluator reset (skeleton)'
        return response


def main(args=None) -> None:
    """Run hw_evaluator_node."""
    rclpy.init(args=args)
    node = HwEvaluatorNode()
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
