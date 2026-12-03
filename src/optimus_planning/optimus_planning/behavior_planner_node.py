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

"""Thin ROS 2 wrapper node for the Mission FSM and LocalTrajectory planner."""

from nav_msgs.msg import Odometry, Path
from optimus_interfaces.msg import EnvironmentState, LocalTrajectory, MissionStatus
from optimus_planning.core.mission_fsm import MissionFSM, MissionFSMConfig
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class BehaviorPlannerNode(Node):
    """Consume /environment/state & /odometry/filtered; publish /planning/trajectory."""

    def __init__(self) -> None:
        """Declare parameters, wire pubs/subs, mission services, and 20 Hz timer."""
        super().__init__('behavior_planner_node')

        self.declare_parameter('task_mode', 1)
        self.declare_parameter('planner_algo', 'quintic_spline')
        self.declare_parameter('target_speed', 1.0)
        self.declare_parameter('plan_rate_hz', 20.0)
        self.declare_parameter('finish_arm_x', 9.20)
        self.declare_parameter('finish_overshoot_x', 0.35)

        task_mode = int(self.get_parameter('task_mode').value)
        self._planner_algo = str(self.get_parameter('planner_algo').value)
        self._target_speed = float(self.get_parameter('target_speed').value)
        plan_rate_hz = float(self.get_parameter('plan_rate_hz').value)

        fsm_cfg = MissionFSMConfig(
            task_mode=task_mode,
            finish_arm_x=float(self.get_parameter('finish_arm_x').value),
            finish_overshoot_x=float(self.get_parameter('finish_overshoot_x').value),
        )
        self._fsm = MissionFSM(fsm_cfg)
        self._latest_env = None
        self._latest_odom = None
        self._start_time_s = None
        self._elapsed_time_s = 0.0

        # TODO(planning): Instantiate TrajectoryGeneratorBase from self._planner_algo
        # ('step_offset' | 'cubic_spline' | 'quintic_spline').

        reliable_5 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        reliable_10 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._traj_pub = self.create_publisher(
            LocalTrajectory, '/planning/trajectory', reliable_5
        )
        self._path_viz_pub = self.create_publisher(Path, '/planning/path_viz', reliable_5)
        self._status_pub = self.create_publisher(MissionStatus, '/mission/status', status_qos)

        self._env_sub = self.create_subscription(
            EnvironmentState, '/environment/state', self._env_cb, reliable_5
        )
        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, reliable_10
        )

        # NOTE (ROS 2 Deadlock Guardrail): never call /world_model/reset or /set_pose
        # synchronously from inside these callbacks; scripts/next_run.sh orchestrates resets.
        self._start_srv = self.create_service(Trigger, '/mission/start', self._start_cb)
        self._stop_srv = self.create_service(Trigger, '/mission/stop', self._stop_cb)
        self._reset_srv = self.create_service(Trigger, '/mission/reset', self._reset_cb)

        self._plan_timer = self.create_timer(1.0 / plan_rate_hz, self._plan_loop)
        self._status_timer = self.create_timer(0.1, self._publish_status)

        self.get_logger().info(
            f'behavior_planner_node skeleton ready '
            f'(task={task_mode}, planner_algo={self._planner_algo})'
        )

    def _env_cb(self, msg: EnvironmentState) -> None:
        """Cache latest world-model snapshot."""
        self._latest_env = msg

    def _odom_cb(self, msg: Odometry) -> None:
        """Cache latest filtered odometry."""
        self._latest_odom = msg

    def _plan_loop(self) -> None:
        """Step FSM and publish LocalTrajectory strictly in odom + RViz Path."""
        now_msg = self.get_clock().now().to_msg()
        progress_s = self._latest_env.progress_s if self._latest_env is not None else 0.0
        self._fsm.step(progress_s=progress_s, env_healthy=True)

        traj = LocalTrajectory()
        traj.header.stamp = now_msg
        traj.header.frame_id = 'odom'
        traj.mode = int(self._fsm.current_trajectory_mode())
        traj.target_speed = (
            0.0
            if traj.mode in (LocalTrajectory.MODE_STOP, LocalTrajectory.MODE_FINISH)
            else self._target_speed
        )
        # TODO(planning): Populate traj.points[] via TrajectoryGeneratorBase and mirror to Path.
        self._traj_pub.publish(traj)

        viz_path = Path()
        viz_path.header = traj.header
        self._path_viz_pub.publish(viz_path)

    def _publish_status(self) -> None:
        """Publish 10 Hz TransientLocal MissionStatus."""
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.state = int(self._fsm.state)
        msg.task_mode = self._fsm.config.task_mode
        msg.elapsed_time_s = self._elapsed_time_s
        msg.progress_s = self._latest_env.progress_s if self._latest_env is not None else 0.0
        msg.ready_for_start = msg.state == MissionStatus.STATE_READY
        msg.status_message = self._fsm.status_message
        self._status_pub.publish(msg)

    def _start_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle /mission/start service."""
        ok = self._fsm.request_start()
        if ok:
            self._start_time_s = self.get_clock().now().nanoseconds * 1e-9
        response.success = ok
        response.message = self._fsm.status_message
        return response

    def _stop_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle /mission/stop service."""
        self._fsm.request_stop()
        response.success = True
        response.message = self._fsm.status_message
        return response

    def _reset_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle /mission/reset service."""
        healthy = self._latest_odom is not None and self._latest_env is not None
        ok = self._fsm.request_reset(sensors_healthy=healthy)
        self._start_time_s = None
        self._elapsed_time_s = 0.0
        response.success = ok
        response.message = self._fsm.status_message
        return response


def main(args=None) -> None:
    """Entry point for behavior_planner_node."""
    rclpy.init(args=args)
    node = BehaviorPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
