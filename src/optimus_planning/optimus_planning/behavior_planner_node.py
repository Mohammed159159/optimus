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

from dataclasses import fields
import math

from nav_msgs.msg import Odometry, Path
from optimus_interfaces.msg import EnvironmentState, LocalTrajectory, MissionStatus
from optimus_planning.core.mission_fsm import (
    EnvSnapshot,
    MissionFSM,
    MissionFSMConfig,
    MissionState,
    ObstacleSnapshot,
    RobotSnapshot,
    RUNNING_STATES,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class BehaviorPlannerNode(Node):
    """Consume /environment/state & /odometry/filtered; publish /planning/trajectory."""

    def __init__(self) -> None:
        """Declare parameters, wire pubs/subs, mission services, and 20 Hz timer."""
        super().__init__('behavior_planner_node')

        self.declare_parameter('planner_algo', 'quintic_spline')
        self.declare_parameter('target_speed', 1.0)
        self.declare_parameter('plan_rate_hz', 20.0)
        self.declare_parameter('input_timeout_s', 0.5)

        # Every MissionFSMConfig field is a ROS parameter with the dataclass default.
        defaults = MissionFSMConfig()
        cfg_values = {}
        for f in fields(MissionFSMConfig):
            default = getattr(defaults, f.name)
            self.declare_parameter(f.name, default)
            cfg_values[f.name] = type(default)(self.get_parameter(f.name).value)
        fsm_cfg = MissionFSMConfig(**cfg_values)
        task_mode = fsm_cfg.task_mode

        self._planner_algo = str(self.get_parameter('planner_algo').value)
        self._target_speed = float(self.get_parameter('target_speed').value)
        plan_rate_hz = float(self.get_parameter('plan_rate_hz').value)
        self._input_timeout_s = float(self.get_parameter('input_timeout_s').value)

        self._fsm = MissionFSM(fsm_cfg)
        self._latest_env = None
        self._latest_odom = None
        self._env_rx_s = None
        self._odom_rx_s = None
        self._last_tick_s = None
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
        # synchronously from inside these callbacks; scripts/run.sh orchestrates resets.
        self._start_srv = self.create_service(Trigger, '/mission/start', self._start_cb)
        self._stop_srv = self.create_service(Trigger, '/mission/stop', self._stop_cb)
        self._reset_srv = self.create_service(Trigger, '/mission/reset', self._reset_cb)

        self._plan_timer = self.create_timer(1.0 / plan_rate_hz, self._plan_loop)
        self._status_timer = self.create_timer(0.1, self._publish_status)

        self.get_logger().info(
            f'behavior_planner_node skeleton ready '
            f'(task={task_mode}, planner_algo={self._planner_algo})'
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _env_cb(self, msg: EnvironmentState) -> None:
        """Cache latest world-model snapshot and its receipt time."""
        self._latest_env = msg
        self._env_rx_s = self._now_s()

    def _odom_cb(self, msg: Odometry) -> None:
        """Cache latest filtered odometry and its receipt time."""
        self._latest_odom = msg
        self._odom_rx_s = self._now_s()

    def _inputs_fresh(self, now_s: float) -> bool:
        """Return True when both /environment/state and /odometry/filtered are recent."""
        for rx_s in (self._env_rx_s, self._odom_rx_s):
            if rx_s is None or now_s - rx_s > self._input_timeout_s:
                return False
        return True

    def _env_snapshot(self) -> EnvSnapshot:
        """Convert EnvironmentState into the FSM's plain dataclass."""
        env = self._latest_env
        return EnvSnapshot(
            progress_s=env.progress_s,
            lane_width=env.lane_width,
            tape_lost_frames=env.tape_lost_frames,
            obstacles=[
                ObstacleSnapshot(
                    id=o.id,
                    x_front=o.x_front,
                    length=o.length,
                    lane_id=o.lane_id,
                    confirmed=o.confirmed,
                )
                for o in env.tracked_obstacles
            ],
        )

    def _robot_snapshot(self) -> RobotSnapshot:
        """Robot speed, lateral offset and heading error w.r.t. the track frame."""
        odom = self._latest_odom
        env = self._latest_env
        q = odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        h = env.track_heading
        x = odom.pose.pose.position.x
        y = odom.pose.pose.position.y - env.track_y_offset
        # Track frame: right-lane centerline through (0, track_y_offset) along h, +y left.
        lateral = -math.sin(h) * x + math.cos(h) * y
        heading_error = math.atan2(math.sin(yaw - h), math.cos(yaw - h))
        return RobotSnapshot(
            speed=odom.twist.twist.linear.x,
            lateral_offset=lateral,
            heading_error=heading_error,
        )

    def _plan_loop(self) -> None:
        """Step FSM and publish LocalTrajectory strictly in odom + RViz Path."""
        now_s = self._now_s()
        now_msg = self.get_clock().now().to_msg()
        healthy = self._inputs_fresh(now_s)
        env = self._env_snapshot() if self._latest_env is not None else None
        robot = (
            self._robot_snapshot()
            if self._latest_odom is not None and self._latest_env is not None
            else None
        )

        prev_state = self._fsm.state
        self._fsm.step(env, robot, sensors_healthy=healthy)
        if self._fsm.state != prev_state:
            self.get_logger().info(
                f'{prev_state.name} -> {self._fsm.state.name}: {self._fsm.status_message}'
            )

        # elapsed_time_s accumulates only while running; frozen on FINISH/STOPPED.
        if self._last_tick_s is not None and prev_state in RUNNING_STATES:
            self._elapsed_time_s += max(0.0, now_s - self._last_tick_s)
        self._last_tick_s = now_s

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
        was_ready = self._fsm.state == MissionState.READY
        ok = self._fsm.request_start()
        if ok and was_ready:
            self._elapsed_time_s = 0.0
        if ok:
            self.get_logger().info(f'/mission/start: {self._fsm.status_message}')
        response.success = ok
        response.message = self._fsm.status_message
        return response

    def _stop_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle /mission/stop service."""
        response.success = self._fsm.request_stop()
        self.get_logger().info(f'/mission/stop: {self._fsm.status_message}')
        response.message = self._fsm.status_message
        return response

    def _reset_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Handle /mission/reset service (READY is re-armed by the plan loop)."""
        ok = self._fsm.request_reset()
        self._elapsed_time_s = 0.0
        self.get_logger().info(f'/mission/reset: {self._fsm.status_message}')
        response.success = ok
        response.message = self._fsm.status_message
        return response


def main(args=None) -> None:
    """Entry point for behavior_planner_node."""
    rclpy.init(args=args)
    node = BehaviorPlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
