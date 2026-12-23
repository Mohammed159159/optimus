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
from typing import List

from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from optimus_interfaces.msg import (
    EnvironmentState,
    LocalTrajectory,
    MissionStatus,
    TrajectoryPoint,
)
from optimus_planning.core.mission_fsm import (
    EnvSnapshot,
    Lane,
    MissionFSM,
    MissionFSMConfig,
    MissionState,
    ObstacleSnapshot,
    RobotSnapshot,
    RUNNING_STATES,
)
from optimus_planning.core.trajectory_generator_base import (
    _track_to_odom,
    create_trajectory_generator,
    ObstacleCorridor,
    TrajectoryGeneratorConfig,
    TrajectoryPointData,
)
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class BehaviorPlannerNode(Node):
    """Consume /environment/state & /odometry/filtered; publish /planning/trajectory."""

    def __init__(self) -> None:
        """Declare parameters, wire pubs/subs, mission services, and 20 Hz timer."""
        super().__init__('behavior_planner_node')

        self.declare_parameter('planner_algo', 'quintic_spline')
        self.declare_parameter('target_speed', 1.0)
        self.declare_parameter('plan_rate_hz', 20.0)
        self.declare_parameter('input_timeout_s', 0.5)
        self.declare_parameter('lane_lost_speed', 0.25)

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
        self._lane_lost_speed = float(self.get_parameter('lane_lost_speed').value)
        self._input_timeout_s = float(self.get_parameter('input_timeout_s').value)

        self._fsm = MissionFSM(fsm_cfg)
        self._latest_env = None
        self._latest_odom = None
        self._env_rx_s = None
        self._odom_rx_s = None
        self._last_tick_s = None
        self._elapsed_time_s = 0.0
        self._last_active_lane = int(Lane.RIGHT)

        traj_defaults = TrajectoryGeneratorConfig()
        traj_cfg_values = {}
        for f in fields(TrajectoryGeneratorConfig):
            default = getattr(traj_defaults, f.name)
            if not self.has_parameter(f.name):
                self.declare_parameter(f.name, default)
            traj_cfg_values[f.name] = type(default)(self.get_parameter(f.name).value)
        traj_cfg = TrajectoryGeneratorConfig(**traj_cfg_values)
        self._traj_gen = create_trajectory_generator(self._planner_algo, traj_cfg)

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
        self._markers_pub = self.create_publisher(MarkerArray, '/planning/markers', reliable_5)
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
        self._param_cb_handle = self.add_on_set_parameters_callback(self._on_parameters_set)

        self.get_logger().info(
            f'behavior_planner_node ready '
            f'(task={task_mode}, planner_algo={self._planner_algo})'
        )

    def _on_parameters_set(self, params) -> SetParametersResult:
        """Accept live speed-profile updates to target_speed."""
        for param in params:
            if param.name == 'target_speed':
                try:
                    new_speed = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason='target_speed must be numeric'
                    )
                if new_speed <= 0.0:
                    return SetParametersResult(
                        successful=False, reason='target_speed must be > 0.0'
                    )
                self._target_speed = new_speed
                self.get_logger().info(
                    f'Updated target_speed live -> {self._target_speed:.2f} m/s'
                )
        return SetParametersResult(successful=True)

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
            lane_locked=env.lane_locked,
            lane_age_s=env.lane_age_s,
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
            yaw=yaw,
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
        if self._fsm.state in RUNNING_STATES:
            self._last_active_lane = int(self._fsm.current_lane)

        # elapsed_time_s accumulates only while running; frozen on FINISH/STOPPED.
        if self._last_tick_s is not None and prev_state in RUNNING_STATES:
            self._elapsed_time_s += max(0.0, now_s - self._last_tick_s)
        self._last_tick_s = now_s

        traj = LocalTrajectory()
        traj.header.stamp = now_msg
        traj.header.frame_id = 'odom'
        traj.mode = int(self._fsm.current_trajectory_mode())
        if self._fsm.state in RUNNING_STATES:
            traj.target_speed = (
                min(self._target_speed, self._lane_lost_speed)
                if self._fsm.lane_lost
                else self._target_speed
            )
        traj.turn_rate = float(self._fsm.turn_rate)
        if self._latest_env is not None:
            traj.track_heading = float(self._latest_env.track_heading)

        viz_path = Path()
        viz_path.header = traj.header

        env_msg = self._latest_env
        if env_msg is not None and traj.mode not in (
            LocalTrajectory.MODE_STOP, LocalTrajectory.MODE_SEARCH
        ):
            obstacles: List[ObstacleCorridor] = [
                ObstacleCorridor(
                    x_front=float(o.x_front),
                    length=float(o.length),
                    d_center=float(o.y_center),      # already a track-frame lateral offset
                    width=float(o.width),
                    lane_id=int(o.lane_id),
                    confirmed=bool(o.confirmed),
                )
                for o in env_msg.tracked_obstacles
            ]
            pts = self._traj_gen.generate(
                mode=traj.mode,
                target_speed=traj.target_speed,
                track_y_offset=float(env_msg.track_y_offset),
                track_heading=float(env_msg.track_heading),
                progress_s=float(env_msg.progress_s),
                lane_width=float(env_msg.lane_width),
                current_lane=self._last_active_lane,
                num_lanes=int(env_msg.num_lanes),
                switch_start_s=self._fsm.switch_start_s,
                switch_length_m=self._fsm.switch_length_m,
                obstacles=obstacles,
                tape_d=[float(d) for d in env_msg.tape_d],
            )
            traj.points = [self._to_msg_point(pt) for pt in pts]
            viz_path.poses = [self._to_pose_stamped(pt, traj.header) for pt in pts]

        self._traj_pub.publish(traj)
        self._path_viz_pub.publish(viz_path)
        if env_msg is not None and self._markers_pub.get_subscription_count() > 0:
            speed = robot.speed if (robot is not None and robot.speed > 0.05) else self._target_speed
            self._markers_pub.publish(self._build_trigger_markers(env_msg, speed, now_msg))

    def _build_trigger_markers(self, env_msg: EnvironmentState, speed: float, stamp) -> MarkerArray:
        """Build flat RViz MarkerArray showing the speed-adaptive d_trigger horizon."""
        d_trig = self._fsm.trigger_distance(speed)
        s_trig = float(env_msg.progress_s) + d_trig
        w = float(env_msg.lane_width)
        n_lanes = max(1, int(env_msg.num_lanes))
        y_off = float(env_msg.track_y_offset)
        h = float(env_msg.track_heading)
        d_mid = -w / 2.0 + 0.5 * n_lanes * w
        life = DurationMsg(sec=0, nanosec=300_000_000)

        arr = MarkerArray()
        bar = Marker()
        bar.header.frame_id = 'odom'
        bar.header.stamp = stamp
        bar.ns, bar.id, bar.type, bar.action = 'd_trigger', 0, Marker.CUBE, Marker.ADD
        bx, by, _ = _track_to_odom(s_trig, d_mid, 0.0, y_off, h)
        bar.pose.position.x, bar.pose.position.y, bar.pose.position.z = bx, by, 0.005
        bar.pose.orientation.z, bar.pose.orientation.w = math.sin(0.5 * h), math.cos(0.5 * h)
        bar.scale.x, bar.scale.y, bar.scale.z = 0.03, n_lanes * w, 0.006
        bar.color.r, bar.color.g, bar.color.b, bar.color.a = 1.0, 0.65, 0.0, 0.9
        bar.lifetime = life
        arr.markers.append(bar)

        lbl = Marker()
        lbl.header.frame_id = 'odom'
        lbl.header.stamp = stamp
        lbl.ns, lbl.id, lbl.type, lbl.action = (
            'd_trigger_label', 1, Marker.TEXT_VIEW_FACING, Marker.ADD
        )
        lx, ly, _ = _track_to_odom(s_trig, -w / 2.0 - 0.15, 0.0, y_off, h)
        lbl.pose.position.x, lbl.pose.position.y, lbl.pose.position.z = lx, ly, 0.15
        lbl.pose.orientation.w = 1.0
        lbl.scale.z = 0.12
        lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 1.0, 0.8, 0.2, 1.0
        lbl.text = f'd_trigger={d_trig:.2f}m'
        lbl.lifetime = life
        arr.markers.append(lbl)
        return arr

    @staticmethod
    def _to_msg_point(pt: TrajectoryPointData) -> TrajectoryPoint:
        """Convert plain TrajectoryPointData to ROS TrajectoryPoint message."""
        msg = TrajectoryPoint()
        msg.x = pt.x
        msg.y = pt.y
        msg.theta = pt.theta
        msg.v = pt.v
        msg.omega = pt.omega
        msg.curvature = pt.curvature
        msg.left_bound = pt.left_bound
        msg.right_bound = pt.right_bound
        msg.t_from_start = pt.t_from_start
        return msg

    @staticmethod
    def _to_pose_stamped(pt: TrajectoryPointData, header) -> PoseStamped:
        """Convert plain TrajectoryPointData to PoseStamped for RViz Path."""
        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x = pt.x
        pose.pose.position.y = pt.y
        pose.pose.position.z = 0.0
        half_yaw = 0.5 * pt.theta
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)
        return pose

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
            self._last_active_lane = int(Lane.RIGHT)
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
        self._last_active_lane = int(Lane.RIGHT)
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
