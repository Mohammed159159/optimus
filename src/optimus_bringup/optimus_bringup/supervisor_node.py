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

"""Shared mission reset orchestrator, speed profile switcher and E-stop supervisor node."""

import math
import shutil
import subprocess
import threading
import time
from typing import List, Optional, Tuple

from optimus_bringup.profiles import load_profile, VALID_PROFILES
from optimus_interfaces.msg import MissionStatus
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import SetPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


PROFILE_TARGETS = ('/behavior_planner_node', '/motion_controller_node')

_DRIVE_AND_READY_STATES = (
    MissionStatus.STATE_READY,
    MissionStatus.STATE_FOLLOW_RIGHT,
    MissionStatus.STATE_SWITCH_LEFT,
    MissionStatus.STATE_FOLLOW_LEFT,
    MissionStatus.STATE_SWITCH_RIGHT,
    MissionStatus.STATE_FINISH,
)


def next_estop_state(mission_state: int, current_estop: bool) -> bool:
    """Map MissionStatus.state onto the simulation /safety/estop_active flag."""
    if mission_state in (MissionStatus.STATE_STOPPED, MissionStatus.STATE_ERROR):
        return True
    if mission_state in _DRIVE_AND_READY_STATES:
        return False
    return current_estop


def select_sim_reset_backend(sim_backend: str, sim_reset_ready: bool) -> str:
    """Return 'mujoco' if sim_backend is 'mujoco' or /sim/reset_pose is ready, else 'gazebo'."""
    if sim_backend == 'mujoco' or sim_reset_ready:
        return 'mujoco'
    return 'gazebo'


def build_gazebo_teleport_command(
    world_name: str,
    robot_name: str,
    x: float,
    y: float,
    z: float,
    yaw: float,
    gz_bin: Optional[str] = None,
) -> Optional[List[str]]:
    """Build the gz CLI command to snap robot_name back to spawn pose."""
    qz = math.sin(0.5 * yaw)
    qw = math.cos(0.5 * yaw)
    pose_req = (
        f'name: "{robot_name}", '
        f'position: {{x: {x}, y: {y}, z: {z}}}, '
        f'orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}'
    )

    gz_path = gz_bin if gz_bin is not None else shutil.which('gz')

    if gz_path:
        return [
            gz_path, 'service',
            '-s', f'/world/{world_name}/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '1500',
            '--req', pose_req,
        ]
    return None


def make_set_pose_request(x: float, y: float, yaw: float) -> SetPose.Request:
    """Create a robot_localization SetPose request in the odom frame."""
    req = SetPose.Request()
    req.pose.header.frame_id = 'odom'
    req.pose.pose.pose.position.x = float(x)
    req.pose.pose.pose.position.y = float(y)
    req.pose.pose.pose.position.z = 0.0
    req.pose.pose.pose.orientation.x = 0.0
    req.pose.pose.pose.orientation.y = 0.0
    req.pose.pose.pose.orientation.z = math.sin(0.5 * float(yaw))
    req.pose.pose.pose.orientation.w = math.cos(0.5 * float(yaw))
    return req


class SupervisorNode(Node):
    """Centralizes /optimus/reset_run orchestration and the software E-stop."""

    def __init__(self) -> None:
        """Declare parameters, services, clients, and optional E-stop publisher."""
        super().__init__('supervisor_node')

        self.declare_parameter('sim_mode', True)
        self.declare_parameter('sim_backend', 'gazebo')
        self.declare_parameter('manage_estop', True)
        self.declare_parameter('task', 1)
        self.declare_parameter('robot_name', 'optimus')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_z', 0.01)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('estop_rate_hz', 10.0)
        self.declare_parameter('profile', 'safe')

        self._sim_mode = bool(self.get_parameter('sim_mode').value)
        self._sim_backend = str(self.get_parameter('sim_backend').value)
        self._manage_estop = bool(self.get_parameter('manage_estop').value)
        self._task = int(self.get_parameter('task').value)
        self._robot_name = str(self.get_parameter('robot_name').value)
        self._spawn_x = float(self.get_parameter('spawn_x').value)
        self._spawn_y = float(self.get_parameter('spawn_y').value)
        self._spawn_z = float(self.get_parameter('spawn_z').value)
        self._spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        estop_rate_hz = max(1.0, float(self.get_parameter('estop_rate_hz').value))
        # The launch file already loaded this profile into the planner and controller.
        self._profile = str(self.get_parameter('profile').value)
        if self._profile not in VALID_PROFILES:
            raise ValueError(
                f"Invalid profile '{self._profile}'; use one of {', '.join(VALID_PROFILES)}")

        self._estop_lock = threading.Lock()
        self._estop_active = False

        self._srv_group = MutuallyExclusiveCallbackGroup()
        self._cli_group = ReentrantCallbackGroup()
        self._sub_group = ReentrantCallbackGroup()

        self._mission_stop_cli = self.create_client(
            Trigger, '/mission/stop', callback_group=self._cli_group
        )
        self._set_pose_cli = self.create_client(
            SetPose, '/set_pose', callback_group=self._cli_group
        )
        self._world_reset_cli = self.create_client(
            Trigger, '/world_model/reset', callback_group=self._cli_group
        )
        self._eval_reset_cli = self.create_client(
            Trigger, '/eval/reset', callback_group=self._cli_group
        )
        self._mission_reset_cli = self.create_client(
            Trigger, '/mission/reset', callback_group=self._cli_group
        )
        self._sim_reset_cli = self.create_client(
            Trigger, '/sim/reset_pose', callback_group=self._cli_group
        )

        self._profile_clis = {
            node: self.create_client(
                SetParameters, f'{node}/set_parameters', callback_group=self._cli_group)
            for node in PROFILE_TARGETS
        }
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._profile_pub = self.create_publisher(String, '/optimus/profile', latched_qos)
        self._profile_pub.publish(String(data=self._profile))
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._reset_srv = self.create_service(
            Trigger,
            '/optimus/reset_run',
            self._reset_run_cb,
            callback_group=self._srv_group,
        )

        self._estop_pub = None
        self._estop_timer = None
        self._status_sub = None
        if self._manage_estop:
            estop_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            status_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._estop_pub = self.create_publisher(Bool, '/safety/estop_active', estop_qos)
            self._status_sub = self.create_subscription(
                MissionStatus,
                '/mission/status',
                self._status_cb,
                status_qos,
                callback_group=self._sub_group,
            )
            self._estop_timer = self.create_timer(
                1.0 / estop_rate_hz,
                self._publish_estop,
                callback_group=self._sub_group,
            )

        self.get_logger().info(
            f'supervisor_node ready (sim_mode={self._sim_mode}, '
            f'sim_backend={self._sim_backend}, '
            f'manage_estop={self._manage_estop}, task={self._task}, profile={self._profile})'
        )

    def _status_cb(self, msg: MissionStatus) -> None:
        with self._estop_lock:
            self._estop_active = next_estop_state(int(msg.state), self._estop_active)

    def _publish_estop(self) -> None:
        if self._estop_pub is None:
            return
        with self._estop_lock:
            active = self._estop_active
        self._estop_pub.publish(Bool(data=active))

    def _call_service(self, client, request, label: str, timeout_s: float = 2.0) -> str:
        if not client.wait_for_service(timeout_sec=0.2):
            return f'{label}:unavailable'
        done_event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _fut: done_event.set())
        if not done_event.wait(timeout=timeout_s):
            return f'{label}:timeout'
        exc = future.exception()
        if exc is not None:
            return f'{label}:error({exc})'
        return f'{label}:ok'

    def _on_set_parameters(self, params) -> SetParametersResult:
        """Apply a new speed profile before accepting the profile parameter."""
        for param in params:
            if param.name != 'profile':
                continue
            profile = str(param.value)
            ok, reason = self._apply_profile(profile)
            if not ok:
                self.get_logger().warn(f'Profile {profile} not applied: {reason}')
                return SetParametersResult(successful=False, reason=reason)
            self._profile = profile
            self._profile_pub.publish(String(data=profile))
            self.get_logger().info(f'Profile -> {profile} ({reason})')
        return SetParametersResult(successful=True)

    def _apply_profile(self, profile: str) -> Tuple[bool, str]:
        """
        Load a profile and set it on the running planner and controller.

        Nodes that are not running (dev modes) are skipped; any running node that
        rejects or does not answer fails the switch.
        """
        try:
            per_node = load_profile(profile)
        except (OSError, ValueError) as exc:
            return False, str(exc)
        applied, skipped = [], []
        for node, params in per_node.items():
            client = self._profile_clis.get(node)
            if client is None:
                return False, f'{node} is not a profile target'
            if not client.wait_for_service(timeout_sec=0.2):
                skipped.append(node)
                continue
            done = threading.Event()
            future = client.call_async(SetParameters.Request(parameters=params))
            future.add_done_callback(lambda _fut: done.set())
            if not done.wait(timeout=2.0):
                return False, f'{node} did not answer'
            if future.exception() is not None:
                return False, f'{node}: {future.exception()}'
            failed = [
                f'{p.name} ({r.reason})'
                for p, r in zip(params, future.result().results) if not r.successful
            ]
            if failed:
                return False, f'{node} rejected {", ".join(failed)}'
            applied.append(node)
        if not applied:
            return False, 'planner and controller are not running'
        summary = f'applied to {", ".join(applied)}'
        if skipped:
            summary += f'; not running: {", ".join(skipped)}'
        return True, summary

    def _teleport_gazebo(self) -> str:
        world_name = f'task{self._task}_world'
        cmd = build_gazebo_teleport_command(
            world_name,
            self._robot_name,
            self._spawn_x,
            self._spawn_y,
            self._spawn_z,
            self._spawn_yaw,
        )
        if cmd is None:
            return 'gazebo:no_cli'
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=3.0)
            if res.returncode == 0:
                return 'gazebo:ok'
            return f'gazebo:rc={res.returncode}'
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f'gazebo:error({exc})'

    def _reset_run_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Execute strict ordered reset across mission, sim pose, EKF, world model, and eval."""
        steps: List[str] = []
        steps.append(self._call_service(self._mission_stop_cli, Trigger.Request(), 'mission_stop'))

        if self._sim_mode:
            backend = select_sim_reset_backend(
                self._sim_backend, self._sim_reset_cli.service_is_ready()
            )
            if backend == 'mujoco':
                steps.append(
                    self._call_service(
                        self._sim_reset_cli, Trigger.Request(), 'mujoco_reset'
                    )
                )
            else:
                steps.append(self._teleport_gazebo())
            time.sleep(0.1)

        set_pose_req = make_set_pose_request(self._spawn_x, self._spawn_y, self._spawn_yaw)
        steps.append(self._call_service(self._set_pose_cli, set_pose_req, 'ekf_set_pose'))
        # Allow ekf_filter_node to publish the zeroed /odometry/filtered sample
        # before world_model_node snapshots T_run_origin in /world_model/reset.
        time.sleep(0.15)
        steps.append(
            self._call_service(self._world_reset_cli, Trigger.Request(), 'world_model_reset')
        )
        steps.append(self._call_service(self._eval_reset_cli, Trigger.Request(), 'eval_reset'))
        steps.append(
            self._call_service(self._mission_reset_cli, Trigger.Request(), 'mission_reset')
        )

        with self._estop_lock:
            self._estop_active = False

        summary = ', '.join(steps)
        self.get_logger().info(f'/optimus/reset_run -> {summary}')
        response.success = True
        response.message = summary
        return response


def main(args=None) -> None:
    """Entry point for supervisor_node."""
    rclpy.init(args=args)
    node = SupervisorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
