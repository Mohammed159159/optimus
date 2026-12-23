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

"""Thin ROS 2 node wrapping MujocoSimCore with Gazebo-equivalent topics and services."""

import array
import os
from pathlib import Path
import sys
import threading
import time
from typing import Optional

# Ensure headless EGL offscreen rendering when headless:=true is passed via ROS args
# before `import mujoco` initializes GL bindings.
if 'MUJOCO_GL' not in os.environ and any('headless:=true' in arg for arg in sys.argv):
    os.environ['MUJOCO_GL'] = 'egl'

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from builtin_interfaces.msg import Time as RosTime  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
import mujoco.viewer  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    HistoryPolicy,
    QoSProfile,
    qos_profile_sensor_data,
    ReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

# Support importing sibling mujoco_sim_core.py both from install/lib/<pkg>/ and source scripts/
_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mujoco_sim_core import MujocoSimCore  # noqa: E402


def _ros_stamp(sim_time_s: float) -> RosTime:
    """Convert floating-point simulation seconds into builtin_interfaces/Time."""
    sec = int(sim_time_s)
    nanosec = int(round((sim_time_s - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    msg = RosTime()
    msg.sec = max(0, sec)
    msg.nanosec = max(0, nanosec)
    return msg


class MujocoSimNode(Node):
    """ROS 2 simulator node exposing Gazebo-compatible topics and /sim/reset_pose."""

    def __init__(self) -> None:
        """Declare parameters, initialize MujocoSimCore, and create pubs/subs/services."""
        super().__init__('mujoco_sim_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('world_file', '')
        self.declare_parameter('robot_file', '')
        self.declare_parameter('headless', False)
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('real_time_factor', 1.0)
        self.declare_parameter('enable_camera', True)
        self.declare_parameter('wheel_radius', 0.0418)
        self.declare_parameter('wheel_separation', 0.273)

        task = int(self.get_parameter('task').value)
        world_file = str(self.get_parameter('world_file').value).strip()
        robot_file = str(self.get_parameter('robot_file').value).strip()
        self.headless = bool(self.get_parameter('headless').value)
        spawn_x = float(self.get_parameter('spawn_x').value)
        spawn_y = float(self.get_parameter('spawn_y').value)
        spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self.real_time_factor = max(0.05, float(self.get_parameter('real_time_factor').value))
        self.enable_camera = bool(self.get_parameter('enable_camera').value)
        wheel_radius = float(self.get_parameter('wheel_radius').value)
        wheel_separation = float(self.get_parameter('wheel_separation').value)

        if not world_file:
            sim_pkg = get_package_share_directory('optimus_simulation')
            world_file = str(Path(sim_pkg) / 'worlds' / 'mujoco' / f'task{task}_world.xml')
        if not robot_file:
            desc_pkg = get_package_share_directory('optimus_description')
            robot_file = str(Path(desc_pkg) / 'mjcf' / 'optimus.xml')

        self.core = MujocoSimCore(
            world_xml=world_file,
            robot_xml=robot_file,
            spawn_x=spawn_x,
            spawn_y=spawn_y,
            spawn_yaw=spawn_yaw,
            enable_camera=self.enable_camera,
            wheel_radius=wheel_radius,
            wheel_separation=wheel_separation,
        )

        clock_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._clock_pub = self.create_publisher(Clock, '/clock', clock_qos)
        self._wheel_odom_pub = self.create_publisher(Odometry, '/wheel/odom', reliable_qos)
        self._gt_odom_pub = self.create_publisher(Odometry, '/ground_truth/odom', reliable_qos)
        self._joint_pub = self.create_publisher(JointState, '/joint_states', reliable_qos)
        self._imu_pub = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self._rgb_pub = self.create_publisher(
            Image, '/camera/image_raw', qos_profile_sensor_data
        )
        self._depth_pub = self.create_publisher(
            Image, '/camera/depth/image_raw', qos_profile_sensor_data
        )
        self._cam_info_pub = self.create_publisher(
            CameraInfo, '/camera/camera_info', qos_profile_sensor_data
        )

        self._cmd_lock = threading.Lock()
        self._cmd_vx = 0.0
        self._cmd_wz = 0.0
        self._cmd_wall_time = 0.0
        self._cmd_timeout_s = 0.5

        self._reset_lock = threading.Lock()
        self._reset_requested = False
        self._reset_done_event = threading.Event()

        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._cmd_cb, reliable_qos
        )
        self._reset_srv = self.create_service(
            Trigger, '/sim/reset_pose', self._reset_pose_cb
        )

        self._cam_info_template = self._build_camera_info_template()
        self.get_logger().info(
            f'mujoco_sim_node ready (task={task}, headless={self.headless}, '
            f'enable_camera={self.enable_camera}, MUJOCO_GL={os.environ.get("MUJOCO_GL", "auto")})'
        )

    def _build_camera_info_template(self) -> CameraInfo:
        """Pre-populate pinhole CameraInfo intrinsics from MujocoSimCore."""
        intr = self.core.camera_intrinsics()
        msg = CameraInfo()
        msg.header.frame_id = 'camera_optical_frame'
        msg.width = intr.width
        msg.height = intr.height
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.k = [
            intr.fx, 0.0, intr.cx,
            0.0, intr.fy, intr.cy,
            0.0, 0.0, 1.0,
        ]
        msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ]
        msg.p = [
            intr.fx, 0.0, intr.cx, 0.0,
            0.0, intr.fy, intr.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return msg

    def _cmd_cb(self, msg: Twist) -> None:
        """Store incoming /cmd_vel target."""
        with self._cmd_lock:
            self._cmd_vx = float(msg.linear.x)
            self._cmd_wz = float(msg.angular.z)
            self._cmd_wall_time = time.monotonic()

    def _reset_pose_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Request a synchronous physics reset on the main simulation thread."""
        with self._reset_lock:
            self._reset_done_event.clear()
            self._reset_requested = True
        if not self._reset_done_event.wait(timeout=2.0):
            response.success = False
            response.message = 'MuJoCo pose reset timed out'
            return response
        response.success = True
        response.message = 'MuJoCo robot pose reset to spawn'
        return response

    def _apply_pending_reset_and_cmd(self) -> None:
        """Handle queued reset and apply active /cmd_vel (with 0.5 s watchdog)."""
        do_reset = False
        with self._reset_lock:
            if self._reset_requested:
                do_reset = True
                self._reset_requested = False

        if do_reset:
            self.core.reset_pose()
            with self._cmd_lock:
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
            self._reset_done_event.set()

        now = time.monotonic()
        with self._cmd_lock:
            if (now - self._cmd_wall_time) > self._cmd_timeout_s:
                vx, wz = 0.0, 0.0
            else:
                vx, wz = self._cmd_vx, self._cmd_wz
        self.core.set_cmd_vel(vx, wz)

    def _publish_clock(self, stamp: RosTime) -> None:
        msg = Clock()
        msg.clock = stamp
        self._clock_pub.publish(msg)

    def _publish_odoms_and_joints(self, stamp: RosTime) -> None:
        wheel = self.core.get_wheel_odom()
        gt = self.core.get_ground_truth_odom()
        js = self.core.get_joint_states()

        for pub, sample in ((self._wheel_odom_pub, wheel), (self._gt_odom_pub, gt)):
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.position.x = sample.x
            odom.pose.pose.position.y = sample.y
            odom.pose.pose.position.z = sample.z
            odom.pose.pose.orientation.x = sample.qx
            odom.pose.pose.orientation.y = sample.qy
            odom.pose.pose.orientation.z = sample.qz
            odom.pose.pose.orientation.w = sample.qw
            odom.twist.twist.linear.x = sample.vx
            odom.twist.twist.linear.y = sample.vy
            odom.twist.twist.angular.z = sample.wz
            pub.publish(odom)

        joint_msg = JointState()
        joint_msg.header.stamp = stamp
        joint_msg.name = ['left_wheel_joint', 'right_wheel_joint']
        joint_msg.position = [js.left_pos, js.right_pos]
        joint_msg.velocity = [js.left_vel, js.right_vel]
        self._joint_pub.publish(joint_msg)

    def _publish_imu(self, stamp: RosTime) -> None:
        sample = self.core.get_imu(add_noise=True)
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = 'imu_link'
        msg.orientation.x = sample.qx
        msg.orientation.y = sample.qy
        msg.orientation.z = sample.qz
        msg.orientation.w = sample.qw
        msg.angular_velocity.x = sample.wx
        msg.angular_velocity.y = sample.wy
        msg.angular_velocity.z = sample.wz
        msg.linear_acceleration.x = sample.ax
        msg.linear_acceleration.y = sample.ay
        msg.linear_acceleration.z = sample.az
        self._imu_pub.publish(msg)

    @staticmethod
    def _pack_image_msg(
        stamp: RosTime,
        height: int,
        width: int,
        encoding: str,
        step: int,
        payload: bytes,
    ) -> Image:
        """Build a sensor_msgs/Image using array('B') to skip Python per-byte checks."""
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_optical_frame'
        msg.height = height
        msg.width = width
        msg.encoding = encoding
        msg.is_bigendian = 0
        msg.step = step
        buf = array.array('B')
        buf.frombytes(payload)
        msg.data = buf
        return msg

    def _publish_camera(self, stamp: RosTime) -> None:
        if not self.enable_camera:
            return
        # Only pay offscreen rendering cost when a downstream subscriber exists
        need_rgb = self._rgb_pub.get_subscription_count() > 0
        need_depth = self._depth_pub.get_subscription_count() > 0
        need_info = self._cam_info_pub.get_subscription_count() > 0
        if not (need_rgb or need_depth or need_info):
            return

        if need_rgb or need_depth:
            rgb, depth = self.core.render_rgbd(add_noise=True)
            if need_rgb:
                self._rgb_pub.publish(
                    self._pack_image_msg(
                        stamp, rgb.shape[0], rgb.shape[1], 'rgb8', rgb.shape[1] * 3,
                        rgb.tobytes(),
                    )
                )
            if need_depth:
                depth_f32 = np.ascontiguousarray(depth, dtype=np.float32)
                self._depth_pub.publish(
                    self._pack_image_msg(
                        stamp, depth_f32.shape[0], depth_f32.shape[1], '32FC1',
                        depth_f32.shape[1] * 4, depth_f32.tobytes(),
                    )
                )

        if need_info:
            info = self._cam_info_template
            info.header.stamp = stamp
            self._cam_info_pub.publish(info)

    def run_sim_loop(self) -> None:
        """Run physics, publishing, and optional viewer on the GL-owning main thread."""
        dt = self.core.timestep  # 0.001 s
        steps_per_tick = max(1, int(round(0.01 / dt)))  # 100 Hz sim-tick cadence
        tick_sim_dt = steps_per_tick * dt

        viewer: Optional[mujoco.viewer.Handle] = None
        if not self.headless:
            viewer = mujoco.viewer.launch_passive(self.core.model, self.core.data)

        tick_count = 0
        next_wall = time.monotonic()
        try:
            while rclpy.ok():
                if viewer is not None and not viewer.is_running():
                    break

                self._apply_pending_reset_and_cmd()
                self.core.step(steps_per_tick)
                tick_count += 1

                stamp = _ros_stamp(self.core.sim_time)
                # 100 Hz: /clock and /imu/data
                self._publish_clock(stamp)
                self._publish_imu(stamp)

                # 50 Hz: /wheel/odom, /ground_truth/odom, /joint_states
                if tick_count % 2 == 0:
                    self._publish_odoms_and_joints(stamp)

                # ~33 Hz: /camera/* (closest integer divider to 30 Hz at 100 Hz ticks)
                if tick_count % 3 == 0:
                    self._publish_camera(stamp)
                    if viewer is not None:
                        viewer.sync()

                next_wall += tick_sim_dt / self.real_time_factor
                sleep_s = next_wall - time.monotonic()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                elif sleep_s < -0.1:
                    # Resync if host lagged behind real time
                    next_wall = time.monotonic()
        finally:
            if viewer is not None:
                viewer.close()
            self.core.close()


def main(args=None) -> None:
    """Entry point for mujoco_sim_node."""
    rclpy.init(args=args)
    node = MujocoSimNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.run_sim_loop()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
