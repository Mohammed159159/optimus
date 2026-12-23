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

"""Pure-Python MuJoCo simulation core for Optimus AMR (zero ROS 2 imports)."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Optional, Tuple

import mujoco
import numpy as np


def _normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class OdometrySample:
    """2D/3D pose and body-frame twist sample."""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    vx: float
    vy: float
    wz: float


@dataclass(frozen=True)
class ImuSample:
    """IMU orientation (x, y, z, w), angular velocity, and linear acceleration."""

    qx: float
    qy: float
    qz: float
    qw: float
    wx: float
    wy: float
    wz: float
    ax: float
    ay: float
    az: float


@dataclass(frozen=True)
class JointStateSample:
    """Wheel joint positions [rad] and velocities [rad/s]."""

    left_pos: float
    right_pos: float
    left_vel: float
    right_vel: float


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics matching sensor_msgs/CameraInfo."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


class MujocoSimCore:
    """Pure-Python MuJoCo physics, sensor, and RGB-D rendering engine."""

    def __init__(
        self,
        world_xml: str,
        robot_xml: str,
        spawn_x: float = 0.0,
        spawn_y: float = 0.0,
        spawn_yaw: float = 0.0,
        enable_camera: bool = True,
        wheel_radius: float = 0.0418,
        wheel_separation: float = 0.273,
        camera_width: int = 640,
        camera_height: int = 480,
        camera_near_m: float = 0.10,
        camera_far_m: float = 10.0,
        gyro_noise_std: float = 0.002,
        accel_noise_std: float = 0.020,
        rgb_noise_std: float = 0.005,
        noise_seed: Optional[int] = 42,
    ) -> None:
        """Compile world + robot MJCF via MjSpec and initialize simulation state."""
        world_path = Path(world_xml)
        robot_path = Path(robot_xml)
        if not world_path.is_file():
            raise FileNotFoundError(f'MuJoCo world XML not found: {world_path}')
        if not robot_path.is_file():
            raise FileNotFoundError(f'MuJoCo robot XML not found: {robot_path}')

        self._spawn_x = float(spawn_x)
        self._spawn_y = float(spawn_y)
        self._spawn_yaw = float(spawn_yaw)
        self._enable_camera = bool(enable_camera)
        self._wheel_radius = float(wheel_radius)
        self._wheel_separation = float(wheel_separation)
        self._cam_width = int(camera_width)
        self._cam_height = int(camera_height)
        self._cam_near = float(camera_near_m)
        self._cam_far = float(camera_far_m)
        self._gyro_std = float(gyro_noise_std)
        self._accel_std = float(accel_noise_std)
        self._rgb_std = float(rgb_noise_std)
        self._rng = np.random.default_rng(noise_seed)

        world_spec = mujoco.MjSpec.from_file(str(world_path))
        robot_spec = mujoco.MjSpec.from_file(str(robot_path))
        robot_body = robot_spec.body('optimus')
        if robot_body is None:
            raise ValueError(f"Body 'optimus' not found in {robot_path}")

        spawn_frame = world_spec.worldbody.add_frame(
            name='optimus_spawn',
            pos=[self._spawn_x, self._spawn_y, 0.0],
            quat=[
                math.cos(0.5 * self._spawn_yaw),
                0.0,
                0.0,
                math.sin(0.5 * self._spawn_yaw),
            ],
        )
        attached = spawn_frame.attach_body(robot_body, '', '')
        attached.add_freejoint(name='optimus_freejoint')

        self.model = world_spec.compile()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self._initial_qpos = self.data.qpos.copy()

        # Cache model IDs & addresses
        self._robot_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, 'optimus'
        )
        self._left_jnt_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, 'left_wheel_joint'
        )
        self._right_jnt_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, 'right_wheel_joint'
        )
        self._left_act_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'left_wheel_vel'
        )
        self._right_act_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'right_wheel_vel'
        )
        self._cam_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_CAMERA, 'rgbd_camera'
        )
        self._gyro_adr, self._gyro_dim = self._sensor_slice('imu_gyro')
        self._accel_adr, self._accel_dim = self._sensor_slice('imu_accel')
        self._quat_adr, self._quat_dim = self._sensor_slice('imu_quat')

        self._left_qpos_adr = int(self.model.jnt_qposadr[self._left_jnt_id])
        self._right_qpos_adr = int(self.model.jnt_qposadr[self._right_jnt_id])
        self._left_dof_adr = int(self.model.jnt_dofadr[self._left_jnt_id])
        self._right_dof_adr = int(self.model.jnt_dofadr[self._right_jnt_id])

        # Monotonic simulation clock offset across resets
        self._time_offset = 0.0

        # RK2 wheel odometry integrator state (starts at odom origin)
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._prev_q_left = float(self.data.qpos[self._left_qpos_adr])
        self._prev_q_right = float(self.data.qpos[self._right_qpos_adr])

        # Lazily initialized on the GL-owning thread
        self._renderer: Optional[mujoco.Renderer] = None
        # The forward camera cannot see the robot itself; skip its detailed CAD meshes.
        self._camera_scene = mujoco.MjvOption()
        self._camera_scene.geomgroup[2] = 0
        self._vel_buf = np.zeros(6, dtype=np.float64)
        self._rgb_noise_pad = 32
        self._rgb_noise_pool: Optional[np.ndarray] = None
        if self._enable_camera and self._rgb_std > 0.0:
            pool_shape = (
                self._cam_height + self._rgb_noise_pad,
                self._cam_width + self._rgb_noise_pad,
                3,
            )
            self._rgb_noise_pool = np.rint(
                self._rng.normal(0.0, self._rgb_std * 255.0, size=pool_shape)
            ).astype(np.int16)

    def _sensor_slice(self, name: str) -> Tuple[int, int]:
        """Return (start_address, dimension) for a named MuJoCo sensor."""
        sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        if sid < 0:
            raise ValueError(f"MuJoCo sensor '{name}' not found")
        return int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid])

    @property
    def timestep(self) -> float:
        """Return physics integration step size [s]."""
        return float(self.model.opt.timestep)

    @property
    def sim_time(self) -> float:
        """Return monotonic simulation time [s] across resets."""
        return self._time_offset + float(self.data.time)

    def set_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        """Convert body twist (v, omega) to left/right wheel angular velocities."""
        half_sep = 0.5 * self._wheel_separation
        v_left = (float(linear_x) - float(angular_z) * half_sep) / self._wheel_radius
        v_right = (float(linear_x) + float(angular_z) * half_sep) / self._wheel_radius
        self.data.ctrl[self._left_act_id] = v_left
        self.data.ctrl[self._right_act_id] = v_right

    def step(self, n_steps: int = 1) -> None:
        """Advance MuJoCo physics by n_steps and integrate RK2 wheel odometry."""
        for _ in range(int(n_steps)):
            mujoco.mj_step(self.model, self.data)
            q_left = float(self.data.qpos[self._left_qpos_adr])
            q_right = float(self.data.qpos[self._right_qpos_adr])

            dl = (q_left - self._prev_q_left) * self._wheel_radius
            dr = (q_right - self._prev_q_right) * self._wheel_radius
            self._prev_q_left = q_left
            self._prev_q_right = q_right

            ds = 0.5 * (dl + dr)
            dyaw = (dr - dl) / self._wheel_separation
            mid_yaw = self._odom_yaw + 0.5 * dyaw
            self._odom_x += ds * math.cos(mid_yaw)
            self._odom_y += ds * math.sin(mid_yaw)
            self._odom_yaw = _normalize_angle(self._odom_yaw + dyaw)

    def get_ground_truth_odom(self) -> OdometrySample:
        """Return ground-truth body pose in world and twist in body frame."""
        pos = self.data.xpos[self._robot_body_id]
        quat = self.data.xquat[self._robot_body_id]  # MuJoCo [w, x, y, z]
        mujoco.mj_objectVelocity(
            self.model,
            self.data,
            mujoco.mjtObj.mjOBJ_BODY,
            self._robot_body_id,
            self._vel_buf,
            1,  # local body frame
        )
        return OdometrySample(
            x=float(pos[0]),
            y=float(pos[1]),
            z=float(pos[2]),
            qx=float(quat[1]),
            qy=float(quat[2]),
            qz=float(quat[3]),
            qw=float(quat[0]),
            vx=float(self._vel_buf[3]),
            vy=float(self._vel_buf[4]),
            wz=float(self._vel_buf[2]),
        )

    def get_wheel_odom(self) -> OdometrySample:
        """Return RK2-integrated wheel odometry matching DiffDrive output."""
        v_left = float(self.data.qvel[self._left_dof_adr]) * self._wheel_radius
        v_right = float(self.data.qvel[self._right_dof_adr]) * self._wheel_radius
        vx = 0.5 * (v_left + v_right)
        wz = (v_right - v_left) / self._wheel_separation
        return OdometrySample(
            x=self._odom_x,
            y=self._odom_y,
            z=0.0,
            qx=0.0,
            qy=0.0,
            qz=math.sin(0.5 * self._odom_yaw),
            qw=math.cos(0.5 * self._odom_yaw),
            vx=vx,
            vy=0.0,
            wz=wz,
        )

    def get_joint_states(self) -> JointStateSample:
        """Return current drive wheel joint angles and angular velocities."""
        return JointStateSample(
            left_pos=float(self.data.qpos[self._left_qpos_adr]),
            right_pos=float(self.data.qpos[self._right_qpos_adr]),
            left_vel=float(self.data.qvel[self._left_dof_adr]),
            right_vel=float(self.data.qvel[self._right_dof_adr]),
        )

    def get_imu(self, add_noise: bool = True) -> ImuSample:
        """Return IMU orientation (x, y, z, w), angular velocity, and linear acceleration."""
        q = self.data.sensordata[self._quat_adr:self._quat_adr + self._quat_dim]
        gyro = self.data.sensordata[self._gyro_adr:self._gyro_adr + self._gyro_dim].copy()
        accel = self.data.sensordata[self._accel_adr:self._accel_adr + self._accel_dim].copy()

        if add_noise:
            if self._gyro_std > 0.0:
                gyro += self._rng.normal(0.0, self._gyro_std, size=3)
            if self._accel_std > 0.0:
                accel += self._rng.normal(0.0, self._accel_std, size=3)

        return ImuSample(
            qx=float(q[1]),
            qy=float(q[2]),
            qz=float(q[3]),
            qw=float(q[0]),
            wx=float(gyro[0]),
            wy=float(gyro[1]),
            wz=float(gyro[2]),
            ax=float(accel[0]),
            ay=float(accel[1]),
            az=float(accel[2]),
        )

    def camera_intrinsics(self) -> CameraIntrinsics:
        """Compute pinhole intrinsics (fx, fy, cx, cy) from MuJoCo camera fovy."""
        fovy_rad = math.radians(float(self.model.cam_fovy[self._cam_id]))
        fy = (0.5 * self._cam_height) / math.tan(0.5 * fovy_rad)
        return CameraIntrinsics(
            width=self._cam_width,
            height=self._cam_height,
            fx=fy,
            fy=fy,
            cx=0.5 * self._cam_width,
            cy=0.5 * self._cam_height,
        )

    def render_rgbd(self, add_noise: bool = True) -> Tuple[np.ndarray, np.ndarray]:
        """Render RGB (H, W, 3 uint8) and metric depth (H, W float32 meters)."""
        if not self._enable_camera:
            raise RuntimeError('render_rgbd() called with enable_camera=False')
        if self._renderer is None:
            self._renderer = mujoco.Renderer(
                self.model, height=self._cam_height, width=self._cam_width
            )

        self._renderer.disable_depth_rendering()
        self._renderer.update_scene(
            self.data, camera='rgbd_camera', scene_option=self._camera_scene)
        rgb = self._renderer.render().copy()
        if add_noise and self._rgb_noise_pool is not None:
            dy = int(self._rng.integers(0, self._rgb_noise_pad))
            dx = int(self._rng.integers(0, self._rgb_noise_pad))
            noise = self._rgb_noise_pool[dy:dy + self._cam_height, dx:dx + self._cam_width]
            rgb = np.clip(rgb.astype(np.int16) + noise, 0, 255).astype(np.uint8)

        self._renderer.enable_depth_rendering()
        self._renderer.update_scene(
            self.data, camera='rgbd_camera', scene_option=self._camera_scene)
        depth = self._renderer.render().copy().astype(np.float32)
        self._renderer.disable_depth_rendering()

        invalid = (~np.isfinite(depth)) | (depth < self._cam_near) | (depth > self._cam_far)
        depth[invalid] = np.inf
        return rgb, depth

    def reset_pose(self) -> None:
        """Reset robot pose, velocities, and wheel odom while keeping clock monotonic."""
        self._time_offset += float(self.data.time)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self._initial_qpos
        mujoco.mj_forward(self.model, self.data)

        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._prev_q_left = float(self.data.qpos[self._left_qpos_adr])
        self._prev_q_right = float(self.data.qpos[self._right_qpos_adr])

    def close(self) -> None:
        """Release offscreen OpenGL renderer resources."""
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
