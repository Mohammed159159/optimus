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

"""L1 unit tests for pure-Python MujocoSimCore (no ROS 2 runtime required)."""

import math
import os
from pathlib import Path
import sys

# Ensure headless EGL offscreen rendering before importing mujoco
os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np  # noqa: E402
import pytest  # noqa: E402

_SIM_PKG_ROOT = Path(__file__).resolve().parent.parent
_SCRIPTS_DIR = _SIM_PKG_ROOT / 'scripts'
if str(_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS_DIR))

from mujoco_sim_core import MujocoSimCore  # noqa: E402

_ROBOT_XML = (
    _SIM_PKG_ROOT.parent / 'optimus_description' / 'mjcf' / 'optimus.xml'
)
_TASK1_WORLD = _SIM_PKG_ROOT / 'worlds' / 'mujoco' / 'task1_world.xml'
_TASK2_WORLD = _SIM_PKG_ROOT / 'worlds' / 'mujoco' / 'task2_world.xml'


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


@pytest.mark.parametrize('world_xml', [_TASK1_WORLD, _TASK2_WORLD])
def test_compile_and_static_stability(world_xml: Path) -> None:
    """Both Task 1 and Task 2 MJCF scenes compile and settle stably at rest."""
    sim = MujocoSimCore(
        world_xml=str(world_xml),
        robot_xml=str(_ROBOT_XML),
        enable_camera=False,
    )
    try:
        sim.step(500)
        gt = sim.get_ground_truth_odom()
        assert abs(gt.x) < 0.01
        assert abs(gt.y) < 0.01
        assert abs(gt.z) < 0.01
        imu = sim.get_imu(add_noise=False)
        assert abs(imu.az - 9.81) < 0.05
    finally:
        sim.close()


def test_diff_drive_forward_and_turn() -> None:
    """Forward and in-place angular commands produce expected motion, odom, and IMU gyro."""
    sim = MujocoSimCore(
        world_xml=str(_TASK1_WORLD),
        robot_xml=str(_ROBOT_XML),
        enable_camera=False,
    )
    try:
        sim.step(100)  # settle
        sim.set_cmd_vel(0.5, 0.0)
        sim.step(1000)  # 1.0 s forward
        gt = sim.get_ground_truth_odom()
        wheel = sim.get_wheel_odom()
        assert gt.x > 0.35
        assert abs(gt.y) < 0.03
        assert abs(wheel.x - gt.x) < 0.08

        sim.set_cmd_vel(0.0, 1.0)
        sim.step(600)  # 0.6 s turn
        gt_turn = sim.get_ground_truth_odom()
        imu_turn = sim.get_imu(add_noise=False)
        yaw = _yaw_from_quat(gt_turn.qx, gt_turn.qy, gt_turn.qz, gt_turn.qw)
        assert yaw > 0.35
        assert imu_turn.wz > 0.5
    finally:
        sim.close()


def test_rgbd_rendering_and_obstacle_depth() -> None:
    """Offscreen RGB-D rendering sees lane floor and Task 2 obstacle 1 at ~3.8-4.0 m."""
    sim = MujocoSimCore(
        world_xml=str(_TASK2_WORLD),
        robot_xml=str(_ROBOT_XML),
        enable_camera=True,
    )
    try:
        sim.step(100)
        intr = sim.camera_intrinsics()
        assert intr.width == 640
        assert intr.height == 480
        assert 450.0 < intr.fx < 465.0

        rgb, depth = sim.render_rgbd(add_noise=False)
        assert rgb.shape == (480, 640, 3)
        assert rgb.dtype == np.uint8
        assert depth.shape == (480, 640)
        assert depth.dtype == np.float32

        # Upper-center crop where obstacle_1_box (x=4.0) projects in 18-deg pitched camera
        center_depth = depth[96:109, 312:336]
        finite = center_depth[np.isfinite(center_depth)]
        assert finite.size > 50
        min_d = float(np.min(finite))
        assert 3.35 < min_d < 3.60  # (3.88 - 0.292) * cos(18 deg) = 3.41
    finally:
        sim.close()


def test_reset_pose_restores_origin_and_keeps_clock_monotonic() -> None:
    """reset_pose() snaps robot back to origin with zero vel and monotonic sim_time."""
    sim = MujocoSimCore(
        world_xml=str(_TASK1_WORLD),
        robot_xml=str(_ROBOT_XML),
        enable_camera=False,
    )
    try:
        sim.set_cmd_vel(0.5, 0.3)
        sim.step(600)
        t_before = sim.sim_time
        assert sim.get_ground_truth_odom().x > 0.10

        sim.reset_pose()
        t_after = sim.sim_time
        assert t_after >= t_before
        gt = sim.get_ground_truth_odom()
        wheel = sim.get_wheel_odom()
        assert abs(gt.x) < 1e-4
        assert abs(gt.y) < 1e-4
        assert abs(gt.vx) < 1e-4
        assert abs(wheel.x) < 1e-4
        assert abs(wheel.y) < 1e-4

        sim.step(100)
        assert sim.sim_time > t_after
    finally:
        sim.close()
