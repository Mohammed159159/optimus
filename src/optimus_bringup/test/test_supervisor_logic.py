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

"""Unit tests for supervisor_node pure helper logic."""

import math

from optimus_bringup.supervisor_node import (
    build_gazebo_teleport_command,
    make_set_pose_request,
    next_estop_state,
    select_sim_reset_backend,
)
from optimus_interfaces.msg import MissionStatus


def test_next_estop_state_latches_on_stop_and_error() -> None:
    """STOPPED and ERROR must assert the E-stop lock."""
    assert next_estop_state(MissionStatus.STATE_STOPPED, False) is True
    assert next_estop_state(MissionStatus.STATE_ERROR, False) is True


def test_next_estop_state_clears_on_ready_and_driving() -> None:
    """READY and active driving states must clear the sim E-stop lock."""
    for state in (
        MissionStatus.STATE_READY,
        MissionStatus.STATE_FOLLOW_RIGHT,
        MissionStatus.STATE_SWITCH_LEFT,
        MissionStatus.STATE_FOLLOW_LEFT,
        MissionStatus.STATE_SWITCH_RIGHT,
        MissionStatus.STATE_FINISH,
    ):
        assert next_estop_state(state, True) is False


def test_next_estop_state_preserves_idle() -> None:
    """IDLE preserves current E-stop value."""
    assert next_estop_state(MissionStatus.STATE_IDLE, False) is False
    assert next_estop_state(MissionStatus.STATE_IDLE, True) is True


def test_build_gazebo_teleport_command_prefers_ign() -> None:
    """Gazebo teleport command formats world name and quaternion correctly."""
    cmd = build_gazebo_teleport_command(
        'task2_world', 'optimus', 0.0, 0.0, 0.01, 0.0, ign_bin='/usr/bin/ign', gz_bin=''
    )
    assert cmd is not None
    assert cmd[0] == '/usr/bin/ign'
    assert '/world/task2_world/set_pose' in cmd
    assert 'ignition.msgs.Pose' in cmd


def test_build_gazebo_teleport_command_none_without_cli() -> None:
    """Returns None when neither ign nor gz CLI is present."""
    assert build_gazebo_teleport_command(
        'task1_world', 'optimus', 0.0, 0.0, 0.01, 0.0, ign_bin='', gz_bin=''
    ) is None


def test_make_set_pose_request() -> None:
    """Create a SetPose request using odom frame and yaw quaternion."""
    req = make_set_pose_request(1.5, -0.2, math.pi / 2.0)
    assert req.pose.header.frame_id == 'odom'
    assert req.pose.pose.pose.position.x == 1.5
    assert req.pose.pose.pose.position.y == -0.2
    assert math.isclose(req.pose.pose.pose.orientation.z, math.sin(math.pi / 4.0), rel_tol=1e-6)
    assert math.isclose(req.pose.pose.pose.orientation.w, math.cos(math.pi / 4.0), rel_tol=1e-6)


def test_select_sim_reset_backend_mujoco_param() -> None:
    """Returns 'mujoco' whenever sim_backend is configured as 'mujoco'."""
    assert select_sim_reset_backend('mujoco', False) == 'mujoco'
    assert select_sim_reset_backend('mujoco', True) == 'mujoco'


def test_select_sim_reset_backend_service_ready_fallback() -> None:
    """Returns 'mujoco' if /sim/reset_pose is ready even with gazebo param."""
    assert select_sim_reset_backend('gazebo', True) == 'mujoco'


def test_select_sim_reset_backend_gazebo_default() -> None:
    """Returns 'gazebo' when sim_backend is not 'mujoco' and service is not ready."""
    assert select_sim_reset_backend('gazebo', False) == 'gazebo'
    assert select_sim_reset_backend('', False) == 'gazebo'
