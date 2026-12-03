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

"""L1 unit tests for MissionFSM pure-Python core (no ROS 2 runtime needed)."""

from optimus_planning.core.mission_fsm import MissionFSM, MissionState, TrajectoryMode


def test_fsm_lifecycle_transitions_and_modes():
    """Verify IDLE -> READY -> FOLLOW_RIGHT -> STOPPED and mode mapping."""
    fsm = MissionFSM()
    assert fsm.state == MissionState.IDLE
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP

    # Cannot start before healthy reset
    assert not fsm.request_start()
    assert not fsm.request_reset(sensors_healthy=False)
    assert fsm.state == MissionState.IDLE

    # Healthy reset arms READY -> start enters FOLLOW_RIGHT
    assert fsm.request_reset(sensors_healthy=True)
    assert fsm.state == MissionState.READY
    assert fsm.request_start()
    assert fsm.state == MissionState.FOLLOW_RIGHT
    assert fsm.current_trajectory_mode() == TrajectoryMode.LANE_KEEP

    # Upstream fault triggers ERROR -> STOP mode
    assert fsm.step(progress_s=1.0, env_healthy=False) == MissionState.ERROR
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP

    # Operator stop transitions to STOPPED
    fsm.request_stop()
    assert fsm.state == MissionState.STOPPED
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP


# TODO(planning — docs/design/v2/mission_and_fsm.md):
# Add L1 tests for:
# 1. Task 2 obstacle-triggered FOLLOW_RIGHT -> SWITCH_LEFT -> FOLLOW_LEFT -> SWITCH_RIGHT
#    using synthetic EnvironmentState snapshots (never hardcoded x=4m / 8m).
# 2. Pass-clearance lock blocking early cut-back until rear axle clears obstacle + 0.35 m.
# 3. Gated two-signal finish rule ignored when progress_s < 9.20 m.
