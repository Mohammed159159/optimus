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

"""Pure-Python 9-state Mission FSM skeleton (zero rclpy imports)."""

from dataclasses import dataclass
from enum import IntEnum


class MissionState(IntEnum):
    """States matching optimus_interfaces/msg/MissionStatus constants."""

    IDLE = 0
    READY = 1
    STOPPED = 2
    ERROR = 3
    FOLLOW_RIGHT = 4
    SWITCH_LEFT = 5
    FOLLOW_LEFT = 6
    SWITCH_RIGHT = 7
    FINISH = 8


class TrajectoryMode(IntEnum):
    """Modes matching optimus_interfaces/msg/LocalTrajectory constants."""

    STOP = 0
    LANE_KEEP = 1
    SWITCH_LEFT = 2
    SWITCH_RIGHT = 3
    FINISH = 4


@dataclass
class MissionFSMConfig:
    """Mission FSM parameters (externalized from planning_params.yaml)."""

    task_mode: int = 1
    finish_arm_x: float = 9.20
    finish_overshoot_x: float = 0.35
    use_tape_end_finish: bool = True
    finish_tape_lost_frames: int = 5
    tape_end_rollout_m: float = 0.65
    pass_clearance_margin_m: float = 0.35


class MissionFSM:
    """
    Deterministic 9-state Mission FSM for Task 1 and Task 2.

    TODO(planning — docs/design/v2/mission_and_fsm.md & implementation_notes.md §4.2):
    1. Section 8 compliance: transitions FOLLOW_RIGHT -> SWITCH_LEFT and
       FOLLOW_LEFT -> SWITCH_RIGHT MUST trigger strictly from confirmed obstacles
       in /environment/state within speed-adaptive d_trigger(v) = L_switch(v) + margin,
       NEVER from hardcoded x = 4.0 m or 8.0 m positions.
    2. Back-to-back obstacle safety (Task 2):
       - Verify adjacent lane clearance before entering SWITCH_LEFT/SWITCH_RIGHT.
       - Enforce pass-clearance lock until passed obstacle rear edge is behind
         the robot's rear axle by >= pass_clearance_margin_m (0.35 m).
    3. Gated two-signal finish rule:
       - Ignore finish triggers while progress_s < finish_arm_x (9.20 m).
       - Primary: tape_lost_frames >= finish_tape_lost_frames -> straight rollout
         for tape_end_rollout_m -> FINISH.
       - Backstop: progress_s >= 10.0 + finish_overshoot_x -> FINISH.
    4. Mode mapping:
       - IDLE/READY/STOPPED/ERROR -> TrajectoryMode.STOP (immediate zero /cmd_vel).
       - FINISH -> TrajectoryMode.FINISH (smooth ramp v -> 0 along straight heading).
    """

    def __init__(self, config: MissionFSMConfig | None = None) -> None:
        """Initialize FSM in STATE_IDLE."""
        self.config = config or MissionFSMConfig()
        self.state = MissionState.IDLE
        self.status_message = 'Initialized in IDLE (waiting for /mission/reset)'

    def request_reset(self, sensors_healthy: bool) -> bool:
        """Transition to READY if sensors/EKF/world_model are healthy, else IDLE."""
        if sensors_healthy:
            self.state = MissionState.READY
            self.status_message = 'Armed in READY'
            return True
        self.state = MissionState.IDLE
        self.status_message = 'Reset rejected: sensors or world model not ready'
        return False

    def request_start(self) -> bool:
        """Transition READY -> FOLLOW_RIGHT."""
        if self.state != MissionState.READY:
            return False
        self.state = MissionState.FOLLOW_RIGHT
        self.status_message = 'Running Task'
        return True

    def request_stop(self) -> None:
        """Transition any state to STOPPED."""
        self.state = MissionState.STOPPED
        self.status_message = 'Stopped by operator'

    def current_trajectory_mode(self) -> TrajectoryMode:
        """Map active MissionState to LocalTrajectory.mode."""
        mapping = {
            MissionState.IDLE: TrajectoryMode.STOP,
            MissionState.READY: TrajectoryMode.STOP,
            MissionState.STOPPED: TrajectoryMode.STOP,
            MissionState.ERROR: TrajectoryMode.STOP,
            MissionState.FOLLOW_RIGHT: TrajectoryMode.LANE_KEEP,
            MissionState.SWITCH_LEFT: TrajectoryMode.SWITCH_LEFT,
            MissionState.FOLLOW_LEFT: TrajectoryMode.LANE_KEEP,
            MissionState.SWITCH_RIGHT: TrajectoryMode.SWITCH_RIGHT,
            MissionState.FINISH: TrajectoryMode.FINISH,
        }
        return mapping[self.state]

    def step(self, progress_s: float, env_healthy: bool = True) -> MissionState:
        """Advance FSM one tick (skeleton — returns current state)."""
        if not env_healthy and self.state not in (
            MissionState.IDLE,
            MissionState.STOPPED,
            MissionState.FINISH,
        ):
            self.state = MissionState.ERROR
            self.status_message = 'Upstream sensor/world_model timeout'
            return self.state

        # TODO(planning): Implement obstacle-triggered switch & gated finish transitions.
        _ = progress_s
        return self.state
