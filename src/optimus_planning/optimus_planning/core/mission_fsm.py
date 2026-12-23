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

"""
Pure-Python 10-state Mission FSM (zero rclpy imports).

Implements docs/design/v2/mission_and_fsm.md and implementation_notes.md §4.2:

* Lifecycle (§1.4): IDLE -> READY automatically once inputs are fresh AND the lane is locked,
  /mission/start -> FOLLOW_RIGHT, /mission/stop -> STOPPED, start from STOPPED
  resumes the previous FOLLOW_* lane (an interrupted SWITCH_* reverts to its
  source lane and re-decides), /mission/reset -> IDLE.
* No lane in view: /mission/start in IDLE turns the robot in place (SEARCH_LANE) until the
  lane is locked and faced, then READY.  The robot never turns before the operator starts it.
* Lane lost before the finish area: slow down, then STOPPED.
* Task 2 lane switches are triggered strictly by confirmed obstacles inside the
  speed-adaptive window d_trigger(v) = L_switch(v) + margin (never by fixed x).
* Adjacent-lane clearance check and pass-clearance lock (back-to-back safety).
* Gated two-signal finish rule (arming gate + tape-end rollout + odometry backstop).

All longitudinal quantities (progress_s, Obstacle.x_front) are distances along
the track frame from the run origin.
"""

from dataclasses import dataclass, field
from enum import IntEnum
import math
from typing import List, Optional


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
    SEARCH_LANE = 9


class TrajectoryMode(IntEnum):
    """Modes matching optimus_interfaces/msg/LocalTrajectory constants."""

    STOP = 0
    LANE_KEEP = 1
    SWITCH_LEFT = 2
    SWITCH_RIGHT = 3
    FINISH = 4
    SEARCH = 5


class Lane(IntEnum):
    """Lane ids matching optimus_interfaces/msg/Obstacle LANE_* constants."""

    UNKNOWN = 0
    RIGHT = 1
    LEFT = 2
    BOTH = 3


RUNNING_STATES = (
    MissionState.FOLLOW_RIGHT,
    MissionState.SWITCH_LEFT,
    MissionState.FOLLOW_LEFT,
    MissionState.SWITCH_RIGHT,
)


@dataclass
class MissionFSMConfig:
    """Mission FSM parameters (externalized from planning_params.yaml)."""

    task_mode: int = 1
    # Gated two-signal finish rule
    track_length_m: float = 10.0
    finish_arm_x: float = 9.20
    finish_overshoot_x: float = 0.35
    use_tape_end_finish: bool = True
    finish_tape_lost_frames: int = 5
    tape_end_rollout_m: float = 0.65
    # Speed-adaptive switch trigger: L_switch(v) = clamp(v * switch_time_s, min, max)
    switch_time_s: float = 1.5
    switch_length_min_m: float = 1.2
    switch_length_max_m: float = 1.8
    trigger_margin_m: float = 0.40
    # Adjacent-lane clearance window [s - behind, s + L_switch + ahead]
    clearance_behind_m: float = 0.35
    clearance_ahead_m: float = 0.50
    # Pass-clearance lock
    pass_clearance_margin_m: float = 0.35
    rear_axle_offset_m: float = 0.0     # rear axle distance behind base_footprint
    # Switch completion
    default_lane_width_m: float = 0.40
    switch_lateral_tol_m: float = 0.05
    switch_heading_tol_rad: float = 0.10
    switch_fallback_extra_m: float = 0.30
    # Lane search: sweep +angle, -angle, back to the start heading
    search_turn_rate: float = 0.4          # [rad/s]
    search_angle_rad: float = 0.9
    search_face_tol_rad: float = 0.09      # facing the lane well enough
    start_face_tol_rad: float = 0.17       # start more tilted than this: turn in place first
    search_lane_seen_s: float = 0.3        # lane_age_s below this: hold still so it can lock
    search_max_hold_ticks: int = 40        # keep turning if it still does not lock
    # Lane lost while driving (ignored from finish_arm_x on, where the tape ends)
    lane_lost_slow_s: float = 0.5
    lane_lost_stop_s: float = 2.0


@dataclass
class ObstacleSnapshot:
    """Plain copy of a tracked Obstacle (longitudinal values in track s)."""

    id: int
    x_front: float
    length: float
    lane_id: int
    confirmed: bool = True

    @property
    def x_rear(self) -> float:
        """Rear edge along the track."""
        return self.x_front + self.length


@dataclass
class EnvSnapshot:
    """Plain copy of the EnvironmentState fields the FSM consumes."""

    progress_s: float
    lane_width: float = 0.40
    tape_lost_frames: int = 0
    lane_locked: bool = True
    lane_age_s: float = 0.0
    obstacles: List[ObstacleSnapshot] = field(default_factory=list)


@dataclass
class RobotSnapshot:
    """Robot motion relative to the track frame (right-lane centerline, +y = left)."""

    speed: float = 0.0
    lateral_offset: float = 0.0
    heading_error: float = 0.0
    yaw: float = 0.0                       # in odom, for the search sweep


@dataclass
class PassLock:
    """Blocks re-entering `lane` until the passed obstacle is cleared."""

    obstacle_id: int
    lane: Lane
    rear_edge_s: float


def _blocks(obstacle_lane: int, lane: Lane) -> bool:
    return obstacle_lane == lane or obstacle_lane == Lane.BOTH


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _other(lane: Lane) -> Lane:
    return Lane.LEFT if lane == Lane.RIGHT else Lane.RIGHT


_FOLLOW = {Lane.RIGHT: MissionState.FOLLOW_RIGHT, Lane.LEFT: MissionState.FOLLOW_LEFT}
_SWITCH_INTO = {Lane.LEFT: MissionState.SWITCH_LEFT, Lane.RIGHT: MissionState.SWITCH_RIGHT}


class MissionFSM:
    """Deterministic 10-state Mission FSM for Task 1 and Task 2."""

    def __init__(self, config: Optional[MissionFSMConfig] = None) -> None:
        """Initialize FSM in STATE_IDLE."""
        self.config = config or MissionFSMConfig()
        self.state = MissionState.IDLE
        self.status_message = 'Initialized in IDLE (waiting for fresh inputs)'
        self._sensors_healthy = False
        self._resume_state: Optional[MissionState] = None
        self.lane_lost = False             # running without a recent lane: drive slowly
        self.turn_rate = 0.0               # yaw rate command while SEARCH_LANE [rad/s]
        self._heading_error = 0.0
        self._begin_sweep()
        self._clear_run_memory()

    # ------------------------------------------------------------------ helpers
    def _clear_run_memory(self) -> None:
        self.pass_locks: List[PassLock] = []
        self.switch_start_s: Optional[float] = None
        self.switch_length_m: Optional[float] = None
        self._switch_lock_id: Optional[int] = None
        self.tape_end_s: Optional[float] = None
        self._tape_end_confirmed = False

    def _begin_sweep(self) -> None:
        self._search_yaw: Optional[float] = None
        self._search_turned = 0.0
        self._search_leg = 0
        self._search_hold = 0
        self._run_after_facing = False

    def _set(self, state: MissionState, message: str) -> None:
        self.state = state
        self.status_message = message

    def switch_length(self, speed: float) -> float:
        """L_switch(v): longitudinal length of the lane-change S-curve."""
        cfg = self.config
        return min(max(max(speed, 0.0) * cfg.switch_time_s, cfg.switch_length_min_m),
                   cfg.switch_length_max_m)

    def trigger_distance(self, speed: float) -> float:
        """d_trigger(v) = L_switch(v) + d_margin."""
        return self.switch_length(speed) + self.config.trigger_margin_m

    @property
    def current_lane(self) -> Lane:
        """Lane the robot is following (source lane while switching)."""
        if self.state in (MissionState.FOLLOW_LEFT, MissionState.SWITCH_RIGHT):
            return Lane.LEFT
        return Lane.RIGHT

    # --------------------------------------------------------------- services
    def request_reset(self) -> bool:
        """Any state -> IDLE; READY is re-armed automatically by step()."""
        self._clear_run_memory()
        self._resume_state = None
        self._set(MissionState.IDLE, 'Reset to IDLE (arming READY once inputs are fresh)')
        return True

    def request_start(self) -> bool:
        """READY -> FOLLOW_RIGHT, or STOPPED -> resume previous FOLLOW_* lane."""
        if not self._sensors_healthy:
            self.status_message = 'Start rejected: inputs not healthy'
            return False
        if self.state == MissionState.IDLE:            # healthy but still IDLE: no lane locked
            self._begin_sweep()
            self._set(MissionState.SEARCH_LANE, 'Turning in place to find the lane')
            return True
        if self.state == MissionState.READY:
            self._start_run()
            return True
        if self.state == MissionState.STOPPED and self._resume_state is not None:
            resume = self._resume_state
            self._resume_state = None
            if resume == MissionState.READY:
                self._start_run()
            elif resume == MissionState.SEARCH_LANE:
                self._begin_sweep()
                self._set(MissionState.SEARCH_LANE, 'Turning in place to find the lane')
            elif resume in (MissionState.SWITCH_LEFT, MissionState.SWITCH_RIGHT):
                # Interrupted switch: revert to the source lane and re-decide next tick.
                source = Lane.RIGHT if resume == MissionState.SWITCH_LEFT else Lane.LEFT
                self.pass_locks = [
                    lk for lk in self.pass_locks if lk.obstacle_id != self._switch_lock_id
                ]
                self._switch_lock_id = None
                self.switch_start_s = None
                self.switch_length_m = None
                self._set(_FOLLOW[source], f'Resumed in {_FOLLOW[source].name} '
                          f'(interrupted {resume.name}, re-deciding)')
            else:
                self._set(resume, f'Resumed in {resume.name}')
            return True
        self.status_message = f'Start rejected in {self.state.name}'
        return False

    def _start_run(self) -> None:
        """Begin a run; a strongly tilted robot first turns to face the lane."""
        self._clear_run_memory()
        if abs(self._heading_error) > self.config.start_face_tol_rad:
            # Driving off at this angle would push a wheel over the tape.
            self._begin_sweep()
            self._run_after_facing = True
            self._set(MissionState.SEARCH_LANE, 'Turning in place to face the lane')
        else:
            self._set(MissionState.FOLLOW_RIGHT, 'Running task')

    def request_stop(self) -> bool:
        """Transition to STOPPED (immediate zero velocity), remembering resume state."""
        if self.state in (MissionState.IDLE, MissionState.ERROR, MissionState.STOPPED):
            self.status_message = f'Stop: already holding zero velocity in {self.state.name}'
            return True
        resumable = (self.state in (MissionState.READY, MissionState.SEARCH_LANE)
                     or self.state in RUNNING_STATES)
        self._resume_state = self.state if resumable else None
        self._set(MissionState.STOPPED, f'Stopped by operator (from {self.state.name})')
        return True

    # -------------------------------------------------------------------- tick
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
            MissionState.SEARCH_LANE: TrajectoryMode.SEARCH,
        }
        return mapping[self.state]

    def step(
        self,
        env: Optional[EnvSnapshot],
        robot: Optional[RobotSnapshot] = None,
        sensors_healthy: bool = True,
    ) -> MissionState:
        """Advance the FSM one planning tick."""
        healthy = sensors_healthy and env is not None
        self._sensors_healthy = healthy
        robot = robot or RobotSnapshot()
        self.turn_rate = 0.0
        self.lane_lost = False
        self._heading_error = robot.heading_error

        if self.state == MissionState.IDLE:
            if healthy and env.lane_locked:
                self._set(MissionState.READY, 'Armed in READY')
            elif healthy and not self.status_message.startswith('Lane not found'):
                self.status_message = 'No lane found yet: START turns the robot to look for it'
            return self.state

        if not healthy:
            if self.state in (MissionState.READY, MissionState.SEARCH_LANE, *RUNNING_STATES):
                self._set(MissionState.ERROR, 'Upstream sensor/world_model timeout')
            return self.state

        if self.state == MissionState.SEARCH_LANE:
            self._search_lane(env, robot)
            return self.state

        if self.state not in RUNNING_STATES:
            return self.state

        if self._check_finish(env):
            return self.state

        if self._check_lane_lost(env):
            return self.state

        if self.config.task_mode == 2:
            self._refresh_pass_locks(env)
            if self.state in (MissionState.SWITCH_LEFT, MissionState.SWITCH_RIGHT):
                self._check_switch_complete(env, robot)
            else:
                self._check_switch_trigger(env, robot)
        return self.state

    # ------------------------------------------------------------ lane search
    def _search_lane(self, env: EnvSnapshot, robot: RobotSnapshot) -> None:
        cfg = self.config
        if env.lane_locked:
            err = robot.heading_error
            if abs(err) <= cfg.search_face_tol_rad:
                if self._run_after_facing:
                    self._set(MissionState.FOLLOW_RIGHT, 'Running task')
                else:
                    self._set(MissionState.READY, 'Lane found: armed in READY')
                return
            rate = min(cfg.search_turn_rate, max(0.15, 1.5 * abs(err)))
            self.turn_rate = -math.copysign(rate, err)
            self.status_message = 'Turning in place to face the lane'
            return

        if self._search_yaw is not None:
            self._search_turned += _wrap(robot.yaw - self._search_yaw)
        self._search_yaw = robot.yaw

        if env.lane_age_s > cfg.search_lane_seen_s:
            self._search_hold = 0
        elif self._search_hold < cfg.search_max_hold_ticks:
            self._search_hold += 1                     # lane in view: hold still while it locks
            return

        targets = (cfg.search_angle_rad, -cfg.search_angle_rad, 0.0)
        error = targets[self._search_leg] - self._search_turned
        if abs(error) <= 0.05:
            self._search_leg += 1
            if self._search_leg == len(targets):
                self._set(MissionState.IDLE,
                          'Lane not found: place the robot in the lane, or START to retry')
                return
            error = targets[self._search_leg] - self._search_turned
        self.turn_rate = math.copysign(cfg.search_turn_rate, error)

    def _check_lane_lost(self, env: EnvSnapshot) -> bool:
        """Slow down (lane_lost), then stop, when the lane is not seen before the finish."""
        cfg = self.config
        if env.progress_s >= cfg.finish_arm_x:
            return False
        self.lane_lost = env.lane_age_s > cfg.lane_lost_slow_s
        if env.lane_age_s <= cfg.lane_lost_stop_s:
            return False
        self._resume_state = self.state
        self._set(MissionState.STOPPED,
                  f'Lane lost for {env.lane_age_s:.1f} s at s={env.progress_s:.2f} m')
        return True

    # ------------------------------------------------------------ finish rule
    def _check_finish(self, env: EnvSnapshot) -> bool:
        cfg = self.config
        s = env.progress_s

        if s >= cfg.track_length_m + cfg.finish_overshoot_x:
            self._set(MissionState.FINISH, f'FINISH: odometry backstop at s={s:.2f} m')
            return True

        if not cfg.use_tape_end_finish:
            return False

        # Record s at the FIRST lost frame (not at confirmation) so the
        # N-frame confirmation delay does not inflate the rollout distance.
        if env.tape_lost_frames == 0:
            if not self._tape_end_confirmed:
                self.tape_end_s = None
            return False
        if self.tape_end_s is None:
            self.tape_end_s = s
        if s < cfg.finish_arm_x:
            return False  # arming gate: ignore tape loss (glare) before finish_arm_x

        if env.tape_lost_frames >= cfg.finish_tape_lost_frames:
            self._tape_end_confirmed = True
        if not self._tape_end_confirmed:
            return False

        s_end = max(self.tape_end_s, cfg.finish_arm_x)
        if s >= s_end + cfg.tape_end_rollout_m:
            self._set(MissionState.FINISH,
                      f'FINISH: tape end at s={s_end:.2f} m + rollout '
                      f'{cfg.tape_end_rollout_m:.2f} m')
            return True
        return False

    # ----------------------------------------------------------- lane switch
    def _refresh_pass_locks(self, env: EnvSnapshot) -> None:
        by_id = {o.id: o for o in env.obstacles}
        rear_axle_s = env.progress_s - self.config.rear_axle_offset_m
        kept = []
        for lock in self.pass_locks:
            obs = by_id.get(lock.obstacle_id)
            if obs is not None:
                lock.rear_edge_s = max(lock.rear_edge_s, obs.x_rear)
            cleared = lock.rear_edge_s <= rear_axle_s - self.config.pass_clearance_margin_m
            # Keep the lock of an in-progress switch until the switch completes.
            if not cleared or lock.obstacle_id == self._switch_lock_id:
                kept.append(lock)
        self.pass_locks = kept

    def _lane_locked(self, lane: Lane) -> bool:
        return any(lock.lane == lane for lock in self.pass_locks
                   if lock.obstacle_id != self._switch_lock_id)

    def _target_lane_clear(self, env: EnvSnapshot, lane: Lane, l_switch: float) -> bool:
        lo = env.progress_s - self.config.clearance_behind_m
        hi = env.progress_s + l_switch + self.config.clearance_ahead_m
        return not any(
            o.confirmed and _blocks(o.lane_id, lane) and o.x_front <= hi and o.x_rear >= lo
            for o in env.obstacles
        )

    def _check_switch_trigger(self, env: EnvSnapshot, robot: RobotSnapshot) -> None:
        lane = self.current_lane
        target = _other(lane)
        s = env.progress_s
        d_trigger = self.trigger_distance(robot.speed)

        ahead = [
            o for o in env.obstacles
            if o.confirmed and _blocks(o.lane_id, lane) and 0.0 < o.x_front - s <= d_trigger
        ]
        if not ahead:
            return
        blocker = min(ahead, key=lambda o: o.x_front)

        if self._lane_locked(target):
            self.status_message = (f'Obstacle {blocker.id} ahead; {target.name} lane '
                                   f'locked until passed obstacle clears')
            return
        l_switch = self.switch_length(robot.speed)
        if not self._target_lane_clear(env, target, l_switch):
            self.status_message = (f'Obstacle {blocker.id} ahead; {target.name} lane '
                                   f'not clear, holding {lane.name}')
            return

        self.pass_locks.append(PassLock(blocker.id, lane, blocker.x_rear))
        self._switch_lock_id = blocker.id
        self.switch_start_s = s
        self.switch_length_m = l_switch
        self._set(_SWITCH_INTO[target],
                  f'{_SWITCH_INTO[target].name}: obstacle {blocker.id} at '
                  f'd={blocker.x_front - s:.2f} m <= d_trigger={d_trigger:.2f} m')

    def _check_switch_complete(self, env: EnvSnapshot, robot: RobotSnapshot) -> None:
        cfg = self.config
        target = Lane.LEFT if self.state == MissionState.SWITCH_LEFT else Lane.RIGHT
        lane_width = env.lane_width if env.lane_width > 0.0 else cfg.default_lane_width_m
        target_y = lane_width if target == Lane.LEFT else 0.0

        aligned = (abs(robot.lateral_offset - target_y) <= cfg.switch_lateral_tol_m
                   and abs(robot.heading_error) <= cfg.switch_heading_tol_rad)
        travelled = env.progress_s - (self.switch_start_s or env.progress_s)
        fallback = travelled >= (self.switch_length_m or 0.0) + cfg.switch_fallback_extra_m

        if aligned or fallback:
            reason = 'aligned' if aligned else f'fallback after {travelled:.2f} m'
            self._switch_lock_id = None
            self.switch_start_s = None
            self.switch_length_m = None
            self._set(_FOLLOW[target], f'{_FOLLOW[target].name}: switch complete ({reason})')
