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

from optimus_planning.core.mission_fsm import (
    EnvSnapshot,
    Lane,
    MissionFSM,
    MissionFSMConfig,
    MissionState,
    ObstacleSnapshot,
    RobotSnapshot,
    TrajectoryMode,
)
import pytest

S = MissionState
RATE_HZ = 20.0


def _obs(oid, x_front, lane, length=0.20, confirmed=True):
    return ObstacleSnapshot(id=oid, x_front=x_front, length=length, lane_id=lane,
                            confirmed=confirmed)


def _env(s, obstacles=(), tape_lost_frames=0):
    return EnvSnapshot(progress_s=s, lane_width=0.40, tape_lost_frames=tape_lost_frames,
                       obstacles=list(obstacles))


def _running_fsm(task_mode=2, **cfg):
    fsm = MissionFSM(MissionFSMConfig(task_mode=task_mode, **cfg))
    fsm.step(_env(0.0))
    assert fsm.request_start()
    return fsm


class ClosedLoopSim:
    """Kinematic stand-in: constant speed, lateral offset ramps linearly during switches."""

    def __init__(self, fsm, obstacle_specs, speed=1.0, sensor_range=3.5, tape_lost_at=9.60):
        self.fsm = fsm
        self.specs = obstacle_specs
        self.speed = speed
        self.range = sensor_range
        self.tape_lost_at = tape_lost_at
        self.s = 0.0
        self.y = 0.0
        self.lost = 0
        self.trace = []  # (s, state) at every transition

    def visible(self):
        return [o for o in self.specs
                if o.x_front - self.s <= self.range and o.x_rear >= self.s - 0.50]

    def tick(self):
        ds = self.speed / RATE_HZ
        self.s += ds
        st = self.fsm.state
        if st in (S.SWITCH_LEFT, S.SWITCH_RIGHT):
            target = 0.40 if st == S.SWITCH_LEFT else 0.0
            step = 0.40 * ds / self.fsm.switch_length_m
            self.y = min(self.y + step, target) if target > self.y else max(self.y - step, target)
        self.lost = self.lost + 1 if self.s >= self.tape_lost_at else 0
        prev = self.fsm.state
        self.fsm.step(_env(self.s, self.visible(), self.lost),
                      RobotSnapshot(speed=self.speed, lateral_offset=self.y))
        if self.fsm.state != prev:
            self.trace.append((round(self.s, 3), self.fsm.state))

    def run(self, until_s=11.0):
        while self.s < until_s and self.fsm.state != S.FINISH:
            self.tick()
        return self.trace


# ----------------------------------------------------------------- lifecycle
def test_lifecycle_auto_ready_start_stop_reset():
    """IDLE -> READY on fresh inputs -> FOLLOW_RIGHT -> STOPPED -> reset -> IDLE."""
    fsm = MissionFSM()
    assert fsm.state == S.IDLE
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP
    assert not fsm.request_start()

    fsm.step(None, sensors_healthy=False)
    assert fsm.state == S.IDLE
    fsm.step(_env(0.0), sensors_healthy=False)
    assert fsm.state == S.IDLE
    fsm.step(_env(0.0))
    assert fsm.state == S.READY

    assert fsm.request_start()
    assert fsm.state == S.FOLLOW_RIGHT
    assert fsm.current_trajectory_mode() == TrajectoryMode.LANE_KEEP

    assert fsm.request_stop()
    assert fsm.state == S.STOPPED
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP

    assert fsm.request_reset()
    assert fsm.state == S.IDLE
    fsm.step(_env(0.0))
    assert fsm.state == S.READY


def test_stale_inputs_trigger_error_and_reset_recovers():
    """Running + stale inputs -> ERROR (sticky) until reset; READY also faults."""
    fsm = _running_fsm()
    fsm.step(_env(1.0), sensors_healthy=False)
    assert fsm.state == S.ERROR
    assert fsm.current_trajectory_mode() == TrajectoryMode.STOP
    fsm.step(_env(1.0))
    assert fsm.state == S.ERROR
    assert not fsm.request_start()
    fsm.request_reset()
    fsm.step(_env(0.0))
    assert fsm.state == S.READY
    fsm.step(_env(0.0), sensors_healthy=False)
    assert fsm.state == S.ERROR


def test_start_rejected_when_inputs_unhealthy():
    fsm = MissionFSM()
    fsm.step(_env(0.0))
    fsm.request_stop()
    fsm.step(_env(0.0), sensors_healthy=False)
    assert fsm.state == S.STOPPED
    assert not fsm.request_start()


def test_stop_from_ready_then_start_runs():
    fsm = MissionFSM()
    fsm.step(_env(0.0))
    fsm.request_stop()
    assert fsm.request_start()
    assert fsm.state == S.FOLLOW_RIGHT


def test_resume_follow_left_after_stop():
    fsm = _running_fsm()
    fsm.state = S.FOLLOW_LEFT
    fsm.request_stop()
    fsm.step(_env(5.0))
    assert fsm.request_start()
    assert fsm.state == S.FOLLOW_LEFT


def test_resume_follow_left_reached_via_switch():
    """Stop/start round-trip while legitimately in FOLLOW_LEFT resumes that lane.

    Unlike ``test_resume_follow_left_after_stop`` (which forces the state), this
    reaches FOLLOW_LEFT through the real obstacle-triggered switch so the resume
    path is exercised with the run memory that a real mission would have.
    """
    fsm = _running_fsm()
    obs = [_obs(1, 3.37, Lane.RIGHT)]  # x_front - d_trigger(1.0) = 3.37 - 1.90 = 1.47
    fsm.step(_env(1.6, obs), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT
    fsm.step(_env(2.2, obs), RobotSnapshot(speed=1.0, lateral_offset=0.38))
    assert fsm.state == S.FOLLOW_LEFT

    assert fsm.request_stop()
    assert fsm._resume_state == S.FOLLOW_LEFT
    fsm.step(_env(2.3))  # STOPPED holds until a fresh start
    assert fsm.state == S.STOPPED
    assert fsm.request_start()
    assert fsm.state == S.FOLLOW_LEFT


def test_interrupted_switch_reverts_to_source_lane_and_redecides():
    fsm = _running_fsm()
    obs = [_obs(1, 3.37, Lane.RIGHT)]
    fsm.step(_env(1.6, obs), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT
    fsm.request_stop()
    assert fsm.request_start()
    assert fsm.state == S.FOLLOW_RIGHT
    assert fsm.pass_locks == []
    # Obstacle still inside the trigger window -> fresh decision re-enters SWITCH_LEFT.
    fsm.step(_env(1.7, obs), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT


def test_finish_is_not_resumable():
    fsm = _running_fsm(task_mode=1)
    fsm.step(_env(10.4))
    assert fsm.state == S.FINISH
    assert fsm.current_trajectory_mode() == TrajectoryMode.FINISH
    fsm.request_stop()
    assert fsm.state == S.STOPPED
    assert not fsm.request_start()


# ---------------------------------------------------- obstacle-triggered Task 2
@pytest.mark.parametrize('x1, x2', [(3.90, 7.90), (2.70, 6.10), (5.30, 8.40)])
def test_task2_full_sequence_is_obstacle_triggered(x1, x2):
    """Switches happen at x_front - d_trigger for ANY obstacle layout (no fixed 4 m / 8 m)."""
    fsm = _running_fsm()
    sim = ClosedLoopSim(fsm, [_obs(1, x1, Lane.RIGHT), _obs(2, x2, Lane.LEFT)])
    trace = sim.run()
    states = [st for _, st in trace]
    assert states == [S.SWITCH_LEFT, S.FOLLOW_LEFT, S.SWITCH_RIGHT, S.FOLLOW_RIGHT, S.FINISH]

    d_trig = fsm.trigger_distance(1.0)
    s_left = trace[0][0]
    s_right = trace[2][0]
    assert s_left == pytest.approx(x1 - d_trig, abs=0.06)
    assert s_right == pytest.approx(x2 - d_trig, abs=0.06)


def test_task2_back_and_forth_left_right_left():
    """Left -> right -> left weave: each switch is obstacle-triggered and the
    pass-clearance lock defers the third switch until the LEFT-lane obstacle clears."""
    fsm = _running_fsm()
    o1 = _obs(1, 3.90, Lane.RIGHT)
    o2 = _obs(2, 6.90, Lane.LEFT)    # x_front - d_trigger = 5.00
    o3 = _obs(3, 9.40, Lane.RIGHT)   # x_front - d_trigger = 7.50

    trace = []

    def step(s, obstacles=(), lat=0.0):
        fsm.step(_env(s, obstacles), RobotSnapshot(speed=1.0, lateral_offset=lat))
        trace.append(fsm.state)

    step(2.05, [o1])                    # RIGHT  -> SWITCH_LEFT
    step(2.85, [o1], lat=0.40)          # align into LEFT
    step(5.05, [o2], lat=0.40)          # LEFT   -> SWITCH_RIGHT
    step(5.85, [o2], lat=0.0)           # align back into RIGHT
    step(7.55, [o3])                    # RIGHT  -> SWITCH_LEFT (lock cleared at s>=7.45)
    step(8.35, [o3], lat=0.40)          # align back into LEFT

    assert trace == [
        S.SWITCH_LEFT, S.FOLLOW_LEFT,
        S.SWITCH_RIGHT, S.FOLLOW_RIGHT,
        S.SWITCH_LEFT, S.FOLLOW_LEFT,
    ]
    assert fsm.state == S.FOLLOW_LEFT


def test_no_switch_before_trigger_window_even_if_obstacle_visible():
    fsm = _running_fsm()
    d_trig = fsm.trigger_distance(1.0)
    fsm.step(_env(0.0, [_obs(1, d_trig + 0.10, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.FOLLOW_RIGHT
    fsm.step(_env(0.15, [_obs(1, d_trig + 0.10, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT


def test_trigger_distance_is_speed_adaptive():
    fsm = MissionFSM(MissionFSMConfig(task_mode=2))
    assert fsm.trigger_distance(0.2) < fsm.trigger_distance(1.0) <= fsm.trigger_distance(3.0)
    assert fsm.trigger_distance(1.0) == pytest.approx(1.5 + 0.40)


def test_unconfirmed_and_other_lane_obstacles_do_not_trigger():
    fsm = _running_fsm()
    fsm.step(_env(2.0, [_obs(1, 3.0, Lane.RIGHT, confirmed=False),
                        _obs(2, 3.0, Lane.LEFT, length=0.2)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.FOLLOW_RIGHT


def test_task1_never_switches():
    fsm = _running_fsm(task_mode=1)
    fsm.step(_env(2.0, [_obs(1, 3.0, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.FOLLOW_RIGHT


def test_blocked_target_lane_holds_current_lane():
    fsm = _running_fsm()
    obs = [_obs(1, 3.0, Lane.RIGHT), _obs(2, 3.5, Lane.LEFT)]
    fsm.step(_env(1.5, obs), RobotSnapshot(speed=1.0))
    assert fsm.state == S.FOLLOW_RIGHT
    assert 'not clear' in fsm.status_message


def test_switch_completes_on_alignment_and_fallback():
    fsm = _running_fsm()
    fsm.step(_env(1.0, [_obs(1, 2.5, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT
    fsm.step(_env(1.5), RobotSnapshot(speed=1.0, lateral_offset=0.20))
    assert fsm.state == S.SWITCH_LEFT
    fsm.step(_env(2.2), RobotSnapshot(speed=1.0, lateral_offset=0.38, heading_error=0.02))
    assert fsm.state == S.FOLLOW_LEFT

    fsm = _running_fsm()
    fsm.step(_env(1.0, [_obs(1, 2.5, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    fsm.step(_env(1.0 + 1.5 + 0.31), RobotSnapshot(speed=1.0, lateral_offset=0.30))
    assert fsm.state == S.FOLLOW_LEFT
    assert 'fallback' in fsm.status_message


# --------------------------------------------------------- pass-clearance lock
def test_pass_clearance_lock_blocks_early_cut_back():
    """Back-to-back obstacles: no cut-back until obstacle 1 rear is 0.35 m behind rear axle."""
    fsm = _running_fsm()
    o1 = _obs(1, 3.0, Lane.RIGHT, length=0.30)  # rear edge at 3.30
    fsm.step(_env(1.5, [o1]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT
    fsm.step(_env(2.5, [o1]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
    assert fsm.state == S.FOLLOW_LEFT

    # Obstacle 2 right behind obstacle 1 in the left lane; obstacle 1 has dropped out
    # of tracking (lock must persist from memory).
    o2 = _obs(2, 4.6, Lane.LEFT)
    for s in (3.0, 3.3, 3.5, 3.64):
        fsm.step(_env(s, [o2]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
        assert fsm.state == S.FOLLOW_LEFT, s
        assert 'locked' in fsm.status_message
    fsm.step(_env(3.66, [o2]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
    assert fsm.state == S.SWITCH_RIGHT


def test_pass_lock_respects_rear_axle_offset():
    fsm = _running_fsm(rear_axle_offset_m=0.10)
    o1 = _obs(1, 3.0, Lane.RIGHT, length=0.30)
    fsm.step(_env(1.5, [o1]), RobotSnapshot(speed=1.0))
    fsm.step(_env(2.5, [o1]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
    o2 = _obs(2, 4.6, Lane.LEFT)
    fsm.step(_env(3.70, [o2]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
    assert fsm.state == S.FOLLOW_LEFT
    fsm.step(_env(3.76, [o2]), RobotSnapshot(speed=1.0, lateral_offset=0.40))
    assert fsm.state == S.SWITCH_RIGHT


# ------------------------------------------------------------- finish rule
def test_finish_ignored_before_arm_gate():
    """Tape loss before finish_arm_x (glare) never finishes the run."""
    fsm = _running_fsm(task_mode=1)
    for i, s in enumerate([8.0, 8.5, 9.0, 9.15]):
        fsm.step(_env(s, tape_lost_frames=10 + i))
        assert fsm.state == S.FOLLOW_RIGHT
    fsm.step(_env(9.19, tape_lost_frames=0))
    assert fsm.state == S.FOLLOW_RIGHT


def test_tape_end_rollout_measured_from_first_lost_frame():
    fsm = _running_fsm(task_mode=1)
    s, lost = 9.40, 0
    while fsm.state != S.FINISH:
        s += 0.05
        lost = lost + 1 if s >= 9.60 else 0
        fsm.step(_env(s, tape_lost_frames=lost))
    assert fsm.tape_end_s == pytest.approx(9.60, abs=0.051)
    assert s == pytest.approx(9.60 + 0.65, abs=0.06)
    assert s < 10.0 + 0.35
    assert 'tape end' in fsm.status_message


def test_task2_tape_end_finish():
    """Task 2 obeys the same gated tape-end rule (lane logic must not block finish)."""
    fsm = _running_fsm(task_mode=2)
    s, lost = 9.40, 0
    for _ in range(100):
        if fsm.state == S.FINISH:
            break
        s += 0.05
        lost = lost + 1 if s >= 9.60 else 0
        fsm.step(_env(s, tape_lost_frames=lost))
    assert fsm.state == S.FINISH
    assert fsm.tape_end_s == pytest.approx(9.60, abs=0.051)
    assert s == pytest.approx(9.60 + 0.65, abs=0.06)
    assert 'tape end' in fsm.status_message


def test_brief_dropout_after_arm_does_not_finish():
    fsm = _running_fsm(task_mode=1)
    for s, lost in [(9.3, 1), (9.35, 2), (9.4, 0), (9.95, 0), (10.0, 0), (10.2, 0)]:
        fsm.step(_env(s, tape_lost_frames=lost))
        assert fsm.state == S.FOLLOW_RIGHT


def test_odometry_backstop_and_disabled_tape_end():
    fsm = _running_fsm(task_mode=1, use_tape_end_finish=False)
    fsm.step(_env(10.0, tape_lost_frames=50))
    assert fsm.state == S.FOLLOW_RIGHT
    fsm.step(_env(10.36))
    assert fsm.state == S.FINISH
    assert 'backstop' in fsm.status_message


def test_backstop_fires_mid_switch():
    fsm = _running_fsm()
    fsm.step(_env(9.0, [_obs(1, 10.0, Lane.RIGHT)]), RobotSnapshot(speed=1.0))
    assert fsm.state == S.SWITCH_LEFT
    fsm.step(_env(10.40), RobotSnapshot(speed=1.0, lateral_offset=0.2))
    assert fsm.state == S.FINISH


# ----------------------------------------------------------------- lane search / loss
def _blind(age=1000.0, locked=False):
    env = _env(0.0)
    env.lane_locked, env.lane_age_s = locked, age
    return env


def test_not_ready_and_not_moving_until_lane_is_locked():
    """Fresh inputs without a lane stay IDLE and never turn on their own."""
    fsm = MissionFSM()
    for _ in range(50):
        fsm.step(_blind())
        assert fsm.state == S.IDLE and fsm.turn_rate == 0.0
    env = _blind(age=0.0, locked=True)
    fsm.step(env)
    assert fsm.state == S.READY


def test_search_sweeps_both_sides_then_gives_up():
    """START without a lane turns left, right, back to the start, and returns to IDLE."""
    fsm = MissionFSM()
    fsm.step(_blind())
    assert fsm.request_start() and fsm.state == S.SEARCH_LANE
    yaw, seen = 3.0, []                                   # crosses the +-pi wrap on purpose
    for _ in range(2000):
        fsm.step(_blind(), RobotSnapshot(yaw=yaw))
        if fsm.state != S.SEARCH_LANE:
            break
        assert fsm.current_trajectory_mode() == TrajectoryMode.SEARCH
        yaw += fsm.turn_rate / RATE_HZ
        seen.append(yaw - 3.0)
    assert fsm.state == S.IDLE and fsm.turn_rate == 0.0
    assert max(seen) == pytest.approx(0.9, abs=0.1) and min(seen) == pytest.approx(-0.9, abs=0.1)
    assert abs(seen[-1]) < 0.1


def test_search_holds_still_then_faces_lane_then_ready():
    """Lane in view: stop turning so it can lock, turn to face it, then READY."""
    fsm = MissionFSM()
    fsm.step(_blind())
    fsm.request_start()
    fsm.step(_blind())
    assert fsm.turn_rate != 0.0
    fsm.step(_blind(age=0.05))
    assert fsm.turn_rate == 0.0
    fsm.step(_blind(age=0.05, locked=True), RobotSnapshot(heading_error=0.5))
    assert fsm.state == S.SEARCH_LANE and fsm.turn_rate < 0.0     # nose left: turn right
    fsm.step(_blind(age=0.05, locked=True), RobotSnapshot(heading_error=0.02))
    assert fsm.state == S.READY and fsm.turn_rate == 0.0


def test_stop_interrupts_search_and_start_restarts_it():
    """The operator can stop the search; stale inputs are an ERROR."""
    fsm = MissionFSM()
    fsm.step(_blind())
    fsm.request_start()
    fsm.request_stop()
    assert fsm.state == S.STOPPED and fsm.current_trajectory_mode() == TrajectoryMode.STOP
    assert fsm.request_start() and fsm.state == S.SEARCH_LANE
    fsm.step(_blind(), sensors_healthy=False)
    assert fsm.state == S.ERROR


def test_lost_lane_slows_then_stops_but_not_at_the_finish():
    """No lane for 0.5 s: slow; 2 s: STOPPED (resumable); ignored where the tape ends."""
    fsm = _running_fsm(task_mode=1)
    env = _env(4.0)
    env.lane_age_s = 1.0
    fsm.step(env)
    assert fsm.state == S.FOLLOW_RIGHT and fsm.lane_lost
    env.lane_age_s = 2.1
    fsm.step(env)
    assert fsm.state == S.STOPPED
    assert fsm.request_start() and fsm.state == S.FOLLOW_RIGHT
    end = _env(9.3)
    end.lane_age_s = 3.0
    fsm.step(end)
    assert fsm.state == S.FOLLOW_RIGHT and not fsm.lane_lost


def test_tilted_start_turns_in_place_before_driving():
    """START from READY at 20 deg faces the lane first, then runs without a second START."""
    fsm = MissionFSM()
    fsm.step(_env(0.0), RobotSnapshot(heading_error=0.35))
    assert fsm.state == S.READY
    assert fsm.request_start() and fsm.state == S.SEARCH_LANE
    fsm.step(_env(0.0), RobotSnapshot(heading_error=0.35))
    assert fsm.current_trajectory_mode() == TrajectoryMode.SEARCH and fsm.turn_rate < 0.0
    fsm.step(_env(0.0), RobotSnapshot(heading_error=0.05))
    assert fsm.state == S.FOLLOW_RIGHT
