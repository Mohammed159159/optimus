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

"""Unit tests for SimulationEvaluatorCore (Option A ground-truth evaluator)."""

import math

from optimus_simulation.evaluator_core import EvaluatorConfig, SimulationEvaluatorCore


def test_clean_task1_run_and_finish_rising_edge():
    """Verify centered Task 1 run has zero touches and triggers finish once."""
    ev = SimulationEvaluatorCore(EvaluatorConfig(task=1, footprint_mode='wheels'))

    # Stationary at start
    s0 = ev.step(0.0, 0.0, 0.0, 1.0)
    assert s0.tape_touches == 0
    assert not s0.finished
    assert math.isclose(s0.min_tape_clearance, 0.070, abs_tol=1e-6)

    # Moving along centerline -> timer starts at t=2.0s
    s1 = ev.step(0.5, 0.0, 0.0, 2.0)
    assert s1.tape_touches == 0
    assert not s1.finished

    # Nose crosses finish_x=10.0 (front bumper at x + 0.22 >= 10.0)
    s2 = ev.step(9.80, 0.0, 0.0, 8.0)
    assert s2.newly_finished
    assert s2.nose_crossed
    assert not s2.full_cleared
    assert math.isclose(s2.nose_cross_time_s, 6.0, abs_tol=1e-6)

    # Second sample while still crossing must NOT re-trigger newly_finished
    s3 = ev.step(10.00, 0.0, 0.0, 8.2)
    assert not s3.newly_finished
    assert s3.nose_crossed
    assert not s3.full_cleared
    assert math.isclose(s3.elapsed_time_s, 6.0, abs_tol=1e-6)

    # Rear bumper clears finish_x=10.0 (rear at x - 0.06 >= 10.0)
    s4 = ev.step(10.07, 0.0, 0.0, 8.5)
    assert s4.full_cleared
    assert math.isclose(s4.full_clear_time_s, 6.5, abs_tol=1e-6)

    # Touching tape AFTER finishing must NOT increment counters
    s5 = ev.step(10.50, 0.15, 0.0, 9.5)
    assert s5.tape_touches == 0
    assert s5.finished


def test_tape_rising_edge_and_hysteresis_rearm():
    """Verify staying on tape counts once and hysteresis prevents edge chatter."""
    ev = SimulationEvaluatorCore(
        EvaluatorConfig(
            task=1,
            footprint_mode='wheels',
            tape_clear_threshold_m=0.005,
            tape_clear_ticks=3,
        )
    )
    # Left outer wheel edge is y + 0.120; left tape inner edge is 0.190.
    # Touch at y = 0.072 -> wheel outer edge at 0.192 > 0.190.
    s1 = ev.step(1.0, 0.072, 0.0, 1.0)
    assert s1.tape_touches == 1
    assert s1.new_outer_tape_events == ['tape_left']

    # Remaining on tape for multiple ticks must NOT increment count
    for k in range(5):
        sk = ev.step(1.1 + 0.1 * k, 0.075, 0.0, 1.1 + 0.1 * k)
        assert sk.tape_touches == 1
        assert sk.new_outer_tape_events == []

    # Step away by only 2 mm (< 5 mm threshold): must stay latched, no re-arm
    for k in range(5):
        sk = ev.step(2.0, 0.068, 0.0, 2.0 + 0.1 * k)
        assert sk.tape_touches == 1

    # Re-touching without clearing threshold must NOT double count
    s_rehit = ev.step(2.6, 0.072, 0.0, 2.6)
    assert s_rehit.tape_touches == 1

    # Clear by 10 mm (>= 5 mm) for 2 ticks (still < 3 ticks), then 3rd tick re-arms
    assert ev.step(3.0, 0.060, 0.0, 3.0).tape_touches == 1
    assert ev.step(3.1, 0.060, 0.0, 3.1).tape_touches == 1
    assert ev.step(3.2, 0.060, 0.0, 3.2).tape_touches == 1

    # Next touch now increments cleanly to 2
    s_second = ev.step(3.5, 0.072, 0.0, 3.5)
    assert s_second.tape_touches == 2
    assert s_second.new_outer_tape_events == ['tape_left']


def test_task2_center_tape_tracked_separately():
    """Verify Task 2 lane switch across center tape does not add outer penalty."""
    ev = SimulationEvaluatorCore(EvaluatorConfig(task=2, footprint_mode='wheels'))

    # Cross shared center tape (y = +0.20) smoothly into left lane (y = +0.40)
    s_cross = ev.step(3.0, 0.20, 0.0, 2.0)
    assert s_cross.center_tape_touches == 1
    assert s_cross.tape_touches == 0
    assert s_cross.new_center_tape_events == ['tape_center']

    # Center cleanly in left lane -> outer tapes at -0.20 and +0.60 untouched
    s_left = ev.step(5.0, 0.40, 0.0, 3.0)
    assert s_left.tape_touches == 0
    assert s_left.center_tape_touches == 1
    assert math.isclose(s_left.min_tape_clearance, 0.070, abs_tol=1e-6)


def test_footprint_mode_wheels_vs_chassis_under_yaw():
    """Verify chassis mode catches front corner overhang that wheel mode ignores."""
    # At y = 0.055 and yaw = +25 deg:
    # Front corner is at x_local=+0.22, y_local=+0.12:
    # y_world = 0.055 + 0.22*sin(25 deg) + 0.12*cos(25 deg) = 0.2567 m (> 0.19 m tape!).
    # Meanwhile rear left wheel at (0, +0.1075) rotated has outer corner well inside 0.19 m.
    yaw = math.radians(25.0)
    ev_wheels = SimulationEvaluatorCore(EvaluatorConfig(task=1, footprint_mode='wheels'))
    ev_chassis = SimulationEvaluatorCore(EvaluatorConfig(task=1, footprint_mode='chassis'))

    sw = ev_wheels.step(2.0, 0.055, yaw, 1.0)
    sc = ev_chassis.step(2.0, 0.055, yaw, 1.0)
    assert sw.tape_touches == 0
    assert sc.tape_touches == 1


def test_task2_obstacle_collisions_rising_edge():
    """Verify Task 2 SAT collision rising-edge counting on both obstacles."""
    ev = SimulationEvaluatorCore(EvaluatorConfig(task=2))

    # Obstacle 1 is at (4.0, 0.0) with hx=0.12 -> spans [3.88, 4.12].
    # Robot nose is x + 0.22 -> at x = 3.60, nose = 3.82 (0.06 m clear).
    s_clear = ev.step(3.60, 0.0, 0.0, 1.0)
    assert s_clear.obstacle_collisions == 0
    assert math.isclose(s_clear.min_obstacle_clearance, 0.060, abs_tol=1e-6)

    # Overlap Obstacle 1 for multiple ticks -> counts once
    s_hit1 = ev.step(3.70, 0.0, 0.0, 1.1)
    assert s_hit1.obstacle_collisions == 1
    assert s_hit1.new_obstacle_events == ['obstacle_1_box']
    assert ev.step(3.80, 0.0, 0.0, 1.2).obstacle_collisions == 1

    # Separate in left lane (>= 3 clear ticks) then clip Obstacle 2 at (8.0, 0.40)
    for k in range(4):
        assert ev.step(5.0 + 0.2 * k, 0.40, 0.0, 2.0 + 0.1 * k).obstacle_collisions == 1

    s_hit2 = ev.step(7.70, 0.40, 0.0, 4.0)
    assert s_hit2.obstacle_collisions == 2
    assert s_hit2.new_obstacle_events == ['obstacle_2_bag']


def test_reset_clears_all_counters_and_latches():
    """Verify reset() clears touches, collisions, finish state, and clearances."""
    ev = SimulationEvaluatorCore(EvaluatorConfig(task=2))
    ev.step(0.1, 0.0, 0.0, 1.0)
    ev.step(3.70, 0.075, 0.0, 2.0)
    ev.step(10.20, 0.0, 0.0, 5.0)

    ev.reset()
    assert math.isinf(ev.min_tape_clearance_overall)
    assert math.isinf(ev.min_obstacle_clearance_overall)

    s = ev.step(0.0, 0.0, 0.0, 10.0)
    assert s.tape_touches == 0
    assert s.center_tape_touches == 0
    assert s.obstacle_collisions == 0
    assert not s.finished
    assert s.nose_cross_time_s is None
    assert s.full_clear_time_s is None
