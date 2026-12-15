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

"""Unit tests for pure-Python Control, Planning, and Perception metrics."""

import math

from optimus_eval.metrics import (
    compute_estimation_error,
    compute_gt_lane_error,
    compute_tracking_error,
    evaluate_trajectory_horizon,
    FsmTransition,
    match_obstacles_frame,
    ObstacleBox,
    summarize_control_run,
    summarize_estimation_run,
    summarize_lane_perception,
    summarize_obstacle_perception,
    summarize_planning_run,
    TrajPoint,
)
import pytest


def test_compute_tracking_error_straight_and_rotated():
    """Verify REP-103 closest-point projection on straight and rotated paths."""
    assert compute_tracking_error(0.0, 0.0, 0.0, []) is None

    straight = [TrajPoint(x=0.5 * i, y=0.0, theta=0.0, v=1.0) for i in range(5)]
    sample = compute_tracking_error(1.02, 0.05, 0.10, straight)
    assert sample is not None
    assert sample.nearest_idx == 2
    assert sample.e_y == pytest.approx(0.05, abs=1e-9)
    assert sample.e_psi == pytest.approx(0.10, abs=1e-9)

    heading = math.pi / 4.0
    rotated = [
        TrajPoint(
            x=math.cos(heading),
            y=math.sin(heading),
            theta=heading,
            v=1.2,
            curvature=0.5,
        )
    ]
    # Offset by +0.10 m along the path's left normal (-sin(h), cos(h)).
    px = math.cos(heading) - 0.10 * math.sin(heading)
    py = math.sin(heading) + 0.10 * math.cos(heading)
    rot_sample = compute_tracking_error(px, py, heading - 0.05, rotated)
    assert rot_sample is not None
    assert rot_sample.e_y == pytest.approx(0.10, abs=1e-9)
    assert rot_sample.e_psi == pytest.approx(-0.05, abs=1e-9)
    assert rot_sample.kappa_ref == pytest.approx(0.5)


def test_summarize_control_run_metrics():
    """Verify RMS/peak tracking errors, velocity error, and finite-diff accel."""
    empty = summarize_control_run([], [], [], [], [], [])
    assert empty.sample_count == 0

    summary = summarize_control_run(
        e_y_list=[0.03, -0.04],
        e_psi_list=[0.10, -0.10],
        v_cmd_list=[1.0, 1.2],
        v_ref_list=[1.0, 1.0],
        omega_cmd_list=[0.2, -0.4],
        timestamps=[0.0, 0.1],
    )
    assert summary.sample_count == 2
    assert summary.rms_e_y_m == pytest.approx(math.sqrt((0.03 ** 2 + 0.04 ** 2) / 2.0))
    assert summary.max_abs_e_y_m == pytest.approx(0.04)
    assert summary.rms_e_psi_rad == pytest.approx(0.10)
    assert summary.rms_v_err_mps == pytest.approx(math.sqrt(0.04 / 2.0))
    assert summary.max_v_mps == pytest.approx(1.2)
    assert summary.max_abs_omega_rps == pytest.approx(0.4)
    assert summary.max_accel_mps2 == pytest.approx(2.0)
    assert summary.max_angular_accel_rps2 == pytest.approx(6.0)


def test_evaluate_trajectory_horizon_and_summarize_planning():
    """Verify corridor feasibility, monotonic time check, and FSM sequence check."""
    empty_h = evaluate_trajectory_horizon([])
    assert empty_h.num_points == 0
    assert empty_h.feasible_corridor

    feasible_pts = [
        TrajPoint(
            x=0.5 * i,
            y=0.0,
            theta=0.0,
            v=1.0,
            omega=0.5 if i == 1 else 0.0,
            curvature=0.5 if i == 1 else 0.0,
            left_bound=0.20,
            right_bound=0.20,
            t_from_start=0.5 * i,
        )
        for i in range(3)
    ]
    h_ok = evaluate_trajectory_horizon(feasible_pts, robot_width=0.24, safety_margin=0.02)
    assert h_ok.horizon_length_m == pytest.approx(1.0)
    assert h_ok.peak_abs_curvature == pytest.approx(0.5)
    assert h_ok.min_corridor_margin_m == pytest.approx(0.20 - 0.14)
    assert h_ok.monotonic_time
    assert h_ok.feasible_corridor

    bad_pts = [
        TrajPoint(x=0.0, y=0.0, theta=0.0, left_bound=0.10, right_bound=0.20, t_from_start=1.0),
        TrajPoint(x=0.5, y=0.0, theta=0.0, left_bound=0.20, right_bound=0.20, t_from_start=0.5),
    ]
    h_bad = evaluate_trajectory_horizon(bad_pts, robot_width=0.24, safety_margin=0.02)
    assert not h_bad.monotonic_time
    assert not h_bad.feasible_corridor
    assert h_bad.min_corridor_margin_m == pytest.approx(-0.04)

    transitions_t2 = [
        FsmTransition(0.0, 1, 'READY', 0.0, 'armed'),
        FsmTransition(1.0, 4, 'FOLLOW_RIGHT', 0.0, 'start'),
        FsmTransition(3.0, 5, 'SWITCH_LEFT', 2.0, 'obs 1'),
        FsmTransition(4.5, 6, 'FOLLOW_LEFT', 3.5, 'aligned'),
        FsmTransition(7.0, 7, 'SWITCH_RIGHT', 6.0, 'obs 2'),
        FsmTransition(8.5, 4, 'FOLLOW_RIGHT', 7.5, 'aligned'),
        FsmTransition(11.0, 8, 'FINISH', 10.3, 'done'),
    ]
    plan_sum = summarize_planning_run(transitions_t2, [h_ok, h_bad], task=2)
    assert plan_sum.expected_sequence_ok
    assert plan_sum.num_switches == 2
    assert plan_sum.infeasible_horizons == 1
    assert plan_sum.elapsed_s == pytest.approx(10.0)

    bad_seq = summarize_planning_run(transitions_t2[:3], [h_ok], task=2)
    assert not bad_seq.expected_sequence_ok


def test_perception_lane_and_obstacle_metrics():
    """Verify GT lane error, confidence/latency summary, and obstacle matching."""
    lat_r, head_r, lid_r = compute_gt_lane_error(2.0, 0.05, 0.02, task=2, lane_width=0.40)
    assert (lat_r, head_r, lid_r) == (pytest.approx(0.05), pytest.approx(0.02), 1)

    lat_l, head_l, lid_l = compute_gt_lane_error(4.0, 0.38, -0.03, task=2, lane_width=0.40)
    assert (lat_l, head_l, lid_l) == (pytest.approx(-0.02), pytest.approx(-0.03), 2)

    # Task 1 never switches to left lane.
    lat_t1, _, lid_t1 = compute_gt_lane_error(4.0, 0.35, 0.0, task=1, lane_width=0.40)
    assert (lat_t1, lid_t1) == (pytest.approx(0.35), 1)

    lane_sum = summarize_lane_perception(
        est_lat=[0.02, 0.99, 0.00],
        gt_lat=[0.00, 0.00, 0.02],
        est_head=[0.01, 0.50, -0.01],
        gt_head=[0.00, 0.00, 0.01],
        confidences=[0.9, 0.1, 0.8],
        latencies_s=[0.02, 0.04, 0.06],
        min_confidence=0.3,
    )
    assert lane_sum.sample_count == 3
    assert lane_sum.valid_frame_ratio == pytest.approx(2.0 / 3.0)
    assert lane_sum.rms_lateral_err_m == pytest.approx(0.02)
    assert lane_sum.mean_latency_ms == pytest.approx(40.0)
    assert lane_sum.p95_latency_ms >= 40.0

    gt_obs = [ObstacleBox(x_front=3.90, length=0.20, y_center=0.0, width=0.20, lane_id=1)]
    preds = [
        ObstacleBox(x_front=3.94, length=0.20, y_center=0.03, width=0.20, confirmed=True),
        ObstacleBox(x_front=5.00, length=0.20, y_center=0.40, width=0.20, confirmed=True),
        ObstacleBox(x_front=2.00, length=0.20, y_center=0.00, width=0.20, confirmed=False),
    ]
    match = match_obstacles_frame(preds, gt_obs, match_dist_m=0.35)
    assert match.tp == 1
    assert match.fp == 1
    assert match.fn == 0

    obs_sum = summarize_obstacle_perception([match])
    assert obs_sum.precision == pytest.approx(0.5)
    assert obs_sum.recall == pytest.approx(1.0)
    assert obs_sum.f1 == pytest.approx(2.0 / 3.0)
    assert obs_sum.rms_x_front_err_m == pytest.approx(0.04)
    assert obs_sum.rms_y_center_err_m == pytest.approx(0.03)


def test_estimation_metrics():
    """Verify pose/twist estimation errors, covariance checks, and summary."""
    empty = summarize_estimation_run([])
    assert empty.sample_count == 0

    s1 = compute_estimation_error(
        est_x=1.03,
        est_y=0.04,
        est_yaw=0.05,
        gt_x=1.00,
        gt_y=0.00,
        gt_yaw=0.00,
        est_vx=1.05,
        est_vyaw=0.10,
        gt_vx=1.00,
        gt_vyaw=0.08,
        pose_cov_diag=(0.01, 0.01, 0.01),
        twist_cov_diag=(0.02, 0.02),
    )
    assert s1.err_xy == pytest.approx(0.05)
    assert s1.err_yaw == pytest.approx(0.05)
    assert s1.err_vx == pytest.approx(0.05)
    assert s1.err_vyaw == pytest.approx(0.02)
    assert s1.cov_valid

    # Zero covariance diagonal marks sample covariance invalid.
    s2 = compute_estimation_error(
        est_x=2.00,
        est_y=0.10,
        est_yaw=-0.05,
        gt_x=2.00,
        gt_y=0.00,
        gt_yaw=0.00,
        pose_cov_diag=(0.0, 0.01, 0.01),
        twist_cov_diag=(0.02, 0.02),
    )
    assert not s2.cov_valid

    summary = summarize_estimation_run([s1, s2])
    assert summary.sample_count == 2
    assert summary.rmse_xy_m == pytest.approx(math.sqrt((0.05 ** 2 + 0.10 ** 2) / 2.0))
    assert summary.max_xy_m == pytest.approx(0.10)
    assert summary.rmse_yaw_rad == pytest.approx(0.05)
    assert summary.final_drift_xy_m == pytest.approx(0.10)
    assert summary.cov_valid_ratio == pytest.approx(0.5)
