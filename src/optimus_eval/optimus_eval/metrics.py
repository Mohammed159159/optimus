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

"""Pure-Python subsystem metrics for Control, Planning, Perception, and Estimation."""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class Point2D:
    """2D planar point in odom [m]."""

    x: float
    y: float


@dataclass(frozen=True)
class TrajPoint:
    """Plain copy of TrajectoryPoint.msg fields in odom."""

    x: float
    y: float
    theta: float
    v: float = 0.0
    omega: float = 0.0
    curvature: float = 0.0
    left_bound: float = 0.20
    right_bound: float = 0.20
    t_from_start: float = 0.0


@dataclass(frozen=True)
class ObstacleBox:
    """Plain obstacle bounding box in odom."""

    x_front: float
    length: float
    y_center: float
    width: float
    lane_id: int = 0
    confirmed: bool = True


# Ground-truth Task 2 SDF obstacles matching evaluator.py / mock_environment_node.py.
TASK2_GT_OBSTACLES: Tuple[ObstacleBox, ...] = (
    ObstacleBox(x_front=3.90, length=0.20, y_center=0.00, width=0.20, lane_id=1, confirmed=True),
    ObstacleBox(x_front=7.90, length=0.20, y_center=0.40, width=0.20, lane_id=2, confirmed=True),
)

EXPECTED_FSM_SEQUENCES = {
    1: ('READY', 'FOLLOW_RIGHT', 'FINISH'),
    2: (
        'READY',
        'FOLLOW_RIGHT',
        'SWITCH_LEFT',
        'FOLLOW_LEFT',
        'SWITCH_RIGHT',
        'FOLLOW_RIGHT',
        'FINISH',
    ),
}


def wrap_to_pi(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _rms(values: Sequence[float]) -> float:
    if not values:
        return 0.0
    return math.sqrt(sum(v * v for v in values) / len(values))


def _is_ordered_subsequence(expected: Sequence[str], observed: Sequence[str]) -> bool:
    it = iter(observed)
    return all(item in it for item in expected)


# ------------------------------------------------------------------ Control
@dataclass(frozen=True)
class TrackingErrorSample:
    """Live REP-103 tracking error against nearest spatial trajectory waypoint."""

    e_y: float
    e_psi: float
    nearest_idx: int
    nearest_x: float
    nearest_y: float
    nearest_theta: float
    v_ref: float
    kappa_ref: float


@dataclass(frozen=True)
class ControlMetricsSummary:
    """Aggregated control tracking & actuation summary across a run."""

    sample_count: int
    rms_e_y_m: float
    max_abs_e_y_m: float
    rms_e_psi_rad: float
    max_abs_e_psi_rad: float
    rms_v_err_mps: float
    max_v_mps: float
    max_abs_omega_rps: float
    max_accel_mps2: float
    max_angular_accel_rps2: float


def compute_tracking_error(
    x: float,
    y: float,
    yaw: float,
    points: Sequence[TrajPoint],
) -> Optional[TrackingErrorSample]:
    """Compute REP-103 lateral and heading error via spatial closest-point projection."""
    if not points:
        return None
    best_idx = min(
        range(len(points)),
        key=lambda i: (x - points[i].x) ** 2 + (y - points[i].y) ** 2,
    )
    ref = points[best_idx]
    e_y = -math.sin(ref.theta) * (x - ref.x) + math.cos(ref.theta) * (y - ref.y)
    e_psi = wrap_to_pi(yaw - ref.theta)
    return TrackingErrorSample(
        e_y=e_y,
        e_psi=e_psi,
        nearest_idx=best_idx,
        nearest_x=ref.x,
        nearest_y=ref.y,
        nearest_theta=ref.theta,
        v_ref=ref.v,
        kappa_ref=ref.curvature,
    )


def summarize_control_run(
    e_y_list: Sequence[float],
    e_psi_list: Sequence[float],
    v_cmd_list: Sequence[float],
    v_ref_list: Sequence[float],
    omega_cmd_list: Sequence[float],
    timestamps: Sequence[float],
) -> ControlMetricsSummary:
    """Compute RMS/peak tracking errors, speed error, and finite-difference accelerations."""
    n = len(e_y_list)
    if n == 0:
        return ControlMetricsSummary(
            sample_count=0,
            rms_e_y_m=0.0,
            max_abs_e_y_m=0.0,
            rms_e_psi_rad=0.0,
            max_abs_e_psi_rad=0.0,
            rms_v_err_mps=0.0,
            max_v_mps=0.0,
            max_abs_omega_rps=0.0,
            max_accel_mps2=0.0,
            max_angular_accel_rps2=0.0,
        )

    v_errors = [vc - vr for vc, vr in zip(v_cmd_list, v_ref_list)]
    max_accel = 0.0
    max_alpha = 0.0
    for i in range(1, min(len(timestamps), len(v_cmd_list), len(omega_cmd_list))):
        dt = timestamps[i] - timestamps[i - 1]
        if dt > 1e-4:
            max_accel = max(max_accel, abs(v_cmd_list[i] - v_cmd_list[i - 1]) / dt)
            max_alpha = max(max_alpha, abs(omega_cmd_list[i] - omega_cmd_list[i - 1]) / dt)

    return ControlMetricsSummary(
        sample_count=n,
        rms_e_y_m=_rms(e_y_list),
        max_abs_e_y_m=max(abs(v) for v in e_y_list),
        rms_e_psi_rad=_rms(e_psi_list),
        max_abs_e_psi_rad=max(abs(v) for v in e_psi_list),
        rms_v_err_mps=_rms(v_errors),
        max_v_mps=max(v_cmd_list) if v_cmd_list else 0.0,
        max_abs_omega_rps=max(abs(w) for w in omega_cmd_list) if omega_cmd_list else 0.0,
        max_accel_mps2=max_accel,
        max_angular_accel_rps2=max_alpha,
    )


# ------------------------------------------------------------------ Planning
@dataclass(frozen=True)
class PlanningHorizonMetrics:
    """Geometry and corridor feasibility metrics for a single LocalTrajectory."""

    num_points: int
    horizon_length_m: float
    peak_abs_curvature: float
    peak_abs_omega: float
    min_left_bound_m: float
    min_right_bound_m: float
    min_corridor_margin_m: float
    monotonic_time: bool
    feasible_corridor: bool


@dataclass(frozen=True)
class FsmTransition:
    """Single observed MissionStatus state transition."""

    t_s: float
    state_id: int
    state_name: str
    progress_s: float
    status_message: str


@dataclass(frozen=True)
class PlanningRunSummary:
    """Aggregated planning FSM and trajectory metrics across a run."""

    task: int
    observed_states: Tuple[str, ...]
    expected_sequence_ok: bool
    num_switches: int
    peak_curvature: float
    min_corridor_margin_m: float
    infeasible_horizons: int
    elapsed_s: float


def evaluate_trajectory_horizon(
    points: Sequence[TrajPoint],
    robot_width: float = 0.306,
    safety_margin: float = 0.02,
) -> PlanningHorizonMetrics:
    """Evaluate arc length, peak curvature, time monotonicity, and corridor clearance."""
    num_pts = len(points)
    if num_pts == 0:
        return PlanningHorizonMetrics(
            num_points=0,
            horizon_length_m=0.0,
            peak_abs_curvature=0.0,
            peak_abs_omega=0.0,
            min_left_bound_m=0.0,
            min_right_bound_m=0.0,
            min_corridor_margin_m=0.0,
            monotonic_time=True,
            feasible_corridor=True,
        )

    arc_len = 0.0
    monotonic = True
    for i in range(1, num_pts):
        arc_len += math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y)
        if points[i].t_from_start < points[i - 1].t_from_start - 1e-9:
            monotonic = False

    min_left = min(pt.left_bound for pt in points)
    min_right = min(pt.right_bound for pt in points)
    w_eff = 0.5 * robot_width + safety_margin
    min_margin = min(min_left, min_right) - w_eff

    return PlanningHorizonMetrics(
        num_points=num_pts,
        horizon_length_m=arc_len,
        peak_abs_curvature=max(abs(pt.curvature) for pt in points),
        peak_abs_omega=max(abs(pt.omega) for pt in points),
        min_left_bound_m=min_left,
        min_right_bound_m=min_right,
        min_corridor_margin_m=min_margin,
        monotonic_time=monotonic,
        feasible_corridor=min_margin >= 0.0,
    )


def summarize_planning_run(
    transitions: Sequence[FsmTransition],
    horizons: Sequence[PlanningHorizonMetrics],
    task: int = 2,
) -> PlanningRunSummary:
    """Summarize FSM transition sequence and horizon feasibility over a run."""
    states = tuple(t.state_name for t in transitions)
    expected = EXPECTED_FSM_SEQUENCES.get(task, ())
    seq_ok = (
        bool(expected)
        and bool(states)
        and states[-1] == 'FINISH'
        and _is_ordered_subsequence(expected, states)
    )
    switches = sum(1 for name in states if name in ('SWITCH_LEFT', 'SWITCH_RIGHT'))

    non_empty = [h for h in horizons if h.num_points > 0]
    peak_k = max((h.peak_abs_curvature for h in non_empty), default=0.0)
    min_margin = min((h.min_corridor_margin_m for h in non_empty), default=0.0)
    infeasible = sum(1 for h in non_empty if not h.feasible_corridor)

    elapsed = 0.0
    if transitions:
        start_candidates = [t.t_s for t in transitions if t.state_name == 'FOLLOW_RIGHT']
        t0 = start_candidates[0] if start_candidates else transitions[0].t_s
        elapsed = max(0.0, transitions[-1].t_s - t0)

    return PlanningRunSummary(
        task=task,
        observed_states=states,
        expected_sequence_ok=seq_ok,
        num_switches=switches,
        peak_curvature=peak_k,
        min_corridor_margin_m=min_margin,
        infeasible_horizons=infeasible,
        elapsed_s=elapsed,
    )


# ---------------------------------------------------------------- Perception
@dataclass(frozen=True)
class LanePerceptionSummary:
    """Aggregated lane-detector accuracy and latency summary."""

    sample_count: int
    valid_frame_ratio: float
    rms_lateral_err_m: float
    max_abs_lateral_err_m: float
    rms_heading_err_rad: float
    max_abs_heading_err_rad: float
    mean_confidence: float
    mean_latency_ms: float
    p95_latency_ms: float


@dataclass(frozen=True)
class ObstacleFrameMatch:
    """Single-frame obstacle detection matching result against ground truth."""

    tp: int
    fp: int
    fn: int
    x_front_errors: Tuple[float, ...]
    y_center_errors: Tuple[float, ...]


@dataclass(frozen=True)
class ObstaclePerceptionSummary:
    """Aggregated obstacle detection precision, recall, F1, and localization RMSE."""

    tp: int
    fp: int
    fn: int
    precision: float
    recall: float
    f1: float
    rms_x_front_err_m: float
    rms_y_center_err_m: float


def compute_gt_lane_error(
    gt_x: float,
    gt_y: float,
    gt_yaw: float,
    task: int = 2,
    lane_width: float = 0.40,
) -> Tuple[float, float, int]:
    """Compute ground-truth (lateral_error, heading_error, lane_id) for the active lane."""
    del gt_x  # longitudinal position does not alter nominal straight-lane centerline
    if task == 2 and gt_y >= 0.5 * lane_width:
        center_y = lane_width
        lane_id = 2
    else:
        center_y = 0.0
        lane_id = 1
    return gt_y - center_y, wrap_to_pi(gt_yaw), lane_id


def summarize_lane_perception(
    est_lat: Sequence[float],
    gt_lat: Sequence[float],
    est_head: Sequence[float],
    gt_head: Sequence[float],
    confidences: Sequence[float],
    latencies_s: Sequence[float] = (),
    min_confidence: float = 0.3,
) -> LanePerceptionSummary:
    """Summarize lane-detection lateral/heading errors, confidence, and latency."""
    n = len(est_lat)
    if n == 0:
        return LanePerceptionSummary(
            sample_count=0,
            valid_frame_ratio=0.0,
            rms_lateral_err_m=0.0,
            max_abs_lateral_err_m=0.0,
            rms_heading_err_rad=0.0,
            max_abs_heading_err_rad=0.0,
            mean_confidence=0.0,
            mean_latency_ms=0.0,
            p95_latency_ms=0.0,
        )

    valid_indices = [i for i, c in enumerate(confidences) if c >= min_confidence]
    valid_ratio = len(valid_indices) / n
    eval_indices = valid_indices if valid_indices else list(range(n))

    lat_errs = [est_lat[i] - gt_lat[i] for i in eval_indices]
    head_errs = [wrap_to_pi(est_head[i] - gt_head[i]) for i in eval_indices]

    if latencies_s:
        sorted_lat_ms = sorted(lat * 1000.0 for lat in latencies_s)
        mean_lat_ms = sum(sorted_lat_ms) / len(sorted_lat_ms)
        p95_idx = min(len(sorted_lat_ms) - 1, int(math.floor(0.95 * (len(sorted_lat_ms) - 1))))
        p95_lat_ms = sorted_lat_ms[p95_idx]
    else:
        mean_lat_ms = 0.0
        p95_lat_ms = 0.0

    return LanePerceptionSummary(
        sample_count=n,
        valid_frame_ratio=valid_ratio,
        rms_lateral_err_m=_rms(lat_errs),
        max_abs_lateral_err_m=max(abs(e) for e in lat_errs),
        rms_heading_err_rad=_rms(head_errs),
        max_abs_heading_err_rad=max(abs(e) for e in head_errs),
        mean_confidence=sum(confidences) / n,
        mean_latency_ms=mean_lat_ms,
        p95_latency_ms=p95_lat_ms,
    )


def match_obstacles_frame(
    detected: Sequence[ObstacleBox],
    ground_truth: Sequence[ObstacleBox],
    match_dist_m: float = 0.35,
) -> ObstacleFrameMatch:
    """Greedily match confirmed detections 1-to-1 against ground-truth obstacles."""
    preds = [o for o in detected if o.confirmed]
    pairs: List[Tuple[float, int, int]] = []
    for pi, pred in enumerate(preds):
        for gi, gt in enumerate(ground_truth):
            dist = math.hypot(pred.x_front - gt.x_front, pred.y_center - gt.y_center)
            if dist <= match_dist_m:
                pairs.append((dist, pi, gi))
    pairs.sort(key=lambda item: item[0])

    matched_preds = set()
    matched_gts = set()
    x_errs: List[float] = []
    y_errs: List[float] = []
    for _, pi, gi in pairs:
        if pi in matched_preds or gi in matched_gts:
            continue
        matched_preds.add(pi)
        matched_gts.add(gi)
        x_errs.append(preds[pi].x_front - ground_truth[gi].x_front)
        y_errs.append(preds[pi].y_center - ground_truth[gi].y_center)

    tp = len(matched_preds)
    fp = len(preds) - tp
    fn = len(ground_truth) - len(matched_gts)
    return ObstacleFrameMatch(
        tp=tp,
        fp=fp,
        fn=fn,
        x_front_errors=tuple(x_errs),
        y_center_errors=tuple(y_errs),
    )


def summarize_obstacle_perception(
    matches: Sequence[ObstacleFrameMatch],
) -> ObstaclePerceptionSummary:
    """Aggregate per-frame obstacle matches into precision, recall, F1, and RMSE."""
    tp = sum(m.tp for m in matches)
    fp = sum(m.fp for m in matches)
    fn = sum(m.fn for m in matches)
    precision = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    recall = tp / (tp + fn) if (tp + fn) > 0 else 0.0
    f1 = (2.0 * precision * recall / (precision + recall)) if (precision + recall) > 0.0 else 0.0

    all_x: List[float] = []
    all_y: List[float] = []
    for m in matches:
        all_x.extend(m.x_front_errors)
        all_y.extend(m.y_center_errors)

    return ObstaclePerceptionSummary(
        tp=tp,
        fp=fp,
        fn=fn,
        precision=precision,
        recall=recall,
        f1=f1,
        rms_x_front_err_m=_rms(all_x),
        rms_y_center_err_m=_rms(all_y),
    )


# ---------------------------------------------------------------- Estimation
@dataclass(frozen=True)
class EstimationSampleError:
    """Single-sample state estimation error against ground truth."""

    err_x: float
    err_y: float
    err_xy: float
    err_yaw: float
    err_vx: float
    err_vyaw: float
    cov_valid: bool


@dataclass(frozen=True)
class EstimationMetricsSummary:
    """Aggregated state estimation accuracy and covariance health summary."""

    sample_count: int
    rmse_xy_m: float
    max_xy_m: float
    rmse_x_m: float
    rmse_y_m: float
    rmse_yaw_rad: float
    max_yaw_rad: float
    rmse_vx_mps: float
    rmse_vyaw_rps: float
    final_drift_xy_m: float
    cov_valid_ratio: float


def compute_estimation_error(
    est_x: float,
    est_y: float,
    est_yaw: float,
    gt_x: float,
    gt_y: float,
    gt_yaw: float,
    est_vx: float = 0.0,
    est_vyaw: float = 0.0,
    gt_vx: float = 0.0,
    gt_vyaw: float = 0.0,
    pose_cov_diag: Sequence[float] = (1.0, 1.0, 1.0),
    twist_cov_diag: Sequence[float] = (1.0, 1.0),
) -> EstimationSampleError:
    """Compute pose, yaw, and twist errors plus covariance positivity check."""
    ex = est_x - gt_x
    ey = est_y - gt_y
    cov_ok = all(
        math.isfinite(c) and c > 0.0 for c in (*pose_cov_diag, *twist_cov_diag)
    )
    vals_ok = all(
        math.isfinite(v)
        for v in (est_x, est_y, est_yaw, est_vx, est_vyaw)
    )
    return EstimationSampleError(
        err_x=ex,
        err_y=ey,
        err_xy=math.hypot(ex, ey),
        err_yaw=wrap_to_pi(est_yaw - gt_yaw),
        err_vx=est_vx - gt_vx,
        err_vyaw=est_vyaw - gt_vyaw,
        cov_valid=cov_ok and vals_ok,
    )


def summarize_estimation_run(
    errors: Sequence[EstimationSampleError],
) -> EstimationMetricsSummary:
    """Summarize state estimation RMSE, max errors, final drift, and covariance ratio."""
    n = len(errors)
    if n == 0:
        return EstimationMetricsSummary(
            sample_count=0,
            rmse_xy_m=0.0,
            max_xy_m=0.0,
            rmse_x_m=0.0,
            rmse_y_m=0.0,
            rmse_yaw_rad=0.0,
            max_yaw_rad=0.0,
            rmse_vx_mps=0.0,
            rmse_vyaw_rps=0.0,
            final_drift_xy_m=0.0,
            cov_valid_ratio=0.0,
        )

    return EstimationMetricsSummary(
        sample_count=n,
        rmse_xy_m=_rms([e.err_xy for e in errors]),
        max_xy_m=max(e.err_xy for e in errors),
        rmse_x_m=_rms([e.err_x for e in errors]),
        rmse_y_m=_rms([e.err_y for e in errors]),
        rmse_yaw_rad=_rms([e.err_yaw for e in errors]),
        max_yaw_rad=max(abs(e.err_yaw) for e in errors),
        rmse_vx_mps=_rms([e.err_vx for e in errors]),
        rmse_vyaw_rps=_rms([e.err_vyaw for e in errors]),
        final_drift_xy_m=errors[-1].err_xy,
        cov_valid_ratio=sum(1 for e in errors if e.cov_valid) / n,
    )
