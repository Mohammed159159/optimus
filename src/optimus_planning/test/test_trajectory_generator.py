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

"""L1 unit tests for TrajectoryGeneratorBase strategies (no ROS 2 runtime)."""

import math

from optimus_planning.core.mission_fsm import Lane, TrajectoryMode
from optimus_planning.core.trajectory_generator_base import (
    create_trajectory_generator,
    CubicSplineTrajectoryGenerator,
    ObstacleCorridor,
    odom_to_track_lateral,
    QuinticSplineTrajectoryGenerator,
    StepOffsetTrajectoryGenerator,
    TrajectoryGeneratorConfig,
)
import pytest


def test_factory_creates_all_strategies_and_rejects_unknown():
    """Factory returns the matching subclass and raises ValueError otherwise."""
    assert isinstance(
        create_trajectory_generator('step_offset'), StepOffsetTrajectoryGenerator
    )
    assert isinstance(
        create_trajectory_generator('cubic_spline'), CubicSplineTrajectoryGenerator
    )
    assert isinstance(
        create_trajectory_generator('quintic_spline'), QuinticSplineTrajectoryGenerator
    )
    with pytest.raises(ValueError, match='Unknown planner_algo'):
        create_trajectory_generator('invalid_algo')


@pytest.mark.parametrize('algo', ['step_offset', 'cubic_spline', 'quintic_spline'])
def test_mode_stop_returns_empty(algo):
    """MODE_STOP always produces an empty trajectory."""
    gen = create_trajectory_generator(algo)
    pts = gen.generate(TrajectoryMode.STOP, 1.0, 0.0, 0.0, 0.0, 0.40)
    assert pts == []


@pytest.mark.parametrize('lane, expected_y', [(Lane.RIGHT, 0.0), (Lane.LEFT, 0.40)])
def test_mode_finish_straight_zero_velocity(lane, expected_y):
    """MODE_FINISH emits straight zero-velocity extension in the active lane."""
    cfg = TrajectoryGeneratorConfig(finish_horizon_m=1.0, ds_m=0.10)
    gen = create_trajectory_generator('quintic_spline', cfg)
    pts = gen.generate(
        TrajectoryMode.FINISH,
        0.0,
        0.0,
        0.0,
        9.8,
        0.40,
        current_lane=lane,
    )
    assert len(pts) == 11
    assert pts[0].x == pytest.approx(9.8)
    assert pts[-1].x == pytest.approx(10.8)
    for pt in pts:
        assert pt.y == pytest.approx(expected_y)
        assert pt.theta == pytest.approx(0.0)
        assert pt.v == 0.0
        assert pt.omega == 0.0
        assert pt.curvature == 0.0
        assert pt.t_from_start == 0.0


def test_lane_keep_right_left_and_rotated_track_frame():
    """MODE_LANE_KEEP respects active lane and transforms cleanly into odom."""
    cfg = TrajectoryGeneratorConfig(horizon_m=1.0, ds_m=0.10)
    gen = create_trajectory_generator('quintic_spline', cfg)

    right_pts = gen.generate(
        TrajectoryMode.LANE_KEEP, 1.2, 0.0, 0.0, 2.0, 0.40, current_lane=Lane.RIGHT
    )
    assert len(right_pts) == 11
    assert right_pts[0].x == pytest.approx(2.0)
    assert right_pts[-1].x == pytest.approx(3.0)
    assert all(pt.y == pytest.approx(0.0) for pt in right_pts)
    assert right_pts[0].t_from_start == 0.0
    assert right_pts[-1].t_from_start == pytest.approx(1.0 / 1.2)

    heading = 0.25
    y_off = 0.12
    left_pts = gen.generate(
        TrajectoryMode.LANE_KEEP, 1.0, y_off, heading, 1.5, 0.40, current_lane=Lane.LEFT
    )
    for pt in left_pts:
        lat = odom_to_track_lateral(pt.x, pt.y, y_off, heading)
        assert lat == pytest.approx(0.40, abs=1e-9)
        assert pt.theta == pytest.approx(heading, abs=1e-9)
        assert pt.v == pytest.approx(1.0)
        assert pt.omega == pytest.approx(0.0)
        assert pt.curvature == pytest.approx(0.0)


@pytest.mark.parametrize('algo', ['step_offset', 'cubic_spline', 'quintic_spline'])
@pytest.mark.parametrize(
    'mode, y0, y1',
    [
        (TrajectoryMode.SWITCH_LEFT, 0.0, 0.40),
        (TrajectoryMode.SWITCH_RIGHT, 0.40, 0.0),
    ],
)
def test_switch_endpoints_and_flat_continuation(algo, mode, y0, y1):
    """All switch strategies start at y0, reach y1 at s0+L, and continue flat."""
    cfg = TrajectoryGeneratorConfig(horizon_m=2.5, ds_m=0.05)
    gen = create_trajectory_generator(algo, cfg)
    pts = gen.generate(
        mode,
        1.0,
        0.0,
        0.0,
        2.0,
        0.40,
        num_lanes=2,
        switch_start_s=2.0,
        switch_length_m=1.5,
    )
    assert len(pts) == 51
    if algo == 'step_offset':
        assert pts[0].y == pytest.approx(y1)
        assert all(pt.curvature == pytest.approx(0.0) for pt in pts)
        assert all(pt.omega == pytest.approx(0.0) for pt in pts)
    else:
        assert pts[0].y == pytest.approx(y0)
    # At u = 1.0 (s = 3.5, index 30) and beyond, trajectory sits on target lane y1.
    for pt in pts[30:]:
        assert pt.y == pytest.approx(y1, abs=1e-9)
        assert pt.theta == pytest.approx(0.0, abs=1e-9)
        assert pt.curvature == pytest.approx(0.0, abs=1e-9)
        assert pt.omega == pytest.approx(0.0, abs=1e-9)


def test_quintic_spline_kinematics_and_curvature():
    """Quintic S-curve has zero endpoint curvature, expected peak, and valid tangents."""
    cfg = TrajectoryGeneratorConfig(horizon_m=2.0, ds_m=0.01)
    gen = create_trajectory_generator('quintic_spline', cfg)
    lane_w = 0.40
    length = 1.5
    speed = 1.4
    pts = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        speed,
        0.0,
        0.0,
        1.0,
        lane_w,
        num_lanes=2,
        switch_start_s=1.0,
        switch_length_m=length,
    )
    end_idx = int(round(length / 0.01))
    assert pts[0].curvature == pytest.approx(0.0, abs=1e-9)
    assert pts[end_idx].curvature == pytest.approx(0.0, abs=1e-9)

    peak_kappa = max(abs(pt.curvature) for pt in pts[: end_idx + 1])
    small_angle_peak = 5.7735 * lane_w / (length * length)
    assert 0.90 * small_angle_peak <= peak_kappa <= small_angle_peak

    for i in range(1, end_idx):
        dx = pts[i + 1].x - pts[i - 1].x
        dy = pts[i + 1].y - pts[i - 1].y
        assert pts[i].theta == pytest.approx(math.atan2(dy, dx), abs=1e-3)
        assert pts[i].omega == pytest.approx(speed * pts[i].curvature, abs=1e-9)
        assert pts[i].t_from_start > pts[i - 1].t_from_start


def test_cubic_spline_kinematics_and_endpoint_curvature():
    """Cubic S-curve has zero endpoint slope, nonzero endpoint kappa, and valid tangents."""
    cfg = TrajectoryGeneratorConfig(horizon_m=2.0, ds_m=0.01)
    gen = create_trajectory_generator('cubic_spline', cfg)
    lane_w = 0.40
    length = 1.5
    speed = 1.2
    pts = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        speed,
        0.0,
        0.0,
        1.0,
        lane_w,
        num_lanes=2,
        switch_start_s=1.0,
        switch_length_m=length,
    )
    end_idx = int(round(length / 0.01))
    expected_kappa_0 = 6.0 * lane_w / (length * length)
    assert pts[0].theta == pytest.approx(0.0, abs=1e-9)
    assert pts[0].curvature == pytest.approx(expected_kappa_0, abs=1e-9)
    assert pts[end_idx].curvature == pytest.approx(0.0, abs=1e-9)
    assert pts[end_idx - 1].curvature == pytest.approx(-expected_kappa_0, rel=0.03)

    for i in range(1, end_idx):
        dx = pts[i + 1].x - pts[i - 1].x
        dy = pts[i + 1].y - pts[i - 1].y
        assert pts[i].theta == pytest.approx(math.atan2(dy, dx), abs=1e-3)
        assert pts[i].omega == pytest.approx(speed * pts[i].curvature, abs=1e-9)


def test_switch_spatial_anchoring_does_not_slide():
    """Advancing progress_s mid-switch keeps identical odom points at overlapping s."""
    cfg = TrajectoryGeneratorConfig(horizon_m=2.0, ds_m=0.05)
    gen = create_trajectory_generator('quintic_spline', cfg)
    pts_a = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        0.0,
        0.0,
        2.0,
        0.40,
        num_lanes=2,
        switch_start_s=2.0,
        switch_length_m=1.5,
    )
    pts_b = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        0.0,
        0.0,
        2.5,
        0.40,
        num_lanes=2,
        switch_start_s=2.0,
        switch_length_m=1.5,
    )
    # s = 2.5 is index 10 in pts_a and index 0 in pts_b.
    for i in range(25):
        assert pts_b[i].x == pytest.approx(pts_a[i + 10].x, abs=1e-9)
        assert pts_b[i].y == pytest.approx(pts_a[i + 10].y, abs=1e-9)
        assert pts_b[i].theta == pytest.approx(pts_a[i + 10].theta, abs=1e-9)


def test_rotated_track_frame_preserves_curvature():
    """Vision-anchored rotated track frame rotates (x, y, theta) and preserves curvature."""
    cfg = TrajectoryGeneratorConfig(horizon_m=1.8, ds_m=0.05)
    gen = create_trajectory_generator('quintic_spline', cfg)
    heading = 0.20
    y_off = -0.15
    pts_zero = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        0.0,
        0.0,
        1.0,
        0.40,
        num_lanes=2,
        switch_start_s=1.0,
        switch_length_m=1.5,
    )
    pts_rot = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        y_off,
        heading,
        1.0,
        0.40,
        num_lanes=2,
        switch_start_s=1.0,
        switch_length_m=1.5,
    )
    for p0, pr in zip(pts_zero, pts_rot):
        assert pr.curvature == pytest.approx(p0.curvature, abs=1e-9)
        assert pr.theta == pytest.approx(
            math.atan2(math.sin(p0.theta + heading), math.cos(p0.theta + heading)),
            abs=1e-9,
        )
        assert odom_to_track_lateral(pr.x, pr.y, y_off, heading) == pytest.approx(p0.y, abs=1e-9)


def test_corridor_bounds_raw_and_obstacle_narrowing():
    """Corridor bounds report raw clearance, widen on switches, and narrow around obstacles."""
    cfg = TrajectoryGeneratorConfig(horizon_m=2.0, ds_m=0.10, obstacle_x_margin_m=0.10)
    gen = create_trajectory_generator('quintic_spline', cfg)

    # Single-lane keep: raw half-lane width on each side (not pre-subtracted).
    keep_pts = gen.generate(
        TrajectoryMode.LANE_KEEP, 1.0, 0.0, 0.0, 0.0, 0.40, current_lane=Lane.RIGHT, num_lanes=1
    )
    for pt in keep_pts:
        assert pt.left_bound == pytest.approx(0.20)
        assert pt.right_bound == pytest.approx(0.20)

    # Switch in 2-lane track widens bounds to two-lane union [-0.20, +0.60].
    sw_pts = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        0.0,
        0.0,
        2.0,
        0.40,
        num_lanes=2,
        switch_start_s=2.0,
        switch_length_m=1.5,
    )
    for pt in sw_pts:
        assert pt.left_bound + pt.right_bound == pytest.approx(0.80)
        assert pt.left_bound >= 0.0
        assert pt.right_bound >= 0.0

    # Confirmed obstacle in right lane narrows right_bound near obstacle; unconfirmed ignored.
    confirmed_obs = ObstacleCorridor(
        x_front=3.0, length=0.20, d_center=0.0, width=0.20, lane_id=Lane.RIGHT, confirmed=True
    )
    unconfirmed_obs = ObstacleCorridor(
        x_front=2.2, length=0.20, d_center=0.40, width=0.20, lane_id=Lane.LEFT, confirmed=False
    )
    obs_pts = gen.generate(
        TrajectoryMode.SWITCH_LEFT,
        1.0,
        0.0,
        0.0,
        2.0,
        0.40,
        num_lanes=2,
        switch_start_s=2.0,
        switch_length_m=1.5,
        obstacles=[confirmed_obs, unconfirmed_obs],
    )
    # At s = 2.2 (index 2), unconfirmed left-lane obstacle does not narrow left_bound.
    assert obs_pts[2].left_bound + obs_pts[2].right_bound == pytest.approx(0.80)
    # At s = 3.1 (index 11), robot is near target left lane (d > 0.10), right_bound capped
    # at obstacle left face (d_center + width/2 = 0.10), so right_bound = d - 0.10.
    pt_obs = obs_pts[11]
    assert pt_obs.right_bound == pytest.approx(pt_obs.y - 0.10, abs=1e-9)
    assert pt_obs.left_bound == pytest.approx(0.60 - pt_obs.y, abs=1e-9)
    assert all(pt.left_bound >= 0.0 and pt.right_bound >= 0.0 for pt in obs_pts)


def test_corridor_uses_measured_tapes():
    """Bounds follow the measured tape positions; a wrong count falls back to nominal."""
    gen = create_trajectory_generator('quintic_spline')

    def first(mode=TrajectoryMode.LANE_KEEP, lane=Lane.RIGHT, tapes=(-0.21, 0.18, 0.59)):
        return gen.generate(mode, 1.0, 0.0, 0.0, 0.0, 0.40, current_lane=lane, num_lanes=2,
                            switch_start_s=0.0, switch_length_m=1.5, tape_d=tapes)[0]

    assert first().left_bound == pytest.approx(0.18)
    assert first().right_bound == pytest.approx(0.21)
    assert first(lane=Lane.LEFT).left_bound == pytest.approx(0.19)
    assert first(lane=Lane.LEFT).right_bound == pytest.approx(0.22)
    assert first(mode=TrajectoryMode.SWITCH_LEFT).left_bound == pytest.approx(0.59)
    assert first(tapes=()).left_bound == pytest.approx(0.20)
