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

"""Pure-Python local trajectory generation cores (zero rclpy imports)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple, Type

from optimus_planning.core.mission_fsm import Lane, TrajectoryMode


@dataclass
class TrajectoryPointData:
    """Plain trajectory sample strictly in odom (maps to TrajectoryPoint.msg)."""

    x: float
    y: float
    theta: float
    v: float
    omega: float
    curvature: float
    left_bound: float
    right_bound: float
    t_from_start: float


@dataclass
class TrajectoryGeneratorConfig:
    """Parameters governing local trajectory horizon and corridor generation."""

    horizon_m: float = 2.5
    ds_m: float = 0.05
    finish_horizon_m: float = 1.5
    default_lane_width_m: float = 0.40
    default_switch_length_m: float = 1.5
    obstacle_x_margin_m: float = 0.15
    obstacle_y_margin_m: float = 0.0


@dataclass
class ObstacleCorridor:
    """Obstacle geometry in track coordinates for raw corridor bound narrowing."""

    x_front: float
    length: float
    d_center: float
    width: float
    lane_id: int
    confirmed: bool = True


def _wrap_to_pi(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def odom_to_track_lateral(
    x: float, y: float, track_y_offset: float, track_heading: float
) -> float:
    """Project an odom (x, y) position onto the track lateral axis (+y left)."""
    return -math.sin(track_heading) * x + math.cos(track_heading) * (y - track_y_offset)


def _track_to_odom(
    s: float, d: float, dd_ds: float, track_y_offset: float, track_heading: float
) -> Tuple[float, float, float]:
    """Transform track (s, d, dd/ds) state into odom (x, y, theta)."""
    cos_h = math.cos(track_heading)
    sin_h = math.sin(track_heading)
    x = cos_h * s - sin_h * d
    y = track_y_offset + sin_h * s + cos_h * d
    theta = _wrap_to_pi(track_heading + math.atan2(dd_ds, 1.0))
    return x, y, theta


class TrajectoryGeneratorBase(ABC):
    """Abstract base class for swappable S-curve & lane-keep trajectory planners."""

    def __init__(self, config: Optional[TrajectoryGeneratorConfig] = None) -> None:
        """Initialize the trajectory generator with optional configuration."""
        self._config = config or TrajectoryGeneratorConfig()

    @property
    def config(self) -> TrajectoryGeneratorConfig:
        """Return active generator configuration."""
        return self._config

    @abstractmethod
    def _switch_profile(self, u: float) -> Tuple[float, float, float]:
        """Evaluate normalized lateral transition (p, dp/du, d2p/du2) for u in [0, 1]."""
        raise NotImplementedError

    def _corridor_bounds(
        self,
        mode: int,
        s: float,
        d: float,
        lane_w: float,
        current_lane: int,
        num_lanes: int,
        obstacles: Sequence[ObstacleCorridor],
        tape_d: Sequence[float] = (),
    ) -> Tuple[float, float]:
        """Compute raw physical (left_bound, right_bound) clearance at (s, d)."""
        # Tape positions right to left: measured by the world model when available.
        n_tapes = max(num_lanes, 2 if current_lane == Lane.LEFT else 1) + 1
        tapes = list(tape_d) if len(tape_d) == n_tapes else [
            (i - 0.5) * lane_w for i in range(n_tapes)]
        if mode in (TrajectoryMode.SWITCH_LEFT, TrajectoryMode.SWITCH_RIGHT) and num_lanes >= 2:
            d_min, d_max = tapes[0], tapes[2]
        elif current_lane == Lane.LEFT:
            d_min, d_max = tapes[1], tapes[2]
        else:
            d_min, d_max = tapes[0], tapes[1]

        x_margin = self._config.obstacle_x_margin_m
        y_margin = self._config.obstacle_y_margin_m
        for obs in obstacles:
            if not obs.confirmed:
                continue
            if obs.x_front - x_margin <= s <= obs.x_front + obs.length + x_margin:
                half_w = 0.5 * obs.width + y_margin
                obs_right = obs.d_center - half_w
                obs_left = obs.d_center + half_w
                if obs.d_center < d:
                    d_min = max(d_min, obs_left)
                elif obs.d_center > d:
                    d_max = min(d_max, obs_right)
                else:
                    d_min = d
                    d_max = d

        return max(0.0, d_max - d), max(0.0, d - d_min)

    def generate(
        self,
        mode: int,
        target_speed: float,
        track_y_offset: float,
        track_heading: float,
        progress_s: float,
        lane_width: float,
        *,
        current_lane: int = 1,
        num_lanes: int = 1,
        switch_start_s: Optional[float] = None,
        switch_length_m: Optional[float] = None,
        obstacles: Sequence[ObstacleCorridor] = (),
        tape_d: Sequence[float] = (),
    ) -> List[TrajectoryPointData]:
        """Generate an ordered horizon of TrajectoryPointData strictly in odom."""
        if mode == TrajectoryMode.STOP:
            return []

        cfg = self._config
        lane_w = lane_width if lane_width > 0.0 else cfg.default_lane_width_m
        ds = max(cfg.ds_m, 1e-3)
        is_finish = mode == TrajectoryMode.FINISH
        horizon = cfg.finish_horizon_m if is_finish else cfg.horizon_m
        n_steps = max(1, int(round(horizon / ds)))
        speed = 0.0 if is_finish else max(target_speed, 0.0)

        is_switch = mode in (TrajectoryMode.SWITCH_LEFT, TrajectoryMode.SWITCH_RIGHT)
        if is_switch:
            y0, y1 = (0.0, lane_w) if mode == TrajectoryMode.SWITCH_LEFT else (lane_w, 0.0)
            delta_y = y1 - y0
            s0 = switch_start_s if switch_start_s is not None else progress_s
            length = max(
                switch_length_m if switch_length_m is not None else cfg.default_switch_length_m,
                0.2,
            )
        else:
            d_const = lane_w if current_lane == Lane.LEFT else 0.0

        points: List[TrajectoryPointData] = []
        t_accum = 0.0
        prev_x = 0.0
        prev_y = 0.0

        for i in range(n_steps + 1):
            s = progress_s + i * ds
            if is_switch:
                u = (s - s0) / length
                if u < 0.0:
                    d, dd, ddd = y0, 0.0, 0.0
                elif u >= 1.0:
                    d, dd, ddd = y1, 0.0, 0.0
                else:
                    p, dp, ddp = self._switch_profile(u)
                    d = y0 + delta_y * p
                    dd = (delta_y / length) * dp
                    ddd = (delta_y / (length * length)) * ddp
                curvature = ddd / ((1.0 + dd * dd) ** 1.5)
                omega = speed * curvature
            else:
                d = d_const
                dd = 0.0
                curvature = 0.0
                omega = 0.0

            x, y, theta = _track_to_odom(s, d, dd, track_y_offset, track_heading)
            if i > 0 and speed > 1e-6:
                t_accum += math.hypot(x - prev_x, y - prev_y) / speed
            prev_x, prev_y = x, y

            left_b, right_b = self._corridor_bounds(
                mode=mode,
                s=s,
                d=d,
                lane_w=lane_w,
                current_lane=current_lane,
                num_lanes=num_lanes,
                obstacles=obstacles,
                tape_d=tape_d,
            )
            points.append(
                TrajectoryPointData(
                    x=x,
                    y=y,
                    theta=theta,
                    v=speed,
                    omega=omega,
                    curvature=curvature,
                    left_bound=left_b,
                    right_bound=right_b,
                    t_from_start=t_accum,
                )
            )
        return points


class QuinticSplineTrajectoryGenerator(TrajectoryGeneratorBase):
    """Minimum-jerk quintic polynomial S-curve lane-change generator."""

    def _switch_profile(self, u: float) -> Tuple[float, float, float]:
        """Evaluate quintic smoothstep and its first two derivatives on [0, 1]."""
        p = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)
        one_minus_u = 1.0 - u
        dp = 30.0 * u * u * one_minus_u * one_minus_u
        ddp = 60.0 * u * (1.0 - 3.0 * u + 2.0 * u * u)
        return p, dp, ddp


class CubicSplineTrajectoryGenerator(TrajectoryGeneratorBase):
    """C1-smooth cubic polynomial S-curve lane-change generator."""

    def _switch_profile(self, u: float) -> Tuple[float, float, float]:
        """Evaluate cubic Hermite smoothstep and its first two derivatives on [0, 1]."""
        p = 3.0 * u * u - 2.0 * u * u * u
        dp = 6.0 * u * (1.0 - u)
        ddp = 6.0 * (1.0 - 2.0 * u)
        return p, dp, ddp


class StepOffsetTrajectoryGenerator(TrajectoryGeneratorBase):
    """Baseline step-offset lane-change generator (immediate lateral jump)."""

    def _switch_profile(self, _u: float) -> Tuple[float, float, float]:
        """Return immediate target-lane offset with zero slope and curvature."""
        return 1.0, 0.0, 0.0


TRAJECTORY_GENERATORS: Dict[str, Type[TrajectoryGeneratorBase]] = {
    'step_offset': StepOffsetTrajectoryGenerator,
    'cubic_spline': CubicSplineTrajectoryGenerator,
    'quintic_spline': QuinticSplineTrajectoryGenerator,
}


def create_trajectory_generator(
    algo: str, config: Optional[TrajectoryGeneratorConfig] = None
) -> TrajectoryGeneratorBase:
    """Instantiate a TrajectoryGeneratorBase implementation by algorithm name."""
    cls = TRAJECTORY_GENERATORS.get(algo)
    if cls is None:
        valid = ', '.join(sorted(TRAJECTORY_GENERATORS))
        raise ValueError(f"Unknown planner_algo '{algo}'. Valid options: {valid}")
    return cls(config)
