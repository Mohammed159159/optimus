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

"""Pure-Python 2D evaluator core shared across simulation and hardware runs."""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class AxisAlignedBox:
    """Axis-aligned 2D rectangle defined by center and half-extents in world frame."""

    name: str
    cx: float
    cy: float
    hx: float
    hy: float


@dataclass(frozen=True)
class OrientedBox:
    """2D oriented bounding box in world frame."""

    cx: float
    cy: float
    hx: float
    hy: float
    yaw: float

    def corners(self) -> List[Tuple[float, float]]:
        """Return the four world-frame corner coordinates of this OBB."""
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        pts: List[Tuple[float, float]] = []
        for lx, ly in (
            (self.hx, self.hy),
            (self.hx, -self.hy),
            (-self.hx, -self.hy),
            (-self.hx, self.hy),
        ):
            pts.append((self.cx + c * lx - s * ly, self.cy + s * lx + c * ly))
        return pts


def sat_obb_aabb_clearance(obb: OrientedBox, aabb: AxisAlignedBox) -> float:
    """
    Compute exact 2D SAT signed clearance between an OBB and an AABB.

    Returns > 0.0 when separated (exact axis-projected minimum gap is bounded below
    by max separating axis gap; exact Euclidean corner/edge gap for separated
    axis-aligned vs rotated boxes is >= returned gap, and <= 0.0 when intersecting
    or touching).
    """
    c = math.cos(obb.yaw)
    s = math.sin(obb.yaw)
    dx = aabb.cx - obb.cx
    dy = aabb.cy - obb.cy

    # Separating axes: world X (1,0), world Y (0,1), OBB X (c,s), OBB Y (-s,c)
    axes = (
        (1.0, 0.0),
        (0.0, 1.0),
        (c, s),
        (-s, c),
    )

    max_gap = -math.inf
    for ax, ay in axes:
        center_dist = abs(dx * ax + dy * ay)
        r_obb = obb.hx * abs(c * ax + s * ay) + obb.hy * abs(-s * ax + c * ay)
        r_aabb = aabb.hx * abs(ax) + aabb.hy * abs(ay)
        gap = center_dist - (r_obb + r_aabb)
        if gap > max_gap:
            max_gap = gap

    return max_gap


def obb_from_robot_local(
    rx: float,
    ry: float,
    ryaw: float,
    local_cx: float,
    local_cy: float,
    hx: float,
    hy: float,
) -> OrientedBox:
    """Transform a robot-frame box (in base_footprint) into a world OrientedBox."""
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    wx = rx + c * local_cx - s * local_cy
    wy = ry + s * local_cx + c * local_cy
    return OrientedBox(cx=wx, cy=wy, hx=hx, hy=hy, yaw=ryaw)


@dataclass
class RisingEdgeContactTracker:
    """Track rising-edge contacts with clearance hysteresis to prevent bounce spam."""

    clear_threshold_m: float
    clear_ticks_required: int
    active: bool = False
    clear_ticks: int = 0
    count: int = 0

    def update(self, clearance_m: float) -> bool:
        """
        Update contact state from current signed clearance.

        Returns True strictly on the rising edge when contact begins.
        """
        if clearance_m <= 0.0:
            self.clear_ticks = 0
            if not self.active:
                self.active = True
                self.count += 1
                return True
            return False

        if self.active:
            if clearance_m >= self.clear_threshold_m:
                self.clear_ticks += 1
                if self.clear_ticks >= self.clear_ticks_required:
                    self.active = False
                    self.clear_ticks = 0
            else:
                self.clear_ticks = 0
        return False

    def reset(self) -> None:
        """Reset contact counter and hysteresis state."""
        self.active = False
        self.clear_ticks = 0
        self.count = 0


@dataclass
class EvaluatorConfig:
    """Geometry and evaluation parameters matching URDF and Gazebo SDF worlds."""

    task: int = 1
    footprint_mode: str = 'wheels'
    wheel_separation: float = 0.273
    wheel_width: float = 0.033
    wheel_radius: float = 0.0418
    chassis_length: float = 0.371
    chassis_width: float = 0.228
    chassis_center_x: float = 0.109
    caster_x: float = 0.2088
    caster_y: float = 0.083
    caster_radius: float = 0.0105
    tape_width: float = 0.020
    tape_x_min: float = -0.50
    tape_x_max: float = 10.50
    finish_x: float = 10.00
    motion_start_x: float = 0.020
    tape_clear_threshold_m: float = 0.005
    tape_clear_ticks: int = 3
    obstacle_clear_threshold_m: float = 0.010
    obstacle_clear_ticks: int = 3


@dataclass
class EvalSnapshot:
    """Snapshot produced on each evaluator update tick."""

    tape_touches: int
    center_tape_touches: int
    obstacle_collisions: int
    finished: bool
    nose_crossed: bool
    full_cleared: bool
    min_tape_clearance: float
    min_obstacle_clearance: float
    elapsed_time_s: float
    nose_cross_time_s: Optional[float]
    full_clear_time_s: Optional[float]
    new_outer_tape_events: List[str] = field(default_factory=list)
    new_center_tape_events: List[str] = field(default_factory=list)
    new_obstacle_events: List[str] = field(default_factory=list)
    newly_finished: bool = False


class SimulationEvaluatorCore:
    """Pure-Python evaluator computing rising-edge tape, obstacle, and finish events."""

    def __init__(self, config: Optional[EvaluatorConfig] = None) -> None:
        """Initialize world geometry and per-entity rising-edge trackers."""
        self.config = config or EvaluatorConfig()
        if self.config.task not in (1, 2):
            raise ValueError(f'Unsupported task {self.config.task}; expected 1 or 2')
        if self.config.footprint_mode not in ('wheels', 'chassis'):
            raise ValueError(
                f"Unsupported footprint_mode '{self.config.footprint_mode}'; "
                "expected 'wheels' or 'chassis'"
            )

        self._outer_tapes, self._center_tapes = self._build_tapes()
        self._obstacles = self._build_obstacles()

        self._outer_tape_trackers: Dict[str, RisingEdgeContactTracker] = {
            t.name: RisingEdgeContactTracker(
                self.config.tape_clear_threshold_m, self.config.tape_clear_ticks
            )
            for t in self._outer_tapes
        }
        self._center_tape_trackers: Dict[str, RisingEdgeContactTracker] = {
            t.name: RisingEdgeContactTracker(
                self.config.tape_clear_threshold_m, self.config.tape_clear_ticks
            )
            for t in self._center_tapes
        }
        self._obstacle_trackers: Dict[str, RisingEdgeContactTracker] = {
            o.name: RisingEdgeContactTracker(
                self.config.obstacle_clear_threshold_m, self.config.obstacle_clear_ticks
            )
            for o in self._obstacles
        }

        self._start_time_s: Optional[float] = None
        self._nose_crossed = False
        self._full_cleared = False
        self._nose_cross_time_s: Optional[float] = None
        self._full_clear_time_s: Optional[float] = None
        self._min_tape_clearance_overall = math.inf
        self._min_obstacle_clearance_overall = math.inf

    def _build_tapes(self) -> Tuple[List[AxisAlignedBox], List[AxisAlignedBox]]:
        """Construct tape strip AABBs matching task1_world.sdf or task2_world.sdf."""
        cx = 0.5 * (self.config.tape_x_min + self.config.tape_x_max)
        hx = 0.5 * (self.config.tape_x_max - self.config.tape_x_min)
        hy = 0.5 * self.config.tape_width

        if self.config.task == 1:
            outer = [
                AxisAlignedBox('tape_right', cx=cx, cy=-0.20, hx=hx, hy=hy),
                AxisAlignedBox('tape_left', cx=cx, cy=0.20, hx=hx, hy=hy),
            ]
            center: List[AxisAlignedBox] = []
            return outer, center

        outer = [
            AxisAlignedBox('tape_right', cx=cx, cy=-0.20, hx=hx, hy=hy),
            AxisAlignedBox('tape_left', cx=cx, cy=0.60, hx=hx, hy=hy),
        ]
        center = [
            AxisAlignedBox('tape_center', cx=cx, cy=0.20, hx=hx, hy=hy),
        ]
        return outer, center

    def _build_obstacles(self) -> List[AxisAlignedBox]:
        """Construct static obstacle AABBs matching task2_world.sdf."""
        if self.config.task == 1:
            return []
        return [
            AxisAlignedBox('obstacle_1_box', cx=4.0, cy=0.0, hx=0.12, hy=0.11),
            AxisAlignedBox('obstacle_2_bag', cx=8.0, cy=0.40, hx=0.13, hy=0.11),
        ]

    def _tape_footprint_obbs(self, x: float, y: float, yaw: float) -> List[OrientedBox]:
        """Return world OBBs used for tape-intersection checks."""
        if self.config.footprint_mode == 'chassis':
            outer_half_w = 0.5 * max(
                self.config.chassis_width,
                self.config.wheel_separation + self.config.wheel_width,
            )
            return [
                obb_from_robot_local(
                    x,
                    y,
                    yaw,
                    local_cx=self.config.chassis_center_x,
                    local_cy=0.0,
                    hx=0.5 * self.config.chassis_length,
                    hy=outer_half_w,
                )
            ]

        half_track = 0.5 * self.config.wheel_separation
        half_tire_w = 0.5 * self.config.wheel_width
        return [
            obb_from_robot_local(
                x, y, yaw, 0.0, half_track, self.config.wheel_radius, half_tire_w
            ),
            obb_from_robot_local(
                x, y, yaw, 0.0, -half_track, self.config.wheel_radius, half_tire_w
            ),
            *(
                obb_from_robot_local(
                    x,
                    y,
                    yaw,
                    self.config.caster_x,
                    side * self.config.caster_y,
                    self.config.caster_radius,
                    self.config.caster_radius,
                )
                for side in (1.0, -1.0)
            ),
        ]

    def _collision_obbs(self, x: float, y: float, yaw: float) -> List[OrientedBox]:
        """Return full physical robot OBBs (chassis + drive wheels) for collisions."""
        half_track = 0.5 * self.config.wheel_separation
        half_tire_w = 0.5 * self.config.wheel_width
        return [
            obb_from_robot_local(
                x,
                y,
                yaw,
                local_cx=self.config.chassis_center_x,
                local_cy=0.0,
                hx=0.5 * self.config.chassis_length,
                hy=0.5 * self.config.chassis_width,
            ),
            obb_from_robot_local(
                x, y, yaw, 0.0, half_track, self.config.wheel_radius, half_tire_w
            ),
            obb_from_robot_local(
                x, y, yaw, 0.0, -half_track, self.config.wheel_radius, half_tire_w
            ),
        ]

    def reset(self) -> None:
        """Reset all counters, clearances, timers, and rising-edge latches."""
        for tracker in self._outer_tape_trackers.values():
            tracker.reset()
        for tracker in self._center_tape_trackers.values():
            tracker.reset()
        for tracker in self._obstacle_trackers.values():
            tracker.reset()
        self._start_time_s = None
        self._nose_crossed = False
        self._full_cleared = False
        self._nose_cross_time_s = None
        self._full_clear_time_s = None
        self._min_tape_clearance_overall = math.inf
        self._min_obstacle_clearance_overall = math.inf

    def step(self, x: float, y: float, yaw: float, sim_time_s: float) -> EvalSnapshot:
        """Evaluate one ground-truth pose sample and return updated metrics."""
        # Once finished, freeze all contact counters and clearances until reset().
        if self._nose_crossed:
            if not self._full_cleared:
                chassis_obb = self._collision_obbs(x, y, yaw)[0]
                x_rear = min(pt[0] for pt in chassis_obb.corners())
                if x_rear >= self.config.finish_x:
                    self._full_cleared = True
                    self._full_clear_time_s = (
                        0.0
                        if self._start_time_s is None
                        else max(0.0, sim_time_s - self._start_time_s)
                    )
            return EvalSnapshot(
                tape_touches=sum(t.count for t in self._outer_tape_trackers.values()),
                center_tape_touches=sum(t.count for t in self._center_tape_trackers.values()),
                obstacle_collisions=sum(t.count for t in self._obstacle_trackers.values()),
                finished=True,
                nose_crossed=True,
                full_cleared=self._full_cleared,
                min_tape_clearance=self._min_tape_clearance_overall,
                min_obstacle_clearance=self._min_obstacle_clearance_overall,
                elapsed_time_s=self._nose_cross_time_s or 0.0,
                nose_cross_time_s=self._nose_cross_time_s,
                full_clear_time_s=self._full_clear_time_s,
                newly_finished=False,
            )

        tape_obbs = self._tape_footprint_obbs(x, y, yaw)
        collision_obbs = self._collision_obbs(x, y, yaw)

        # Start elapsed run timer once the robot moves past motion_start_x
        if self._start_time_s is None and x >= self.config.motion_start_x:
            self._start_time_s = sim_time_s

        # Outer tape clearance & rising-edge touch detection
        new_outer_events: List[str] = []
        min_outer_tape_clearance = math.inf
        for tape in self._outer_tapes:
            clearance = min(sat_obb_aabb_clearance(obb, tape) for obb in tape_obbs)
            min_outer_tape_clearance = min(min_outer_tape_clearance, clearance)
            if self._outer_tape_trackers[tape.name].update(clearance):
                new_outer_events.append(tape.name)

        if math.isfinite(min_outer_tape_clearance):
            self._min_tape_clearance_overall = min(
                self._min_tape_clearance_overall, min_outer_tape_clearance
            )

        # Task 2 center tape rising-edge detection (tracked separately)
        new_center_events: List[str] = []
        for tape in self._center_tapes:
            clearance = min(sat_obb_aabb_clearance(obb, tape) for obb in tape_obbs)
            if self._center_tape_trackers[tape.name].update(clearance):
                new_center_events.append(tape.name)

        # Obstacle collision rising-edge detection
        new_obstacle_events: List[str] = []
        min_obstacle_clearance = math.inf
        for obs in self._obstacles:
            clearance = min(sat_obb_aabb_clearance(obb, obs) for obb in collision_obbs)
            min_obstacle_clearance = min(min_obstacle_clearance, clearance)
            if self._obstacle_trackers[obs.name].update(clearance):
                new_obstacle_events.append(obs.name)

        if math.isfinite(min_obstacle_clearance):
            self._min_obstacle_clearance_overall = min(
                self._min_obstacle_clearance_overall, min_obstacle_clearance
            )

        # Finish-line rising-edge detection from full chassis OBB corners
        chassis_obb = collision_obbs[0]
        corner_xs = [pt[0] for pt in chassis_obb.corners()]
        x_front = max(corner_xs)
        x_rear = min(corner_xs)

        elapsed_s = (
            0.0 if self._start_time_s is None else max(0.0, sim_time_s - self._start_time_s)
        )

        newly_finished = False
        if not self._nose_crossed and x_front >= self.config.finish_x:
            self._nose_crossed = True
            self._nose_cross_time_s = elapsed_s
            newly_finished = True

        if not self._full_cleared and x_rear >= self.config.finish_x:
            self._full_cleared = True
            self._full_clear_time_s = elapsed_s

        return EvalSnapshot(
            tape_touches=sum(t.count for t in self._outer_tape_trackers.values()),
            center_tape_touches=sum(t.count for t in self._center_tape_trackers.values()),
            obstacle_collisions=sum(t.count for t in self._obstacle_trackers.values()),
            finished=self._nose_crossed,
            nose_crossed=self._nose_crossed,
            full_cleared=self._full_cleared,
            min_tape_clearance=min_outer_tape_clearance,
            min_obstacle_clearance=(
                min_obstacle_clearance if self._obstacles else math.inf
            ),
            elapsed_time_s=(
                self._nose_cross_time_s if self._nose_cross_time_s is not None else elapsed_s
            ),
            nose_cross_time_s=self._nose_cross_time_s,
            full_clear_time_s=self._full_clear_time_s,
            new_outer_tape_events=new_outer_events,
            new_center_tape_events=new_center_events,
            new_obstacle_events=new_obstacle_events,
            newly_finished=newly_finished,
        )

    @property
    def min_tape_clearance_overall(self) -> float:
        """Return minimum outer-tape clearance recorded across the run."""
        return self._min_tape_clearance_overall

    @property
    def min_obstacle_clearance_overall(self) -> float:
        """Return minimum obstacle clearance recorded across the run."""
        return self._min_obstacle_clearance_overall
