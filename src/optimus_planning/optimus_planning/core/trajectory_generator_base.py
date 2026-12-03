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

"""Pure-Python abstract interface for local trajectory generation (zero rclpy)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List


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


class TrajectoryGeneratorBase(ABC):
    """Abstract base class for swappable S-curve & lane-keep trajectory planners."""

    @abstractmethod
    def generate(
        self,
        mode: int,
        target_speed: float,
        track_y_offset: float,
        track_heading: float,
        progress_s: float,
        lane_width: float,
    ) -> List[TrajectoryPointData]:
        """
        Generate an ordered horizon of TrajectoryPointData strictly in odom.

        TODO(planning — docs/design/v2/interfaces.md §2.5 & implementation_notes.md §2.6):
        1. Implement swappable strategies ('step_offset' | 'cubic_spline' | 'quintic_spline').
        2. Anchor lane centerlines and +/-lane_width S-curves to the live
           vision-anchored (track_y_offset, track_heading) in odom.
        3. Populate exact curvature kappa = omega / v and feedforward (v, omega) per
           point so C++ Pure Pursuit / Stanley + curvature feedforward tracks tightly.
        4. Populate left_bound & right_bound as RAW drivable clearance to physical
           lane tape / obstacle keep-out boundaries (DO NOT pre-subtract robot_width or
           safety_margin here — optimus_control subtracts those locally from YAML).
        5. During SWITCH_LEFT / SWITCH_RIGHT, widen bounds to the two-lane union
           minus inflated obstacle keep-out boxes so Corridor-MPC stays feasible.
        """
        raise NotImplementedError
