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
Map of the lane tapes built from what the camera actually saw (zero rclpy imports).

Tape floor points are accumulated in a 2 cm grid in odom.  A cell counts as tape only after
several images hit it, which removes glare and single-frame noise.  Around the robot one line
per tape is fitted to the recently seen cells; neighbouring lines must be one lane width apart
or neither is trusted.
"""

from dataclasses import dataclass
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class TapeFit:
    """One tape in the track frame: d = d_ref + slope * (s - s_ref), seen for s_min..s_max."""

    d_ref: float
    slope: float
    s_ref: float
    s_min: float
    s_max: float

    def d_at(self, s: float) -> float:
        """Lateral position of the tape at track distance s."""
        return self.d_ref + self.slope * (s - self.s_ref)


class TapeMap:
    """Occupancy grid of tape points in odom plus robust line fits per tape."""

    def __init__(self, cell_m: float = 0.02, min_hits: int = 3, max_cells: int = 20000,
                 window_behind_m: float = 0.5, window_ahead_m: float = 1.5,
                 recent_s: float = 2.0, gate_m: float = 0.10,
                 spacing_tol_m: float = 0.05) -> None:
        """Store grid and fit parameters."""
        self.cell = cell_m
        self.min_hits = min_hits
        self.max_cells = max_cells
        self.behind, self.ahead = window_behind_m, window_ahead_m
        self.recent_s = recent_s
        self.gate = gate_m
        self.spacing_tol = spacing_tol_m
        self._cells: Dict[Tuple[int, int], List[float]] = {}     # key -> [hits, sum x, sum y, t]

    def clear(self) -> None:
        """Forget every stored point."""
        self._cells.clear()

    def add(self, points: Sequence[Tuple[float, float]], stamp_s: float) -> None:
        """Add the tape points of one image (odom); a cell gains at most one hit per image."""
        seen = set()
        for x, y in points:
            key = (int(math.floor(x / self.cell)), int(math.floor(y / self.cell)))
            if key in seen:
                continue
            seen.add(key)
            c = self._cells.get(key)
            if c is None:
                self._cells[key] = [1, x, y, stamp_s]
            else:
                c[0] += 1
                c[1] += x
                c[2] += y
                c[3] = stamp_s
        if len(self._cells) > self.max_cells:
            oldest = sorted(self._cells, key=lambda k: self._cells[k][3])
            for key in oldest[:self.max_cells // 10]:
                del self._cells[key]

    def points(self, since_s: Optional[float] = None) -> List[Tuple[float, float]]:
        """Return confirmed tape points in odom, optionally only those seen since since_s."""
        return [(c[1] / c[0], c[2] / c[0]) for c in self._cells.values()
                if c[0] >= self.min_hits and (since_s is None or c[3] >= since_s)]

    def fit(self, to_track: Callable[[float, float], Tuple[float, float]], s_robot: float,
            nominal_d: Sequence[float], lane_width: float, now_s: float
            ) -> List[Optional[TapeFit]]:
        """Fit one line per tape around the robot; None where a tape is not measurable."""
        fits: List[Optional[TapeFit]] = [None] * len(nominal_d)
        pts = self.points(now_s - self.recent_s)
        if len(pts) < 8:
            return fits
        sd = np.array([to_track(x, y) for x, y in pts])
        near = (sd[:, 0] >= s_robot - self.behind) & (sd[:, 0] <= s_robot + self.ahead)
        sd = sd[near]
        for i, d0 in enumerate(nominal_d):
            fits[i] = self._fit_one(sd[np.abs(sd[:, 1] - d0) <= self.gate], s_robot)
        # Neighbouring tapes must be one lane width apart, otherwise neither is trusted.
        bad = set()
        for i in range(len(fits) - 1):
            a, b = fits[i], fits[i + 1]
            if a is None or b is None:
                continue
            s_mid = max(a.s_ref, b.s_ref)
            if abs(b.d_at(s_mid) - a.d_at(s_mid) - lane_width) > self.spacing_tol:
                bad.update((i, i + 1))
        for i in bad:
            fits[i] = None
        return fits

    @staticmethod
    def _fit_one(sd: np.ndarray, s_robot: float) -> Optional[TapeFit]:
        for _ in range(2):                              # second pass without outliers
            if len(sd) < 8 or np.ptp(sd[:, 0]) < 0.25:
                return None
            slope, icpt = np.polyfit(sd[:, 0], sd[:, 1], 1)
            res = sd[:, 1] - (slope * sd[:, 0] + icpt)
            keep = np.abs(res) <= max(0.015, 2.0 * float(np.std(res)))
            if keep.all():
                break
            sd = sd[keep]
        if float(np.std(res)) > 0.015 or abs(slope) > math.tan(math.radians(10.0)):
            return None
        s_min, s_max = float(sd[:, 0].min()), float(sd[:, 0].max())
        s_ref = min(max(s_robot, s_min), s_max)         # never extrapolate the reported offset
        return TapeFit(float(slope * s_ref + icpt), float(slope), s_ref, s_min, s_max)


def tape_positions(fits: Sequence[Optional[TapeFit]], nominal_d: Sequence[float],
                   lane_width: float) -> Tuple[List[float], List[bool]]:
    """Measured lateral position per tape; hidden tapes follow the nearest measured one."""
    measured = [f is not None for f in fits]
    out = []
    for i, f in enumerate(fits):
        if f is not None:
            out.append(f.d_ref)
            continue
        near = [j for j, ok in enumerate(measured) if ok]
        if near:
            j = min(near, key=lambda k: abs(k - i))
            out.append(fits[j].d_ref + (i - j) * lane_width)
        else:
            out.append(float(nominal_d[i]))
    return out, measured
