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



"""Threshold + row-centroid lane detector (pure Python, zero rclpy imports).

Pipeline (one camera frame):
  1. Mask:    grayscale -> crop floor band -> inverse threshold -> morphological close.
  2. Points:  scan every ROW_STEP-th row, keep tape-width runs, link run centres into tapes.
  3. Ground:  back-project each tape pixel onto the flat floor (pinhole + camera mount pose)
              and fit a straight line y = slope * x + intercept in base_footprint.
  4. Lane:    pick the nearest tape on each side OF THE ROBOT, check ~0.40 m spacing, compute
              lateral_error / heading_error / tape_offsets_y / confidence.
"""

import math
from typing import List, Optional, Tuple

import cv2
import numpy as np

from optimus_perception.core.lane_detector_base import LaneDetectorBase, LaneResult

# (slope, intercept) of a floor line  y = slope * x + intercept  in base_footprint
Line = Tuple[float, float]


class ThresholdCentroidDetector(LaneDetectorBase):
    """Classical lane detector: dark-tape threshold + per-row run centroids + ground projection."""

    def __init__(
        self,
        lane_width: float = 0.40,
        camera_x: float = 0.13,
        camera_z: float = 0.18,
        camera_pitch_deg: float = 15.0,
        camera_y: float = 0.0,
        default_hfov_rad: float = 1.2217,
        roi_top_frac: float = 0.45,
        roi_bottom_frac: float = 0.85,
        dark_threshold: int = 100,
        row_step: int = 8,
        min_run_px: int = 3,
        max_run_px: int = 45,
        link_du_px: float = 25.0,
        min_points: int = 10,
        width_tol: float = 0.05,
        lookahead: float = 0.60,
    ) -> None:
        """Store camera mount geometry and tuning parameters."""
        self.lane_width = lane_width
        self.cam_x = camera_x
        self.cam_y = camera_y
        self.cam_z = camera_z
        self.pitch = math.radians(camera_pitch_deg)
        self.default_hfov = default_hfov_rad
        self.roi_top_frac = roi_top_frac
        self.roi_bottom_frac = roi_bottom_frac
        self.dark_threshold = dark_threshold
        self.row_step = row_step
        self.min_run = min_run_px
        self.max_run = max_run_px
        self.link_du = link_du_px
        self.min_points = min_points
        self.width_tol = width_tol
        self.lookahead = lookahead
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

    # ------------------------------------------------------------------ public API
    def detect(self, bgr_image, camera_intrinsics: Optional[dict] = None):
        """Return (LaneResult, annotated debug image) for one BGR frame."""
        h, w = bgr_image.shape[:2]
        fx, fy, cx, cy = self._intrinsics(camera_intrinsics, w, h)

        tapes_px = self._find_tapes(bgr_image)
        lines, points = [], []
        for tape in tapes_px:
            pts = self._ground_points(tape, fx, fy, cx, cy)
            line = self._fit_line(pts)
            if line is not None:
                lines.append(line)
                points.append(pts)
        result, left, right = self._lane_from_lines(lines)
        result.tape_points = points

        debug = self._draw(bgr_image, tapes_px, result, left, right, fx, fy, cx, cy)
        return result, debug

    # ------------------------------------------------------------------ stage 0: intrinsics
    def _intrinsics(self, intr: Optional[dict], w: int, h: int):
        """Use CameraInfo K if given, otherwise derive from the image size and nominal HFOV."""
        if intr and intr.get('fx', 0.0) > 0.0:
            return intr['fx'], intr['fy'], intr['cx'], intr['cy']
        f = (w / 2.0) / math.tan(self.default_hfov / 2.0)
        return f, f, w / 2.0, h / 2.0

    # ------------------------------------------------------------------ stages 1 + 2: tape pixels
    def _find_tapes(self, bgr) -> List[List[Tuple[float, int]]]:
        """Mask the dark tape in the floor band and link per-row run centres into tapes."""
        h = bgr.shape[0]
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        top, bottom = int(self.roi_top_frac * h), int(self.roi_bottom_frac * h)
        _, mask = cv2.threshold(gray[top:bottom, :], self.dark_threshold, 255,
                                cv2.THRESH_BINARY_INV)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)
        last_col = mask.shape[1] - 1

        tapes: List[List[Tuple[float, int]]] = []
        for v_roi in range(mask.shape[0] - 1, -1, -self.row_step):     # bottom -> top
            v = top + v_roi
            on = (mask[v_roi] > 0).astype(np.int8)
            edges = np.diff(np.concatenate(([0], on, [0])))
            starts = np.where(edges == 1)[0]
            ends = np.where(edges == -1)[0] - 1
            used = set()
            for s, e in zip(starts, ends):
                width = e - s + 1
                if not (self.min_run <= width <= self.max_run) or s == 0 or e == last_col:
                    continue            # too wide (obstacle) / too narrow (noise) / cut by border
                u = (s + e) / 2.0
                best, best_d = None, self.link_du
                for i, tape in enumerate(tapes):
                    last_u, last_v = tape[-1]
                    if i in used or last_v - v > 3 * self.row_step:
                        continue
                    d = abs(u - last_u)
                    if d < best_d:
                        best, best_d = i, d
                if best is None:
                    tapes.append([(u, v)])
                    used.add(len(tapes) - 1)
                else:
                    tapes[best].append((u, v))
                    used.add(best)
        return [t for t in tapes if len(t) >= self.min_points]

    # ------------------------------------------------------------------ stage 3: ground projection
    def _pixel_to_ground(self, u, v, fx, fy, cx, cy) -> Optional[Tuple[float, float]]:
        """Intersect the ray through pixel (u, v) with the floor (z = 0) in base_footprint."""
        xn, yn = (u - cx) / fx, (v - cy) / fy
        forward = math.cos(self.pitch) - yn * math.sin(self.pitch)
        down = math.sin(self.pitch) + yn * math.cos(self.pitch)
        if down <= 1e-6:
            return None                                  # at/above the horizon
        t = self.cam_z / down
        return self.cam_x + t * forward, self.cam_y - t * xn

    def _ground_to_pixel(self, x, y, fx, fy, cx, cy) -> Optional[Tuple[int, int]]:
        """Project a floor point back into the image (used only for drawing)."""
        f = x - self.cam_x
        zc = f * math.cos(self.pitch) + self.cam_z * math.sin(self.pitch)
        yc = -f * math.sin(self.pitch) + self.cam_z * math.cos(self.pitch)
        if zc <= 1e-6:
            return None
        return int(cx + fx * (self.cam_y - y) / zc), int(cy + fy * yc / zc)

    def _ground_points(self, tape_px, fx, fy, cx, cy) -> List[Tuple[float, float]]:
        """Project the pixels of one tape to the floor."""
        pts = [self._pixel_to_ground(u, v, fx, fy, cx, cy) for u, v in tape_px]
        return [p for p in pts if p is not None]

    @staticmethod
    def _fit_line(pts: List[Tuple[float, float]]) -> Optional[Line]:
        """Fit y = slope * x + intercept to the floor points of one tape."""
        if len(pts) < 2:
            return None
        xs = np.array([p[0] for p in pts])
        ys = np.array([p[1] for p in pts])
        slope, intercept = np.polyfit(xs, ys, 1)
        return float(slope), float(intercept)

    # ------------------------------------------------------------------ stage 4: lane geometry
    def _y_ahead(self, line: Line) -> float:
        return line[0] * self.lookahead + line[1]

    def _lane_from_lines(self, lines: List[Line]):
        """Pick the bracketing tapes and compute the LaneResult fields."""
        result = LaneResult(lane_width=self.lane_width)
        if not lines:
            return result, None, None

        result.tape_offsets_y = sorted(self._y_ahead(line) for line in lines)

        # Left/right is the side on which the tape passes the robot (intercept, x = 0).
        # At the lookahead row a robot turned by ~20 deg has already "crossed" its own tape,
        # which would shift the lane by a full lane width.
        lefts = [line for line in lines if line[1] > 0.0]
        rights = [line for line in lines if line[1] <= 0.0]
        left = min(lefts, key=lambda line: line[1]) if lefts else None
        right = max(rights, key=lambda line: line[1]) if rights else None
        result.left_detected = left is not None
        result.right_detected = right is not None

        if left and right:
            width = (self._y_ahead(left) - self._y_ahead(right)) * math.cos(math.atan(left[0]))
            result.lane_width = width
            result.confidence = 1.0 if abs(width - self.lane_width) <= self.width_tol else 0.3
        elif left:
            right = (left[0], left[1] - self.lane_width / math.cos(math.atan(left[0])))
            result.confidence = 0.5
        else:
            left = (right[0], right[1] + self.lane_width / math.cos(math.atan(right[0])))
            result.confidence = 0.5

        lane_angle = (math.atan(left[0]) + math.atan(right[0])) / 2.0
        result.heading_error = -lane_angle                       # +ve: nose LEFT of lane
        centre_y = (left[1] + right[1]) / 2.0
        result.lateral_error = -centre_y * math.cos(lane_angle)  # +ve: robot LEFT of centre

        cs, cb = (left[0] + right[0]) / 2.0, centre_y
        result.centerline = [(float(x), float(cs * x + cb)) for x in np.linspace(0.4, 1.2, 9)]
        return result, left, right

    # ------------------------------------------------------------------ debug image
    def _draw(self, bgr, tapes_px, result, left, right, fx, fy, cx, cy):
        dbg = bgr.copy()
        h = dbg.shape[0]
        cv2.rectangle(dbg, (0, int(self.roi_top_frac * h)),
                      (dbg.shape[1] - 1, int(self.roi_bottom_frac * h)), (180, 180, 180), 1)
        for tape in tapes_px:
            for u, v in tape:
                cv2.circle(dbg, (int(u), int(v)), 3, (0, 200, 0), -1)
        xs = np.linspace(0.40, 1.20, 20)

        def polyline(slope, intercept, colour):
            pts = [self._ground_to_pixel(x, slope * x + intercept, fx, fy, cx, cy) for x in xs]
            pts = [p for p in pts if p is not None]
            if len(pts) >= 2:
                cv2.polylines(dbg, [np.array(pts, dtype=np.int32)], False, colour, 2)

        if left and right:
            polyline(*left, (255, 0, 0))
            polyline(*right, (255, 0, 0))
            polyline((left[0] + right[0]) / 2.0, (left[1] + right[1]) / 2.0, (0, 0, 255))
        text = (f'lat={result.lateral_error:+.3f} m  '
                f'head={math.degrees(result.heading_error):+.1f} deg  '
                f'conf={result.confidence:.2f}')
        cv2.putText(dbg, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
        return dbg