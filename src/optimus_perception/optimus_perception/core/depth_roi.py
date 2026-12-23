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

"""Depth ROI obstacle detector (pure Python, zero rclpy imports).

Pipeline (one 32FC1 depth frame, metres):
  1. Valid:    keep finite depth in [min_range, max_range].
  2. Points:   back-project every valid pixel to (x fwd, y left, z up) in base_footprint
               using the pinhole intrinsics and the camera mount pose.
  3. Filter:   keep points standing up (z_min < z < z_max) inside the forward corridor.
  4. Cluster:  top-down occupancy grid -> dilate -> connected components; measure each
               object with robust percentiles (x_front = nearest leading edge, not centroid).
               Objects touching the left/right image border are flagged truncated
               (confidence capped) because part of them is outside the field of view.
"""

import math
from typing import List, Optional

import cv2
import numpy as np

from optimus_perception.core.obstacle_detector_base import DetectedObstacle, ObstacleDetectorBase


class DepthRoiDetector(ObstacleDetectorBase):
    """Classical depth obstacle detector: ground removal + grid clustering + percentile boxes."""

    def __init__(
        self,
        min_range: float = 0.25,
        max_range: float = 4.00,
        camera_x: float = 0.13,
        camera_z: float = 0.18,
        camera_pitch_deg: float = 15.0,
        camera_y: float = 0.0,
        default_hfov_rad: float = 1.2217,
        z_min: float = 0.03,
        z_max: float = 0.60,
        x_min: float = 0.20,
        corridor_half_width: float = 0.65,
        grid: float = 0.02,
        min_points_per_cell: int = 3,
        min_cells: int = 4,
        conf_cells: int = 10,
        default_length: float = 0.30,
        truncated_confidence: float = 0.5,
        p_lo: float = 1.0,
        p_hi: float = 99.0,
    ) -> None:
        """Store camera mount geometry and tuning parameters."""
        self.min_range, self.max_range = min_range, max_range
        self.cam_x, self.cam_y, self.cam_z = camera_x, camera_y, camera_z
        self.pitch = math.radians(camera_pitch_deg)
        self.default_hfov = default_hfov_rad
        self.z_min, self.z_max = z_min, z_max
        self.x_min, self.x_max = x_min, max_range
        self.y_half = corridor_half_width
        self.grid = grid
        self.min_points_per_cell = min_points_per_cell
        self.min_cells = min_cells
        self.conf_cells = conf_cells
        self.default_length = default_length
        self.truncated_confidence = truncated_confidence
        self.p_lo, self.p_hi = p_lo, p_hi
        self.last_labels = None          # H x W object labels of the last frame (for drawing)
        self.last_truncated: List[bool] = []

    # ------------------------------------------------------------------ public API
    def detect(self, depth_image, camera_intrinsics: Optional[dict] = None
               ) -> List[DetectedObstacle]:
        """Return obstacles (nearest first) in base_footprint for one depth frame [m]."""
        depth = np.asarray(depth_image, dtype=np.float32)
        h, w = depth.shape[:2]
        fx, fy, cx, cy = self._intrinsics(camera_intrinsics, w, h)

        valid = self._valid(depth)
        x, y, z = self._points(depth, valid, fx, fy, cx, cy)
        mask = self._obstacle_mask(x, y, z, valid)
        return self._cluster(x, y, z, mask)

    # ------------------------------------------------------------------ stage 0: intrinsics
    def _intrinsics(self, intr: Optional[dict], w: int, h: int):
        if intr and intr.get('fx', 0.0) > 0.0:
            return intr['fx'], intr['fy'], intr['cx'], intr['cy']
        f = (w / 2.0) / math.tan(self.default_hfov / 2.0)
        return f, f, w / 2.0, h / 2.0

    # ------------------------------------------------------------------ stage 1: valid pixels
    def _valid(self, depth):
        with np.errstate(invalid='ignore'):
            return np.isfinite(depth) & (depth >= self.min_range) & (depth <= self.max_range)

    # ------------------------------------------------------------------ stage 2: 3D points
    def _points(self, depth, valid, fx, fy, cx, cy):
        v, u = np.indices(depth.shape)
        d = np.where(valid, depth, np.nan)
        xc = (u - cx) / fx * d
        yc = (v - cy) / fy * d
        forward = d * math.cos(self.pitch) - yc * math.sin(self.pitch)
        down = d * math.sin(self.pitch) + yc * math.cos(self.pitch)
        return self.cam_x + forward, self.cam_y - xc, self.cam_z - down

    # ------------------------------------------------------------------ stage 3: obstacle mask
    def _obstacle_mask(self, x, y, z, valid):
        with np.errstate(invalid='ignore'):
            keep = ((z > self.z_min) & (z < self.z_max)
                    & (x > self.x_min) & (x < self.x_max)
                    & (np.abs(y) < self.y_half))
        return valid & keep

    # ------------------------------------------------------------------ stage 4: cluster + measure
    def _cluster(self, x, y, z, mask) -> List[DetectedObstacle]:
        labels_img = np.zeros(mask.shape, np.int32)
        self.last_labels, self.last_truncated = labels_img, []
        if not mask.any():
            return []

        xs, ys, zs = x[mask], y[mask], z[mask]
        mask_pixels = np.flatnonzero(mask)
        cols = mask_pixels % mask.shape[1]
        last_col = mask.shape[1] - 1

        nx = int(math.ceil((self.x_max - self.x_min) / self.grid))
        ny = int(math.ceil(2 * self.y_half / self.grid))
        ix = np.clip(((xs - self.x_min) / self.grid).astype(int), 0, nx - 1)
        iy = np.clip(((ys + self.y_half) / self.grid).astype(int), 0, ny - 1)
        counts = np.zeros((nx, ny), np.int32)
        np.add.at(counts, (ix, iy), 1)
        occupied = (counts >= self.min_points_per_cell).astype(np.uint8)

        grown = cv2.dilate(occupied, np.ones((3, 3), np.uint8))
        n_labels, cell_labels = cv2.connectedComponents(grown, connectivity=8)
        point_labels = cell_labels[ix, iy]

        found = []
        for lab in range(1, n_labels):
            n_cells = int(np.sum(occupied[cell_labels == lab]))
            sel = point_labels == lab
            if n_cells < self.min_cells or not sel.any():
                continue
            ox, oy, oz = xs[sel], ys[sel], zs[sel]
            x_front = float(np.percentile(ox, self.p_lo))
            x_back = float(np.percentile(ox, self.p_hi))
            y_right = float(np.percentile(oy, self.p_lo))
            y_left = float(np.percentile(oy, self.p_hi))
            truncated = bool(np.any((cols[sel] == 0) | (cols[sel] == last_col)))
            confidence = min(1.0, n_cells / float(self.conf_cells))
            if truncated:
                confidence = min(confidence, self.truncated_confidence)
            found.append((DetectedObstacle(
                x_front=x_front,
                y_center=(y_left + y_right) / 2.0,
                width=y_left - y_right,
                length=max(self.default_length, x_back - x_front),
                height=float(np.percentile(oz, self.p_hi)),
                min_distance=float(np.percentile(np.hypot(ox, oy), self.p_lo)),
                confidence=confidence,
            ), sel, truncated))

        found.sort(key=lambda item: item[0].x_front)            # nearest first
        for i, (_, sel, truncated) in enumerate(found):
            labels_img.flat[mask_pixels[sel]] = i + 1
            self.last_truncated.append(truncated)
        return [item[0] for item in found]

    # ------------------------------------------------------------------ debug image
    def draw_debug(self, depth_image, obstacles: List[DetectedObstacle], max_vis_m: float = 4.0):
        """Depth colour image with each detected object outlined and labelled."""
        depth = np.asarray(depth_image, dtype=np.float32)
        good = np.isfinite(depth)
        scaled = np.zeros(depth.shape, np.uint8)
        scaled[good] = (255 * (1.0 - np.clip(depth[good] / max_vis_m, 0, 1))).astype(np.uint8)
        gray = cv2.cvtColor(scaled, cv2.COLOR_GRAY2BGR)
        out = (gray * 0.5).astype(np.uint8)
        colours = [(0, 0, 255), (255, 0, 0), (0, 180, 0), (0, 165, 255), (255, 0, 255)]
        labels = self.last_labels if self.last_labels is not None else np.zeros(depth.shape, int)
        for i, obs in enumerate(obstacles):
            c = colours[i % len(colours)]
            region = labels == i + 1
            if region.any():
                out[region] = (0.4 * out[region] + 0.6 * np.array(c)).astype(np.uint8)
                pts = np.column_stack(np.nonzero(region))[:, ::-1].astype(np.int32)
                bu, bv, bw, bh = cv2.boundingRect(pts)
                cv2.rectangle(out, (bu, bv), (bu + bw, bv + bh), c, 2)
            trunc = ' TRUNC' if i < len(self.last_truncated) and self.last_truncated[i] else ''
            text = (f'#{i + 1} x={obs.x_front:.2f} y={obs.y_center:+.2f} '
                    f'w={obs.width:.2f} c={obs.confidence:.1f}{trunc}')
            cv2.putText(out, text, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, c, 2)
        if not obstacles:
            cv2.putText(out, 'no obstacles', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2)
        return out