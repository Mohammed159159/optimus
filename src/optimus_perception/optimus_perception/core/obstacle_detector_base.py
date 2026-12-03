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

"""Pure-Python abstract interface for obstacle detection (zero rclpy imports)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class DetectedObstacle:
    """Single-frame obstacle geometry in base_footprint (REP-103)."""

    x_front: float
    y_center: float
    width: float
    length: float
    height: float
    min_distance: float
    confidence: float


class ObstacleDetectorBase(ABC):
    """Abstract base class for swappable depth/LiDAR obstacle algorithms."""

    @abstractmethod
    def detect(
        self,
        depth_image,
        camera_intrinsics: Optional[dict] = None,
    ) -> List[DetectedObstacle]:
        """
        Process one depth frame (32FC1 meters) and return obstacles in base_footprint.

        TODO(perception — docs/design/v2/implementation_notes.md §3.4 & interfaces.md):
        1. Sanitize non-finite pixels (NaN / Inf from Gazebo sky or stereo dropouts)
           using np.isfinite(depth) & (depth >= min_range) & (depth <= max_range).
        2. Reject ground-plane points geometrically using camera height (z=0.18 m)
           and downward pitch (+15 deg) so floor never triggers phantom obstacles.
        3. Implement swappable backends:
           - 'depth_roi': Fast NumPy ROI clustering / minimum-percentile depth.
           - 'virtual_scan': Band projection (or depthimage_to_laserscan) clustering.
        4. Report unambiguous x_front (nearest leading edge, NOT bounding-box
           centroid) so the planner never cuts back early into deep boxes/bags.
        5. Set default conservative length (e.g., 0.30 m) when rear face is occluded.
        """
        raise NotImplementedError
