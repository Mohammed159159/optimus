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

"""Pure-Python abstract interface for lane detection (zero rclpy imports)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, Tuple


@dataclass
class LaneResult:
    """Lane detection result in base_footprint (REP-103: +x forward, +y left)."""

    lateral_error: float = 0.0
    heading_error: float = 0.0
    lane_width: float = 0.40
    confidence: float = 0.0
    left_detected: bool = False
    right_detected: bool = False
    tape_offsets_y: List[float] = field(default_factory=list)
    centerline: List[Tuple[float, float]] = field(default_factory=list)
    # One list of (x, y) floor points per detected tape
    tape_points: List[List[Tuple[float, float]]] = field(default_factory=list)


class LaneDetectorBase(ABC):
    """Abstract base class for swappable lane perception algorithms."""

    @abstractmethod
    def detect(
        self,
        bgr_image,
        camera_intrinsics: Optional[dict] = None,
    ) -> Tuple[LaneResult, Optional[object]]:
        """
        Process one RGB/BGR image and return (LaneResult, optional debug image).

        TODO(perception — docs/design/v2/implementation_notes.md §3.1–3.3):
        1. Respect camera geometry: with mount x=+0.13 m, z=0.18 m, pitch=+15 deg,
           HFOV=70 deg, VFOV=50 deg, single-lane tapes enter at ~0.41 m ahead of
           base_footprint, and Task 2 outer-left tape (+0.60 m) is visible from
           ~0.98 m ahead. Place IPM / sliding-window ROIs in [0.45 m, 1.80 m].
        2. Use adaptive local thresholding or Black-Hat morphological filtering +
           bird's-eye IPM + parallel RANSAC/sliding-window fit (avoid global grayscale
           thresholds that fail under indoor floor glare).
        3. Reject dark blobs wider than ~1.5–3.5 cm tape width and optionally mask
           nearby obstacle depth footprints so dark bags/shadows are never mistaken
           for black electrical tape.
        4. Populate tape_offsets_y[] sorted ascending (right-to-left) for ALL
           detected tapes so world_model_node can disambiguate Task 2's 3 tapes
           (-0.20, +0.20, +0.60) without jumping +/-0.40 m mid-switch.
        """
        raise NotImplementedError
