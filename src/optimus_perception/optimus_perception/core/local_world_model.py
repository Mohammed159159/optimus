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

"""Pure-Python structured local world model (Option B, zero rclpy imports)."""

from dataclasses import dataclass, field
from typing import List, Tuple

from optimus_perception.core.lane_detector_base import LaneResult
from optimus_perception.core.obstacle_detector_base import DetectedObstacle


@dataclass
class TrackedObstacle:
    """Persistent tracked obstacle expressed in odom."""

    id: int
    x_front: float
    y_center: float
    width: float
    length: float
    height: float
    min_distance: float
    confidence: float
    lane_id: int
    confirmed: bool
    hits: int = 1
    last_seen_s: float = 0.0


@dataclass
class WorldSnapshot:
    """Output snapshot exported by world_model_node on /environment/state."""

    track_y_offset: float = 0.0
    track_heading: float = 0.0
    progress_s: float = 0.0
    num_lanes: int = 1
    lane_width: float = 0.40
    lane_confidence: float = 0.0
    left_tape_detected: bool = False
    right_tape_detected: bool = False
    tape_lost_frames: int = 0
    right_lane_blocked: bool = False
    left_lane_blocked: bool = False
    tracked_obstacles: List[TrackedObstacle] = field(default_factory=list)


class LocalWorldModel:
    """
    Deterministic 3-part local world model in odom (PDF §5.3).

    TODO(world_model — docs/design/v2/architecture.md §4 & implementation_notes.md §4):
    1. Run-local origin (T_run_origin): snapshot on reset() so progress_s starts at
       0.0 m instantaneously between the 3 timed competition runs.
    2. Vision-anchored track frame (track_y_offset, track_heading): smooth valid
       LaneResult updates against timestamp-matched odom -> base_footprint transforms
       (never Time(0)) so 1 deg start misalignment cannot cause 17.5 cm drift.
    3. End-of-tape coasting: when progress_s >= finish_arm_x and lane_confidence drops
       below min_lane_confidence, freeze (track_y_offset, track_heading) and increment
       tape_lost_frames for behavior_planner_node's gated finish rule.
    4. Persistent obstacle tracking: associate base_footprint detections transformed
       into odom via nearest-neighbor + EMA, require hits >= min_confirm_frames (e.g. 3)
       to set confirmed=True, assign LANE_RIGHT/LANE_LEFT/LANE_BOTH, and retain passed
       obstacles until rear edge is safely behind the robot's rear axle.
    """

    def __init__(self, num_lanes: int = 1, lane_width: float = 0.40) -> None:
        """Initialize world model topology and reset run state."""
        self.num_lanes = num_lanes
        self.lane_width = lane_width
        self._origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._snapshot = WorldSnapshot(num_lanes=num_lanes, lane_width=lane_width)

    def reset(self, odom_x: float = 0.0, odom_y: float = 0.0, odom_yaw: float = 0.0) -> None:
        """Snapshot run-local origin and clear tracked obstacles / tape-loss counters."""
        self._origin = (odom_x, odom_y, odom_yaw)
        self._snapshot = WorldSnapshot(
            num_lanes=self.num_lanes,
            lane_width=self.lane_width,
        )

    def update_odom(self, odom_x: float, odom_y: float, odom_yaw: float) -> WorldSnapshot:
        """Update longitudinal progress_s along track_heading from T_run_origin."""
        # TODO(world_model): Project (odom_x - ox, odom_y - oy) onto track_heading.
        ox, _, _ = self._origin
        self._snapshot.progress_s = max(0.0, odom_x - ox)
        return self._snapshot

    def update_lane(
        self, lane: LaneResult, robot_pose_at_stamp: Tuple[float, float, float]
    ) -> WorldSnapshot:
        """Update vision-anchored track frame and tape-visibility counters."""
        # TODO(world_model): Associate 3-tape offsets, smooth track frame, track tape_lost_frames.
        self._snapshot.lane_confidence = lane.confidence
        self._snapshot.left_tape_detected = lane.left_detected
        self._snapshot.right_tape_detected = lane.right_detected
        return self._snapshot

    def update_obstacles(
        self,
        detections: List[DetectedObstacle],
        robot_pose_at_stamp: Tuple[float, float, float],
        stamp_s: float,
    ) -> WorldSnapshot:
        """Transform base_footprint obstacles to odom, track, confirm, and assign lanes."""
        # TODO(world_model): Associate detections, EMA smooth, confirm after K hits, assign lane.
        return self._snapshot

    @property
    def snapshot(self) -> WorldSnapshot:
        """Return latest WorldSnapshot."""
        return self._snapshot
