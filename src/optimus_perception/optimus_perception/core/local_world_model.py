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
Pure-Python structured local world model (Option B, zero rclpy imports).

Three parts (docs/design/v2/architecture.md section 4, implementation_notes.md section 4):

1. Run-local origin + vision-anchored track frame.
   The track frame is the RIGHT-lane centerline, a straight line in odom through
   (0, track_y_offset) with direction track_heading.  Coordinates in it:
       s = distance along the track from the run origin   (progress_s, Obstacle.x_front)
       d = lateral offset from the right-lane centerline  (+ left; left lane centre = +W)
   Every confident LaneState is turned into one point on the centerline + one
   direction (using the robot pose AT THE CAMERA STAMP).  The first lock_frames of them
   are collected and their median fixes the frame (lane_locked); later ones are blended
   in with an EMA.  The tape points themselves are stored in a TapeMap.

2. End-of-tape coasting: tape_lost_frames counts consecutive lane frames with no tape;
   low-confidence frames never move the track frame, so it freezes automatically.

3. Persistent obstacle tracking in track coordinates: transform -> associate
   (nearest neighbour) -> EMA smooth -> confirm after K hits -> lane assignment ->
   keep while beside / just behind the robot until the rear edge is safely passed.
"""

from collections import deque
from dataclasses import dataclass, field
import math
from statistics import median
from typing import List, Optional, Tuple

from optimus_perception.core.lane_detector_base import LaneResult
from optimus_perception.core.obstacle_detector_base import DetectedObstacle
from optimus_perception.core.tape_map import tape_positions, TapeFit, TapeMap

# Lane ids (match optimus_interfaces/msg/Obstacle constants)
LANE_UNKNOWN = 0
LANE_RIGHT = 1
LANE_LEFT = 2
LANE_BOTH = 3

Pose2D = Tuple[float, float, float]          # (x, y, yaw) of base_footprint in odom


@dataclass
class TrackedObstacle:
    """Persistent tracked obstacle in TRACK coordinates (x_front = s, y_center = d)."""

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
    misses: int = 0

    @property
    def x_rear(self) -> float:
        """Rear edge along the track [m]."""
        return self.x_front + self.length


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
    lane_locked: bool = False
    last_lane_stamp_s: Optional[float] = None      # stamp of the last accepted measurement
    tape_d: List[float] = field(default_factory=list)
    tape_measured: List[bool] = field(default_factory=list)
    tape_fits: List[Optional[TapeFit]] = field(default_factory=list)
    right_lane_blocked: bool = False
    left_lane_blocked: bool = False
    tracked_obstacles: List[TrackedObstacle] = field(default_factory=list)


@dataclass
class WorldModelConfig:
    """Tuning parameters (externalized to perception_params.yaml by world_model_node)."""

    # Track frame
    min_lane_confidence: float = 0.5     # ignore LaneState below this
    lock_frames: int = 10                # median of this many images fixes the track frame
    lock_heading_spread_rad: float = math.radians(2.0)   # they must agree this well (MAD)
    lock_offset_spread_m: float = 0.03
    tape_point_max_x_m: float = 1.8      # farther tape points are too noisy to map
    heading_alpha: float = 0.05          # EMA weight of one heading measurement
    offset_alpha: float = 0.20           # EMA weight of one centerline-offset measurement
    max_heading_jump_rad: float = math.radians(15.0)   # reject outliers vs current estimate
    max_heading_update_err_rad: float = math.radians(8.0)  # freeze heading mid-turn
    lane_ambiguity_tol: float = 0.30     # reject if lane index is ambiguous (fraction of W)
    # Obstacles
    assoc_gate_m: float = 0.40           # max (s, d) distance to match a detection to a track
    obstacle_alpha: float = 0.40         # EMA weight of a confidence-1.0 detection
    min_confirm_frames: int = 3          # hits needed before confirmed = True
    max_unconfirmed_misses: int = 2      # drop an unconfirmed track after this many misses
    retention_behind_m: float = 0.60     # keep until x_rear < progress_s - this
    stale_timeout_s: float = 2.0         # drop a confirmed track that is AHEAD but unseen
    lane_overlap_min_m: float = 0.03     # min overlap with a lane interval to occupy it
    blocked_lookahead_m: float = 3.5     # lane flags only consider obstacles this far ahead


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class LocalWorldModel:
    """Deterministic 3-part local world model in odom (PDF section 5.3)."""

    def __init__(self, num_lanes: int = 1, lane_width: float = 0.40,
                 config: Optional[WorldModelConfig] = None,
                 lookahead_m: float = 0.60) -> None:
        """Initialize world model topology and reset run state."""
        self.num_lanes = max(1, int(num_lanes))
        self.lane_width = lane_width
        self.lookahead_m = lookahead_m          # row at which LaneState.tape_offsets_y is taken
        self.cfg = config or WorldModelConfig()
        self.reset()

    # ================================================================ part 1: origin + track
    def reset(self, odom_x: float = 0.0, odom_y: float = 0.0, odom_yaw: float = 0.0) -> None:
        """
        Snapshot run-local origin and clear tracked obstacles / tape-loss counters.

        Until vision says otherwise, assume the robot starts on the right-lane centerline
        pointing along the track (PDF: the vehicle starts in the right lane).
        """
        self._origin = (odom_x, odom_y)
        self._heading = _wrap(odom_yaw)
        self._offset = odom_y - math.tan(self._heading) * odom_x   # y-intercept at x = 0
        self._track_initialized = False
        self._lock_buffer = deque(maxlen=max(1, int(self.cfg.lock_frames)))
        self.tape_map = TapeMap()
        self._robot: Pose2D = (odom_x, odom_y, odom_yaw)
        self._tracks: List[TrackedObstacle] = []
        self._next_id = 1
        self._snapshot = WorldSnapshot(num_lanes=self.num_lanes, lane_width=self.lane_width)
        self._snapshot.tape_d = self._nominal_tapes()
        self._snapshot.tape_measured = [False] * (self.num_lanes + 1)
        self._snapshot.tape_fits = [None] * (self.num_lanes + 1)
        self._refresh_snapshot()

    # ---- conversions between odom and track coordinates -------------------
    def _u(self) -> Tuple[float, float]:
        return math.cos(self._heading), math.sin(self._heading)

    def to_track(self, x: float, y: float) -> Tuple[float, float]:
        """Odom point -> (s, d) in the track frame."""
        ux, uy = self._u()
        ox, oy = self._origin
        s = (x - ox) * ux + (y - oy) * uy
        # lateral offset from the centerline y = offset + tan(h) x, measured along the normal
        d = -uy * x + ux * (y - self._offset)
        return s, d

    def to_odom(self, s: float, d: float) -> Tuple[float, float]:
        """(s, d) in the track frame -> odom point (used for RViz markers)."""
        ux, uy = self._u()
        ox, oy = self._origin
        # foot of the origin on the centerline
        d0 = -uy * ox + ux * (oy - self._offset)
        px, py = ox + d0 * uy, oy - d0 * ux
        return px + s * ux - d * uy, py + s * uy + d * ux

    def update_odom(self, odom_x: float, odom_y: float, odom_yaw: float) -> WorldSnapshot:
        """Update longitudinal progress_s along track_heading from T_run_origin."""
        self._robot = (odom_x, odom_y, odom_yaw)
        self._refresh_snapshot()
        return self._snapshot

    def update_lane_status(self, lane: LaneResult) -> WorldSnapshot:
        """Forward lane health and count tape loss (needs no robot pose)."""
        snap = self._snapshot
        snap.lane_confidence = lane.confidence
        snap.left_tape_detected = lane.left_detected
        snap.right_tape_detected = lane.right_detected
        if not lane.left_detected and not lane.right_detected:
            snap.tape_lost_frames += 1
        else:
            snap.tape_lost_frames = 0
        return snap

    def update_lane(self, lane: LaneResult, robot_pose_at_stamp: Pose2D,
                    stamp_s: float = 0.0) -> WorldSnapshot:
        """Update vision-anchored track frame, tape map and tape-visibility counters."""
        self.update_lane_status(lane)
        if lane.confidence >= self.cfg.min_lane_confidence and \
                self._fuse_lane(lane, robot_pose_at_stamp):
            self._snapshot.last_lane_stamp_s = stamp_s
            if self._track_initialized:
                self._map_tapes(lane, robot_pose_at_stamp, stamp_s)
        self._refresh_snapshot()
        return self._snapshot

    # ---- tape map ---------------------------------------------------------
    def _nominal_tapes(self) -> List[float]:
        return [(i - 0.5) * self.lane_width for i in range(self.num_lanes + 1)]

    def _map_tapes(self, lane: LaneResult, pose: Pose2D, stamp_s: float) -> None:
        """Store the tape points of one image and refit the tapes around the robot."""
        rx, ry, ryaw = pose
        c, s_ = math.cos(ryaw), math.sin(ryaw)
        nominal = self._nominal_tapes()
        keep = []
        for tape in lane.tape_points:
            pts = [(rx + c * x - s_ * y, ry + s_ * x + c * y)
                   for x, y in tape if x <= self.cfg.tape_point_max_x_m]
            if not pts:
                continue
            d_tape = median(self.to_track(x, y)[1] for x, y in pts)
            if min(abs(d_tape - d0) for d0 in nominal) <= self.tape_map.gate:
                keep.extend(pts)                      # anything else is not a lane tape
        self.tape_map.add(keep, stamp_s)
        s_robot, _ = self.to_track(rx, ry)
        fits = self.tape_map.fit(self.to_track, s_robot, nominal, self.lane_width, stamp_s)
        snap = self._snapshot
        snap.tape_fits = fits
        snap.tape_d, snap.tape_measured = tape_positions(fits, nominal, self.lane_width)

    def _try_lock(self, lane_dir: float, px: float, py: float) -> None:
        """Fix the track frame at the median of lock_frames agreeing measurements."""
        buf = self._lock_buffer
        buf.append((lane_dir, px, py))
        if len(buf) < buf.maxlen:
            return
        h0 = buf[0][0]
        dh = [_wrap(h - h0) for h, _, _ in buf]
        heading = h0 + median(dh)
        if self.cfg.heading_alpha <= 0.0:
            heading = self._heading                             # heading fixed by configuration
        offsets = [y - math.tan(heading) * x for _, x, y in buf]
        offset = median(offsets)
        if median(abs(d - median(dh)) for d in dh) > self.cfg.lock_heading_spread_rad or \
                median(abs(o - offset) for o in offsets) > self.cfg.lock_offset_spread_m:
            return                                              # images disagree: keep looking
        self._heading, self._offset = _wrap(heading), offset
        self._track_initialized = True
        self._snapshot.lane_locked = True

    def _fuse_lane(self, lane: LaneResult, pose: Pose2D) -> bool:
        """One confident LaneState -> centerline point + direction; False if rejected."""
        rx, ry, ryaw = pose
        W = self.lane_width
        lane_dir = _wrap(ryaw - lane.heading_error)          # bracketed-lane direction in odom
        if self._track_initialized and \
                abs(_wrap(lane_dir - self._heading)) > self.cfg.max_heading_jump_rad:
            return False                                        # outlier (e.g. fake tape)

        # Which lane is bracketed?  k = 0 right lane, k = 1 left lane.
        k = 0
        if self.num_lanes == 1:
            if self._track_initialized:
                # Outside the lane the detector brackets an imaginary neighbour lane.
                _, d_robot = self.to_track(rx, ry)
                if abs(d_robot - lane.lateral_error) > self.cfg.lane_ambiguity_tol * W:
                    return False
        else:
            if len(lane.tape_offsets_y) >= 3:
                # All three tapes seen: the rightmost one is the right lane's right tape.
                # Right-lane centre at the lookahead row -> lateral offset at the robot.
                y_rc = lane.tape_offsets_y[0] + W / 2.0
                y0 = y_rc + self.lookahead_m * math.tan(lane.heading_error)
                k_float = (-y0 * math.cos(lane.heading_error) - lane.lateral_error) / W
            else:
                _, d_robot = self.to_track(rx, ry)              # prediction from current frame
                k_float = (d_robot - lane.lateral_error) / W
                k_near = min(max(round(k_float), 0), self.num_lanes - 1)
                if self._track_initialized and \
                        abs(k_float - k_near) > self.cfg.lane_ambiguity_tol:
                    return False                 # robot on a tape, or an imaginary lane: skip
            k = int(round(min(max(k_float, 0.0), self.num_lanes - 1)))
        d_robot_meas = lane.lateral_error + k * W

        # Measured centerline: passes through the robot position shifted by -d_robot_meas
        # along the lane normal, with direction lane_dir.
        nx, ny = -math.sin(lane_dir), math.cos(lane_dir)
        px, py = rx - d_robot_meas * nx, ry - d_robot_meas * ny

        if not self._track_initialized:
            self._try_lock(lane_dir, px, py)
            return True
        if (
            self.cfg.heading_alpha > 0.0
            and lane.left_detected
            and lane.right_detected
            and abs(lane.heading_error) <= self.cfg.max_heading_update_err_rad
        ):
            self._heading = _wrap(self._heading + self.cfg.heading_alpha *
                                  _wrap(lane_dir - self._heading))
        offset_meas = py - math.tan(self._heading) * px
        self._offset += self.cfg.offset_alpha * (offset_meas - self._offset)
        return True

    # ================================================================ part 3: obstacles
    def detection_to_track(self, det: DetectedObstacle, pose: Pose2D):
        """
        Convert a base_footprint detection to (s_front, d_min, d_max) in the track frame.

        The detector reports x_front = the nearest visible point along the ROBOT's x axis.
        An obstacle face square to the track, seen from a robot turned by rel_yaw, is a
        slanted segment in base_footprint whose nearest point is ONE corner: the right end
        when the robot is turned left (rel_yaw > 0), the left end when turned right.  Only
        that corner is placed at x_front; the other end follows from the face length.
        """
        rx, ry, ryaw = pose
        c, s_ = math.cos(ryaw), math.sin(ryaw)
        rel = _wrap(ryaw - self._heading)            # robot yaw relative to the track
        y_lo = det.y_center - det.width / 2.0
        y_hi = det.y_center + det.width / 2.0

        def track_of(xb: float, yb: float) -> Tuple[float, float]:
            return self.to_track(rx + c * xb - s_ * yb, ry + s_ * xb + c * yb)

        if abs(rel) < math.radians(2.0):
            s_a, d_a = track_of(det.x_front, y_lo)
            s_b, d_b = track_of(det.x_front, y_hi)
            return (s_a + s_b) / 2.0, min(d_a, d_b), max(d_a, d_b)
        corner_y = y_lo if rel > 0.0 else y_hi
        s_front, d_corner = track_of(det.x_front, corner_y)
        face_len = det.width / max(math.cos(rel), 0.5)     # true lateral span of the face
        if rel > 0.0:
            return s_front, d_corner, d_corner + face_len
        return s_front, d_corner - face_len, d_corner

    def update_obstacles(self, detections: List[DetectedObstacle], robot_pose_at_stamp: Pose2D,
                         stamp_s: float) -> WorldSnapshot:
        """Transform base_footprint obstacles to odom, track, confirm, and assign lanes."""
        cfg = self.cfg
        meas = []
        for det in detections:
            s_front, d_lo, d_hi = self.detection_to_track(det, robot_pose_at_stamp)
            meas.append((det, s_front, (d_lo + d_hi) / 2.0, d_hi - d_lo))

        matched = set()
        # greedy nearest-neighbour association, closest pairs first
        pairs = []
        for mi, (_, s_f, d_c, _) in enumerate(meas):
            for ti, tr in enumerate(self._tracks):
                dist = math.hypot(s_f - tr.x_front, d_c - tr.y_center)
                if dist <= cfg.assoc_gate_m:
                    pairs.append((dist, mi, ti))
        pairs.sort()
        used_m, used_t = set(), set()
        for _, mi, ti in pairs:
            if mi in used_m or ti in used_t:
                continue
            used_m.add(mi)
            used_t.add(ti)
            self._update_track(self._tracks[ti], *meas[mi], stamp_s)
            matched.add(ti)
        for mi, m in enumerate(meas):
            if mi not in used_m:
                self._new_track(*m, stamp_s)

        # misses / pruning
        kept = []
        for ti, tr in enumerate(self._tracks):
            if ti not in matched and tr.last_seen_s != stamp_s:
                tr.misses += 1
            if not tr.confirmed and tr.misses >= cfg.max_unconfirmed_misses:
                continue
            kept.append(tr)
        self._tracks = kept
        self._refresh_snapshot(stamp_s)
        return self._snapshot

    def _new_track(self, det: DetectedObstacle, s_front: float, d_c: float, width: float,
                   stamp_s: float) -> None:
        tr = TrackedObstacle(
            id=self._next_id, x_front=s_front, y_center=d_c, width=width,
            length=det.length, height=det.height, min_distance=det.min_distance,
            confidence=det.confidence, lane_id=LANE_UNKNOWN, confirmed=False,
            hits=1, last_seen_s=stamp_s, misses=0)
        self._next_id += 1
        tr.confirmed = tr.hits >= self.cfg.min_confirm_frames
        self._tracks.append(tr)

    def _update_track(self, tr: TrackedObstacle, det: DetectedObstacle, s_front: float,
                      d_c: float, width: float, stamp_s: float) -> None:
        """EMA-blend one detection into a track; partial (truncated) views count less."""
        a = self.cfg.obstacle_alpha * max(0.0, min(1.0, det.confidence))
        full_view = det.confidence >= 0.8
        if full_view:
            tr.x_front += a * (s_front - tr.x_front)
            tr.y_center += a * (d_c - tr.y_center)
            tr.width += a * (width - tr.width)
        else:
            # a truncated view only shows part of the face: never let it shrink the box
            # or pull the leading edge backwards
            tr.x_front = min(tr.x_front, tr.x_front + a * (s_front - tr.x_front))
            lo = min(tr.y_center - tr.width / 2.0, d_c - width / 2.0)
            hi = max(tr.y_center + tr.width / 2.0, d_c + width / 2.0)
            if tr.confirmed:
                lo = tr.y_center - tr.width / 2.0 + a * (lo - (tr.y_center - tr.width / 2.0))
                hi = tr.y_center + tr.width / 2.0 + a * (hi - (tr.y_center + tr.width / 2.0))
            tr.y_center, tr.width = (lo + hi) / 2.0, hi - lo
        tr.length = max(tr.length, det.length)
        tr.height += a * (det.height - tr.height)
        tr.min_distance = det.min_distance
        tr.confidence += 0.3 * (det.confidence - tr.confidence)
        tr.hits += 1
        tr.misses = 0
        tr.last_seen_s = stamp_s
        if tr.hits >= self.cfg.min_confirm_frames:
            tr.confirmed = True

    def _lane_of(self, tr: TrackedObstacle) -> int:
        W, m = self.lane_width, self.cfg.lane_overlap_min_m
        lo, hi = tr.y_center - tr.width / 2.0, tr.y_center + tr.width / 2.0

        def occupies(a: float, b: float) -> bool:
            return min(hi, b) - max(lo, a) >= m
        right = occupies(-W / 2.0, W / 2.0)
        left = self.num_lanes >= 2 and occupies(W / 2.0, 1.5 * W)
        if right and left:
            return LANE_BOTH
        if right:
            return LANE_RIGHT
        if left:
            return LANE_LEFT
        return LANE_UNKNOWN

    # ================================================================ snapshot
    def _refresh_snapshot(self, now_s: Optional[float] = None) -> None:
        cfg = self.cfg
        snap = self._snapshot
        rx, ry, _ = self._robot
        s_robot, _ = self.to_track(rx, ry)
        snap.progress_s = max(0.0, s_robot)
        snap.track_heading = self._heading
        snap.track_y_offset = self._offset

        kept = []
        for tr in self._tracks:
            if tr.x_rear < snap.progress_s - cfg.retention_behind_m:
                continue                                           # safely passed
            if (now_s is not None and tr.confirmed and tr.x_front > snap.progress_s + 0.5
                    and now_s - tr.last_seen_s > cfg.stale_timeout_s):
                continue                                           # should be visible but is not
            tr.lane_id = self._lane_of(tr)
            kept.append(tr)
        self._tracks = kept

        def blocked(lane: int) -> bool:
            return any(
                t.confirmed and t.lane_id in (lane, LANE_BOTH)
                and t.x_rear >= snap.progress_s
                and t.x_front - snap.progress_s <= cfg.blocked_lookahead_m
                for t in self._tracks)
        snap.right_lane_blocked = blocked(LANE_RIGHT)
        snap.left_lane_blocked = blocked(LANE_LEFT)
        snap.tracked_obstacles = list(self._tracks)

    @property
    def snapshot(self) -> WorldSnapshot:
        """Return latest WorldSnapshot."""
        return self._snapshot
