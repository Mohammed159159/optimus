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

"""L1 unit tests for LocalWorldModel pure-Python core (no ROS 2 runtime needed)."""

import math

from optimus_perception.core.lane_detector_base import LaneResult
from optimus_perception.core.local_world_model import (
    LANE_BOTH, LANE_LEFT, LANE_RIGHT, LANE_UNKNOWN, LocalWorldModel)
from optimus_perception.core.obstacle_detector_base import DetectedObstacle

BOX = dict(width=0.22, length=0.30, height=0.25, confidence=1.0)


def box_seen_from(robot_x, robot_y, robot_yaw, face_x, centre_y, **kw):
    """
    Build the DetectedObstacle depth_roi reports for a box face at world (face_x, centre_y).

    Like the real detector it sees the front face's two corners and reports the nearest x
    (x_front) and the y-extent (width) in base_footprint.
    """
    p = dict(BOX, **kw)
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    pts = []
    for wy in (centre_y - p['width'] / 2.0, centre_y + p['width'] / 2.0):
        dx, dy = face_x - robot_x, wy - robot_y
        pts.append((c * dx + s * dy, -s * dx + c * dy))
    xs, ys = [q[0] for q in pts], [q[1] for q in pts]
    return DetectedObstacle(x_front=min(xs), y_center=(min(ys) + max(ys)) / 2.0,
                            width=max(ys) - min(ys), length=p['length'], height=p['height'],
                            min_distance=min(math.hypot(*q) for q in pts),
                            confidence=p['confidence'])


def lane_seen_from(robot_y, robot_yaw=0.0, lane_centre_y=0.0, conf=1.0):
    """Build the LaneState of a straight lane along world x centred at lane_centre_y."""
    return LaneResult(lateral_error=robot_y - lane_centre_y, heading_error=robot_yaw,
                      lane_width=0.40, confidence=conf, left_detected=conf > 0,
                      right_detected=conf > 0)


def test_world_model_reset_and_odom_progress():
    """Verify run-local origin snapshot resets progress_s to zero."""
    wm = LocalWorldModel(num_lanes=2, lane_width=0.40)
    wm.reset(odom_x=3.0, odom_y=0.1, odom_yaw=0.0)

    snap0 = wm.update_odom(3.0, 0.1, 0.0)
    assert math.isclose(snap0.progress_s, 0.0, abs_tol=1e-9)
    assert snap0.num_lanes == 2

    snap1 = wm.update_odom(5.25, 0.1, 0.0)
    assert math.isclose(snap1.progress_s, 2.25, abs_tol=1e-9)


def test_world_model_lane_confidence_propagation():
    """Verify update_lane updates lane_confidence and tape flags."""
    wm = LocalWorldModel(num_lanes=1, lane_width=0.40)
    lane = LaneResult(lateral_error=0.01, heading_error=0.0, lane_width=0.40,
                      confidence=0.92, left_detected=True, right_detected=True)
    snap = wm.update_lane(lane, robot_pose_at_stamp=(1.0, 0.0, 0.0))
    assert math.isclose(snap.lane_confidence, 0.92, abs_tol=1e-9)
    assert snap.left_tape_detected
    assert snap.right_tape_detected


def test_progress_follows_track_heading():
    """progress_s is measured along the (vision) track heading, not along odom x."""
    wm = LocalWorldModel(num_lanes=1)
    h = math.radians(5.0)
    wm.reset(0.0, 0.0, h)                    # robot placed 5 deg off odom x, on the track
    snap = wm.update_odom(2.0 * math.cos(h), 2.0 * math.sin(h), h)
    assert math.isclose(snap.progress_s, 2.0, abs_tol=1e-6)


def test_vision_anchors_track_frame_against_misalignment():
    """Robot starts 2 deg rotated and 5 cm off-centre: vision recovers the true lane line."""
    wm = LocalWorldModel(num_lanes=1)
    yaw0 = math.radians(2.0)
    wm.reset(0.0, 0.0, yaw0)                 # odom origin = robot start (wrong assumptions)
    # true lane: along odom direction -yaw0, robot is 5 cm LEFT of its centre
    for _ in range(200):
        wm.update_lane(LaneResult(lateral_error=0.05, heading_error=yaw0, confidence=1.0,
                                  left_detected=True, right_detected=True), (0.0, 0.0, yaw0))
    snap = wm.snapshot
    assert abs(snap.track_heading - 0.0) < math.radians(0.2)
    assert abs(snap.track_y_offset - (-0.05)) < 0.005


def test_low_confidence_lane_does_not_move_track():
    """Frames below min_lane_confidence never change the track frame (finish coasting)."""
    wm = LocalWorldModel(num_lanes=1)
    wm.update_lane(lane_seen_from(0.0), (0.0, 0.0, 0.0))
    before = (wm.snapshot.track_y_offset, wm.snapshot.track_heading)
    wm.update_lane(LaneResult(lateral_error=0.3, heading_error=0.3, confidence=0.3,
                              left_detected=True, right_detected=True), (0.0, 0.0, 0.0))
    assert (wm.snapshot.track_y_offset, wm.snapshot.track_heading) == before


def test_tape_lost_frames_counts_and_resets():
    """tape_lost_frames counts consecutive frames with both tapes absent."""
    wm = LocalWorldModel(num_lanes=1)
    for i in range(1, 6):
        assert wm.update_lane(LaneResult(), (9.5, 0.0, 0.0)).tape_lost_frames == i
    assert wm.update_lane(lane_seen_from(0.0), (9.6, 0.0, 0.0)).tape_lost_frames == 0


def test_left_lane_measurement_keeps_right_lane_reference():
    """In Task 2 a LaneState of the LEFT lane must not shift the right-lane centerline."""
    wm = LocalWorldModel(num_lanes=2)
    wm.update_lane(lane_seen_from(0.0), (0.0, 0.0, 0.0))          # anchored in right lane
    for _ in range(50):                                            # now driving in left lane
        wm.update_lane(lane_seen_from(0.42, lane_centre_y=0.40), (5.0, 0.42, 0.0))
    assert abs(wm.snapshot.track_y_offset) < 0.005


def test_three_tapes_resolve_lane_without_prior():
    """With all 3 tapes visible the lane index comes from the tapes, not the prediction."""
    wm = LocalWorldModel(num_lanes=2)
    lane = lane_seen_from(0.40, lane_centre_y=0.40)
    lane.tape_offsets_y = [-0.60, -0.20, 0.20]     # robot in the left lane, all tapes visible
    wm.update_lane(lane, (5.0, 0.40, 0.0))
    assert abs(wm.snapshot.track_y_offset) < 0.005


def test_obstacle_transformed_with_pose_at_stamp():
    """L1 TODO 1: base_footprint obstacle -> track coordinates with the stamped pose."""
    wm = LocalWorldModel(num_lanes=2)
    pose = (3.0, -0.08, math.radians(10.0))
    det = box_seen_from(*pose, face_x=3.88, centre_y=0.0)
    wm.update_obstacles([det], pose, stamp_s=1.0)
    tr = wm.snapshot.tracked_obstacles[0]
    assert abs(tr.x_front - 3.88) < 0.01          # nearest corner = true leading edge
    assert abs(tr.y_center - 0.0) < 0.01
    assert abs(tr.width - 0.22) < 0.01
    assert tr.lane_id == LANE_RIGHT


def test_confirmation_needs_three_hits():
    """L1 TODO 2: confirmed only after min_confirm_frames consecutive hits."""
    wm = LocalWorldModel(num_lanes=2)
    pose = (2.0, 0.0, 0.0)
    det = box_seen_from(*pose, face_x=3.88, centre_y=0.0)
    flags = []
    wm.update_odom(*pose)
    for k in range(3):
        snap = wm.update_obstacles([det], pose, stamp_s=float(k))
        flags.append(snap.tracked_obstacles[0].confirmed)
        assert len(snap.tracked_obstacles) == 1 and snap.tracked_obstacles[0].id == 1
    assert flags == [False, False, True]
    assert wm.snapshot.right_lane_blocked and not wm.snapshot.left_lane_blocked


def test_single_frame_noise_is_dropped():
    """An unconfirmed track that disappears is forgotten."""
    wm = LocalWorldModel(num_lanes=2)
    pose = (2.0, 0.0, 0.0)
    wm.update_obstacles([box_seen_from(*pose, face_x=3.0, centre_y=0.0)], pose, 0.0)
    wm.update_obstacles([], pose, 0.1)
    wm.update_obstacles([], pose, 0.2)
    assert wm.snapshot.tracked_obstacles == []
    assert not wm.snapshot.right_lane_blocked


def test_obstacle_retained_after_leaving_view_until_passed():
    """L1 TODO 3: a confirmed obstacle is kept beside/behind the robot until cleared."""
    wm = LocalWorldModel(num_lanes=2)
    for k in range(5):
        pose = (2.0 + 0.2 * k, 0.0, 0.0)
        wm.update_obstacles([box_seen_from(*pose, face_x=3.88, centre_y=0.0)], pose, 0.1 * k)
        wm.update_odom(*pose)
    # robot switches left and drives past: box no longer seen
    t = 1.0
    for x in (3.6, 3.9, 4.1):                             # box rear edge = 3.88 + 0.30 = 4.18
        wm.update_odom(x, 0.40, 0.0)
        wm.update_obstacles([], (x, 0.40, 0.0), t)
        t += 0.1
        assert len(wm.snapshot.tracked_obstacles) == 1, x
        assert wm.snapshot.right_lane_blocked, x          # beside the robot: still blocked
    wm.update_odom(4.7, 0.40, 0.0)                        # rear 4.18 >= 4.7 - 0.6: kept
    assert len(wm.snapshot.tracked_obstacles) == 1
    assert not wm.snapshot.right_lane_blocked             # rear edge behind base_footprint
    wm.update_odom(4.9, 0.40, 0.0)                        # rear 4.18 < 4.30 -> passed
    assert wm.snapshot.tracked_obstacles == []


def test_truncated_view_does_not_shrink_confirmed_box():
    """A partial (conf 0.5) view at the image edge must not shrink a confirmed box."""
    wm = LocalWorldModel(num_lanes=2)
    pose = (2.0, 0.0, 0.0)
    for k in range(4):
        wm.update_obstacles([box_seen_from(*pose, face_x=3.88, centre_y=0.0)], pose, 0.1 * k)
    strip = box_seen_from(*pose, face_x=3.90, centre_y=-0.07, width=0.08, confidence=0.5)
    for k in range(10):
        wm.update_obstacles([strip], pose, 1.0 + 0.1 * k)
    tr = wm.snapshot.tracked_obstacles[0]
    assert tr.width >= 0.21
    assert abs(tr.x_front - 3.88) < 0.01


def test_lane_assignment():
    """Lane ids from the lateral extent: right, left, both, and outside the track."""
    wm = LocalWorldModel(num_lanes=2)
    pose = (0.0, 0.0, 0.0)
    cases = [(0.0, 0.22, LANE_RIGHT), (0.40, 0.22, LANE_LEFT), (0.20, 0.30, LANE_BOTH),
             (-0.35, 0.05, LANE_UNKNOWN)]
    dets = [box_seen_from(*pose, face_x=2.0 + i, centre_y=y, width=w)
            for i, (y, w, _) in enumerate(cases)]
    snap = wm.update_obstacles(dets, pose, 0.0)
    lanes = {round(t.x_front): t.lane_id for t in snap.tracked_obstacles}
    assert [lanes[2 + i] for i in range(4)] == [c[2] for c in cases]


def test_task1_has_no_left_lane():
    """With num_lanes = 1 an obstacle in the left lane's place is outside the track."""
    wm = LocalWorldModel(num_lanes=1)
    pose = (0.0, 0.0, 0.0)
    snap = wm.update_obstacles([box_seen_from(*pose, face_x=2.0, centre_y=0.40)], pose, 0.0)
    assert snap.tracked_obstacles[0].lane_id == LANE_UNKNOWN


def tapes_seen_from(robot_x, robot_y, robot_yaw=0.0, tapes=(-0.20, 0.20), centre=0.0):
    """Build a LaneState with the floor points of tapes lying along world x."""
    lane = lane_seen_from(robot_y, robot_yaw, centre)
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    for y_tape in tapes:
        pts = []
        for k in range(30):
            dx, dy = 0.5 + 0.04 * k, y_tape - robot_y
            pts.append((c * dx + s * dy, -s * dx + c * dy))
        lane.tape_points.append(pts)
    return lane


def test_lane_locks_on_median_of_several_frames():
    """Two wild frames out of ten must not decide the lane direction."""
    wm = LocalWorldModel(num_lanes=1)
    for k in range(10):
        assert not wm.snapshot.lane_locked
        bad = k in (0, 4)
        wm.update_lane(LaneResult(lateral_error=0.3 if bad else 0.02,
                                  heading_error=0.6 if bad else 0.1, confidence=1.0,
                                  left_detected=True, right_detected=True), (0.0, 0.0, 0.0))
    snap = wm.snapshot
    assert snap.lane_locked
    assert math.isclose(snap.track_heading, -0.1, abs_tol=1e-6)
    assert abs(snap.track_y_offset + 0.02) < 0.002


def test_lane_does_not_lock_while_frames_disagree():
    """Alternating lanes 0.40 m apart never lock."""
    wm = LocalWorldModel(num_lanes=1)
    for k in range(40):
        wm.update_lane(lane_seen_from(0.0, 0.0, 0.40 * (k % 2)), (0.0, 0.0, 0.0))
    assert not wm.snapshot.lane_locked


def test_imaginary_neighbour_lane_is_rejected_after_lock():
    """Outside the lane the detector brackets a lane that does not exist (Task 1)."""
    wm = LocalWorldModel(num_lanes=1)
    for _ in range(10):
        wm.update_lane(lane_seen_from(0.0), (0.0, 0.0, 0.0), 1.0)
    wm.update_lane(lane_seen_from(0.22, lane_centre_y=0.40), (1.0, 0.22, 0.0), 2.0)
    assert abs(wm.snapshot.track_y_offset) < 1e-9
    assert wm.snapshot.last_lane_stamp_s == 1.0           # lane_age_s keeps growing


def test_tapes_are_measured_where_they_really_are():
    """A lane 0.42 m wide is reported as measured, not as the nominal 0.40 m."""
    wm = LocalWorldModel(num_lanes=1)
    for k in range(20):
        wm.update_lane(tapes_seen_from(0.0, 0.0, tapes=(-0.21, 0.21)), (0.0, 0.0, 0.0), 0.03 * k)
    snap = wm.snapshot
    assert snap.tape_measured == [True, True]
    assert abs(snap.tape_d[0] + 0.21) < 0.005 and abs(snap.tape_d[1] - 0.21) < 0.005


def test_wrong_spacing_is_not_trusted_and_hidden_tape_is_inferred():
    """Tapes 0.30 m apart are rejected; with one tape the other is one lane width away."""
    wm = LocalWorldModel(num_lanes=1)
    for k in range(20):
        wm.update_lane(tapes_seen_from(0.0, 0.0, tapes=(-0.15, 0.15)), (0.0, 0.0, 0.0), 0.03 * k)
    assert wm.snapshot.tape_measured == [False, False]
    assert wm.snapshot.tape_d == [-0.20, 0.20]

    wm = LocalWorldModel(num_lanes=1)
    for k in range(20):
        wm.update_lane(tapes_seen_from(0.0, 0.0, tapes=(0.22,)), (0.0, 0.0, 0.0), 0.03 * k)
    assert wm.snapshot.tape_measured == [False, True]
    assert abs(wm.snapshot.tape_d[0] + 0.18) < 0.005


def test_single_frame_glare_is_not_mapped_and_reset_clears_map():
    """A streak seen once is not tape; /world_model/reset forgets the map."""
    wm = LocalWorldModel(num_lanes=1)
    for k in range(20):
        wm.update_lane(tapes_seen_from(0.0, 0.0), (0.0, 0.0, 0.0), 0.03 * k)
    before = len(wm.tape_map.points())
    assert before > 20
    wm.update_lane(tapes_seen_from(0.0, 0.0, tapes=(-0.20, 0.13)), (0.0, 0.0, 0.0), 0.7)
    assert len(wm.tape_map.points()) == before
    wm.reset()
    assert wm.tape_map.points() == [] and not wm.snapshot.lane_locked
