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
from optimus_perception.core.local_world_model import LocalWorldModel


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
    lane = LaneResult(
        lateral_error=0.01,
        heading_error=0.0,
        lane_width=0.40,
        confidence=0.92,
        left_detected=True,
        right_detected=True,
    )
    snap = wm.update_lane(lane, robot_pose_at_stamp=(1.0, 0.0, 0.0))
    assert math.isclose(snap.lane_confidence, 0.92, abs_tol=1e-9)
    assert snap.left_tape_detected
    assert snap.right_tape_detected


# TODO(perception — docs/design/v2/architecture.md §4 & implementation_notes.md §4):
# Add L1 tests for:
# 1. Timestamp-matched odom transform projecting base_footprint obstacles into odom.
# 2. Temporal confirmation hysteresis (confirmed=True only after >= K hits).
# 3. Task 2 persistent obstacle retention after passing out of camera FOV.
