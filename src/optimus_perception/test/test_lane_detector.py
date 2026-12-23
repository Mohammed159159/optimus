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
"""L1 unit tests for ThresholdCentroidDetector on synthetic camera frames (no ROS 2 needed)."""

import math

import cv2
import numpy as np

from optimus_perception.core.threshold_centroid import ThresholdCentroidDetector

W, H = 640, 480
FX = (W / 2) / math.tan(1.2217 / 2)
PITCH = math.radians(15.0)
TAPES_Y = (-0.20, 0.20, 0.60)          # Task 2 tape positions in the world [m]


def render(robot_y: float = 0.0, yaw_deg: float = 0.0, tapes=TAPES_Y):
    """Draw black floor tapes as seen by the Optimus camera from pose (0, robot_y, yaw)."""
    img = np.full((H, W, 3), 255, np.uint8)
    psi = math.radians(yaw_deg)
    for y_world in tapes:
        pts = []
        for x_world in np.linspace(-1.0, 5.0, 600):
            dx, dy = x_world, y_world - robot_y
            xr = dx * math.cos(psi) + dy * math.sin(psi)
            yr = -dx * math.sin(psi) + dy * math.cos(psi)
            f = xr - 0.13
            zc = f * math.cos(PITCH) + 0.18 * math.sin(PITCH)
            if f < 0.05 or zc < 0.05:
                continue
            yc = -f * math.sin(PITCH) + 0.18 * math.cos(PITCH)
            pts.append((int(W / 2 + FX * (-yr) / zc), int(H / 2 + FX * yc / zc)))
        for a, b in zip(pts, pts[1:]):
            if max(abs(a[0]), abs(b[0])) < 5000:
                cv2.line(img, a, b, (10, 10, 10), 9)
    return img


def test_centered_lane():
    res, dbg = ThresholdCentroidDetector().detect(render())
    assert abs(res.lateral_error) < 0.01
    assert abs(math.degrees(res.heading_error)) < 1.0
    assert res.confidence == 1.0 and res.left_detected and res.right_detected
    assert dbg.shape == (H, W, 3)


def test_drift_left_gives_positive_lateral_error():
    res, _ = ThresholdCentroidDetector().detect(render(robot_y=0.08))
    assert abs(res.lateral_error - 0.08) < 0.01


def test_yaw_left_gives_positive_heading_error():
    res, _ = ThresholdCentroidDetector().detect(render(yaw_deg=10.0))
    assert abs(math.degrees(res.heading_error) - 10.0) < 1.0
    assert abs(res.lateral_error) < 0.01


def test_tape_offsets_sorted_right_to_left():
    res, _ = ThresholdCentroidDetector().detect(render())
    assert res.tape_offsets_y == sorted(res.tape_offsets_y)
    assert any(abs(y + 0.20) < 0.02 for y in res.tape_offsets_y)
    assert any(abs(y - 0.20) < 0.02 for y in res.tape_offsets_y)


def test_single_tape_lowers_confidence():
    res, _ = ThresholdCentroidDetector().detect(render(tapes=(0.20,)))
    assert res.confidence == 0.5
    assert res.left_detected and not res.right_detected
    assert abs(res.lateral_error) < 0.01


def test_blank_image_has_zero_confidence():
    res, _ = ThresholdCentroidDetector().detect(np.full((H, W, 3), 255, np.uint8))
    assert res.confidence == 0.0


def test_large_tilt_keeps_left_and_right_apart():
    """Beyond ~20 deg the tape crosses ahead of the robot; it must keep its side."""
    for yaw in (-28.0, -22.0, 22.0, 28.0):
        res, _ = ThresholdCentroidDetector().detect(render(yaw_deg=yaw, tapes=(-0.20, 0.20)))
        assert res.confidence >= 0.5, yaw
        assert abs(res.lateral_error) < 0.02, yaw
        assert abs(math.degrees(res.heading_error) - yaw) < 1.5, yaw


def test_tape_points_lie_on_the_tapes():
    """Every reported floor point belongs to a real tape."""
    res, _ = ThresholdCentroidDetector().detect(render(tapes=(-0.20, 0.20)))
    assert len(res.tape_points) == 2
    for tape in res.tape_points:
        side = math.copysign(0.20, tape[0][1])
        assert all(abs(y - side) < 0.02 for _, y in tape)
