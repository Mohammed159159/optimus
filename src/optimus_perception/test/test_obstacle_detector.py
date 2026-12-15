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

"""L1 unit tests for DepthRoiDetector on synthetic depth frames (no ROS 2 needed)."""

import math

import numpy as np

from optimus_perception.core.depth_roi import DepthRoiDetector

W, H = 640, 480
FX = (W / 2) / math.tan(1.2217 / 2)
PITCH = math.radians(15.0)


def render_depth(boxes=(), robot_yaw_deg: float = 0.0):
    """Planar depth [m] of a flat floor plus upright boxes (x_front, y_center, width, height)."""
    v, u = np.indices((H, W))
    xn, yn = (u - W / 2) / FX, (v - H / 2) / FX
    fwd = np.cos(PITCH) - yn * np.sin(PITCH)
    down = np.sin(PITCH) + yn * np.cos(PITCH)
    left = -xn
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(down > 1e-6, 0.18 / down, np.inf)
        for x_front, y_c, width, height in boxes:
            tb = (x_front - 0.13) / fwd
            yb = left * tb
            zb = 0.18 - down * tb
            hit = ((fwd > 0) & (np.abs(yb - y_c) < width / 2)
                   & (zb >= 0) & (zb <= height) & (tb < t))
            t = np.where(hit, tb, t)
    return np.where(np.isfinite(t), t, np.inf).astype(np.float32)


def test_empty_floor_has_no_obstacles():
    assert DepthRoiDetector().detect(render_depth()) == []


def test_single_box_measured():
    obs = DepthRoiDetector().detect(render_depth([(0.88, 0.0, 0.22, 0.25)]))
    assert len(obs) == 1
    o = obs[0]
    assert abs(o.x_front - 0.88) < 0.02
    assert abs(o.y_center) < 0.02
    assert abs(o.width - 0.22) < 0.02
    assert abs(o.height - 0.25) < 0.02
    assert o.length >= 0.30
    assert o.confidence == 1.0


def test_two_objects_are_separated_and_sorted():
    obs = DepthRoiDetector().detect(render_depth([(1.50, -0.35, 0.05, 0.10),
                                                 (0.88, 0.0, 0.22, 0.25)]))
    assert len(obs) == 2
    assert obs[0].x_front < obs[1].x_front                    # nearest first
    assert abs(obs[1].y_center + 0.35) < 0.03


def test_outside_corridor_is_ignored():
    assert DepthRoiDetector().detect(render_depth([(1.50, 0.75, 0.05, 0.10)])) == []


def test_all_nan_frame_does_not_crash():
    depth = np.full((H, W), np.nan, np.float32)
    assert DepthRoiDetector().detect(depth) == []


def test_object_cut_by_image_edge_is_low_confidence():
    det = DepthRoiDetector()
    obs = det.detect(render_depth([(0.80, -0.40, 0.30, 0.25)]))   # right part outside the view
    assert len(obs) == 1
    assert obs[0].confidence <= 0.5
    assert det.last_truncated == [True]


def test_debug_image_shape():
    depth = render_depth([(0.88, 0.0, 0.22, 0.25)])
    det = DepthRoiDetector()
    dbg = det.draw_debug(depth, det.detect(depth))
    assert dbg.shape == (H, W, 3)