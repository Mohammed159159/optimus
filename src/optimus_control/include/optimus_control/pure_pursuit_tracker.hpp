// Copyright 2026 Optimus Team
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef OPTIMUS_CONTROL__PURE_PURSUIT_TRACKER_HPP_
#define OPTIMUS_CONTROL__PURE_PURSUIT_TRACKER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "optimus_control/tracker_base.hpp"

namespace optimus_control
{

struct PurePursuitParams
{
  double lookahead_min{0.30};
  double lookahead_max{0.90};
  double lookahead_gain{0.25};
};

/// Pure-C++ geometric Pure Pursuit tracker (zero rclcpp imports).
///
/// Selects a speed-adaptive lookahead point at distance L_d ahead of the spatially
/// closest trajectory sample, transforms it into the robot body frame (x_L, y_L),
/// and commands the circular arc curvature kappa = 2 * y_L / (x_L^2 + y_L^2).
class PurePursuitTracker : public TrackerBase
{
public:
  explicit PurePursuitTracker(const PurePursuitParams & params = PurePursuitParams{})
  : params_(params)
  {
  }

  ControlCommand compute(
    const RobotPose2D & pose,
    const std::vector<TrajectorySample> & points,
    double target_speed,
    double dt,
    const ControlLimits & limits) override
  {
    (void)dt;
    if (points.empty()) {
      return ControlCommand{0.0, 0.0};
    }

    const TrackingError err = computeTrackingError(pose, points);
    const TrajectorySample & ref = points[err.nearest_idx];

    double v_ref = 0.0;
    if (target_speed > 0.0) {
      v_ref = (ref.v > 0.0) ? ref.v : target_speed;
    }
    v_ref = std::clamp(v_ref, 0.0, std::max(0.0, limits.v_max));
    if (v_ref <= 0.0) {
      return ControlCommand{0.0, 0.0};
    }

    const double ld_min = std::max(0.05, params_.lookahead_min);
    const double ld_max = std::max(ld_min, params_.lookahead_max);
    const double ld = std::clamp(
      std::max(0.0, params_.lookahead_gain) * v_ref + ld_min, ld_min, ld_max);

    std::size_t goal_idx = err.nearest_idx;
    while (goal_idx + 1 < points.size()) {
      const double dist = std::hypot(points[goal_idx].x - pose.x, points[goal_idx].y - pose.y);
      if (dist >= ld) {
        break;
      }
      ++goal_idx;
    }

    const double dx = points[goal_idx].x - pose.x;
    const double dy = points[goal_idx].y - pose.y;
    const double cos_th = std::cos(pose.theta);
    const double sin_th = std::sin(pose.theta);
    const double x_local = cos_th * dx + sin_th * dy;
    const double y_local = -sin_th * dx + cos_th * dy;
    const double ld_sq = x_local * x_local + y_local * y_local;

    if (ld_sq < 1e-6) {
      return ControlCommand{v_ref, 0.0};
    }

    const double kappa = (2.0 * y_local) / ld_sq;
    const double omega_max = std::max(0.0, limits.omega_max);
    const double omega = std::clamp(v_ref * kappa, -omega_max, omega_max);
    return ControlCommand{v_ref, omega};
  }

  void reset() override
  {
  }

  void setParams(const PurePursuitParams & params)
  {
    params_ = params;
  }

  const PurePursuitParams & params() const
  {
    return params_;
  }

private:
  PurePursuitParams params_;
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__PURE_PURSUIT_TRACKER_HPP_
