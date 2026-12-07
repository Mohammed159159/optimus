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

#ifndef OPTIMUS_CONTROL__TRACKER_BASE_HPP_
#define OPTIMUS_CONTROL__TRACKER_BASE_HPP_

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace optimus_control
{

struct RobotPose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double v{0.0};
  double omega{0.0};
};

struct TrajectorySample
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double v{0.0};
  double omega{0.0};
  double curvature{0.0};
  double left_bound{0.20};
  double right_bound{0.20};
  double t_from_start{0.0};
};

struct ControlCommand
{
  double v{0.0};
  double omega{0.0};
};

struct ControlLimits
{
  double v_max{1.5};
  double omega_max{3.0};
  double a_max{2.0};
  double alpha_max{6.0};
  double v_deadband{0.0};
  double robot_width{0.240};
  double safety_margin{0.020};

  double effectiveHalfWidth() const
  {
    return 0.5 * robot_width + safety_margin;
  }
};

struct TrackingError
{
  double lateral_error{0.0};
  double heading_error{0.0};
  std::size_t nearest_idx{0};
};

/// Wrap angle to [-pi, pi].
inline double wrapToPi(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

/// Shared live tracking-error helper in odom (docs/design/v2/implementation_notes.md §2.1).
///
/// Finds the spatially closest sample in `points` (never indexed by t_from_start) and
/// computes REP-103 path-frame errors (+e_y left of path, +e_psi nose left of tangent):
///   e_y   = -sin(theta_r) * (x - x_r) + cos(theta_r) * (y - y_r)
///   e_psi = wrapToPi(theta - theta_r)
inline TrackingError computeTrackingError(
  const RobotPose2D & pose,
  const std::vector<TrajectorySample> & points)
{
  TrackingError err;
  if (points.empty()) {
    return err;
  }

  std::size_t best_idx = 0;
  double best_dist_sq = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double dx = pose.x - points[i].x;
    const double dy = pose.y - points[i].y;
    const double dist_sq = dx * dx + dy * dy;
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      best_idx = i;
    }
  }

  const TrajectorySample & ref = points[best_idx];
  const double dx = pose.x - ref.x;
  const double dy = pose.y - ref.y;

  err.nearest_idx = best_idx;
  err.lateral_error = -std::sin(ref.theta) * dx + std::cos(ref.theta) * dy;
  err.heading_error = wrapToPi(pose.theta - ref.theta);
  return err;
}

/// Pure-C++ abstract base class for swappable tracking controllers (zero rclcpp imports).
///
/// TODO(control — docs/design/v2/implementation_notes.md §2 & championship_playbook.md §3):
/// Implement concrete strategies in separate headers/sources:
/// - PIDTracker
/// - StanleyTracker (+ curvature feedforward: omega = v * kappa_ref + omega_fb)
/// - PurePursuitTracker (+ curvature feedforward)
/// - CorridorMpcTracker (OSQP / acados LTV-MPC consuming left_bound/right_bound minus
///   limits.effectiveHalfWidth() and front-chassis yaw sweep)
class TrackerBase
{
public:
  virtual ~TrackerBase() = default;

  virtual ControlCommand compute(
    const RobotPose2D & pose,
    const std::vector<TrajectorySample> & points,
    double target_speed,
    double dt,
    const ControlLimits & limits) = 0;

  virtual void reset() = 0;
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__TRACKER_BASE_HPP_
