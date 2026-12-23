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

#ifndef OPTIMUS_CONTROL__LANE_GUARD_HPP_
#define OPTIMUS_CONTROL__LANE_GUARD_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "optimus_control/tracker_base.hpp"

namespace optimus_control
{

/// Footprint and thresholds of the lane guard. x is forward from base_footprint (drive axle).
struct LaneGuardParams
{
  bool enabled{true};
  double robot_width{0.306};         // outer wheel-to-wheel envelope [m]
  double wheel_radius{0.0418};       // the wheels reach this far ahead of and behind the axle
  double chassis_width{0.228};
  double chassis_front_x{0.2945};
  double chassis_rear_x{-0.0765};
  double tape_half_width{0.010};     // bounds point at the tape centre; stay off its inner edge
  double slow_margin{0.020};         // start slowing below this clearance [m]
  double crawl_speed{0.20};          // speed when a corner is, or is about to be, over a tape
  double horizon_s{0.4};             // look this far ahead
  double recover_timeout_s{3.0};     // stop when over a tape this long without improving
};

struct LaneGuardResult
{
  double clearance_now{std::numeric_limits<double>::infinity()};
  double clearance_ahead{std::numeric_limits<double>::infinity()};
  double speed_limit{std::numeric_limits<double>::infinity()};
  bool stop{false};
};

/// Pure-C++ lane guard (zero rclcpp imports).
///
/// Compares every corner of the robot, now and over a short prediction, with the lane edges
/// carried by the trajectory (left_bound/right_bound, perpendicular to track_heading).
/// Close to an edge it lowers the speed limit, which also shortens the pure-pursuit
/// lookahead so the robot corrects harder.  It stops for good (until reset()) when the
/// robot centre leaves the lane or a corner stays over a tape without getting closer to it.
class LaneGuard
{
public:
  LaneGuardResult update(
    const RobotPose2D & pose, double commanded_omega,
    const std::vector<TrajectorySample> & points, double track_heading, double dt,
    const LaneGuardParams & p)
  {
    LaneGuardResult out;
    if (!p.enabled || points.empty()) {
      return out;
    }
    out.clearance_now = footprintClearance(pose, points, track_heading, p);
    out.clearance_ahead = out.clearance_now;
    constexpr int kSteps = 4;
    RobotPose2D q = pose;
    const double step = std::max(0.0, p.horizon_s) / kSteps;
    for (int i = 0; i < kSteps; ++i) {
      q.theta += 0.5 * commanded_omega * step;
      q.x += pose.v * std::cos(q.theta) * step;
      q.y += pose.v * std::sin(q.theta) * step;
      q.theta += 0.5 * commanded_omega * step;
      out.clearance_ahead = std::min(
        out.clearance_ahead, footprintClearance(q, points, track_heading, p));
    }

    if (out.clearance_ahead <= 0.0) {
      out.speed_limit = p.crawl_speed;
    } else if (out.clearance_ahead < p.slow_margin) {
      // Cruise speed at the slow margin, crawl speed at the tape.
      const double f = out.clearance_ahead / p.slow_margin;
      out.speed_limit = p.crawl_speed + f * std::max(0.0, cruise(points) - p.crawl_speed);
    }

    if (out.clearance_now >= 0.0) {
      over_tape_s_ = 0.0;
      best_over_tape_ = -std::numeric_limits<double>::infinity();
    } else if (out.clearance_now > best_over_tape_ + kProgress) {
      over_tape_s_ = 0.0;                         // still recovering
      best_over_tape_ = out.clearance_now;
    } else {
      over_tape_s_ += std::max(0.0, dt);
    }
    const double centre = pointClearance(pose.x, pose.y, points, track_heading);
    if (centre < 0.0 || over_tape_s_ > p.recover_timeout_s) {
      stopped_ = true;
    }
    out.stop = stopped_;
    if (stopped_) {
      out.speed_limit = 0.0;
    }
    return out;
  }

  void reset()
  {
    over_tape_s_ = 0.0;
    best_over_tape_ = -std::numeric_limits<double>::infinity();
    stopped_ = false;
  }

  /// Smallest distance from any robot corner to the inner edge of a tape (negative = over it).
  static double footprintClearance(
    const RobotPose2D & pose, const std::vector<TrajectorySample> & points,
    double track_heading, const LaneGuardParams & p)
  {
    const double wy = 0.5 * p.robot_width;
    const double cy = 0.5 * p.chassis_width;
    const std::array<std::array<double, 2>, 8> corners{{
      {p.wheel_radius, wy}, {p.wheel_radius, -wy}, {-p.wheel_radius, wy}, {-p.wheel_radius, -wy},
      {p.chassis_front_x, cy}, {p.chassis_front_x, -cy},
      {p.chassis_rear_x, cy}, {p.chassis_rear_x, -cy}}};
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    double best = std::numeric_limits<double>::infinity();
    for (const auto & k : corners) {
      best = std::min(
        best, pointClearance(
          pose.x + c * k[0] - s * k[1], pose.y + s * k[0] + c * k[1], points, track_heading));
    }
    return best - p.tape_half_width;
  }

private:
  static constexpr double kProgress = 0.003;      // [m] smaller gains do not count as recovery

  static double cruise(const std::vector<TrajectorySample> & points)
  {
    return points.front().v;
  }

  /// Signed distance of one odom point to the nearer lane edge (positive = inside).
  static double pointClearance(
    double x, double y, const std::vector<TrajectorySample> & points, double track_heading)
  {
    const double c = std::cos(track_heading);
    const double s = std::sin(track_heading);
    const double along = c * x + s * y;
    const double lateral = -s * x + c * y;
    const TrajectorySample * ref = &points.front();
    double best = std::numeric_limits<double>::infinity();
    for (const auto & pt : points) {
      const double d = std::abs(c * pt.x + s * pt.y - along);
      if (d < best) {
        best = d;
        ref = &pt;
      }
    }
    const double ref_lateral = -s * ref->x + c * ref->y;
    return std::min(
      ref_lateral + ref->left_bound - lateral, lateral - (ref_lateral - ref->right_bound));
  }

  double over_tape_s_{0.0};
  double best_over_tape_{-std::numeric_limits<double>::infinity()};
  bool stopped_{false};
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__LANE_GUARD_HPP_
