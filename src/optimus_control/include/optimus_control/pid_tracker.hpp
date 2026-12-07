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

#ifndef OPTIMUS_CONTROL__PID_TRACKER_HPP_
#define OPTIMUS_CONTROL__PID_TRACKER_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "optimus_control/tracker_base.hpp"

namespace optimus_control
{

struct PIDGains
{
  double k_y{7.5};
  double k_psi{5.1};
  double k_i{0.0};
  double integral_limit{0.5};
  bool use_feedforward{true};
};

/// Pure-C++ curvature-feedforward + path-frame PD/PID tracker (zero rclcpp imports).
///
/// Computes omega = v_ref * kappa_ref - k_y * e_y - k_psi * e_psi - k_i * int(e_y dt)
/// in REP-103 odom coordinates with anti-windup integral clamping.
class PIDTracker : public TrackerBase
{
public:
  explicit PIDTracker(const PIDGains & gains = PIDGains{})
  : gains_(gains)
  {
  }

  ControlCommand compute(
    const RobotPose2D & pose,
    const std::vector<TrajectorySample> & points,
    double target_speed,
    double dt,
    const ControlLimits & limits) override
  {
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

    if (dt > 0.0 && gains_.k_i > 0.0 && gains_.integral_limit > 0.0) {
      integral_ey_ = std::clamp(
        integral_ey_ + err.lateral_error * dt,
        -gains_.integral_limit,
        gains_.integral_limit);
    }

    const double omega_ff = gains_.use_feedforward ? (v_ref * ref.curvature) : 0.0;
    const double omega_fb =
      -gains_.k_y * err.lateral_error -
      gains_.k_psi * err.heading_error -
      gains_.k_i * integral_ey_;

    const double omega_max = std::max(0.0, limits.omega_max);
    const double omega = std::clamp(omega_ff + omega_fb, -omega_max, omega_max);
    return ControlCommand{v_ref, omega};
  }

  void reset() override
  {
    integral_ey_ = 0.0;
  }

  void setGains(const PIDGains & gains)
  {
    gains_ = gains;
  }

  const PIDGains & gains() const
  {
    return gains_;
  }

  double integralError() const
  {
    return integral_ey_;
  }

private:
  PIDGains gains_;
  double integral_ey_{0.0};
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__PID_TRACKER_HPP_
