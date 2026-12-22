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

#ifndef OPTIMUS_ESTIMATION__WHEEL_JOINT_KINEMATICS_HPP_
#define OPTIMUS_ESTIMATION__WHEEL_JOINT_KINEMATICS_HPP_

#include <cmath>

namespace optimus_estimation
{

/// Angular rates of the left and right drive wheels [rad/s].
struct WheelRates
{
  double left{0.0};
  double right{0.0};
};

/// Planar body twist: forward speed [m/s] and yaw rate [rad/s, CCW positive].
struct BodyTwist
{
  double vx{0.0};
  double vyaw{0.0};
};

/// Differential-drive forward kinematics.
inline BodyTwist wheelRatesToTwist(
  const WheelRates & rates, double wheel_radius, double wheel_separation)
{
  BodyTwist twist;
  twist.vx = 0.5 * wheel_radius * (rates.right + rates.left);
  twist.vyaw = wheel_radius * (rates.right - rates.left) / wheel_separation;
  return twist;
}

/// Derives wheel rates from successive wheel angles, for firmware without velocities.
class WheelRateEstimator
{
public:
  WheelRateEstimator(double max_dt_s, double max_rate)
  : max_dt_s_(max_dt_s), max_rate_(max_rate)
  {
  }

  /// Returns true and fills rates when a valid interval is available. The first
  /// sample, time gaps, and jumps (e.g. an MCU reboot zeroing its encoders) only
  /// re-prime the estimator.
  bool update(double left, double right, double stamp_s, WheelRates & rates)
  {
    if (!std::isfinite(left) || !std::isfinite(right)) {
      return false;
    }
    const double dt = stamp_s - stamp_s_;
    const double left_rate = (left - left_) / dt;
    const double right_rate = (right - right_) / dt;
    const bool valid = primed_ && dt > 0.0 && dt <= max_dt_s_ &&
      std::abs(left_rate) <= max_rate_ && std::abs(right_rate) <= max_rate_;
    primed_ = true;
    left_ = left;
    right_ = right;
    stamp_s_ = stamp_s;
    if (valid) {
      rates.left = left_rate;
      rates.right = right_rate;
    }
    return valid;
  }

private:
  double max_dt_s_;
  double max_rate_;
  bool primed_{false};
  double left_{0.0};
  double right_{0.0};
  double stamp_s_{0.0};
};

}  // namespace optimus_estimation

#endif  // OPTIMUS_ESTIMATION__WHEEL_JOINT_KINEMATICS_HPP_
