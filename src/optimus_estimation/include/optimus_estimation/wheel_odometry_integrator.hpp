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

#ifndef OPTIMUS_ESTIMATION__WHEEL_ODOMETRY_INTEGRATOR_HPP_
#define OPTIMUS_ESTIMATION__WHEEL_ODOMETRY_INTEGRATOR_HPP_

#include <cmath>

namespace optimus_estimation
{

/// Wrap angle in radians into (-pi, pi].
inline double wrapToPi(double angle)
{
  if (!std::isfinite(angle)) {
    return 0.0;
  }
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double wrapped = std::fmod(angle + kPi, kTwoPi);
  if (wrapped < 0.0) {
    wrapped += kTwoPi;
  }
  wrapped -= kPi;
  if (wrapped <= -kPi) {
    wrapped += kTwoPi;
  }
  return wrapped;
}

/// 2D SE(2) state for wheel-only dead-reckoning benchmarking.
struct WheelOdomState
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vyaw{0.0};
};

/// Pure-C++17 RK2 midpoint wheel-odometry integrator (zero rclcpp imports).
/// Used by estimator:=wheel_only for benchmarking against ekf_rl and /ground_truth/odom.
class WheelOdometryIntegrator
{
public:
  explicit WheelOdometryIntegrator(double max_dt_s = 1.0)
  : max_dt_s_(max_dt_s)
  {
  }

  /// Integrate twist (vx, vyaw) over dt [s] using midpoint RK2.
  /// Returns false and leaves state untouched if dt is non-finite, <= 0, or > max_dt_s_.
  bool update(double vx, double vyaw, double dt)
  {
    if (!std::isfinite(dt) || dt <= 0.0 || dt > max_dt_s_) {
      return false;
    }
    const double safe_vx = std::isfinite(vx) ? vx : 0.0;
    const double safe_vyaw = std::isfinite(vyaw) ? vyaw : 0.0;

    const double yaw_mid = state_.yaw + 0.5 * safe_vyaw * dt;
    state_.x += safe_vx * std::cos(yaw_mid) * dt;
    state_.y += safe_vx * std::sin(yaw_mid) * dt;
    state_.yaw = wrapToPi(state_.yaw + safe_vyaw * dt);
    state_.vx = safe_vx;
    state_.vyaw = safe_vyaw;
    return true;
  }

  /// Reset pose (used at startup and on /set_pose service calls).
  void resetPose(double x, double y, double yaw)
  {
    state_.x = std::isfinite(x) ? x : 0.0;
    state_.y = std::isfinite(y) ? y : 0.0;
    state_.yaw = wrapToPi(yaw);
    state_.vx = 0.0;
    state_.vyaw = 0.0;
  }

  const WheelOdomState & state() const
  {
    return state_;
  }

private:
  double max_dt_s_{1.0};
  WheelOdomState state_{};
};

}  // namespace optimus_estimation

#endif  // OPTIMUS_ESTIMATION__WHEEL_ODOMETRY_INTEGRATOR_HPP_
