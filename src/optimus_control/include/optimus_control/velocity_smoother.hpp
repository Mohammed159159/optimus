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

#ifndef OPTIMUS_CONTROL__VELOCITY_SMOOTHER_HPP_
#define OPTIMUS_CONTROL__VELOCITY_SMOOTHER_HPP_

#include <algorithm>
#include <cmath>

#include "optimus_control/tracker_base.hpp"

namespace optimus_control
{

/// Pure-C++ velocity and acceleration limiter (zero rclcpp imports).
///
/// Enforces magnitude limits (v_max, omega_max), discrete Euler acceleration ramps
/// (a_max * dt, alpha_max * dt), and output deadband clamping while strictly storing
/// the PRE-deadband ramped state in `last_cmd_` so ramps never stall at zero.
class VelocitySmoother
{
public:
  ControlCommand smooth(
    const ControlCommand & desired,
    double dt,
    const ControlLimits & limits)
  {
    if (dt <= 0.0) {
      return ControlCommand{0.0, 0.0};
    }

    const double v_max = std::max(0.0, limits.v_max);
    const double omega_max = std::max(0.0, limits.omega_max);
    const double v_target = std::clamp(desired.v, -v_max, v_max);
    const double omega_target = std::clamp(desired.omega, -omega_max, omega_max);

    const double dv_max = std::max(0.0, limits.a_max) * dt;
    const double domega_max = std::max(0.0, limits.alpha_max) * dt;

    ControlCommand ramped;
    ramped.v = std::clamp(v_target, last_cmd_.v - dv_max, last_cmd_.v + dv_max);
    ramped.omega = std::clamp(
      omega_target, last_cmd_.omega - domega_max, last_cmd_.omega + domega_max);

    // Store pre-deadband state so ramp increments accumulate past v_deadband.
    last_cmd_ = ramped;

    ControlCommand out = ramped;
    if (limits.v_deadband > 0.0 && std::abs(out.v) < limits.v_deadband) {
      out.v = 0.0;
    }
    return out;
  }

  void reset()
  {
    last_cmd_ = ControlCommand{0.0, 0.0};
  }

  const ControlCommand & lastCommand() const
  {
    return last_cmd_;
  }

private:
  ControlCommand last_cmd_{0.0, 0.0};
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__VELOCITY_SMOOTHER_HPP_
