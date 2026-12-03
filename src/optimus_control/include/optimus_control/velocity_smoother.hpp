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

#include "optimus_control/tracker_base.hpp"

namespace optimus_control
{

/// Pure-C++ velocity/acceleration limiter skeleton (zero rclcpp imports).
///
/// TODO(control — docs/design/v2/implementation_notes.md §2.4):
/// 1. Saturate (v, omega) to +/- limits.v_max and +/- limits.omega_max.
/// 2. Ramp velocity changes using limits.a_max * dt and limits.alpha_max * dt.
/// 3. CRITICAL PRE-DEADBAND FEEDBACK RULE:
///    Always store the PRE-deadband ramped (v, omega) in `last_cmd_` for the next tick,
///    and apply `limits.v_deadband` clamping ONLY to the returned output. Feeding back
///    a zeroed post-deadband value erases ramp increments and leaves the robot stuck at 0.
class VelocitySmoother
{
public:
  ControlCommand smooth(
    const ControlCommand & desired,
    double dt,
    const ControlLimits & limits)
  {
    (void)dt;
    (void)limits;
    last_cmd_ = desired;
    return ControlCommand{0.0, 0.0};
  }

  void reset()
  {
    last_cmd_ = ControlCommand{0.0, 0.0};
  }

private:
  ControlCommand last_cmd_{0.0, 0.0};
};

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__VELOCITY_SMOOTHER_HPP_
