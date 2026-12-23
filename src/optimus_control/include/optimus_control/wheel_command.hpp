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

#ifndef OPTIMUS_CONTROL__WHEEL_COMMAND_HPP_
#define OPTIMUS_CONTROL__WHEEL_COMMAND_HPP_

#include <algorithm>
#include <cmath>

namespace optimus_control
{

/// Wheel angular velocities [rad/s], positive when driving forward.
struct WheelCommand
{
  double left{0.0};
  double right{0.0};
};

/// Differential-drive inverse kinematics. If either wheel would exceed max_wheel_speed,
/// both are scaled together so the commanded path curvature is kept.
inline WheelCommand twistToWheelCommand(
  double v, double omega, double wheel_radius, double wheel_separation, double max_wheel_speed)
{
  WheelCommand cmd;
  cmd.left = (v - 0.5 * omega * wheel_separation) / wheel_radius;
  cmd.right = (v + 0.5 * omega * wheel_separation) / wheel_radius;
  const double peak = std::max(std::abs(cmd.left), std::abs(cmd.right));
  if (peak > max_wheel_speed) {
    const double scale = max_wheel_speed / peak;
    cmd.left *= scale;
    cmd.right *= scale;
  }
  return cmd;
}

}  // namespace optimus_control

#endif  // OPTIMUS_CONTROL__WHEEL_COMMAND_HPP_
