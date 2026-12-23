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

#include <gtest/gtest.h>

#include "optimus_control/wheel_command.hpp"

using optimus_control::twistToWheelCommand;

TEST(WheelCommand, StraightDrivesBothWheelsEqually)
{
  const auto cmd = twistToWheelCommand(0.35, 0.0, 0.035, 0.215, 24.0);
  EXPECT_NEAR(cmd.left, 10.0, 1e-9);
  EXPECT_NEAR(cmd.right, 10.0, 1e-9);
}

TEST(WheelCommand, PositiveYawTurnsLeft)
{
  const auto cmd = twistToWheelCommand(0.0, 1.0, 0.035, 0.215, 24.0);
  EXPECT_NEAR(cmd.left, -0.1075 / 0.035, 1e-9);
  EXPECT_NEAR(cmd.right, 0.1075 / 0.035, 1e-9);
}

TEST(WheelCommand, SaturationKeepsCurvature)
{
  const auto raw = twistToWheelCommand(2.0, 3.0, 0.035, 0.215, 1e6);
  const auto cmd = twistToWheelCommand(2.0, 3.0, 0.035, 0.215, 24.0);
  EXPECT_NEAR(cmd.right, 24.0, 1e-9);
  EXPECT_NEAR(cmd.left / cmd.right, raw.left / raw.right, 1e-9);
}
