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

#include <cmath>
#include <vector>

#include "optimus_control/tracker_base.hpp"
#include "optimus_control/velocity_smoother.hpp"

TEST(TrackerCoreTest, WrapToPiBounds)
{
  EXPECT_NEAR(optimus_control::wrapToPi(0.0), 0.0, 1e-9);
  EXPECT_NEAR(optimus_control::wrapToPi(3.0 * M_PI), M_PI, 1e-9);
  EXPECT_NEAR(optimus_control::wrapToPi(-3.0 * M_PI), -M_PI, 1e-9);
}

TEST(TrackerCoreTest, EffectiveHalfWidthMatchesGeometry)
{
  optimus_control::ControlLimits limits;
  limits.robot_width = 0.240;
  limits.safety_margin = 0.020;
  EXPECT_NEAR(limits.effectiveHalfWidth(), 0.140, 1e-9);
}

TEST(TrackerCoreTest, VelocitySmootherResetZerosOutput)
{
  optimus_control::VelocitySmoother smoother;
  optimus_control::ControlLimits limits;
  smoother.reset();
  auto cmd = smoother.smooth(optimus_control::ControlCommand{0.5, 0.2}, 0.01, limits);
  // Skeleton returns zero until VelocitySmoother::smooth is implemented.
  EXPECT_DOUBLE_EQ(cmd.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd.omega, 0.0);

  // TODO(control — docs/design/v2/implementation_notes.md §2):
  // 1. Add computeTrackingError(pose, synthetic_points) unit tests verifying REP-103 sign
  //    conventions (+e_y left of path) and spatial closest-point projection.
  // 2. Add pre-deadband ramp test verifying VelocitySmoother::smooth stores pre-deadband
  //    last_cmd_ so acceleration ramps do not stall at v_deadband.
  // 3. Add PIDTracker / StanleyTracker / PurePursuitTracker / CorridorMpcTracker tests on
  //    a straight line and a 0.40 m S-curve trajectory.
  (void)std::vector<optimus_control::TrajectorySample>{};
}
