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

#include "optimus_control/lane_guard.hpp"

using optimus_control::LaneGuard;
using optimus_control::LaneGuardParams;
using optimus_control::RobotPose2D;
using optimus_control::TrajectorySample;

namespace
{
/// Straight lane of 0.40 m along `heading`, tapes 0.20 m either side of the path.
std::vector<TrajectorySample> lane(double heading = 0.0, double left = 0.20, double right = 0.20)
{
  std::vector<TrajectorySample> pts;
  for (int i = 0; i <= 50; ++i) {
    TrajectorySample p;
    p.x = 0.05 * i * std::cos(heading);
    p.y = 0.05 * i * std::sin(heading);
    p.theta = heading;
    p.v = 0.85;
    p.left_bound = left;
    p.right_bound = right;
    pts.push_back(p);
  }
  return pts;
}

RobotPose2D pose(double x, double y, double deg, double v)
{
  RobotPose2D p;
  p.x = x;
  p.y = y;
  p.theta = deg * M_PI / 180.0;
  p.v = v;
  return p;
}
}  // namespace

TEST(LaneGuardTest, CentredRobotDrivesAtFullSpeed)
{
  LaneGuard guard;
  const auto r = guard.update(pose(0.5, 0.0, 0.0, 0.85), 0.0, lane(), 0.0, 0.02, {});
  EXPECT_NEAR(r.clearance_now, 0.20 - 0.153 - 0.010, 1e-9);
  EXPECT_TRUE(std::isinf(r.speed_limit));
  EXPECT_FALSE(r.stop);
}

TEST(LaneGuardTest, FrontCornerReachesTheTapeWhenTilted)
{
  const LaneGuardParams p;
  EXPECT_GT(LaneGuard::footprintClearance(pose(0.5, 0.0, 14.0, 0.0), lane(), 0.0, p), 0.0);
  EXPECT_LT(LaneGuard::footprintClearance(pose(0.5, 0.0, 18.0, 0.0), lane(), 0.0, p), 0.0);
  EXPECT_LT(LaneGuard::footprintClearance(pose(0.5, 0.0, -18.0, 0.0), lane(), 0.0, p), 0.0);
}

TEST(LaneGuardTest, ClearanceDoesNotDependOnTrackHeading)
{
  const LaneGuardParams p;
  const double h = 0.5;
  const double a = LaneGuard::footprintClearance(pose(0.5, 0.01, 5.0, 0.0), lane(), 0.0, p);
  RobotPose2D q;
  q.x = std::cos(h) * 0.5 - std::sin(h) * 0.01;
  q.y = std::sin(h) * 0.5 + std::cos(h) * 0.01;
  q.theta = 5.0 * M_PI / 180.0 + h;
  EXPECT_NEAR(LaneGuard::footprintClearance(q, lane(h), h, p), a, 1e-9);
}

TEST(LaneGuardTest, SlowsBetweenMarginAndTape)
{
  LaneGuard guard;
  const LaneGuardParams p;
  const auto r = guard.update(pose(0.5, 0.027, 0.0, 0.0), 0.0, lane(), 0.0, 0.02, p);
  EXPECT_NEAR(r.clearance_now, 0.010, 1e-9);
  EXPECT_NEAR(r.speed_limit, 0.5 * (0.85 + p.crawl_speed), 1e-6);
}

TEST(LaneGuardTest, CrawlsWhenAboutToCrossEvenIfStillInside)
{
  LaneGuard guard;
  const LaneGuardParams p;
  const auto r = guard.update(pose(0.5, 0.0, 6.0, 0.85), 0.0, lane(), 0.0, 0.02, p);
  EXPECT_GT(r.clearance_now, 0.0);
  EXPECT_LT(r.clearance_ahead, 0.0);
  EXPECT_DOUBLE_EQ(r.speed_limit, p.crawl_speed);
  EXPECT_FALSE(r.stop);
}

TEST(LaneGuardTest, StopsAndLatchesWhenItCannotRecover)
{
  LaneGuard guard;
  const LaneGuardParams p;
  bool stopped = false;
  double t = 0.0;
  for (; t < 5.0 && !stopped; t += 0.02) {
    stopped = guard.update(pose(0.5, 0.05, 0.0, 0.2), 0.0, lane(), 0.0, 0.02, p).stop;
  }
  EXPECT_TRUE(stopped);
  EXPECT_NEAR(t, p.recover_timeout_s, 0.1);
  const auto back = guard.update(pose(0.5, 0.0, 0.0, 0.0), 0.0, lane(), 0.0, 0.02, p);
  EXPECT_TRUE(back.stop);
  EXPECT_DOUBLE_EQ(back.speed_limit, 0.0);
  guard.reset();
  EXPECT_FALSE(guard.update(pose(0.5, 0.0, 0.0, 0.0), 0.0, lane(), 0.0, 0.02, p).stop);
}

TEST(LaneGuardTest, SlowButSteadyRecoveryIsNotStopped)
{
  LaneGuard guard;
  const LaneGuardParams p;
  for (double t = 0.0; t < 6.0; t += 0.02) {       // 5 mm per second back to the centre
    const double y = 0.08 - 0.005 * t;
    ASSERT_FALSE(guard.update(pose(0.5, y, 0.0, 0.1), 0.0, lane(), 0.0, 0.02, p).stop) << t;
  }
}

TEST(LaneGuardTest, StopsAtOnceWhenRobotCentreIsOutside)
{
  LaneGuard guard;
  EXPECT_TRUE(guard.update(pose(0.5, 0.21, 0.0, 0.2), 0.0, lane(), 0.0, 0.02, {}).stop);
}

TEST(LaneGuardTest, LaneSwitchMayUseBothLanes)
{
  LaneGuard guard;
  // Mid switch: 0.20 m left of the right-lane centre, edges at -0.20 and +0.60.
  const auto r = guard.update(
    pose(0.5, 0.0, 0.0, 0.85), 0.0, lane(0.0, 0.40, 0.40), 0.0, 0.02, {});
  EXPECT_TRUE(std::isinf(r.speed_limit));
}

TEST(LaneGuardTest, DisabledGuardNeverInterferes)
{
  LaneGuard guard;
  LaneGuardParams p;
  p.enabled = false;
  const auto r = guard.update(pose(0.5, 0.5, 0.0, 0.85), 0.0, lane(), 0.0, 0.02, p);
  EXPECT_FALSE(r.stop);
  EXPECT_TRUE(std::isinf(r.speed_limit));
}
