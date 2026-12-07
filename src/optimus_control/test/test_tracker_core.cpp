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

#include "optimus_control/pid_tracker.hpp"
#include "optimus_control/pure_pursuit_tracker.hpp"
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

TEST(TrackerCoreTest, VelocitySmootherSaturatesRampsAndResets)
{
  optimus_control::VelocitySmoother smoother;
  optimus_control::ControlLimits limits;
  limits.v_max = 1.0;
  limits.omega_max = 2.0;
  limits.a_max = 1.5;
  limits.alpha_max = 5.0;
  limits.v_deadband = 0.0;

  // Non-positive dt returns zero without mutating internal state.
  auto zero_dt_cmd = smoother.smooth(optimus_control::ControlCommand{1.0, 1.0}, 0.0, limits);
  EXPECT_DOUBLE_EQ(zero_dt_cmd.v, 0.0);
  EXPECT_DOUBLE_EQ(zero_dt_cmd.omega, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastCommand().v, 0.0);

  // First 0.02 s step ramps by a_max*dt = 0.03 m/s and alpha_max*dt = 0.10 rad/s.
  auto cmd1 = smoother.smooth(optimus_control::ControlCommand{5.0, -8.0}, 0.02, limits);
  EXPECT_NEAR(cmd1.v, 0.03, 1e-9);
  EXPECT_NEAR(cmd1.omega, -0.10, 1e-9);

  // Steady-state saturates cleanly at +/- (v_max, omega_max).
  optimus_control::ControlCommand cmd_sat;
  for (int i = 0; i < 60; ++i) {
    cmd_sat = smoother.smooth(optimus_control::ControlCommand{5.0, -8.0}, 0.02, limits);
  }
  EXPECT_NEAR(cmd_sat.v, 1.0, 1e-9);
  EXPECT_NEAR(cmd_sat.omega, -2.0, 1e-9);

  // Reset zeroes last_cmd_ back to rest.
  smoother.reset();
  EXPECT_DOUBLE_EQ(smoother.lastCommand().v, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastCommand().omega, 0.0);
  auto cmd_after_reset = smoother.smooth(optimus_control::ControlCommand{1.0, 0.0}, 0.02, limits);
  EXPECT_NEAR(cmd_after_reset.v, 0.03, 1e-9);
  EXPECT_NEAR(cmd_after_reset.omega, 0.0, 1e-9);
}

TEST(TrackerCoreTest, VelocitySmootherPreDeadbandRampClearsDeadband)
{
  optimus_control::VelocitySmoother smoother;
  optimus_control::ControlLimits limits;
  limits.v_max = 1.5;
  limits.omega_max = 3.0;
  limits.a_max = 1.5;
  limits.alpha_max = 6.0;
  limits.v_deadband = 0.12;

  const double dt = 0.02;  // dv = 0.03 m/s per tick -> clears 0.12 m/s on tick 4.
  for (int tick = 1; tick <= 3; ++tick) {
    auto cmd = smoother.smooth(optimus_control::ControlCommand{1.0, 0.0}, dt, limits);
    EXPECT_DOUBLE_EQ(cmd.v, 0.0);
    EXPECT_NEAR(smoother.lastCommand().v, 0.03 * tick, 1e-9);
  }

  auto tick4 = smoother.smooth(optimus_control::ControlCommand{1.0, 0.0}, dt, limits);
  EXPECT_NEAR(tick4.v, 0.12, 1e-9);

  optimus_control::ControlCommand tick40;
  for (int tick = 5; tick <= 40; ++tick) {
    tick40 = smoother.smooth(optimus_control::ControlCommand{1.0, 0.0}, dt, limits);
  }
  EXPECT_NEAR(tick40.v, 1.0, 1e-9);
}

TEST(TrackerCoreTest, ComputeTrackingErrorEmptyReturnsZero)
{
  optimus_control::RobotPose2D pose{1.0, 2.0, 0.5, 0.0, 0.0};
  std::vector<optimus_control::TrajectorySample> empty_points;
  auto err = optimus_control::computeTrackingError(pose, empty_points);
  EXPECT_EQ(err.nearest_idx, 0u);
  EXPECT_DOUBLE_EQ(err.lateral_error, 0.0);
  EXPECT_DOUBLE_EQ(err.heading_error, 0.0);
}

TEST(TrackerCoreTest, ComputeTrackingErrorStraightPathRep103Signs)
{
  std::vector<optimus_control::TrajectorySample> points;
  for (int i = 0; i <= 4; ++i) {
    optimus_control::TrajectorySample pt;
    pt.x = 0.5 * static_cast<double>(i);
    pt.y = 0.0;
    pt.theta = 0.0;
    points.push_back(pt);
  }

  // Left of +X path -> +e_y; nose angled left -> +e_psi.
  optimus_control::RobotPose2D left_pose{1.02, 0.15, 0.25, 0.0, 0.0};
  auto left_err = optimus_control::computeTrackingError(left_pose, points);
  EXPECT_EQ(left_err.nearest_idx, 2u);
  EXPECT_NEAR(left_err.lateral_error, 0.15, 1e-9);
  EXPECT_NEAR(left_err.heading_error, 0.25, 1e-9);

  // Right of +X path -> -e_y; heading wrapping across +-pi boundary.
  points[2].theta = M_PI - 0.05;
  optimus_control::RobotPose2D wrap_pose{1.0, -0.08, -M_PI + 0.05, 0.0, 0.0};
  auto wrap_err = optimus_control::computeTrackingError(wrap_pose, points);
  EXPECT_EQ(wrap_err.nearest_idx, 2u);
  EXPECT_NEAR(wrap_err.heading_error, 0.10, 1e-9);
}

TEST(TrackerCoreTest, ComputeTrackingErrorTiltedPathProjection)
{
  const double theta_r = M_PI / 6.0;  // 30 deg
  std::vector<optimus_control::TrajectorySample> points(3);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double s = static_cast<double>(i);
    points[i].x = s * std::cos(theta_r);
    points[i].y = s * std::sin(theta_r);
    points[i].theta = theta_r;
  }

  // Offset by +0.20 m along REP-103 left-normal [-sin(theta_r), cos(theta_r)] at s=1.0.
  const double lat = 0.20;
  optimus_control::RobotPose2D pose{
    points[1].x - lat * std::sin(theta_r),
    points[1].y + lat * std::cos(theta_r),
    theta_r - 0.12,
    0.0,
    0.0
  };

  auto err = optimus_control::computeTrackingError(pose, points);
  EXPECT_EQ(err.nearest_idx, 1u);
  EXPECT_NEAR(err.lateral_error, lat, 1e-9);
  EXPECT_NEAR(err.heading_error, -0.12, 1e-9);
}

TEST(TrackerCoreTest, PIDTrackerSpeedSelectionAndSigns)
{
  optimus_control::PIDGains gains;
  gains.k_y = 7.5;
  gains.k_psi = 5.1;
  gains.k_i = 0.0;
  gains.use_feedforward = true;

  optimus_control::PIDTracker tracker(gains);
  optimus_control::ControlLimits limits;
  limits.v_max = 1.5;
  limits.omega_max = 3.0;

  // Empty points returns zero.
  std::vector<optimus_control::TrajectorySample> empty_pts;
  auto cmd_empty = tracker.compute(
    optimus_control::RobotPose2D{}, empty_pts, 1.0, 0.02, limits);
  EXPECT_DOUBLE_EQ(cmd_empty.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd_empty.omega, 0.0);

  // Build single curved sample: curvature +0.5 m^-1, ref.v = 0.8 m/s.
  optimus_control::TrajectorySample sample;
  sample.x = 1.0;
  sample.y = 0.0;
  sample.theta = 0.0;
  sample.v = 0.8;
  sample.curvature = 0.5;
  std::vector<optimus_control::TrajectorySample> pts{sample};

  // Detailed planner (ref.v > 0) uses ref.v; zero error -> pure feedforward v_ref * kappa.
  optimus_control::RobotPose2D on_path{1.0, 0.0, 0.0, 0.0, 0.0};
  auto cmd_detailed = tracker.compute(on_path, pts, 1.2, 0.02, limits);
  EXPECT_NEAR(cmd_detailed.v, 0.8, 1e-9);
  EXPECT_NEAR(cmd_detailed.omega, 0.8 * 0.5, 1e-9);

  // Simple planner (ref.v == 0) falls back to target_speed.
  pts[0].v = 0.0;
  auto cmd_fallback = tracker.compute(on_path, pts, 1.2, 0.02, limits);
  EXPECT_NEAR(cmd_fallback.v, 1.2, 1e-9);
  EXPECT_NEAR(cmd_fallback.omega, 1.2 * 0.5, 1e-9);

  // target_speed <= 0 stops robot even if ref.v > 0.
  pts[0].v = 0.8;
  auto cmd_stop = tracker.compute(on_path, pts, 0.0, 0.02, limits);
  EXPECT_DOUBLE_EQ(cmd_stop.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd_stop.omega, 0.0);

  // Left of straight path (+e_y) steers right (-omega).
  pts[0].curvature = 0.0;
  optimus_control::RobotPose2D left_pose{1.0, 0.10, 0.0, 0.0, 0.0};
  auto cmd_left = tracker.compute(left_pose, pts, 1.2, 0.02, limits);
  EXPECT_NEAR(cmd_left.omega, -7.5 * 0.10, 1e-9);

  // Feedforward disabled returns zero on-path even with nonzero curvature.
  gains.use_feedforward = false;
  optimus_control::PIDTracker no_ff_tracker(gains);
  pts[0].curvature = 0.5;
  auto cmd_no_ff = no_ff_tracker.compute(on_path, pts, 1.2, 0.02, limits);
  EXPECT_NEAR(cmd_no_ff.omega, 0.0, 1e-9);
}

TEST(TrackerCoreTest, PIDTrackerAntiWindupAndReset)
{
  optimus_control::PIDGains gains;
  gains.k_y = 0.0;
  gains.k_psi = 0.0;
  gains.k_i = 2.0;
  gains.integral_limit = 0.25;
  gains.use_feedforward = false;

  optimus_control::PIDTracker tracker(gains);
  optimus_control::ControlLimits limits;
  optimus_control::TrajectorySample sample;
  sample.x = 0.0;
  sample.y = 0.0;
  sample.theta = 0.0;
  std::vector<optimus_control::TrajectorySample> pts{sample};

  optimus_control::RobotPose2D pose{0.0, 0.5, 0.0, 0.0, 0.0};
  optimus_control::ControlCommand cmd;
  for (int i = 0; i < 100; ++i) {
    cmd = tracker.compute(pose, pts, 1.0, 0.02, limits);
  }
  EXPECT_NEAR(tracker.integralError(), 0.25, 1e-9);
  EXPECT_NEAR(cmd.omega, -2.0 * 0.25, 1e-9);

  tracker.reset();
  EXPECT_DOUBLE_EQ(tracker.integralError(), 0.0);
}

TEST(TrackerCoreTest, PIDTrackerClosedLoopStraightAndSCurve)
{
  optimus_control::PIDGains gains;
  gains.k_y = 7.5;
  gains.k_psi = 5.1;
  gains.k_i = 0.0;
  gains.use_feedforward = true;

  optimus_control::ControlLimits limits;
  limits.v_max = 1.5;
  limits.omega_max = 3.5;

  const double v_cruise = 1.2;
  const double dt = 0.01;

  // 1. Straight path convergence from +0.10 m lateral offset.
  std::vector<optimus_control::TrajectorySample> straight_pts;
  for (int i = 0; i <= 400; ++i) {
    optimus_control::TrajectorySample pt;
    pt.x = 0.01 * static_cast<double>(i);
    pt.y = 0.0;
    pt.theta = 0.0;
    pt.v = v_cruise;
    pt.curvature = 0.0;
    straight_pts.push_back(pt);
  }

  optimus_control::PIDTracker straight_tracker(gains);
  optimus_control::RobotPose2D pose{0.0, 0.10, 0.0, 0.0, 0.0};
  for (int step = 0; step < 300; ++step) {
    auto cmd = straight_tracker.compute(pose, straight_pts, v_cruise, dt, limits);
    pose.x += cmd.v * std::cos(pose.theta) * dt;
    pose.y += cmd.v * std::sin(pose.theta) * dt;
    pose.theta = optimus_control::wrapToPi(pose.theta + cmd.omega * dt);
  }
  auto end_straight_err = optimus_control::computeTrackingError(pose, straight_pts);
  EXPECT_LT(std::abs(end_straight_err.lateral_error), 0.005);
  EXPECT_LT(std::abs(end_straight_err.heading_error), 0.01);

  // 2. Optimus Task 2 0.40 m quintic S-curve (L_s = 1.6 m from x=0.5 to x=2.1).
  std::vector<optimus_control::TrajectorySample> scurve_pts;
  const double dy = 0.40;
  const double L_s = 1.6;
  const double x_start = 0.5;
  for (int i = 0; i <= 350; ++i) {
    const double x = 0.01 * static_cast<double>(i);
    double y = 0.0;
    double yp = 0.0;
    double ypp = 0.0;
    if (x >= x_start && x <= x_start + L_s) {
      const double u = (x - x_start) / L_s;
      y = dy * u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      yp = (dy / L_s) * 30.0 * u * u * (1.0 - 2.0 * u + u * u);
      ypp = (dy / (L_s * L_s)) * 60.0 * u * (1.0 - 3.0 * u + 2.0 * u * u);
    } else if (x > x_start + L_s) {
      y = dy;
    }
    optimus_control::TrajectorySample pt;
    pt.x = x;
    pt.y = y;
    pt.theta = std::atan2(yp, 1.0);
    pt.v = v_cruise;
    pt.curvature = ypp / std::pow(1.0 + yp * yp, 1.5);
    scurve_pts.push_back(pt);
  }

  optimus_control::PIDTracker scurve_tracker(gains);
  optimus_control::RobotPose2D sc_pose{0.0, 0.0, 0.0, 0.0, 0.0};
  double max_abs_ey = 0.0;
  for (int step = 0; step < 260; ++step) {
    auto cmd = scurve_tracker.compute(sc_pose, scurve_pts, v_cruise, dt, limits);
    sc_pose.x += cmd.v * std::cos(sc_pose.theta) * dt;
    sc_pose.y += cmd.v * std::sin(sc_pose.theta) * dt;
    sc_pose.theta = optimus_control::wrapToPi(sc_pose.theta + cmd.omega * dt);
    auto err = optimus_control::computeTrackingError(sc_pose, scurve_pts);
    max_abs_ey = std::max(max_abs_ey, std::abs(err.lateral_error));
  }
  EXPECT_LT(max_abs_ey, 0.02);
}

TEST(TrackerCoreTest, PurePursuitGeometryAndSpeedSelection)
{
  optimus_control::PurePursuitParams params;
  params.lookahead_min = 0.30;
  params.lookahead_max = 0.90;
  params.lookahead_gain = 0.25;
  optimus_control::PurePursuitTracker tracker(params);

  optimus_control::ControlLimits limits;
  limits.v_max = 1.5;
  limits.omega_max = 4.0;

  // Empty trajectory returns zero.
  std::vector<optimus_control::TrajectorySample> empty_pts;
  auto cmd_empty = tracker.compute(
    optimus_control::RobotPose2D{}, empty_pts, 1.0, 0.02, limits);
  EXPECT_DOUBLE_EQ(cmd_empty.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd_empty.omega, 0.0);

  // Build carrot path: (0,0) and (0.40, +0.20), so ld^2 = 0.20, kappa = 2*0.20/0.20 = 2.0.
  optimus_control::TrajectorySample p0;
  p0.x = 0.0;
  p0.y = 0.0;
  p0.v = 0.0;
  optimus_control::TrajectorySample p1;
  p1.x = 0.40;
  p1.y = 0.20;
  p1.v = 0.0;
  std::vector<optimus_control::TrajectorySample> pts{p0, p1};

  optimus_control::RobotPose2D pose{0.0, 0.0, 0.0, 0.0, 0.0};
  auto cmd = tracker.compute(pose, pts, 0.6, 0.02, limits);
  EXPECT_NEAR(cmd.v, 0.6, 1e-9);
  EXPECT_NEAR(cmd.omega, 0.6 * 2.0, 1e-9);

  // target_speed <= 0 stops even if ref.v > 0.
  pts[0].v = 0.8;
  auto cmd_stop = tracker.compute(pose, pts, 0.0, 0.02, limits);
  EXPECT_DOUBLE_EQ(cmd_stop.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd_stop.omega, 0.0);

  // setParams updates parameters cleanly.
  params.lookahead_min = 0.40;
  tracker.setParams(params);
  EXPECT_DOUBLE_EQ(tracker.params().lookahead_min, 0.40);
}

TEST(TrackerCoreTest, PurePursuitEndOfPathZeroDistanceGuard)
{
  optimus_control::PurePursuitTracker tracker;
  optimus_control::ControlLimits limits;

  optimus_control::TrajectorySample pt;
  pt.x = 1.0;
  pt.y = 2.0;
  std::vector<optimus_control::TrajectorySample> pts{pt};

  // Robot directly on the final point -> ld_sq == 0 -> safe zero angular velocity.
  optimus_control::RobotPose2D pose{1.0, 2.0, 0.4, 0.0, 0.0};
  auto cmd = tracker.compute(pose, pts, 0.8, 0.02, limits);
  EXPECT_NEAR(cmd.v, 0.8, 1e-9);
  EXPECT_DOUBLE_EQ(cmd.omega, 0.0);
}

TEST(TrackerCoreTest, PurePursuitClosedLoopStraightAndSCurve)
{
  optimus_control::PurePursuitParams params;
  params.lookahead_min = 0.30;
  params.lookahead_max = 0.90;
  params.lookahead_gain = 0.25;

  optimus_control::ControlLimits limits;
  limits.v_max = 1.5;
  limits.omega_max = 3.5;

  const double v_cruise = 0.8;
  const double dt = 0.01;

  // 1. Straight path convergence from +0.10 m lateral offset.
  std::vector<optimus_control::TrajectorySample> straight_pts;
  for (int i = 0; i <= 400; ++i) {
    optimus_control::TrajectorySample pt;
    pt.x = 0.01 * static_cast<double>(i);
    pt.y = 0.0;
    pt.theta = 0.0;
    pt.v = v_cruise;
    straight_pts.push_back(pt);
  }

  optimus_control::PurePursuitTracker straight_tracker(params);
  optimus_control::RobotPose2D pose{0.0, 0.10, 0.0, 0.0, 0.0};
  for (int step = 0; step < 350; ++step) {
    auto cmd = straight_tracker.compute(pose, straight_pts, v_cruise, dt, limits);
    pose.x += cmd.v * std::cos(pose.theta) * dt;
    pose.y += cmd.v * std::sin(pose.theta) * dt;
    pose.theta = optimus_control::wrapToPi(pose.theta + cmd.omega * dt);
  }
  auto end_straight_err = optimus_control::computeTrackingError(pose, straight_pts);
  EXPECT_LT(std::abs(end_straight_err.lateral_error), 0.01);
  EXPECT_LT(std::abs(end_straight_err.heading_error), 0.02);

  // 2. Optimus Task 2 0.40 m quintic S-curve (L_s = 1.6 m from x=0.5 to x=2.1).
  std::vector<optimus_control::TrajectorySample> scurve_pts;
  const double dy = 0.40;
  const double L_s = 1.6;
  const double x_start = 0.5;
  for (int i = 0; i <= 350; ++i) {
    const double x = 0.01 * static_cast<double>(i);
    double y = 0.0;
    double yp = 0.0;
    if (x >= x_start && x <= x_start + L_s) {
      const double u = (x - x_start) / L_s;
      y = dy * u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      yp = (dy / L_s) * 30.0 * u * u * (1.0 - 2.0 * u + u * u);
    } else if (x > x_start + L_s) {
      y = dy;
    }
    optimus_control::TrajectorySample pt;
    pt.x = x;
    pt.y = y;
    pt.theta = std::atan2(yp, 1.0);
    pt.v = v_cruise;
    scurve_pts.push_back(pt);
  }

  optimus_control::PurePursuitTracker scurve_tracker(params);
  optimus_control::RobotPose2D sc_pose{0.0, 0.0, 0.0, 0.0, 0.0};
  double max_abs_ey = 0.0;
  for (int step = 0; step < 360; ++step) {
    auto cmd = scurve_tracker.compute(sc_pose, scurve_pts, v_cruise, dt, limits);
    sc_pose.x += cmd.v * std::cos(sc_pose.theta) * dt;
    sc_pose.y += cmd.v * std::sin(sc_pose.theta) * dt;
    sc_pose.theta = optimus_control::wrapToPi(sc_pose.theta + cmd.omega * dt);
    auto err = optimus_control::computeTrackingError(sc_pose, scurve_pts);
    max_abs_ey = std::max(max_abs_ey, std::abs(err.lateral_error));
  }
  EXPECT_LT(max_abs_ey, 0.06);
}
