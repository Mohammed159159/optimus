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

#include <array>
#include <cmath>
#include <limits>

#include "optimus_estimation/covariance_conditioner.hpp"
#include "optimus_estimation/wheel_odometry_integrator.hpp"

TEST(CovarianceConditionerTest, FillsZeroGazeboOdomCovariance)
{
  optimus_estimation::CovarianceConditionerConfig cfg;
  std::array<double, 36> cov{};
  cov.fill(0.0);

  const bool modified = optimus_estimation::conditionCovariance6x6(
    cov, cfg.odom_twist_var, true, cfg.min_variance);

  EXPECT_TRUE(modified);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(cov[i * 7], cfg.odom_twist_var[i]);
  }
  EXPECT_DOUBLE_EQ(cov[1], 0.0);
}

TEST(CovarianceConditionerTest, PreservesPositiveHardwareCovarianceWhenFillZerosOnly)
{
  optimus_estimation::CovarianceConditionerConfig cfg;
  std::array<double, 36> cov{};
  cov.fill(0.0);
  const std::array<double, 6> hw_var{0.02, 0.03, 0.04, 0.05, 0.06, 0.07};
  for (std::size_t i = 0; i < 6; ++i) {
    cov[i * 7] = hw_var[i];
  }

  const bool modified_keep = optimus_estimation::conditionCovariance6x6(
    cov, cfg.odom_pose_var, true, cfg.min_variance);
  EXPECT_FALSE(modified_keep);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(cov[i * 7], hw_var[i]);
  }

  const bool modified_overwrite = optimus_estimation::conditionCovariance6x6(
    cov, cfg.odom_pose_var, false, cfg.min_variance);
  EXPECT_TRUE(modified_overwrite);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(cov[i * 7], cfg.odom_pose_var[i]);
  }
}

TEST(CovarianceConditionerTest, PreservesRep145ImuUnknownSentinel)
{
  optimus_estimation::CovarianceConditionerConfig cfg;
  std::array<double, 9> ori_cov{};
  ori_cov.fill(0.0);
  ori_cov[0] = -1.0;

  const bool modified = optimus_estimation::conditionCovariance3x3(
    ori_cov, cfg.imu_orientation_var, true, cfg.min_variance, true);
  EXPECT_FALSE(modified);
  EXPECT_DOUBLE_EQ(ori_cov[0], -1.0);
  EXPECT_DOUBLE_EQ(ori_cov[4], 0.0);
}

TEST(CovarianceConditionerTest, SanitizesNonFiniteAndEnforcesFloor)
{
  const double nan_val = std::numeric_limits<double>::quiet_NaN();
  const double inf_val = std::numeric_limits<double>::infinity();
  std::array<double, 9> gyro_cov{
    nan_val, inf_val, 0.0,
    0.0, 1.0e-12, 0.0,
    0.0, 0.0, -0.5};
  const std::array<double, 3> defaults{4.0e-6, 4.0e-6, 4.0e-6};

  const bool modified = optimus_estimation::conditionCovariance3x3(
    gyro_cov, defaults, true, 1.0e-6, false);

  EXPECT_TRUE(modified);
  EXPECT_DOUBLE_EQ(gyro_cov[0], 4.0e-6);
  EXPECT_DOUBLE_EQ(gyro_cov[1], 0.0);
  EXPECT_DOUBLE_EQ(gyro_cov[4], 1.0e-6);
  EXPECT_DOUBLE_EQ(gyro_cov[8], 4.0e-6);
}

TEST(WheelOdometryIntegratorTest, IntegratesStraightAndCircularArc)
{
  optimus_estimation::WheelOdometryIntegrator straight;
  for (int i = 0; i < 500; ++i) {
    EXPECT_TRUE(straight.update(1.0, 0.0, 0.02));
  }
  EXPECT_NEAR(straight.state().x, 10.0, 1e-9);
  EXPECT_NEAR(straight.state().y, 0.0, 1e-9);
  EXPECT_NEAR(straight.state().yaw, 0.0, 1e-9);

  // Full 360-degree circle of radius R = 2.0 m over T = 4 * pi s at v = 1.0, w = 0.5.
  optimus_estimation::WheelOdometryIntegrator circle;
  const int steps = 1000;
  const double total_t = 4.0 * M_PI;
  const double dt = total_t / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    EXPECT_TRUE(circle.update(1.0, 0.5, dt));
  }
  EXPECT_NEAR(circle.state().x, 0.0, 1e-4);
  EXPECT_NEAR(circle.state().y, 0.0, 1e-4);
  EXPECT_NEAR(circle.state().yaw, 0.0, 1e-6);
}

TEST(WheelOdometryIntegratorTest, GuardsInvalidDtAndResetsCleanly)
{
  optimus_estimation::WheelOdometryIntegrator integrator(0.5);
  EXPECT_TRUE(integrator.update(1.0, 0.2, 0.1));
  const auto before = integrator.state();

  EXPECT_FALSE(integrator.update(1.0, 0.2, 0.0));
  EXPECT_FALSE(integrator.update(1.0, 0.2, -0.05));
  EXPECT_FALSE(integrator.update(1.0, 0.2, 0.75));
  EXPECT_FALSE(integrator.update(1.0, 0.2, std::numeric_limits<double>::quiet_NaN()));

  EXPECT_DOUBLE_EQ(integrator.state().x, before.x);
  EXPECT_DOUBLE_EQ(integrator.state().y, before.y);
  EXPECT_DOUBLE_EQ(integrator.state().yaw, before.yaw);

  integrator.resetPose(0.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(integrator.state().x, 0.0);
  EXPECT_DOUBLE_EQ(integrator.state().y, 0.0);
  EXPECT_DOUBLE_EQ(integrator.state().yaw, 0.0);
  EXPECT_DOUBLE_EQ(integrator.state().vx, 0.0);
  EXPECT_DOUBLE_EQ(integrator.state().vyaw, 0.0);
}
