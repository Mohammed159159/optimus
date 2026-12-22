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
#include <cstddef>

#include "optimus_estimation/imu_frame.hpp"
#include "optimus_estimation/wheel_joint_kinematics.hpp"

namespace oe = optimus_estimation;

TEST(WheelJointKinematics, ForwardAndCounterClockwise)
{
  const auto forward = oe::wheelRatesToTwist({10.0, 10.0}, 0.035, 0.215);
  EXPECT_NEAR(forward.vx, 0.35, 1e-9);
  EXPECT_NEAR(forward.vyaw, 0.0, 1e-9);

  const auto left_turn = oe::wheelRatesToTwist({-10.0, 10.0}, 0.035, 0.215);
  EXPECT_NEAR(left_turn.vx, 0.0, 1e-9);
  EXPECT_NEAR(left_turn.vyaw, 0.7 / 0.215, 1e-9);
}

TEST(WheelRateEstimator, DifferentiatesAndRejectsBadIntervals)
{
  oe::WheelRateEstimator estimator(0.5, 100.0);
  oe::WheelRates rates;
  EXPECT_FALSE(estimator.update(1.0, 2.0, 10.0, rates));  // first sample
  ASSERT_TRUE(estimator.update(1.2, 2.4, 10.02, rates));
  EXPECT_NEAR(rates.left, 10.0, 1e-6);
  EXPECT_NEAR(rates.right, 20.0, 1e-6);
  EXPECT_FALSE(estimator.update(1.2, 2.4, 10.02, rates));  // repeated stamp
  EXPECT_FALSE(estimator.update(1.3, 2.5, 12.0, rates));  // gap
  EXPECT_FALSE(estimator.update(100.0, 0.0, 12.02, rates));  // encoder jump
  EXPECT_TRUE(estimator.update(100.1, 0.1, 12.04, rates));  // recovers
}

TEST(ImuFrame, OpticalYawRateMapsToBaseZ)
{
  // base <- optical for a level camera: x_opt = -y, y_opt = -z, z_opt = +x.
  const auto rot = oe::quaternionToMatrix(-0.5, 0.5, -0.5, 0.5);
  // Turning left is a negative rate about the optical y (down) axis.
  const auto rate = oe::rotateVector(rot, {0.0, -1.5, 0.0});
  EXPECT_NEAR(rate[0], 0.0, 1e-9);
  EXPECT_NEAR(rate[1], 0.0, 1e-9);
  EXPECT_NEAR(rate[2], 1.5, 1e-9);
  // Gravity reaction points up, i.e. along -y optical.
  EXPECT_NEAR(oe::rotateVector(rot, {0.0, -9.81, 0.0})[2], 9.81, 1e-9);

  const auto cov = oe::rotateCovariance(rot, {1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0});
  EXPECT_NEAR(cov[0], 3.0, 1e-9);
  EXPECT_NEAR(cov[4], 1.0, 1e-9);
  EXPECT_NEAR(cov[8], 2.0, 1e-9);
}

TEST(GyroBiasEstimator, AveragesOnlyWhileStill)
{
  oe::GyroBiasEstimator estimator(4, 0.05, 0.1);
  EXPECT_FALSE(estimator.update({0.01, 0.0, 0.0}));
  EXPECT_FALSE(estimator.update({0.01, 0.0, 0.08}));  // moved: window restarts
  EXPECT_EQ(estimator.restarts(), 1u);
  EXPECT_FALSE(estimator.update({0.01, 0.0, 0.02}));  // moved back: restarts again
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_FALSE(estimator.update({0.01, -0.02, 0.02}));
  }
  EXPECT_TRUE(estimator.update({0.01, -0.02, 0.02}));
  EXPECT_NEAR(estimator.bias()[0], 0.01, 1e-9);
  EXPECT_NEAR(estimator.bias()[2], 0.02, 1e-9);
}

TEST(GyroBiasEstimator, RejectsSteadyTurn)
{
  oe::GyroBiasEstimator estimator(4, 0.05, 0.1);
  for (std::size_t i = 0; i < 20; ++i) {
    EXPECT_FALSE(estimator.update({0.0, -0.8, 0.0}));
  }
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_FALSE(estimator.update({0.0, -0.02, 0.0}));
  }
  EXPECT_TRUE(estimator.update({0.0, -0.02, 0.0}));
  EXPECT_NEAR(estimator.bias()[1], -0.02, 1e-9);
}
