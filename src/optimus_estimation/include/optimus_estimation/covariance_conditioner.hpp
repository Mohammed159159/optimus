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

#ifndef OPTIMUS_ESTIMATION__COVARIANCE_CONDITIONER_HPP_
#define OPTIMUS_ESTIMATION__COVARIANCE_CONDITIONER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace optimus_estimation
{

/// Default sensor covariance configuration for conditioning /wheel/odom and /imu/data
/// before robot_localization ekf_node fusion (docs/design/v2/simulation_and_workspace.md §5).
struct CovarianceConditionerConfig
{
  std::array<double, 6> odom_pose_var{0.01, 0.01, 0.01, 0.01, 0.01, 0.01};
  std::array<double, 6> odom_twist_var{0.001, 0.0001, 0.001, 0.001, 0.001, 0.005};
  std::array<double, 3> imu_orientation_var{0.001, 0.001, 0.001};
  // Gazebo Fortress IMU plugin injects stddev = 0.002 rad/s (var = 4e-6) on angular velocity
  // and stddev = 0.020 m/s^2 (var = 4e-4) on linear acceleration.
  std::array<double, 3> imu_angular_velocity_var{4.0e-6, 4.0e-6, 4.0e-6};
  std::array<double, 3> imu_linear_acceleration_var{4.0e-4, 4.0e-4, 4.0e-4};
  bool fill_zeros_only{true};
  bool preserve_imu_unknown_sentinel{true};
  double min_variance{1.0e-6};
};

namespace detail
{

template<std::size_t N>
bool conditionSquareCovariance(
  std::array<double, N * N> & cov,
  const std::array<double, N> & defaults,
  bool fill_zeros_only,
  double min_variance)
{
  const double floor_var = (std::isfinite(min_variance) && min_variance > 0.0) ?
    min_variance : 1.0e-6;
  bool modified = false;

  if (!fill_zeros_only) {
    cov.fill(0.0);
    for (std::size_t i = 0; i < N; ++i) {
      const double def = std::isfinite(defaults[i]) ? defaults[i] : floor_var;
      cov[i * (N + 1)] = std::max(def, floor_var);
    }
    return true;
  }

  for (std::size_t r = 0; r < N; ++r) {
    for (std::size_t c = 0; c < N; ++c) {
      const std::size_t idx = r * N + c;
      if (r == c) {
        if (!std::isfinite(cov[idx]) || cov[idx] <= 0.0) {
          const double def = std::isfinite(defaults[r]) ? defaults[r] : floor_var;
          cov[idx] = std::max(def, floor_var);
          modified = true;
        } else if (cov[idx] < floor_var) {
          cov[idx] = floor_var;
          modified = true;
        }
      } else if (!std::isfinite(cov[idx])) {
        cov[idx] = 0.0;
        modified = true;
      }
    }
  }
  return modified;
}

}  // namespace detail

/// Condition a 6x6 row-major ROS covariance matrix (pose or twist).
/// Returns true if any entry was replaced or clamped.
inline bool conditionCovariance6x6(
  std::array<double, 36> & cov,
  const std::array<double, 6> & defaults,
  bool fill_zeros_only = true,
  double min_variance = 1.0e-6)
{
  return detail::conditionSquareCovariance<6>(cov, defaults, fill_zeros_only, min_variance);
}

/// Condition a 3x3 row-major ROS covariance matrix (IMU orientation, gyro, or accel).
/// When preserve_unknown_sentinel is true, REP-145 cov[0] == -1.0 is preserved unchanged.
/// Returns true if any entry was replaced or clamped.
inline bool conditionCovariance3x3(
  std::array<double, 9> & cov,
  const std::array<double, 3> & defaults,
  bool fill_zeros_only = true,
  double min_variance = 1.0e-6,
  bool preserve_unknown_sentinel = true)
{
  if (preserve_unknown_sentinel && cov[0] == -1.0) {
    return false;
  }
  return detail::conditionSquareCovariance<3>(cov, defaults, fill_zeros_only, min_variance);
}

}  // namespace optimus_estimation

#endif  // OPTIMUS_ESTIMATION__COVARIANCE_CONDITIONER_HPP_
