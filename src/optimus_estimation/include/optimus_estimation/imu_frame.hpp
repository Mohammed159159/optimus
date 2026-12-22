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

#ifndef OPTIMUS_ESTIMATION__IMU_FRAME_HPP_
#define OPTIMUS_ESTIMATION__IMU_FRAME_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace optimus_estimation
{

using Vector3 = std::array<double, 3>;
using Matrix3 = std::array<double, 9>;  // row-major

/// Rotation matrix of a unit quaternion.
inline Matrix3 quaternionToMatrix(double x, double y, double z, double w)
{
  return {
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)};
}

/// Rotate a vector: R * v.
inline Vector3 rotateVector(const Matrix3 & rot, const Vector3 & v)
{
  Vector3 out{};
  for (std::size_t r = 0; r < 3; ++r) {
    out[r] = rot[3 * r] * v[0] + rot[3 * r + 1] * v[1] + rot[3 * r + 2] * v[2];
  }
  return out;
}

/// Rotate a covariance: R * C * R^T.
inline Matrix3 rotateCovariance(const Matrix3 & rot, const Matrix3 & cov)
{
  Matrix3 out{};
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) {
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          out[3 * r + c] += rot[3 * r + i] * cov[3 * i + j] * rot[3 * c + j];
        }
      }
    }
  }
  return out;
}

/// Averages the gyro over a window in which the robot stands still. The window
/// restarts whenever any axis varies by more than still_range [rad/s] or reads more
/// than max_bias [rad/s]; the latter catches a steady turn, which varies little.
class GyroBiasEstimator
{
public:
  GyroBiasEstimator(std::size_t samples, double still_range, double max_bias)
  : samples_(std::max<std::size_t>(samples, 1)), still_range_(still_range), max_bias_(max_bias)
  {
  }

  /// Add a sample; returns true once the bias is known.
  bool update(const Vector3 & gyro)
  {
    if (ready_) {
      return true;
    }
    if (!std::isfinite(gyro[0]) || !std::isfinite(gyro[1]) || !std::isfinite(gyro[2])) {
      return false;
    }
    if (std::any_of(
        gyro.begin(), gyro.end(), [this](double rate) {return std::abs(rate) > max_bias_;}))
    {
      ++restarts_;
      count_ = 0;
      return false;
    }
    if (count_ == 0) {
      start(gyro);
    }
    for (std::size_t i = 0; i < 3; ++i) {
      min_[i] = std::min(min_[i], gyro[i]);
      max_[i] = std::max(max_[i], gyro[i]);
      if (max_[i] - min_[i] > still_range_) {
        ++restarts_;
        start(gyro);
        break;
      }
    }
    for (std::size_t i = 0; i < 3; ++i) {
      sum_[i] += gyro[i];
    }
    if (++count_ < samples_) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      bias_[i] = sum_[i] / static_cast<double>(count_);
    }
    ready_ = true;
    return true;
  }

  const Vector3 & bias() const {return bias_;}
  std::size_t restarts() const {return restarts_;}

private:
  void start(const Vector3 & gyro)
  {
    count_ = 0;
    sum_ = {};
    min_ = gyro;
    max_ = gyro;
  }

  std::size_t samples_;
  double still_range_;
  double max_bias_;
  std::size_t count_{0};
  std::size_t restarts_{0};
  bool ready_{false};
  Vector3 sum_{};
  Vector3 min_{};
  Vector3 max_{};
  Vector3 bias_{};
};

}  // namespace optimus_estimation

#endif  // OPTIMUS_ESTIMATION__IMU_FRAME_HPP_
