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

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "optimus_estimation/imu_frame.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace optimus_estimation
{

/// Hardware only: rotates the camera IMU from its optical axes (z forward) into
/// base_footprint and removes the gyro bias measured while standing still.
/// ekf.yaml fuses the sensor's z rate alone, which must therefore be the yaw rate.
class ImuFrameNode : public rclcpp::Node
{
public:
  ImuFrameNode()
  : Node("imu_frame_node"),
    target_frame_(declare_parameter("target_frame", "base_footprint")),
    calibrated_(!declare_parameter("calibrate_gyro_bias", true)),
    bias_estimator_(
      static_cast<std::size_t>(
        std::max<std::int64_t>(declare_parameter("bias_samples", 400), 1)),
      declare_parameter("bias_still_range", 0.05),
      declare_parameter("max_bias", 0.10)),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/camera/imu", rclcpp::SensorDataQoS(),
      std::bind(&ImuFrameNode::imuCallback, this, std::placeholders::_1));
    if (!calibrated_) {
      RCLCPP_INFO(get_logger(), "Keep the robot still: measuring gyro bias...");
    }
  }

private:
  void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    const Vector3 gyro{
      msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
    if (!calibrated_) {
      if (!bias_estimator_.update(gyro)) {
        if (bias_estimator_.restarts() > 0) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Robot is moving; gyro bias calibration restarted. /imu/data is held back.");
        }
        return;
      }
      calibrated_ = true;
      const auto & bias = bias_estimator_.bias();
      RCLCPP_INFO(
        get_logger(), "Gyro bias [%.5f, %.5f, %.5f] rad/s", bias[0], bias[1], bias[2]);
    }
    if (!has_rotation_ && !lookupRotation(msg->header.frame_id)) {
      return;
    }

    const auto & bias = bias_estimator_.bias();
    const Vector3 rate = rotateVector(
      rotation_, {gyro[0] - bias[0], gyro[1] - bias[1], gyro[2] - bias[2]});
    const Vector3 accel = rotateVector(
      rotation_,
      {msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z});

    sensor_msgs::msg::Imu out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = target_frame_;
    out.orientation_covariance[0] = -1.0;  // REP-145: no orientation estimate
    out.angular_velocity.x = rate[0];
    out.angular_velocity.y = rate[1];
    out.angular_velocity.z = rate[2];
    out.angular_velocity_covariance = rotateCovariance(
      rotation_, msg->angular_velocity_covariance);
    out.linear_acceleration.x = accel[0];
    out.linear_acceleration.y = accel[1];
    out.linear_acceleration.z = accel[2];
    out.linear_acceleration_covariance = rotateCovariance(
      rotation_, msg->linear_acceleration_covariance);
    imu_pub_->publish(out);
  }

  /// The camera mount is rigid, so one lookup is enough.
  bool lookupRotation(const std::string & source_frame)
  {
    std::string error;
    if (!tf_buffer_.canTransform(target_frame_, source_frame, tf2::TimePointZero, &error)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for TF %s <- %s: %s",
        target_frame_.c_str(), source_frame.c_str(), error.c_str());
      return false;
    }
    const auto q = tf_buffer_.lookupTransform(
      target_frame_, source_frame, tf2::TimePointZero).transform.rotation;
    rotation_ = quaternionToMatrix(q.x, q.y, q.z, q.w);
    has_rotation_ = true;
    return true;
  }

  std::string target_frame_;
  bool calibrated_;
  GyroBiasEstimator bias_estimator_;
  bool has_rotation_{false};
  Matrix3 rotation_{};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace optimus_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_estimation::ImuFrameNode>());
  rclcpp::shutdown();
  return 0;
}
