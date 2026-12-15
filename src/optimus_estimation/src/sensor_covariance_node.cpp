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

#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "optimus_estimation/covariance_conditioner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace optimus_estimation
{

class SensorCovarianceNode : public rclcpp::Node
{
public:
  SensorCovarianceNode()
  : Node("sensor_covariance_node")
  {
    this->declare_parameter("odom_input_topic", "/wheel/odom");
    this->declare_parameter("odom_output_topic", "/estimation/wheel/odom");
    this->declare_parameter("imu_input_topic", "/imu/data");
    this->declare_parameter("imu_output_topic", "/estimation/imu/data");

    this->declare_parameter("fill_zeros_only", config_.fill_zeros_only);
    this->declare_parameter(
      "preserve_imu_unknown_sentinel", config_.preserve_imu_unknown_sentinel);
    this->declare_parameter("min_variance", config_.min_variance);

    this->declare_parameter(
      "odom_pose_var",
      std::vector<double>(config_.odom_pose_var.begin(), config_.odom_pose_var.end()));
    this->declare_parameter(
      "odom_twist_var",
      std::vector<double>(config_.odom_twist_var.begin(), config_.odom_twist_var.end()));
    this->declare_parameter(
      "imu_orientation_var",
      std::vector<double>(config_.imu_orientation_var.begin(), config_.imu_orientation_var.end()));
    this->declare_parameter(
      "imu_angular_velocity_var",
      std::vector<double>(
        config_.imu_angular_velocity_var.begin(), config_.imu_angular_velocity_var.end()));
    this->declare_parameter(
      "imu_linear_acceleration_var",
      std::vector<double>(
        config_.imu_linear_acceleration_var.begin(), config_.imu_linear_acceleration_var.end()));

    const std::string odom_in = this->get_parameter("odom_input_topic").as_string();
    const std::string odom_out = this->get_parameter("odom_output_topic").as_string();
    const std::string imu_in = this->get_parameter("imu_input_topic").as_string();
    const std::string imu_out = this->get_parameter("imu_output_topic").as_string();

    config_.fill_zeros_only = this->get_parameter("fill_zeros_only").as_bool();
    config_.preserve_imu_unknown_sentinel =
      this->get_parameter("preserve_imu_unknown_sentinel").as_bool();
    config_.min_variance = this->get_parameter("min_variance").as_double();

    loadArrayParam<6>("odom_pose_var", config_.odom_pose_var);
    loadArrayParam<6>("odom_twist_var", config_.odom_twist_var);
    loadArrayParam<3>("imu_orientation_var", config_.imu_orientation_var);
    loadArrayParam<3>("imu_angular_velocity_var", config_.imu_angular_velocity_var);
    loadArrayParam<3>("imu_linear_acceleration_var", config_.imu_linear_acceleration_var);

    auto reliable_qos = rclcpp::QoS(10).reliable();
    auto sensor_qos = rclcpp::SensorDataQoS();

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_out, reliable_qos);
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_out, reliable_qos);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_in, reliable_qos,
      std::bind(&SensorCovarianceNode::odomCallback, this, std::placeholders::_1));

    // SensorDataQoS connects cleanly to both RELIABLE Gazebo bridges and BEST_EFFORT IMU drivers.
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_in, sensor_qos,
      std::bind(&SensorCovarianceNode::imuCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "sensor_covariance_node ready: (%s -> %s, %s -> %s, fill_zeros_only=%s)",
      odom_in.c_str(), odom_out.c_str(), imu_in.c_str(), imu_out.c_str(),
      config_.fill_zeros_only ? "true" : "false");
  }

private:
  template<std::size_t N>
  void loadArrayParam(const std::string & name, std::array<double, N> & target)
  {
    const auto values = this->get_parameter(name).as_double_array();
    if (values.size() != N) {
      RCLCPP_WARN(
        this->get_logger(),
        "Parameter '%s' expected %zu values, got %zu; keeping defaults.",
        name.c_str(), N, values.size());
      return;
    }
    for (std::size_t i = 0; i < N; ++i) {
      target[i] = values[i];
    }
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    nav_msgs::msg::Odometry out = *msg;
    const bool pose_mod = conditionCovariance6x6(
      out.pose.covariance, config_.odom_pose_var,
      config_.fill_zeros_only, config_.min_variance);
    const bool twist_mod = conditionCovariance6x6(
      out.twist.covariance, config_.odom_twist_var,
      config_.fill_zeros_only, config_.min_variance);

    if (!logged_odom_ && (pose_mod || twist_mod)) {
      logged_odom_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Conditioned /wheel/odom zero/invalid covariance (pose=%s, twist=%s).",
        pose_mod ? "filled" : "kept", twist_mod ? "filled" : "kept");
    }
    odom_pub_->publish(out);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    sensor_msgs::msg::Imu out = *msg;
    const bool ori_mod = conditionCovariance3x3(
      out.orientation_covariance, config_.imu_orientation_var,
      config_.fill_zeros_only, config_.min_variance,
      config_.preserve_imu_unknown_sentinel);
    const bool gyro_mod = conditionCovariance3x3(
      out.angular_velocity_covariance, config_.imu_angular_velocity_var,
      config_.fill_zeros_only, config_.min_variance, false);
    const bool accel_mod = conditionCovariance3x3(
      out.linear_acceleration_covariance, config_.imu_linear_acceleration_var,
      config_.fill_zeros_only, config_.min_variance, false);

    if (!logged_imu_ && (ori_mod || gyro_mod || accel_mod)) {
      logged_imu_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Conditioned /imu/data zero/invalid covariance (ori=%s, gyro=%s, accel=%s).",
        ori_mod ? "filled" : "kept",
        gyro_mod ? "filled" : "kept",
        accel_mod ? "filled" : "kept");
    }
    imu_pub_->publish(out);
  }

  CovarianceConditionerConfig config_{};
  bool logged_odom_{false};
  bool logged_imu_{false};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace optimus_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_estimation::SensorCovarianceNode>());
  rclcpp::shutdown();
  return 0;
}
