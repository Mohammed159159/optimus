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
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "optimus_estimation/wheel_joint_kinematics.hpp"
#include "optimus_estimation/wheel_odometry_integrator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace optimus_estimation
{

/// Hardware only: converts the MCU's wheel JointState into /wheel/odom, which
/// Gazebo and MuJoCo publish directly in simulation.
class JointStateOdomNode : public rclcpp::Node
{
public:
  JointStateOdomNode()
  : Node("joint_state_odom_node"),
    left_joint_(declare_parameter("left_joint", "left_wheel_joint")),
    right_joint_(declare_parameter("right_joint", "right_wheel_joint")),
    wheel_radius_(declare_parameter("wheel_radius", 0.0418)),
    wheel_separation_(declare_parameter("wheel_separation", 0.273)),
    max_stamp_offset_s_(declare_parameter("max_stamp_offset_s", 0.5)),
    source_(declare_parameter("source", "auto")),
    rate_estimator_(kMaxDt, declare_parameter("max_wheel_rate", 100.0)),
    integrator_(kMaxDt)
  {
    if (wheel_radius_ <= 0.0 || wheel_separation_ <= 0.0) {
      throw std::invalid_argument("wheel_radius and wheel_separation must be positive");
    }
    if (source_ != "auto" && source_ != "velocity" && source_ != "position") {
      throw std::invalid_argument("source must be auto, velocity or position");
    }
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/wheel/odom", rclcpp::QoS(10).reliable());
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&JointStateOdomNode::jointCallback, this, std::placeholders::_1));

    // The EKF takes yaw from the gyro alone. Withholding odometry until the
    // calibrated IMU is live keeps it silent, so the planner cannot arm too early.
    if (declare_parameter("wait_for_imu", true)) {
      imu_ready_ = false;
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::ConstSharedPtr) {imu_ready_ = true;});
    }
  }

private:
  static constexpr double kMaxDt = 0.5;

  void jointCallback(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    if (!imu_ready_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Holding /wheel/odom until /imu/data arrives");
      return;
    }
    imu_sub_.reset();
    const auto left_it = std::find(msg->name.begin(), msg->name.end(), left_joint_);
    const auto right_it = std::find(msg->name.begin(), msg->name.end(), right_joint_);
    if (left_it == msg->name.end() || right_it == msg->name.end()) {
      std::string names;
      for (const auto & name : msg->name) {
        names += " '" + name + "'";
      }
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "JointState must name '%s' and '%s'; received:%s",
        left_joint_.c_str(), right_joint_.c_str(), names.empty() ? " none" : names.c_str());
      return;
    }
    const auto left = static_cast<std::size_t>(left_it - msg->name.begin());
    const auto right = static_cast<std::size_t>(right_it - msg->name.begin());
    const std::size_t needed = std::max(left, right) + 1;

    const rclcpp::Time stamp = resolveStamp(msg->header.stamp);
    WheelRates rates;
    if (source_ != "position" && msg->velocity.size() >= needed) {
      rates.left = msg->velocity[left];
      rates.right = msg->velocity[right];
      if (!std::isfinite(rates.left) || !std::isfinite(rates.right)) {
        return;
      }
    } else if (source_ != "velocity" && msg->position.size() >= needed) {
      if (!rate_estimator_.update(
          msg->position[left], msg->position[right], stamp.seconds(), rates))
      {
        return;
      }
    } else {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "JointState has no usable wheel data (source=%s, %zu positions, %zu velocities)",
        source_.c_str(), msg->position.size(), msg->velocity.size());
      return;
    }

    const BodyTwist twist = wheelRatesToTwist(rates, wheel_radius_, wheel_separation_);
    if (has_stamp_) {
      integrator_.update(twist.vx, twist.vyaw, (stamp - last_stamp_).seconds());
    }
    last_stamp_ = stamp;
    has_stamp_ = true;

    // Covariances stay zero; sensor_covariance_node fills them.
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = integrator_.state().x;
    odom.pose.pose.position.y = integrator_.state().y;
    odom.pose.pose.orientation.z = std::sin(0.5 * integrator_.state().yaw);
    odom.pose.pose.orientation.w = std::cos(0.5 * integrator_.state().yaw);
    odom.twist.twist.linear.x = twist.vx;
    odom.twist.twist.angular.z = twist.vyaw;
    odom_pub_->publish(odom);
  }

  /// Use arrival time when the MCU clock is not synchronized with the Jetson.
  rclcpp::Time resolveStamp(const builtin_interfaces::msg::Time & msg_stamp)
  {
    const rclcpp::Time now = this->now();
    const rclcpp::Time stamp(msg_stamp, now.get_clock_type());
    const double offset = (now - stamp).seconds();
    if (std::abs(offset) <= max_stamp_offset_s_) {
      return stamp;
    }
    RCLCPP_WARN_ONCE(
      get_logger(),
      "JointState stamp is %.3f s off; using arrival time. Sync the MCU clock "
      "with rmw_uros_sync_session().", offset);
    return now;
  }

  std::string left_joint_;
  std::string right_joint_;
  double wheel_radius_;
  double wheel_separation_;
  double max_stamp_offset_s_;
  std::string source_;
  WheelRateEstimator rate_estimator_;
  WheelOdometryIntegrator integrator_;
  bool imu_ready_{true};
  bool has_stamp_{false};
  rclcpp::Time last_stamp_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace optimus_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_estimation::JointStateOdomNode>());
  rclcpp::shutdown();
  return 0;
}
