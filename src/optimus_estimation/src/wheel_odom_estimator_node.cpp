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
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "optimus_estimation/covariance_conditioner.hpp"
#include "optimus_estimation/wheel_odometry_integrator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_localization/srv/set_pose.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace optimus_estimation
{

class WheelOdomEstimatorNode : public rclcpp::Node
{
public:
  WheelOdomEstimatorNode()
  : Node("wheel_odom_estimator_node")
  {
    this->declare_parameter("odom_input_topic", "/wheel/odom");
    this->declare_parameter("output_topic", "/odometry/filtered");
    this->declare_parameter("odom_frame", "odom");
    this->declare_parameter("base_frame", "base_footprint");
    this->declare_parameter("publish_tf", true);
    this->declare_parameter("max_dt_s", 1.0);
    this->declare_parameter(
      "pose_var", std::vector<double>{0.01, 0.01, 0.01, 0.01, 0.01, 0.01});
    this->declare_parameter(
      "twist_var", std::vector<double>{0.001, 0.0001, 0.001, 0.001, 0.001, 0.005});

    const std::string odom_in = this->get_parameter("odom_input_topic").as_string();
    const std::string odom_out = this->get_parameter("output_topic").as_string();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();
    const double max_dt_s = this->get_parameter("max_dt_s").as_double();
    integrator_ = WheelOdometryIntegrator(max_dt_s);

    loadArrayParam<6>("pose_var", pose_var_);
    loadArrayParam<6>("twist_var", twist_var_);

    auto reliable_qos = rclcpp::QoS(10).reliable();
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_out, reliable_qos);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_in, reliable_qos,
      std::bind(&WheelOdomEstimatorNode::odomCallback, this, std::placeholders::_1));

    set_pose_srv_ = this->create_service<robot_localization::srv::SetPose>(
      "/set_pose",
      std::bind(
        &WheelOdomEstimatorNode::setPoseCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      this->get_logger(),
      "wheel_odom_estimator_node ready (benchmarking backend: %s -> %s, tf=%s)",
      odom_in.c_str(), odom_out.c_str(), publish_tf_ ? "true" : "false");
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

  void setPoseCallback(
    const std::shared_ptr<robot_localization::srv::SetPose::Request> req,
    std::shared_ptr<robot_localization::srv::SetPose::Response> res)
  {
    const auto & p = req->pose.pose.pose;
    const double yaw = std::atan2(
      2.0 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
      1.0 - 2.0 * (p.orientation.y * p.orientation.y + p.orientation.z * p.orientation.z));
    integrator_.resetPose(p.position.x, p.position.y, yaw);
    has_prev_stamp_ = false;
    RCLCPP_INFO(
      this->get_logger(),
      "/set_pose reset wheel_only estimate to (%.3f, %.3f, %.3f rad)",
      p.position.x, p.position.y, yaw);
    (void)res;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0) {
      return;
    }

    if (has_prev_stamp_) {
      const double dt = (stamp - prev_stamp_).seconds();
      if (dt <= 0.0) {
        // Sim/bag time jumped backward: reset timestamp without corrupting integrated pose.
        prev_stamp_ = stamp;
        return;
      }
      integrator_.update(msg->twist.twist.linear.x, msg->twist.twist.angular.z, dt);
    }
    prev_stamp_ = stamp;
    has_prev_stamp_ = true;

    const WheelOdomState & s = integrator_.state();
    const double half_yaw = 0.5 * s.yaw;
    const double qz = std::sin(half_yaw);
    const double qw = std::cos(half_yaw);

    nav_msgs::msg::Odometry out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = base_frame_;
    out.pose.pose.position.x = s.x;
    out.pose.pose.position.y = s.y;
    out.pose.pose.position.z = 0.0;
    out.pose.pose.orientation.x = 0.0;
    out.pose.pose.orientation.y = 0.0;
    out.pose.pose.orientation.z = qz;
    out.pose.pose.orientation.w = qw;

    out.twist.twist.linear.x = s.vx;
    out.twist.twist.linear.y = 0.0;
    out.twist.twist.linear.z = 0.0;
    out.twist.twist.angular.x = 0.0;
    out.twist.twist.angular.y = 0.0;
    out.twist.twist.angular.z = s.vyaw;

    conditionCovariance6x6(out.pose.covariance, pose_var_, false, 1.0e-6);
    conditionCovariance6x6(out.twist.covariance, twist_var_, false, 1.0e-6);
    odom_pub_->publish(out);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = msg->header.stamp;
      tf_msg.header.frame_id = odom_frame_;
      tf_msg.child_frame_id = base_frame_;
      tf_msg.transform.translation.x = s.x;
      tf_msg.transform.translation.y = s.y;
      tf_msg.transform.translation.z = 0.0;
      tf_msg.transform.rotation.x = 0.0;
      tf_msg.transform.rotation.y = 0.0;
      tf_msg.transform.rotation.z = qz;
      tf_msg.transform.rotation.w = qw;
      tf_broadcaster_->sendTransform(tf_msg);
    }
  }

  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_footprint"};
  bool publish_tf_{true};
  std::array<double, 6> pose_var_{0.01, 0.01, 0.01, 0.01, 0.01, 0.01};
  std::array<double, 6> twist_var_{0.001, 0.0001, 0.001, 0.001, 0.001, 0.005};

  WheelOdometryIntegrator integrator_{};
  bool has_prev_stamp_{false};
  rclcpp::Time prev_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<robot_localization::srv::SetPose>::SharedPtr set_pose_srv_;
};

}  // namespace optimus_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_estimation::WheelOdomEstimatorNode>());
  rclcpp::shutdown();
  return 0;
}
