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

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "optimus_control/tracker_base.hpp"
#include "optimus_control/velocity_smoother.hpp"
#include "optimus_interfaces/msg/local_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"

namespace optimus_control
{

class MotionControllerNode : public rclcpp::Node
{
public:
  MotionControllerNode()
  : Node("motion_controller_node")
  {
    this->declare_parameter("controller_type", "pure_pursuit");
    this->declare_parameter("control_rate_hz", 50.0);
    this->declare_parameter("watchdog_timeout_s", 0.25);
    this->declare_parameter("robot_width", 0.240);
    this->declare_parameter("safety_margin", 0.020);
    this->declare_parameter("v_max", 1.5);
    this->declare_parameter("omega_max", 3.0);
    this->declare_parameter("a_max", 2.0);
    this->declare_parameter("alpha_max", 6.0);

    controller_type_ = this->get_parameter("controller_type").as_string();
    control_rate_hz_ = this->get_parameter("control_rate_hz").as_double();
    watchdog_timeout_s_ = this->get_parameter("watchdog_timeout_s").as_double();
    limits_.robot_width = this->get_parameter("robot_width").as_double();
    limits_.safety_margin = this->get_parameter("safety_margin").as_double();
    limits_.v_max = this->get_parameter("v_max").as_double();
    limits_.omega_max = this->get_parameter("omega_max").as_double();
    limits_.a_max = this->get_parameter("a_max").as_double();
    limits_.alpha_max = this->get_parameter("alpha_max").as_double();

    // TODO(control): Instantiate TrackerBase subclass from controller_type_
    // ('pid' | 'stanley' | 'pure_pursuit' | 'mpc') and warn if control_rate_hz_
    // is too slow for PID/Pure Pursuit or too fast for nonlinear MPC.

    auto reliable_qos = rclcpp::QoS(10).reliable();
    auto traj_qos = rclcpp::QoS(5).reliable();

    // Publish strictly to /cmd_vel_nav (twist_mux is sole /cmd_vel publisher).
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", reliable_qos);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", reliable_qos,
      std::bind(&MotionControllerNode::odomCallback, this, std::placeholders::_1));

    traj_sub_ = this->create_subscription<optimus_interfaces::msg::LocalTrajectory>(
      "/planning/trajectory", traj_qos,
      std::bind(&MotionControllerNode::trajCallback, this, std::placeholders::_1));

    // CRITICAL (docs/design/v2/implementation_notes.md §1):
    // Always use rclcpp::create_timer with this->get_clock() (NEVER create_wall_timer),
    // stored as rclcpp::TimerBase::SharedPtr so use_sim_time:=true freezes cleanly when paused.
    control_timer_ = rclcpp::create_timer(
      this,
      this->get_clock(),
      rclcpp::Duration::from_seconds(1.0 / control_rate_hz_),
      std::bind(&MotionControllerNode::controlLoop, this));

    RCLCPP_INFO(
      this->get_logger(),
      "motion_controller_node skeleton ready (controller=%s, rate=%.1f Hz)",
      controller_type_.c_str(), control_rate_hz_);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = msg;
  }

  void trajCallback(const optimus_interfaces::msg::LocalTrajectory::SharedPtr msg)
  {
    latest_traj_ = msg;
  }

  void publishZeroCmd()
  {
    geometry_msgs::msg::Twist zero_cmd;
    cmd_pub_->publish(zero_cmd);
  }

  void controlLoop()
  {
    const rclcpp::Time now = this->get_clock()->now();

    // Guard 1: wait for first /clock tick when use_sim_time is true
    if (now.nanoseconds() == 0) {
      return;
    }

    // Guard 2: handle Gazebo world reset (sim time jumps backward -> dt <= 0.0)
    if (has_prev_time_) {
      const double dt = (now - prev_time_).seconds();
      if (dt <= 0.0) {
        smoother_.reset();
        prev_time_ = now;
        publishZeroCmd();
        return;
      }
    }
    prev_time_ = now;
    has_prev_time_ = true;

    // Guard 3: require valid upstream inputs and enforce 0.25 s staleness watchdog
    if (!latest_odom_ || !latest_traj_) {
      publishZeroCmd();
      return;
    }

    // TODO(control): Enforce watchdog_timeout_s_ staleness check against
    // latest_odom_->header.stamp and latest_traj_->header.stamp using now.
    //
    // TODO(control): Check trajectory mode & empty guard before tracker lookup:
    // - MODE_STOP or points.empty(): reset tracker + smoother, publishZeroCmd() immediately.
    // - MODE_FINISH: ramp v -> 0 smoothly through smoother_ along straight heading.
    // - Active modes: run TrackerBase::compute() -> VelocitySmoother::smooth() -> publish.
    publishZeroCmd();
  }

  std::string controller_type_;
  double control_rate_hz_{50.0};
  double watchdog_timeout_s_{0.25};
  ControlLimits limits_;
  VelocitySmoother smoother_;

  bool has_prev_time_{false};
  rclcpp::Time prev_time_{0, 0, RCL_ROS_TIME};

  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  optimus_interfaces::msg::LocalTrajectory::SharedPtr latest_traj_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<optimus_interfaces::msg::LocalTrajectory>::SharedPtr traj_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace optimus_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_control::MotionControllerNode>());
  rclcpp::shutdown();
  return 0;
}
