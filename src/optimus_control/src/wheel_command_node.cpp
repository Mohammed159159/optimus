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
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "optimus_control/wheel_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace optimus_control
{

/// Hardware only: converts /cmd_vel into the [left, right] rad/s /wheel_cmd that the
/// ESP32 subscribes to. Gazebo and MuJoCo consume /cmd_vel directly.
class WheelCommandNode : public rclcpp::Node
{
public:
  WheelCommandNode()
  : Node("wheel_command_node"),
    wheel_radius_(declare_parameter("wheel_radius", 0.0418)),
    wheel_separation_(declare_parameter("wheel_separation", 0.273)),
    max_wheel_speed_(declare_parameter("max_wheel_speed", 24.0))
  {
    const double timeout_s = declare_parameter("cmd_timeout_s", 0.2);
    if (wheel_radius_ <= 0.0 || wheel_separation_ <= 0.0 || max_wheel_speed_ <= 0.0 ||
      timeout_s <= 0.0)
    {
      throw std::invalid_argument(
              "wheel_radius, wheel_separation, max_wheel_speed and cmd_timeout_s "
              "must be positive");
    }
    const auto qos = rclcpp::QoS(10).reliable();
    wheel_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("/wheel_cmd", qos);
    // twist_mux goes silent when the E-stop locks, so silence has to mean stop.
    watchdog_ = create_wall_timer(
      std::chrono::duration<double>(timeout_s), [this]() {publish(WheelCommand{});});
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", qos, std::bind(&WheelCommandNode::cmdCallback, this, std::placeholders::_1));
  }

private:
  void cmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
  {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring non-finite /cmd_vel");
      return;
    }
    watchdog_->reset();
    publish(
      twistToWheelCommand(
        msg->linear.x, msg->angular.z, wheel_radius_, wheel_separation_, max_wheel_speed_));
  }

  void publish(const WheelCommand & cmd)
  {
    std_msgs::msg::Float32MultiArray msg;
    msg.data = {static_cast<float>(cmd.left), static_cast<float>(cmd.right)};
    wheel_pub_->publish(msg);
  }

  double wheel_radius_;
  double wheel_separation_;
  double max_wheel_speed_;

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr wheel_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace optimus_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_control::WheelCommandNode>());
  rclcpp::shutdown();
  return 0;
}
