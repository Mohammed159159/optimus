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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "optimus_control/lane_guard.hpp"
#include "optimus_control/pid_tracker.hpp"
#include "optimus_control/pure_pursuit_tracker.hpp"
#include "optimus_control/tracker_base.hpp"
#include "optimus_control/velocity_smoother.hpp"
#include "optimus_interfaces/msg/local_trajectory.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace optimus_control
{

inline double quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

class MotionControllerNode : public rclcpp::Node
{
public:
  MotionControllerNode()
  : Node("motion_controller_node")
  {
    this->declare_parameter("controller_type", "pure_pursuit");
    this->declare_parameter("control_rate_hz", 50.0);
    this->declare_parameter("watchdog_timeout_s", 0.25);
    this->declare_parameter("robot_width", 0.306);
    this->declare_parameter("safety_margin", 0.020);
    this->declare_parameter("v_max", 1.5);
    this->declare_parameter("omega_max", 3.0);
    this->declare_parameter("a_max", 2.0);
    this->declare_parameter("alpha_max", 6.0);
    this->declare_parameter("v_deadband", 0.0);
    this->declare_parameter("v_stop_eps", 0.02);
    this->declare_parameter("pid_ky", 7.5);
    this->declare_parameter("pid_kpsi", 5.1);
    this->declare_parameter("pid_ki", 0.0);
    this->declare_parameter("pid_integral_limit", 0.5);
    this->declare_parameter("pid_use_feedforward", true);
    this->declare_parameter("pp_lookahead_min", 0.30);
    this->declare_parameter("pp_lookahead_max", 0.90);
    this->declare_parameter("pp_lookahead_gain", 0.25);

    // Lane guard: robot_width and v_stop_eps above are shared with the tracker.
    guard_params_.enabled = this->declare_parameter("lane_guard_enabled", true);
    guard_params_.wheel_radius = this->declare_parameter("wheel_radius", 0.0418);
    guard_params_.chassis_width = this->declare_parameter("chassis_width", 0.228);
    guard_params_.chassis_front_x = this->declare_parameter("chassis_front_x", 0.2945);
    guard_params_.chassis_rear_x = this->declare_parameter("chassis_rear_x", -0.0765);
    guard_params_.tape_half_width = this->declare_parameter("tape_half_width", 0.010);
    guard_params_.slow_margin = this->declare_parameter("lane_guard_slow_margin", 0.020);
    guard_params_.crawl_speed = this->declare_parameter("lane_guard_crawl_speed", 0.20);
    guard_params_.horizon_s = this->declare_parameter("lane_guard_horizon_s", 0.4);
    guard_params_.recover_timeout_s =
      this->declare_parameter("lane_guard_recover_timeout_s", 3.0);

    controller_type_ = this->get_parameter("controller_type").as_string();
    control_rate_hz_ = std::max(1.0, this->get_parameter("control_rate_hz").as_double());
    watchdog_timeout_s_ = this->get_parameter("watchdog_timeout_s").as_double();
    limits_.robot_width = this->get_parameter("robot_width").as_double();
    limits_.safety_margin = this->get_parameter("safety_margin").as_double();
    limits_.v_max = this->get_parameter("v_max").as_double();
    limits_.omega_max = this->get_parameter("omega_max").as_double();
    limits_.a_max = this->get_parameter("a_max").as_double();
    limits_.alpha_max = this->get_parameter("alpha_max").as_double();
    limits_.v_deadband = this->get_parameter("v_deadband").as_double();
    v_stop_eps_ = this->get_parameter("v_stop_eps").as_double();

    pid_gains_.k_y = this->get_parameter("pid_ky").as_double();
    pid_gains_.k_psi = this->get_parameter("pid_kpsi").as_double();
    pid_gains_.k_i = this->get_parameter("pid_ki").as_double();
    pid_gains_.integral_limit = this->get_parameter("pid_integral_limit").as_double();
    pid_gains_.use_feedforward = this->get_parameter("pid_use_feedforward").as_bool();
    pp_params_.lookahead_min = this->get_parameter("pp_lookahead_min").as_double();
    pp_params_.lookahead_max = this->get_parameter("pp_lookahead_max").as_double();
    pp_params_.lookahead_gain = this->get_parameter("pp_lookahead_gain").as_double();

    if (controller_type_ != "mpc" && control_rate_hz_ < 20.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "control_rate_hz=%.1f Hz is low for '%s' (recommend 50-100 Hz).",
        control_rate_hz_, controller_type_.c_str());
    } else if (controller_type_ == "mpc" && control_rate_hz_ > 30.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "control_rate_hz=%.1f Hz may exceed nonlinear MPC budget (recommend 15-25 Hz).",
        control_rate_hz_);
    }

    const bool is_planned_tracker =
      controller_type_ == "stanley" ||
      controller_type_ == "mpc";
    if (controller_type_ == "pid") {
      active_controller_ = "pid";
      tracker_ = std::make_unique<PIDTracker>(pid_gains_);
    } else if (controller_type_ == "pure_pursuit") {
      active_controller_ = "pure_pursuit";
      tracker_ = std::make_unique<PurePursuitTracker>(pp_params_);
    } else if (is_planned_tracker) {
      active_controller_ = "pid";
      RCLCPP_WARN(
        this->get_logger(),
        "controller_type='%s' is not implemented yet; falling back to 'pid'.",
        controller_type_.c_str());
      tracker_ = std::make_unique<PIDTracker>(pid_gains_);
    } else {
      active_controller_ = "pid";
      RCLCPP_ERROR(
        this->get_logger(),
        "Unknown controller_type='%s'; falling back to 'pid'.",
        controller_type_.c_str());
      tracker_ = std::make_unique<PIDTracker>(pid_gains_);
    }

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&MotionControllerNode::onSetParameters, this, std::placeholders::_1));

    auto reliable_qos = rclcpp::QoS(10).reliable();
    auto traj_qos = rclcpp::QoS(5).reliable();

    // Publish strictly to /cmd_vel_nav (twist_mux is sole /cmd_vel publisher).
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", reliable_qos);

    clearance_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      "/control/lane_clearance", reliable_qos);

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
      "motion_controller_node ready (controller=%s, rate=%.1f Hz, v_max=%.2f)",
      controller_type_.c_str(), control_rate_hz_, limits_.v_max);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = msg;
  }

  void trajCallback(const optimus_interfaces::msg::LocalTrajectory::SharedPtr msg)
  {
    latest_traj_ = msg;
    latest_samples_.clear();
    latest_samples_.reserve(msg->points.size());
    for (const auto & pt : msg->points) {
      TrajectorySample sample;
      sample.x = pt.x;
      sample.y = pt.y;
      sample.theta = pt.theta;
      sample.v = pt.v;
      sample.omega = pt.omega;
      sample.curvature = pt.curvature;
      sample.left_bound = pt.left_bound;
      sample.right_bound = pt.right_bound;
      sample.t_from_start = pt.t_from_start;
      latest_samples_.push_back(sample);
    }
  }

  void publishCmd(const ControlCommand & cmd)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = cmd.v;
    msg.angular.z = cmd.omega;
    cmd_pub_->publish(msg);
  }

  void publishZeroCmd()
  {
    publishCmd(ControlCommand{0.0, 0.0});
  }

  void resetControllers()
  {
    if (tracker_) {
      tracker_->reset();
    }
    smoother_.reset();
    lane_guard_.reset();
  }

  void logActiveStatus(uint8_t mode, double target_speed)
  {
    if (active_controller_ == "pure_pursuit") {
      RCLCPP_INFO(
        this->get_logger(),
        "Controller ACTIVE [active=%s requested=%s mode=%u target_v=%.2f] | "
        "ld_min=%.2f ld_max=%.2f ld_gain=%.2f | "
        "v_max=%.2f w_max=%.2f a_max=%.2f alpha_max=%.2f deadband=%.2f",
        active_controller_.c_str(), controller_type_.c_str(),
        static_cast<unsigned int>(mode), target_speed,
        pp_params_.lookahead_min, pp_params_.lookahead_max, pp_params_.lookahead_gain,
        limits_.v_max, limits_.omega_max, limits_.a_max,
        limits_.alpha_max, limits_.v_deadband);
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Controller ACTIVE [active=%s requested=%s mode=%u target_v=%.2f] | "
      "ky=%.2f kpsi=%.2f ki=%.2f int_lim=%.2f ff=%s | "
      "v_max=%.2f w_max=%.2f a_max=%.2f alpha_max=%.2f deadband=%.2f",
      active_controller_.c_str(), controller_type_.c_str(),
      static_cast<unsigned int>(mode), target_speed,
      pid_gains_.k_y, pid_gains_.k_psi, pid_gains_.k_i,
      pid_gains_.integral_limit, pid_gains_.use_feedforward ? "true" : "false",
      limits_.v_max, limits_.omega_max, limits_.a_max,
      limits_.alpha_max, limits_.v_deadband);
  }

  void controlLoop()
  {
    const rclcpp::Time now = this->get_clock()->now();

    // Guard 1: wait for first /clock tick when use_sim_time is true
    if (now.nanoseconds() == 0) {
      return;
    }

    // Guard 2: handle startup dt and Gazebo world reset (sim time jumps backward -> dt <= 0.0)
    if (!has_prev_time_) {
      prev_time_ = now;
      has_prev_time_ = true;
      publishZeroCmd();
      return;
    }

    const double dt = (now - prev_time_).seconds();
    if (dt <= 0.0) {
      resetControllers();
      finish_latched_ = false;
      was_active_ = false;
      prev_time_ = now;
      publishZeroCmd();
      return;
    }
    prev_time_ = now;
    const double safe_dt = std::min(dt, 0.2);

    // Guard 3: require valid upstream inputs and enforce 0.25 s staleness watchdog
    if (!latest_odom_ || !latest_traj_) {
      publishZeroCmd();
      return;
    }

    const auto clock_type = this->get_clock()->get_clock_type();
    const rclcpp::Time odom_stamp(latest_odom_->header.stamp, clock_type);
    const rclcpp::Time traj_stamp(latest_traj_->header.stamp, clock_type);
    if (
      odom_stamp.nanoseconds() == 0 ||
      traj_stamp.nanoseconds() == 0 ||
      (now - odom_stamp).seconds() > watchdog_timeout_s_ ||
      (now - traj_stamp).seconds() > watchdog_timeout_s_)
    {
      resetControllers();
      finish_latched_ = false;
      was_active_ = false;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Upstream staleness watchdog tripped (odom_age=%.3f s, traj_age=%.3f s); holding zero.",
        (now - odom_stamp).seconds(), (now - traj_stamp).seconds());
      publishZeroCmd();
      return;
    }

    // Guard 4: Check trajectory mode & empty guard before tracker lookup
    const uint8_t mode = latest_traj_->mode;
    if (mode == optimus_interfaces::msg::LocalTrajectory::MODE_SEARCH) {
      // Turn in place to find the lane; there is no path yet.
      finish_latched_ = false;
      was_active_ = false;
      lane_guard_.reset();
      const double rate = std::isfinite(latest_traj_->turn_rate) ? latest_traj_->turn_rate : 0.0;
      publishCmd(smoother_.smooth(ControlCommand{0.0, rate}, safe_dt, limits_));
      return;
    }
    if (
      mode == optimus_interfaces::msg::LocalTrajectory::MODE_STOP ||
      latest_samples_.empty())
    {
      if (was_active_) {
        RCLCPP_INFO(
          this->get_logger(),
          "Controller STOPPED [active=%s]", active_controller_.c_str());
        was_active_ = false;
      }
      finish_latched_ = false;
      resetControllers();
      publishZeroCmd();
      return;
    }

    if (mode == optimus_interfaces::msg::LocalTrajectory::MODE_FINISH) {
      if (was_active_) {
        RCLCPP_INFO(
          this->get_logger(),
          "Controller FINISHING (ramping to zero) [active=%s]",
          active_controller_.c_str());
        was_active_ = false;
      }
      if (finish_latched_) {
        publishZeroCmd();
        return;
      }
      const ControlCommand decel_cmd =
        smoother_.smooth(ControlCommand{0.0, 0.0}, safe_dt, limits_);
      if (std::abs(smoother_.lastCommand().v) < v_stop_eps_) {
        finish_latched_ = true;
        resetControllers();
        publishZeroCmd();
        return;
      }
      publishCmd(decel_cmd);
      return;
    }

    // Active tracking modes (MODE_LANE_KEEP, MODE_SWITCH_LEFT, MODE_SWITCH_RIGHT)
    finish_latched_ = false;
    if (!was_active_) {
      was_active_ = true;
      logActiveStatus(mode, latest_traj_->target_speed);
    }
    RobotPose2D pose;
    pose.x = latest_odom_->pose.pose.position.x;
    pose.y = latest_odom_->pose.pose.position.y;
    pose.theta = quaternionToYaw(latest_odom_->pose.pose.orientation);
    pose.v = latest_odom_->twist.twist.linear.x;
    pose.omega = latest_odom_->twist.twist.angular.z;

    // The guard lowers v_max, so the tracker itself slows down and shortens its lookahead.
    guard_params_.robot_width = limits_.robot_width;
    const LaneGuardResult guard = lane_guard_.update(
      pose, smoother_.lastCommand().omega, latest_samples_, latest_traj_->track_heading,
      safe_dt, guard_params_);
    if (std::isfinite(guard.clearance_now)) {
      std_msgs::msg::Float64 clearance;
      clearance.data = guard.clearance_now;
      clearance_pub_->publish(clearance);
    }
    if (guard.stop) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Lane guard: robot is out of the lane (clearance %.3f m) and could not recover; "
        "holding zero until /mission/stop or a reset.", guard.clearance_now);
      publishCmd(smoother_.smooth(ControlCommand{0.0, 0.0}, safe_dt, limits_));
      return;
    }
    ControlLimits limits = limits_;
    if (guard.speed_limit < limits.v_max) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Lane guard: clearance %.3f m now, %.3f m ahead; limiting speed to %.2f m/s.",
        guard.clearance_now, guard.clearance_ahead, guard.speed_limit);
      limits.v_max = guard.speed_limit;
    }

    const ControlCommand desired = tracker_->compute(
      pose, latest_samples_, latest_traj_->target_speed, safe_dt, limits);
    // limits_ on purpose: the smoother must ramp down to the new speed, not jump to it.
    publishCmd(smoother_.smooth(desired, safe_dt, limits_));
  }

  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    ControlLimits new_limits = limits_;
    PIDGains new_pid = pid_gains_;
    PurePursuitParams new_pp = pp_params_;
    LaneGuardParams new_guard = guard_params_;
    double new_watchdog = watchdog_timeout_s_;
    double new_stop_eps = v_stop_eps_;

    for (const auto & p : params) {
      const std::string & name = p.get_name();
      if (name == "v_max") {
        new_limits.v_max = p.as_double();
      } else if (name == "omega_max") {
        new_limits.omega_max = p.as_double();
      } else if (name == "a_max") {
        new_limits.a_max = p.as_double();
      } else if (name == "alpha_max") {
        new_limits.alpha_max = p.as_double();
      } else if (name == "v_deadband") {
        new_limits.v_deadband = p.as_double();
      } else if (name == "robot_width") {
        new_limits.robot_width = p.as_double();
      } else if (name == "safety_margin") {
        new_limits.safety_margin = p.as_double();
      } else if (name == "lane_guard_enabled") {
        new_guard.enabled = p.as_bool();
      } else if (name == "lane_guard_slow_margin") {
        new_guard.slow_margin = p.as_double();
      } else if (name == "lane_guard_crawl_speed") {
        new_guard.crawl_speed = p.as_double();
      } else if (name == "lane_guard_horizon_s") {
        new_guard.horizon_s = p.as_double();
      } else if (name == "lane_guard_recover_timeout_s") {
        new_guard.recover_timeout_s = p.as_double();
      } else if (name == "watchdog_timeout_s") {
        new_watchdog = p.as_double();
      } else if (name == "v_stop_eps") {
        new_stop_eps = p.as_double();
      } else if (name == "pid_ky") {
        new_pid.k_y = p.as_double();
      } else if (name == "pid_kpsi") {
        new_pid.k_psi = p.as_double();
      } else if (name == "pid_ki") {
        new_pid.k_i = p.as_double();
      } else if (name == "pid_integral_limit") {
        new_pid.integral_limit = p.as_double();
      } else if (name == "pid_use_feedforward") {
        new_pid.use_feedforward = p.as_bool();
      } else if (name == "pp_lookahead_min") {
        new_pp.lookahead_min = p.as_double();
      } else if (name == "pp_lookahead_max") {
        new_pp.lookahead_max = p.as_double();
      } else if (name == "pp_lookahead_gain") {
        new_pp.lookahead_gain = p.as_double();
      }
    }

    if (
      new_limits.v_max < 0.0 ||
      new_limits.omega_max < 0.0 ||
      new_limits.a_max < 0.0 ||
      new_limits.alpha_max < 0.0 ||
      new_limits.v_deadband < 0.0 ||
      new_watchdog < 0.0 ||
      new_stop_eps < 0.0 ||
      new_guard.slow_margin < 0.0 ||
      new_guard.crawl_speed <= 0.0 ||
      new_guard.horizon_s < 0.0 ||
      new_guard.recover_timeout_s < 0.0 ||
      new_pid.integral_limit < 0.0 ||
      new_pp.lookahead_min < 0.05 ||
      new_pp.lookahead_max < new_pp.lookahead_min ||
      new_pp.lookahead_gain < 0.0)
    {
      result.successful = false;
      result.reason = "Invalid negative parameter or lookahead_max < lookahead_min";
      return result;
    }

    limits_ = new_limits;
    pid_gains_ = new_pid;
    pp_params_ = new_pp;
    guard_params_ = new_guard;
    watchdog_timeout_s_ = new_watchdog;
    v_stop_eps_ = new_stop_eps;

    if (auto * pid = dynamic_cast<PIDTracker *>(tracker_.get())) {
      pid->setGains(pid_gains_);
    } else if (auto * pp = dynamic_cast<PurePursuitTracker *>(tracker_.get())) {
      pp->setParams(pp_params_);
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Updated live params [active=%s] (ky=%.2f, kpsi=%.2f, ff=%s, ld=[%.2f..%.2f], v_max=%.2f)",
      active_controller_.c_str(), pid_gains_.k_y, pid_gains_.k_psi,
      pid_gains_.use_feedforward ? "true" : "false",
      pp_params_.lookahead_min, pp_params_.lookahead_max, limits_.v_max);
    return result;
  }

  std::string controller_type_;
  std::string active_controller_{"pid"};
  double control_rate_hz_{50.0};
  double watchdog_timeout_s_{0.25};
  double v_stop_eps_{0.02};
  ControlLimits limits_;
  PIDGains pid_gains_;
  PurePursuitParams pp_params_;
  std::unique_ptr<TrackerBase> tracker_;
  VelocitySmoother smoother_;
  LaneGuard lane_guard_;
  LaneGuardParams guard_params_;

  bool has_prev_time_{false};
  bool finish_latched_{false};
  bool was_active_{false};
  rclcpp::Time prev_time_{0, 0, RCL_ROS_TIME};

  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  optimus_interfaces::msg::LocalTrajectory::SharedPtr latest_traj_;
  std::vector<TrajectorySample> latest_samples_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr clearance_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<optimus_interfaces::msg::LocalTrajectory>::SharedPtr traj_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace optimus_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<optimus_control::MotionControllerNode>());
  rclcpp::shutdown();
  return 0;
}
