Fix: In C++ optimus_control, always use rclcpp::create_timer(this, this->get_clock(), period, cb) and measure message staleness with this->get_clock()->now() (in Python, self.create_timer() respects use_sim_time automatically).


Four Subtle Guardrails to Add Alongside the Fix
When you update decisions.md and write optimus_control, include these four details so the rclcpp::create_timer swap does not bite you at compile time or during Gazebo resets:

Store it as rclcpp::TimerBase::SharedPtr (and pass rclcpp::Duration): Unlike create_wall_timer, rclcpp::create_timer takes an rclcpp::Duration and returns rclcpp::TimerBase::SharedPtr—assigning it to WallTimer::SharedPtr will fail to compile:

C++
// Member variable: rclcpp::TimerBase::SharedPtr control_timer_;
control_timer_ = rclcpp::create_timer(
  this,
  this->get_clock(),
  rclcpp::Duration::from_seconds(1.0 / control_rate_hz_),
  std::bind(&ControlNode::controlLoop, this));
Guard now == 0 at startup: Before ros_gz_bridge publishes the first /clock tick, this->get_clock()->now().nanoseconds() is 0. Skip control and watchdog math until now.nanoseconds() > 0.

Guard negative dt on Gazebo resets: If you reset the Gazebo world without restarting optimus_control, sim time jumps backwards (dt <= 0.0). On dt <= 0.0, reset PID integrators and prev_time_, command zero /cmd_vel, and return cleanly instead of letting derivative/MPC terms blow up.

Be deliberate about which timestamp drives the 0.25 s watchdog:

Comparing this->get_clock()->now() against rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type()) detects both dead nodes and delayed upstream data (e.g., a stalled camera frame).

Keep in mind for Milestone 2: if your embedded computer and laptop run nodes across two machines without tight NTP/chrony sync, cross-machine header.stamp checks can false-trip—so logging last_rx_time_ = this->get_clock()->now() on arrival (or enforcing chrony sync) is worth noting in your docs.

[!tip] 10-Second Verification Test
Once optimus_control is built, launch Gazebo, pause the simulation for 5 seconds, and check the controller logs and /cmd_vel rate (ros2 topic hz /cmd_vel). With rclcpp::create_timer, callbacks freeze completely while paused and resume with zero watchdog trip when you hit Play.
