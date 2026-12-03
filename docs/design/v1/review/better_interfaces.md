Cleanest fix: Keep LocalTrajectory.msg 100% in odom, drop lateral_error and heading_error from it, let optimus_control compute tracking errors live from points[] + /odometry/filtered (and update decoupling.md and the waypoints[] comment to match).

Clean Updated LocalTrajectory.msg
Keep the message strictly in odom (and fix the stale comment):

```plaintext
# Planner-to-controller command contract.
# All geometric fields in points[] are expressed in header.frame_id (standard: "odom")
# so lane-keeping segments and lane-switch S-curves remain anchored in world space.
std_msgs/Header header

# High-level maneuver mode
uint8 MODE_STOP = 0
uint8 MODE_LANE_KEEP = 1
uint8 MODE_SWITCH_LEFT = 2
uint8 MODE_SWITCH_RIGHT = 3
uint8 MODE_FINISH = 4
uint8 mode

# Nominal target cruise speed [m/s] (fallback for controllers that ignore per-point v)
float64 target_speed

# Ordered local reference trajectory in header.frame_id (index 0 is start/nearest reference)
TrajectoryPoint[] points
```

Two Implementation Details This Fix IntroducesDropping the precomputed errors is strictly cleaner, but keep two details in mind when writing optimus_planning and optimus_control:Timestamp-Matched Projection in optimus_planning: Even for simple LANE_KEEP (when LaneState only gives lateral_error and heading_error without centerline[]), the planner converts that lane centerline into a short forward array of TrajectoryPoints in odom. Look up the robot's odom -> base_footprint transform at LaneState.header.stamp (via tf2), not Time(0) / "latest"—otherwise camera processing delay creates a systematic lateral offset at higher speeds.Shared Error Helper in optimus_control: Put one small C++ helper inside optimus_control so both PID and Stanley compute live errors identically from the nearest reference point $(x_r, y_r, \theta_r)$ in points[] and the latest /odometry/filtered pose $(x, y, \theta)$:$$e_y = -\sin(\theta_r)(x - x_r) + \cos(\theta_r)(y - y_r)$$$$e_\psi = \operatorname{wrap\_to\_pi}(\theta - \theta_r)$$(Under REP-103, $e_y > 0$ means the robot is left of the reference path, and $e_\psi > 0$ means the nose is angled left of the tangent.)[!warning] Empty Trajectory GuardIn optimus_control, check mode == MODE_STOP || mode == MODE_FINISH || points.empty() before running the nearest-point lookup, and immediately command zero /cmd_vel.
