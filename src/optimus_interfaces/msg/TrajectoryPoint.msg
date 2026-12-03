# Reference state along a local trajectory (frame: LocalTrajectory.header.frame_id, strictly "odom").

# Reference pose in odom [m, m, rad]
float64 x
float64 y
float64 theta

# Feedforward linear and angular velocities [m/s, rad/s]
float64 v
float64 omega

# Signed path curvature kappa = omega / v [1/m] (0.0 on straight segments)
float64 curvature

# RAW drivable lateral clearance from this waypoint (x, y) to the physical left/right
# corridor boundaries (lane tape edge or obstacle keep-out face) [m], non-negative.
# IMPORTANT: Do NOT pre-subtract robot_width or safety_margin here.
# optimus_control reads robot_width and safety_margin from YAML and computes
# (robot_width / 2.0 + safety_margin) locally so trajectories stay robot-geometry-agnostic.
float64 left_bound
float64 right_bound

# Time offset from LocalTrajectory.header.stamp [s].
# Indexing contract:
#   - Geometric trackers (PID / Stanley / Pure Pursuit): MUST index points[] via spatial
#     closest-point projection against /odometry/filtered (never time-only lookup).
#   - Horizon controllers (MPC): sample along t_from_start (anchored from closest spatial point).
float64 t_from_start
