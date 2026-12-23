# Planner-to-controller command contract.
# All geometric fields in points[] are strictly expressed in header.frame_id ("odom").
std_msgs/Header header

# High-level maneuver mode
uint8 MODE_STOP         = 0   # Immediate zero /cmd_vel (IDLE, READY, STOPPED, ERROR)
uint8 MODE_LANE_KEEP    = 1   # Track lane centerline smoothly
uint8 MODE_SWITCH_LEFT  = 2   # Execute +lane_width S-curve into left lane
uint8 MODE_SWITCH_RIGHT = 3   # Execute -lane_width S-curve into right lane
uint8 MODE_FINISH       = 4   # Smooth deceleration ramp v -> 0 along straight heading, then latch stop
uint8 MODE_SEARCH       = 5   # Turn in place at turn_rate to find and face the lane; points[] is empty
uint8 mode

# Yaw rate for MODE_SEARCH [rad/s, CCW positive]; 0.0 in every other mode.
float64 turn_rate

# Lane direction in odom [rad]. left_bound/right_bound are measured perpendicular to it.
float64 track_heading

# Nominal target cruise speed [m/s] (fallback for controllers that ignore per-point v; 0.0 on STOP/FINISH)
float64 target_speed

# Ordered local reference trajectory in header.frame_id ("odom").
# Index 0 is the start/nearest reference along the active horizon.
TrajectoryPoint[] points
