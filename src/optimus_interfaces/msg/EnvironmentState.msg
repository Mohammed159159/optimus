# Structured local world model published by world_model_node.
# header.frame_id MUST be "odom".
std_msgs/Header header

# Vision-anchored track reference frame in odom (right-lane centerline at run start).
float64 track_y_offset
float64 track_heading

# Longitudinal progress along track_heading from T_run_origin [m].
float64 progress_s

# Lane topology
uint8 num_lanes                 # 1 (Task 1) or 2 (Task 2)
float64 lane_width              # nominal 0.40 m

# Latest lane-vision health forwarded for finish-line & coasting gates
float64 lane_confidence         # [0.0, 1.0]
bool left_tape_detected
bool right_tape_detected
uint32 tape_lost_frames         # consecutive frames with both tapes absent

# True once several agreeing images have fixed the track frame. Never drive before this.
bool lane_locked

# Seconds since a lane measurement was last accepted (grows on tape loss, glare or outliers).
float64 lane_age_s

# Lateral position of every tape centre line in the track frame [m], right to left
# (num_lanes + 1 values; nominally -0.20, +0.20[, +0.60]). A tape that is not measured holds
# the position implied by a measured neighbour, or its nominal position if there is none.
float64[] tape_d
# tape_measured[i] is true when tape_d[i] was fitted to recently seen tape points.
bool[] tape_measured

# Semantic lane occupancy derived from confirmed tracked_obstacles ahead
bool right_lane_blocked
bool left_lane_blocked

# Persistent tracked obstacles in the TRACK frame: x_front is measured along the track (same
# axis as progress_s) and y_center from the right-lane centerline (+left). Not odom x/y.
# Includes obstacles still beside/just behind the robot until safely cleared.
Obstacle[] tracked_obstacles
