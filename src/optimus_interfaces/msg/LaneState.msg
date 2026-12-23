# Detected lane geometry in base_footprint (REP-103: +x forward, +y left).
std_msgs/Header header

# Signed lateral offset of base_footprint from the currently bracketed lane center [m].
# Positive (+y) means the vehicle is to the LEFT of the lane centerline.
float64 lateral_error

# Signed heading error relative to the detected lane tangent [rad].
# Positive means the vehicle nose is angled LEFT of the lane direction.
float64 heading_error

# Estimated width of the bracketed lane [m] (nominal 0.40 m).
float64 lane_width

# Overall detection confidence in [0.0, 1.0].
# world_model_node ignores vision updates when confidence < min_lane_confidence.
float64 confidence

# Flags indicating whether left and right boundary tapes of the bracketed lane are visible.
bool left_detected
bool right_detected

# Lateral y-positions [m] in base_footprint of ALL detected black tape lines at the
# nominal lookahead distance, sorted ascending (right-to-left).
# Enables world_model_node to disambiguate Task 2's 3 parallel tapes (-0.20, +0.20, +0.60).
# May be empty for single-lane Task 1 prototype detectors.
float64[] tape_offsets_y

# Optional sampled centerline points in base_footprint (z = 0.0).
# Populated by IPM / polynomial-fit detectors; may be left empty by centroid detectors.
geometry_msgs/Point[] centerline

# Floor points of every detected tape in base_footprint (z = 0.0), one tape after another.
# tape_sizes[i] is the number of consecutive tape_points that belong to tape i.
# world_model_node stores these to map the real tapes; detectors may leave both empty.
geometry_msgs/Point[] tape_points
uint32[] tape_sizes
