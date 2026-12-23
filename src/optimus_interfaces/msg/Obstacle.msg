# Single obstacle description: in base_footprint inside ObstacleArray, and in the track frame
# (distance along / lateral offset from the right-lane centerline) inside EnvironmentState.

uint8 LANE_UNKNOWN = 0
uint8 LANE_RIGHT   = 1
uint8 LANE_LEFT    = 2
uint8 LANE_BOTH    = 3

# Tracking ID (0 for raw single-frame detections in ObstacleArray; persistent >0 in EnvironmentState).
uint32 id

# Nearest leading edge along +x [m] (NOT centroid — prevents cutting back early into deep boxes).
float64 x_front

# Lateral center position along +y [m].
float64 y_center

# Estimated lateral width (y-span), longitudinal length (x-depth), and height (z) [m].
# When rear face is occluded in raw perception, length defaults to a conservative YAML value.
float64 width
float64 length
float64 height

# Closest measured Euclidean range to the obstacle surface [m].
float64 min_distance

# Detection/track confidence in [0.0, 1.0].
float64 confidence

# Lane assignment (LANE_UNKNOWN in raw perception; populated by world_model_node).
uint8 lane_id

# Temporal confirmation flag (false in raw perception; true in world_model_node after >= K hits).
bool confirmed
