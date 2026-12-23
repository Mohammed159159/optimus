# High-level mission FSM status published by behavior_planner_node.
std_msgs/Header header

# Shared pre-run & safety states
uint8 STATE_IDLE         = 0
uint8 STATE_READY        = 1
uint8 STATE_STOPPED      = 2
uint8 STATE_ERROR        = 3

# Active run states
uint8 STATE_FOLLOW_RIGHT = 4
uint8 STATE_SWITCH_LEFT  = 5
uint8 STATE_FOLLOW_LEFT  = 6
uint8 STATE_SWITCH_RIGHT = 7
uint8 STATE_FINISH       = 8

# Pre-run: turning in place to find the lane (after /mission/start with no lane locked)
uint8 STATE_SEARCH_LANE  = 9

uint8 state

# Active competition task (1 = single-lane keeping, 2 = two-lane obstacle avoidance)
uint8 TASK_1 = 1
uint8 TASK_2 = 2
uint8 task_mode

# Elapsed time since /mission/start [s] (0.0 before start; frozen on FINISH/STOPPED)
float64 elapsed_time_s

# Current longitudinal progress along track [m]
float64 progress_s

# True only when sensors, EKF, and lane lock are healthy and robot is armed in STATE_READY
bool ready_for_start

# Human-readable diagnostic / transition / fault reason
string status_message
