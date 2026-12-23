# Frozen Interface Contract (`optimus_interfaces` v0.2.0)

`optimus_interfaces` is the Day-1 contract package that unblocks parallel development across all 7–8 teammates. It defines **7 custom messages** and relies on **standard ROS 2 service types** (`std_srvs/srv/Trigger`, `robot_localization/srv/SetPose`) to avoid unnecessary custom `.srv` boilerplate.

> **Why custom messages + standard RViz projections?** Standard ROS 2 types lack lane dual-tape flags (`LaneState`), structured tracked obstacles with front-edge & lane semantics (`Obstacle`), unified track-corridor world state (`EnvironmentState`), and time/curvature/corridor-bounded trajectories (`LocalTrajectory` — `nav_msgs/Path` carries poses only). Pair these 7 contracts with standard RViz projection topics (`/environment/markers`, `/planning/path_viz`, `/perception/debug_image`) for native visualization.

> **Why `float64` everywhere?** Standard ROS 2 geometry/odometry messages, Python `float`, and C++ Eigen/OSQP/CasADi libraries all default to `double` (`float64`). Using `float64` eliminates cast boilerplate at negligible DDS cost (`20–100 Hz`).

---

## 1. Package Layout

```text
optimus_interfaces/
├── CMakeLists.txt
├── package.xml
└── msg/
    ├── LaneState.msg
    ├── Obstacle.msg
    ├── ObstacleArray.msg
    ├── EnvironmentState.msg
    ├── TrajectoryPoint.msg
    ├── LocalTrajectory.msg
    └── MissionStatus.msg
```

---

## 2. Message Definitions

### 2.1 `msg/LaneState.msg`
Pure geometric lane output from `lane_detector_node` in `base_footprint`. Supports both simple single-lane centroid detectors and Task 2 multi-tape (3-tape) detectors.

```text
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
```

### 2.2 `msg/Obstacle.msg`
Unambiguous geometric + semantic obstacle record. Coordinate fields (`x_front`, `y_center`) are expressed in the **enclosing message's `header.frame_id`** (`base_footprint` inside `ObstacleArray`), except inside `EnvironmentState`, where they are in the **track frame**.

```text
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
```

### 2.3 `msg/ObstacleArray.msg`

```text
# Raw per-frame obstacles detected by obstacle_detector_node.
# header.frame_id MUST be "base_footprint".
std_msgs/Header header

Obstacle[] obstacles
```

### 2.4 `msg/EnvironmentState.msg`
Published by `world_model_node` on `/environment/state` (Option B — explicit PDF §5.3 environment representation). Includes lane-visibility metadata so `behavior_planner_node` can handle end-of-tape finish detection and heading-hold coasting without bypassing `world_model_node`.

```text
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
```

### 2.5 `msg/TrajectoryPoint.msg`
Time- and curvature-parameterized reference point strictly in `LocalTrajectory.header.frame_id` (`"odom"`).

```text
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
```

### 2.6 `msg/LocalTrajectory.msg`
100% strictly in `odom` — no mixed `base_footprint` error fields. `optimus_control` computes live `(e_y, e_psi)` at `50–100 Hz` from `points[]` and `/odometry/filtered` (see [`implementation_notes.md`](./implementation_notes.md#21-shared-live-tracking-error-helper-strictly-in-odom)).

```text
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
```

### 2.7 `msg/MissionStatus.msg`
Published by `behavior_planner_node` on `/mission/status` (`Reliable`, `Transient Local`, depth 1, `10 Hz`) to expose the full 10-state FSM for operator scripts, RViz overlays, and `rosbag2` logs.

```text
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
```

---

## 3. Service Contracts (Standard ROS 2 Services)

No custom `.srv` files are needed; reuse standard services:

| Service | Type | Server Node | Semantics |
|---|---|---|---|
| `/optimus/reset_run` | `std_srvs/srv/Trigger` | `supervisor_node` | Orchestrates strict ordered reset: `/mission/stop` → Gazebo `set_pose` (if `sim_mode`) → `/set_pose` → `/world_model/reset` → `/eval/reset` → `/mission/reset` |
| `/mission/reset` | `std_srvs/srv/Trigger` | `behavior_planner_node` | Resets FSM to `IDLE`, verifies health checks, transitions to `READY` if sensors/EKF/lane lock are valid |
| `/mission/start` | `std_srvs/srv/Trigger` | `behavior_planner_node` | Valid only in `STATE_READY`; transitions to `STATE_FOLLOW_RIGHT` and starts run timer |
| `/mission/stop` | `std_srvs/srv/Trigger` | `behavior_planner_node` | Immediately transitions any active state to `STATE_STOPPED` (`MODE_STOP`) |
| `/world_model/reset` | `std_srvs/srv/Trigger` | `world_model_node` | Snapshots `T_run_origin = current_ekf_pose`, clears tracked obstacles, resets `progress_s = 0.0` and `tape_lost_frames = 0` |
| `/set_pose` | `robot_localization/srv/SetPose` | `ekf_node` | Built-in `robot_localization` reset to `(0, 0, 0)` so TF, RViz, and PlotJuggler restart cleanly at the origin |

> **ROS 2 Deadlock Guardrail:** Never call `/world_model/reset` or `/set_pose` synchronously (`spin_until_future_complete`) from inside a `behavior_planner_node` service callback on a `MutuallyExclusiveCallbackGroup`. `supervisor_node` (`/optimus/reset_run`) orchestrates the ordered reset externally using a `MultiThreadedExecutor` with separate `MutuallyExclusiveCallbackGroup` (service server) and `ReentrantCallbackGroup` (outgoing service clients) plus `threading.Event` callbacks.

---

## 4. Build Configuration

### `package.xml`
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>optimus_interfaces</name>
  <version>0.2.0</version>
  <description>Algorithm-agnostic ROS 2 message interfaces for the MCT443s Optimus AMR stack.</description>
  <maintainer email="team@example.com">Optimus Team</maintainer>
  <license>MIT</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>

  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <member_of_group>rosidl_interface_packages</member_of_group>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

### `CMakeLists.txt`
```cmake
cmake_minimum_required(VERSION 3.8)
project(optimus_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LaneState.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  "msg/EnvironmentState.msg"
  "msg/TrajectoryPoint.msg"
  "msg/LocalTrajectory.msg"
  "msg/MissionStatus.msg"
  DEPENDENCIES
    std_msgs
    geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

---

## 5. Contract Verification Commands (L2 Smoke Check)

Run these immediately after scaffolding `optimus_interfaces` and before tagging `v0.2.0` for the team:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_interfaces --symlink-install
source install/setup.bash

# 1. Confirm all 7 messages are registered
ros2 interface package optimus_interfaces

# 2. Confirm expanded definitions & nested references
ros2 interface show optimus_interfaces/msg/EnvironmentState
ros2 interface show optimus_interfaces/msg/LocalTrajectory
ros2 interface show optimus_interfaces/msg/MissionStatus

# 3. Verify Python bindings & constants
python3 -c "
from optimus_interfaces.msg import (
    LaneState, Obstacle, ObstacleArray, EnvironmentState,
    TrajectoryPoint, LocalTrajectory, MissionStatus
)
assert LocalTrajectory.MODE_FINISH == 4
assert MissionStatus.STATE_FOLLOW_RIGHT == 4
assert Obstacle.LANE_LEFT == 2
print('optimus_interfaces v0.2.0 bindings OK')
"

# 4. Run package linters
colcon test --packages-select optimus_interfaces
colcon test-result --verbose
```
