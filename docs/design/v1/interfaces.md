With `TrajectoryPoint.msg` locked in, `optimus_interfaces` is ready to build and freeze as the team's Day-1 contract. Every other package in the workspace will depend solely on these five messages and standard ROS 2 types.

## 1. Package Layout

Create the package under your workspace `src/` directory:

```text
optimus_interfaces/
├── CMakeLists.txt
├── package.xml
└── msg/
    ├── LaneState.msg
    ├── Obstacle.msg
    ├── ObstacleArray.msg
    ├── TrajectoryPoint.msg
    └── LocalTrajectory.msg

```

> [!note] Why `float64` Instead of `float32`?
> Standard ROS 2 messages (`nav_msgs/Odometry`, `geometry_msgs/Point`, `geometry_msgs/Twist`), Python `float`, and C++ math/MPC libraries (Eigen, OSQP, CasADi) all default to `double` (`float64`). Using `float64` across `optimus_interfaces` eliminates constant type-casting boilerplate in your C++ controller and adds negligible overhead at 20–50 Hz over local DDS.

---

## 2. Message Definitions

### `msg/LaneState.msg`

```text
# Detected lane geometry in the vehicle base_footprint frame (REP-103: +x forward, +y left).
std_msgs/Header header

# Signed lateral offset of base_footprint from current lane center [m].
# Positive (+y) means the vehicle is to the left of the lane centerline.
float64 lateral_error

# Signed heading error relative to lane tangent [rad].
# Positive means the vehicle nose is angled left of the lane direction.
float64 heading_error

# Estimated width of the active lane [m] (nominal 0.40 m).
float64 lane_width

# Detection confidence in [0.0, 1.0]. Planner falls back to EKF odometry when low.
float64 confidence

# Flags indicating whether each boundary tape is currently visible.
bool left_detected
bool right_detected

# Optional sampled lane centerline points in base_footprint (z = 0.0).
# Populated by IPM / polynomial-fit detectors; may be left empty by simple centroid detectors.
geometry_msgs/Point[] centerline

```

### `msg/Obstacle.msg`

```text
# Single detected obstacle in base_footprint frame (REP-103: +x forward, +y left).
# Perception reports geometry only; lane assignment is handled by optimus_planning.

# Optional tracking ID (0 if untracked / single-frame detection).
uint32 id

# Centroid position of the obstacle front face or bounding box [m].
float64 x
float64 y

# Estimated lateral width and vertical height [m].
float64 width
float64 height

# Closest measured distance along the robot's view to the obstacle [m].
float64 min_distance

# Detection confidence in [0.0, 1.0].
float64 confidence

```

### `msg/ObstacleArray.msg`

```text
# Collection of obstacles detected in the current frame (frame_id: base_footprint).
std_msgs/Header header

Obstacle[] obstacles

```

### `msg/TrajectoryPoint.msg`

```text
# Time-parameterized reference state along a local trajectory (frame: LocalTrajectory.header.frame_id, typically odom).
# Supports Pure Pursuit / Stanley (x, y, theta, v, curvature) and Corridor-Constrained MPC (full horizon + bounds).

# Reference pose [m, m, rad]
float64 x
float64 y
float64 theta

# Feedforward linear and angular velocities [m/s, rad/s]
float64 v
float64 omega

# Signed path curvature kappa = omega / v [1/m]
float64 curvature

# Safe lateral corridor clearance from this waypoint to left/right lane edges [m].
# Both values are non-negative distances (e.g., 0.20 m nominal half-lane minus safety margin).
float64 left_bound
float64 right_bound

# Time offset from LocalTrajectory.header.stamp [s]
float64 t_from_start

```

### `msg/LocalTrajectory.msg`

```text
# Planner-to-controller command contract.
# header.frame_id should be "odom" for waypoints[] so lane-switch S-curves stay anchored in world space.
std_msgs/Header header

# High-level maneuver mode
uint8 MODE_STOP = 0
uint8 MODE_LANE_KEEP = 1
uint8 MODE_SWITCH_LEFT = 2
uint8 MODE_SWITCH_RIGHT = 3
uint8 MODE_FINISH = 4
uint8 mode

# Nominal target cruise speed [m/s] (used by PID/Pure Pursuit; MPC may use per-point v)
float64 target_speed

# Instantaneous tracking errors in base_footprint [m, rad] for direct error-based controllers (PID/Stanley)
float64 lateral_error
float64 heading_error

# Ordered local reference trajectory (index 0 is nearest/current reference)
TrajectoryPoint[] points

```

---

## 3. Build Configuration

### `package.xml`

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>optimus_interfaces</name>
  <version>0.1.0</version>
  <description>Algorithm-agnostic ROS 2 message interfaces for the MCT443s Autonomous Mobile Robot stack.</description>
  <maintainer email="team@example.com">optimus Team</maintainer>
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
  "msg/TrajectoryPoint.msg"
  "msg/LocalTrajectory.msg"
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

## 4. Verification & Contract Testing

Because this package has no runtime nodes, verify code generation for both C++ and Python immediately via `colcon` and the ROS 2 CLI before tagging it as `v0.1.0` for your team:

```bash
# 1. Build only the interface package
cd ~/optimus_ws
colcon build --packages-select optimus_interfaces --symlink-install
source install/setup.bash

# 2. Verify all 5 messages are registered
ros2 interface package optimus_interfaces

# 3. Inspect expanded definitions (confirms nested types & constants resolved)
ros2 interface show optimus_interfaces/msg/LocalTrajectory

# 4. Verify Python bindings import cleanly
python3 -c "from optimus_interfaces.msg import LaneState, Obstacle, ObstacleArray, TrajectoryPoint, LocalTrajectory; m = LocalTrajectory(); assert m.MODE_SWITCH_LEFT == 2; print('Python bindings OK')"

# 5. Run package linters (checks package.xml / CMakeLists formatting)
colcon test --packages-select optimus_interfaces
colcon test-result --verbose

```

Once `optimus_interfaces` builds cleanly and is pushed to `main`, your teammates can branch in parallel. Ready to move to **Step 2 (`optimus_description` + `optimus_simulation`)** to get the 24 cm differential-drive robot and Task 1 / Task 2 Gazebo Fortress worlds up and running?
