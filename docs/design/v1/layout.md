---
dg-publish: true
---
Standardizing on **ROS 2 Humble**, **`ros_gz`**, and a **Python/C++ split** gives you fast algorithm iteration where computer vision and state machines live, and deterministic execution where control and estimation run.

## 1. Workspace Layout & Language Split

Split the `colcon` workspace into eight thin packages so all 7–8 team members can own distinct packages without stepping on each other's branches.

|**Package**|**Build Type**|**Language**|**Responsibility**|**Swap Mechanism**|
|---|---|---|---|---|
|`optimus_interfaces`|`ament_cmake`|`.msg` / `.srv`|Frozen data contracts (auto-generates C++ and Python bindings)|Versioned contract (rarely changes)|
|`optimus_description`|`ament_cmake`|Xacro / URDF|Chassis, wheels, IMU, and RGB-D camera frames and inertials|Launch arg (`robot_variant`)|
|`optimus_simulation`|`ament_cmake`|SDF / YAML|Task 1 & Task 2 Gazebo worlds, `ros_gz_bridge` config, spawn launch|Launch arg (`task:=1` or `2`)|
|`optimus_estimation`|`ament_cmake`|C++ / YAML|`robot_localization` EKF configs + optional custom C++ EKF/UKF node|Launch arg (`estimator:=ekf_rl` or `custom`)|
|`optimus_perception`|`ament_python`|Python|`lane_detector_node` + `obstacle_detector_node` (OpenCV / NumPy)|YAML param (`lane_algo`, `obstacle_algo`)|
|`optimus_planning`|`ament_python`|Python|Task 1 / Task 2 FSM + local path generator (step, cubic, quintic)|YAML param (`planner_algo`, `task_mode`)|
|`optimus_control`|`ament_cmake`|C++17|50–100 Hz tracking node (`TrackerBase` → PID, Stanley, Pure Pursuit) + accel limiter|YAML param (`controller_type`)|
|`optimus_bringup`|`ament_python`|Python / YAML|Top-level launch files, algorithm preset YAMLs, RViz2 layouts|Single entry point for A/B runs|

**Why this split works:**

- **C++ for `optimus_control` and `optimus_estimation`:** Keeps the motion loop jitter-free at 50–100 Hz and lets you use a clean abstract C++ base class (`TrackerBase`) so teammates can add Stanley or Pure Pursuit without touching the ROS 2 wrapper.
    
- **Python for `optimus_perception` and `optimus_planning`:** OpenCV/NumPy prototyping is drastically faster, and Python FSM logic is easy to walk through during the Section 8 code review. If a perception loop becomes CPU-bound on hardware later, you can rewrite only that node in C++ while keeping the exact same topic interface.

## 2. `optimus_interfaces` Contract Specification

Design the three custom messages around **vehicle-centric geometry**, not algorithm internals. All coordinate conventions follow **REP-103** ($+x$ forward, $+y$ left, $+z$ up).

See [[interfaces]] for more details.

## 3. `ros_gz` (Humble) Architecture & Pitfall Guardrails

On Ubuntu 22.04 + ROS 2 Humble, `ros-humble-ros-gz` pairs natively with **Gazebo Fortress**. Lock these five rules into `optimus_simulation` on Day 1 to avoid the most common `ros_gz` debugging traps:

- **Single TF Owner for `odom` → `base_footprint`:** Disable TF publishing on Gazebo's `DiffDrive` plugin (or do not bridge its `/tf` topic) whenever `ekf_node` is active. Two publishers on `odom` → `base_footprint` cause violent pose jumping in RViz2 and unstable controllers.
    
- **Mandatory Clock Bridge:** Bridge `/clock` (`rosgraph_msgs/msg/Clock` from Gazebo to ROS 2) and pass `use_sim_time: true` to every node—including `robot_state_publisher` and `ekf_node`—or TF extrapolation errors will break perception-to-base transforms.
    
- **Explicit Optical Frame IDs:** Gazebo Fortress camera sensors default to scoped names like `optimus/base_link/rgbd_camera` in message headers. Set the sensor's ignition frame ID tag explicitly to `camera_optical_frame` (with a static URDF rotation of $(-\pi/2, 0, -\pi/2)$ from `camera_link`) so depth projections match REP-103.
    
- **Depth Image Bridge & `NaN`/`Inf` Guard:** Bridge RGB and Depth using `ros_gz_image` (lighter than routing raw images through a generic `parameter_bridge`) with `SensorDataQoS` (Best Effort, Volatile, Depth 5). Fortress depth frames use `32FC1` meters with `inf`/`NaN` for sky or out-of-range pixels—sanitize non-finite values before computing obstacle distance.
    
- **DDS Isolation for Team Labs:** Set `ROS_LOCALHOST_ONLY=1` (or assign unique `ROS_DOMAIN_ID` values) in your shell setup so 7–8 teammates running Gazebo on the same university Wi-Fi do not cross-subscribe to each other's `/cmd_vel` or `/clock` topics.

## 4. Verification & Testing Strategy per Layer

Keep the ROS 2 wrapper thin and isolate pure math/vision modules so every layer is testable without waiting for full integration:

|**Layer**|**Primary Test Method**|**What You Verify**|
|---|---|---|
|**Algorithm Cores** (lane fit, obstacle ROI, trajectory math, PID/Stanley/Pure Pursuit)|`pytest` (Python) and `gtest` (C++)|Sign conventions, zero-error stability, `NaN` depth rejection, S-curve continuity—runs in milliseconds without Gazebo.|
|**State Estimation** (`ekf_node`)|`rosbag2` replay + `PlotJuggler`|Compare `/odometry/filtered` yaw and position against Gazebo's ground-truth pose (`OdometryPublisher` plugin) during straight runs and 40 cm lane shifts.|
|**Perception** (`lane_detector`, `obstacle_detector`)|`rosbag2` + `RViz2` overlays|Inspect annotated debug image (`/perception/debug_image`) and `MarkerArray` bounding boxes in `base_footprint` against Gazebo ground truth.|
|**Full Closed-Loop System**|Gazebo Task 1 & Task 2 launch + `PlotJuggler`|Log completion time, peak lateral error, and wheel-to-tape clearance to prevent 3-touch penalties and benchmark for top-5 speed bonuses.|

## Two Decisions to Finalize Before Scaffolding Code

1. **Simulated Drive Interface:** Do you want Gazebo's native **`DiffDrive` system plugin** (fastest path to a working Milestone 1 sim—just bridges `/cmd_vel` and `/wheel/odom`), or **`gz_ros2_control` + `diff_drive_controller`** (more boilerplate upfront, but mirrors a `ros2_control` hardware interface if you plan to use it in Milestone 2)?
    
2. **Baseline Robot Dimensions:** To lock the URDF geometry and camera mounting, what rough dimensions are you targeting (e.g., chassis width around 20–24 cm to leave safe margin inside the 40 cm lane, wheel radius, and camera height/pitch)?

See [[decisions]].