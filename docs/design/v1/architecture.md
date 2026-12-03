---
dg-publish: true
---
Locking down the autonomous architecture first is the right call. If you design a clean **Sim-to-Real Driver Boundary** now, Milestone 1 runs end-to-end in Gazebo and Milestone 2 becomes a driver swap rather than a rewrite—while all 7–8 teammates get explicit subsystem seams to build against immediately.

## 1. Proposed System Architecture

To hit every simulation requirement in Section 5 without over-engineering (no SLAM or full Nav2 stack is needed for a structured 10 m straight track), a 5-layer ROS 2 pipeline fits cleanly:

```mermaid
flowchart LR
    subgraph SIM["1. Sim / Hardware Boundary"]
        CAM["RGB-D Camera"]
        IMU["IMU"]
        ENC["Diff-Drive / Encoders"]
    end

    subgraph EST["2. State Estimation"]
        EKF["ekf_node (robot_localization)"]
    end

    subgraph PERC["3. Perception"]
        LANE["lane_detector_node"]
        OBS["obstacle_detector_node"]
    end

    subgraph PLAN["4. Decision & Planning"]
        FSM["behavior_planner_node (Task 1 / Task 2 FSM)"]
    end

    subgraph CTRL["5. Motion Control"]
        CTL["motion_controller_node"]
    end

    ENC -->|"/wheel/odom"| EKF
    IMU -->|"/imu/data"| EKF
    EKF -->|"/odometry/filtered & TF"| FSM
    EKF -->|"/odometry/filtered"| CTL

    CAM -->|"/camera/image_raw"| LANE
    CAM -->|"/camera/depth/image_raw"| OBS

    LANE -->|"/perception/lane_state"| FSM
    LANE -->|"/perception/lane_state"| CTL
    OBS -->|"/perception/obstacle_state"| FSM

    FSM -->|"/planning/reference"| CTL
    CTL -->|"/cmd_vel"| ENC

```

* **Sim / Hardware Boundary:** Gazebo publishes raw camera RGB, depth, camera intrinsics, IMU, and wheel odometry, and consumes `/cmd_vel`. Your autonomy stack never imports simulator-specific packages.
* **State Estimation (`robot_localization`):** Fuses wheel odometry ($v_x, \dot{\psi}$) with IMU orientation/angular velocity ($\psi, \dot{\psi}$) into `/odometry/filtered` and broadcasts `odom -> base_footprint`. Because both tasks are 10 m straight runs, yaw drift is your primary enemy; fusing IMU keeps heading locked even if tape markings temporarily leave the camera FOV mid-maneuver.
* **Perception (Split into Two Nodes):**
* `lane_detector_node`: Extracts black tape boundaries from RGB (e.g., bird's-eye IPM + sliding window or Hough/contour fit) and publishes lateral offset $e_y$, heading error $e_\psi$, and detection confidence.
* `obstacle_detector_node`: Processes the depth stream to detect obstacles in the current and adjacent lanes, outputting distance $d_x$, lateral center $y_{\text{obs}}$, and width in `base_link`, plus RViz2 `MarkerArray` visuals to cleanly satisfy the "environment representation" requirement.

* **Decision & Planning (`behavior_planner_node`):** Runs a deterministic Finite State Machine parameterized for Task 1 (lane keep only) vs. Task 2 (`FOLLOW_RIGHT` $\rightarrow$ `SWITCH_LEFT` $\rightarrow$ `FOLLOW_LEFT` $\rightarrow$ `SWITCH_RIGHT` $\rightarrow$ `FINISH`). Triggering transitions strictly from `/perception/obstacle_state` (never hardcoded $x = 4\text{ m}$ or $8\text{ m}$ thresholds) directly satisfies the Section 8 code-review check.

* **Motion Control (`motion_controller_node`):** Converts the planner reference and current state into smooth `/cmd_vel` commands (linear $v$ and angular $\omega$) with acceleration limits so you can push for top-5 completion time bonuses without wheel slip or tape-touch penalties.

---

## 2. Baseline TF Tree & Topic Contract

Following **REP-103** ($+x$ forward, $+y$ left, $+z$ up) and **REP-105** (coordinate frames):

`odom` $\rightarrow$ `base_footprint` $\rightarrow$ `base_link` $\rightarrow$ `{imu_link, camera_link -> camera_optical_frame, left_wheel_link, right_wheel_link}`

| Topic | Type (Baseline) | Producer $\rightarrow$ Consumer | QoS Profile (REP-157) |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | Sim $\rightarrow$ `lane_detector` | `SensorDataQoS` (Best Effort, Volatile, Depth 5) |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Sim $\rightarrow$ `obstacle_detector` | `SensorDataQoS` (Best Effort, Volatile, Depth 5) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Sim $\rightarrow$ Perception nodes | `SensorDataQoS` |
| `/imu/data` | `sensor_msgs/Imu` | Sim $\rightarrow$ `ekf_node` | `SensorDataQoS` |
| `/wheel/odom` | `nav_msgs/Odometry` | Sim $\rightarrow$ `ekf_node` | `Reliable`, Volatile, Depth 10 |
| `/odometry/filtered` | `nav_msgs/Odometry` | `ekf_node` $\rightarrow$ Planner, Controller | `Reliable`, Volatile, Depth 10 |
| `/perception/lane_state` | Custom or `geometry_msgs` | `lane_detector` $\rightarrow$ Planner, Controller | `Reliable`, Volatile, Depth 5 |
| `/perception/obstacle_state` | Custom or `LaserScan` | `obstacle_detector` $\rightarrow$ Planner | `Reliable`, Volatile, Depth 5 |
| `/planning/reference` | `nav_msgs/Path` or Custom | `behavior_planner` $\rightarrow$ Controller | `Reliable`, Volatile, Depth 5 |
| `/cmd_vel` | `geometry_msgs/Twist` (or `TwistStamped`) | `motion_controller` $\rightarrow$ Sim | `Reliable`, Volatile, Depth 10 |

---

## 3. Four Architectural Decisions to Lock Before Package Design

Before we freeze the exact interfaces and package layout, there are four design choices where the right answer depends on your team's preferences and target performance:

1. **Control & Lane-Switching Paradigm:**
* **Option A — Vision-Error Controller + Odom-Guided Lane Shift:** Controller tracks $(e_y, e_\psi)$ directly via PID/Stanley during lane keeping. When an obstacle triggers a switch, the FSM commands a fixed lateral shift of $\pm 0.40\text{ m}$ tracked via EKF pose (or shifts the target tape offset), then re-engages vision centering. Fast to build and tune.
* **Option B — Local Trajectory (`nav_msgs/Path`) + Pure Pursuit / Stanley:** Planner generates a continuous local reference path in `odom` (straight centerline corrected by vision, or a smooth cubic/quintic S-curve for the 40 cm lane shift). Controller always runs one unified path-tracking algorithm. Better for high-speed runs and zero tape-touch oscillation, with slightly more math upfront.

2. **Depth-Camera Obstacle Pipeline:**
* **Option A — Direct Depth Image ROI (OpenCV/NumPy):** Crop the depth frame above the ground plane (to ignore floor noise), split into left/center/right lane corridors, and compute minimum percentile depth. Ultra-lightweight and easy to explain in the code review.
* **Option B — Virtual 2D Scan (`depthimage_to_laserscan`):** Convert a horizontal band of the depth image into `sensor_msgs/LaserScan`, then run standard range/clustering logic. Great visualization in RViz2 and clean abstraction if hardware ever changes.
* **Option C — Full 3D `PointCloud2`:** High fidelity, but heavy CPU overhead once you move to a Raspberry Pi or Jetson Nano in Milestone 2.

3. **Custom Interfaces Package (`amr_interfaces`) vs. Standard Messages Only:**
* Adding a small `amr_interfaces` package (`LaneState.msg`, `ObstacleInfo.msg`) makes node contracts self-documenting and readable for a 7–8 person team, at the minor cost of ensuring everyone builds that package first.

4. **ROS 2 Distro & Simulator Target:**
* **ROS 2 Humble** (Ubuntu 22.04) vs. **ROS 2 Jazzy** (Ubuntu 24.04), and **Gazebo Fortress/Harmonic** (`ros_gz`). This dictates whether `diff_drive_controller` expects `Twist` or `TwistStamped` and which `ros_gz_bridge` YAML conventions apply.

Which ROS 2 distro/Gazebo pairing is your team standardizing on, and which options do you lean toward for the control paradigm (A vs. B), depth obstacle pipeline (A vs. B), and custom message package?
