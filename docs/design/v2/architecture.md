# System Architecture, Topic Contract & World Model

This document is the authoritative specification for Optimus's node graph, coordinate frames, QoS rules, structured world model, and modularity patterns.

---

## 1. Six-Stage ROS 2 Pipeline

Strict unidirectional layering (`Sensors → Estimation / Perception → World Model → Planning → Control → Command Arbitration → Actuator`) eliminates split authority between perception and planning and guarantees that `motion_controller_node` always consumes one uniform contract across every tracking algorithm.

```mermaid
flowchart LR
    subgraph HAL["1. Sim / Hardware Boundary"]
        CAM["RGB-D Camera<br/>(TA-approved)"]
        IMU["IMU"]
        ENC["Diff-Drive / Encoders"]
    end

    subgraph EST["2. State Estimation"]
        EKF["ekf_node<br/>(robot_localization)"]
    end

    subgraph PERC["3. Perception (Pure Geometry)"]
        LANE["lane_detector_node"]
        OBS["obstacle_detector_node"]
    end

    subgraph WM["4. Environment Representation"]
        WORLD["world_model_node<br/>(Local World Model)"]
    end

    subgraph PLAN["5. Decision & Local Planning"]
        FSM["behavior_planner_node<br/>(Task 1 / Task 2 FSM + Traj Gen)"]
    end

    subgraph CTRL["6. Control & Arbitration"]
        CTL["motion_controller_node<br/>(C++ PID / Stanley / PP / MPC)"]
        MUX["twist_mux<br/>(Sole /cmd_vel Owner)"]
    end

    ENC -->|"/wheel/odom"| EKF
    IMU -->|"/imu/data"| EKF
    EKF -->|"/odometry/filtered & TF"| WORLD
    EKF -->|"/odometry/filtered"| FSM
    EKF -->|"/odometry/filtered"| CTL

    CAM -->|"/camera/image_raw<br/>/camera/camera_info"| LANE
    CAM -->|"/camera/depth/image_raw<br/>/camera/camera_info"| OBS

    LANE -->|"/perception/lane_state"| WORLD
    OBS -->|"/perception/obstacles"| WORLD

    WORLD -->|"/environment/state"| FSM
    FSM -->|"/planning/trajectory"| CTL

    CTL -->|"/cmd_vel_nav"| MUX
    MUX -->|"/cmd_vel"| ENC
```

### Why Strict Layering Beats `lane_detector → motion_controller`
1. **No split authority:** During `SWITCH_LEFT` / `SWITCH_RIGHT`, raw lane vision crosses the center tape and is transiently ambiguous. Routing everything through `world_model_node → behavior_planner_node` gives `motion_controller_node` a single authoritative `LocalTrajectory` in `odom`.
2. **Decoupled rates:** Camera perception runs at `15–30 Hz` with variable latency while C++ motion control runs at `50–100 Hz` against `50 Hz` `/odometry/filtered` without waiting on camera frames.
3. **True controller swappability:** PID, Stanley, Pure Pursuit, and Corridor-Constrained LTV-MPC all subscribe to the exact same two inputs (`/planning/trajectory` and `/odometry/filtered`) and publish `/cmd_vel_nav`.

---

## 2. Canonical Topic, Frame & QoS Contract

All custom autonomy topics use the `optimus_*` namespace conventions. Only **one** publisher (`twist_mux`) is ever permitted to publish on `/cmd_vel`.

### 2.1 Core Autonomy & Control Topics

| Topic | Message Type | Frame ID | Producer → Consumer | QoS Policy |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | — | `ros_gz_bridge` → All sim nodes | `Best Effort`, Volatile, Depth 1 (sim only) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `camera_optical_frame` | `ros_gz_image` / Cam → `lane_detector_node` | Sub: `SensorDataQoS` (`Best Effort`, Depth 5) |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` (`32FC1`) | `camera_optical_frame` | `ros_gz_image` / Cam → `obstacle_detector_node` | Sub: `SensorDataQoS` (`Best Effort`, Depth 5) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `camera_optical_frame` | `ros_gz_bridge` / Cam → Perception nodes | Sub: `SensorDataQoS` (`Best Effort`, Depth 5) |
| `/imu/data` | `sensor_msgs/msg/Imu` | `imu_link` | `ros_gz_bridge` / IMU → `ekf_node` | Verify matched QoS with `ekf_node` (see §2.3) |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | `odom` (child `base_footprint`) | `ros_gz_bridge` / MCU → `ekf_node` | `Reliable`, Volatile, Depth 10 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `odom` (child `base_footprint`) | `ekf_node` → World Model, Planner, Controller | `Reliable`, Volatile, Depth 10 |
| `/perception/lane_state` | `optimus_interfaces/msg/LaneState` | `base_footprint` | `lane_detector_node` → `world_model_node` | `Reliable`, Volatile, Depth 5 |
| `/perception/obstacles` | `optimus_interfaces/msg/ObstacleArray` | `base_footprint` | `obstacle_detector_node` → `world_model_node` | `Reliable`, Volatile, Depth 5 |
| `/environment/state` | `optimus_interfaces/msg/EnvironmentState` | `odom` | `world_model_node` → `behavior_planner_node` | `Reliable`, Volatile, Depth 5 |
| `/planning/trajectory` | `optimus_interfaces/msg/LocalTrajectory` | `odom` | `behavior_planner_node` → `motion_controller_node` | `Reliable`, Volatile, Depth 5 |
| `/mission/status` | `optimus_interfaces/msg/MissionStatus` | `odom` | `behavior_planner_node` → Operator / Scripts / UI | `Reliable`, `Transient Local`, Depth 1 (10 Hz) |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | — | `motion_controller_node` → `twist_mux` | `Reliable`, Volatile, Depth 10 |
| `/cmd_vel_teleop` | `geometry_msgs/msg/Twist` | — | Teleop node → `twist_mux` | `Reliable`, Volatile, Depth 10 |
| `/safety/estop_active` | `std_msgs/msg/Bool` | — | Safety / Operator → `twist_mux` lock | `Reliable`, Volatile, Depth 1 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | — | `twist_mux` *(sole publisher)* → Gazebo / MCU | `Reliable`, Volatile, Depth 10 |

### 2.2 Visualization, Debug & Benchmarking Topics

Because RViz2 cannot natively render custom `optimus_interfaces` messages, publish lightweight standard visualization projections alongside the core topics (`10–20 Hz`, `Reliable`, `Volatile`):

| Topic | Message Type | Frame ID | Producer | Purpose |
|---|---|---|---|---|
| `/environment/markers` | `visualization_msgs/msg/MarkerArray` | `odom` | `world_model_node` | Tape rails (`LINE_STRIP`), free/blocked lane strips, confirmed obstacle `CUBE`s + inflated keep-out wireframes, ID/distance text, `10.0 m` finish line |
| `/planning/path_viz` | `nav_msgs/msg/Path` | `odom` | `behavior_planner_node` | RViz-native projection of `LocalTrajectory.points[]` |
| `/perception/debug_image` | `sensor_msgs/msg/Image` | `camera_optical_frame` | `lane_detector_node` | Annotated camera view with detected tape fits, IPM overlay, and masked obstacle footprints |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | `odom` | Gazebo `OdometryPublisher` | **Evaluation, Gazebo mocks & PlotJuggler ONLY.** Never imported by `optimus_perception`/`optimus_planning`/`optimus_control` (`Best Effort`, Depth 5) |
| `/eval/tape_touches` | `std_msgs/msg/Int32` | — | `sim_evaluator_node` (`optimus_eval`) | Rising-edge outer boundary tape touch count (`Reliable`, Depth 10) |
| `/eval/center_tape_touches` | `std_msgs/msg/Int32` | — | `sim_evaluator_node` (`optimus_eval`) | Task 2 shared center-tape cross count (tracked separately from penalty) |
| `/eval/obstacle_collisions` | `std_msgs/msg/Int32` | — | `sim_evaluator_node` (`optimus_eval`) | Rising-edge obstacle collision count (`Reliable`, Depth 10) |
| `/eval/finished` | `std_msgs/msg/Bool` | — | `sim_evaluator_node` (`optimus_eval`) | Rising-edge finish-line flag (`true` once robot nose crosses `x = 10.0 m`) |
| `/eval/min_tape_clearance` | `std_msgs/msg/Float64` | — | `sim_evaluator_node` (`optimus_eval`) | Continuous minimum signed outer-tape clearance `[m]` |
| `/eval/min_obstacle_clearance` | `std_msgs/msg/Float64` | — | `sim_evaluator_node` (`optimus_eval`) | Continuous minimum signed obstacle clearance `[m]` (Task 2) |
| `/eval/elapsed_time` | `std_msgs/msg/Float64` | — | `sim_evaluator_node` / `hw_evaluator_node` | Active run elapsed clock `[s]` for live HUD display |

*(Evaluation reset service: `/eval/reset` (`std_srvs/srv/Trigger`) resets all `sim_evaluator_node` counters, clearances, timers, and rising-edge latches between timed simulation runs.)*

### 2.3 Explicit ROS 2 Jazzy QoS Compatibility Rules
- **RxO invariant:** A `RELIABLE` publisher connects to both `RELIABLE` and `BEST_EFFORT` subscribers, whereas a `BEST_EFFORT` publisher **silently drops 100% of samples** to a `RELIABLE` subscriber.
- **Custom perception subscribers (`lane_detector_node`, `obstacle_detector_node`):** Always subscribe with `SensorDataQoS` (`BEST_EFFORT`, `VOLATILE`, depth 5). This works seamlessly with both default-`RELIABLE` Gazebo bridges *and* `BEST_EFFORT` real camera drivers.
- **`ros_gz_image` (`image_bridge`):** Pass `-p qos:=sensor_data` so images publish `BEST_EFFORT` cleanly in simulation.
- **`ekf_node` (`/imu/data` and `/wheel/odom`):** In Jazzy, keep `ros_gz_bridge` publishing `/wheel/odom` as `RELIABLE` and verify `/imu/data` QoS compatibility on the live graph during L3 smoke tests via:
  ```bash
  ros2 topic info /imu/data -v
  ros2 topic info /camera/image_raw -v
  ros2 topic info /cmd_vel -v   # Confirm Publisher count == 1 (twist_mux only)
  ```
- **Late-joining `/mission/status`:** Use `RELIABLE` + `TRANSIENT_LOCAL` (depth 1) on both publisher and CLI/script subscribers so run-control scripts immediately see the current FSM state.

---

## 3. Coordinate Frames & TF Ownership (REP-103 / REP-105)

All body frames follow **REP-103** (`+x` forward, `+y` left, `+z` up). Optical camera frames follow **REP-103 optical convention** (`+z` forward, `+x` right, `+y` down).

```text
odom ──(dynamic: ekf_node ONLY)──▶ base_footprint ──(static: URDF)──▶ base_link
                                                                         ├── imu_link
                                                                         ├── camera_link ──(rpy -pi/2, 0, -pi/2)──▶ camera_optical_frame
                                                                         ├── left_wheel_link  (continuous joint)
                                                                         └── right_wheel_link (continuous joint)
```

- **Single dynamic TF owner:** `ekf_node` (`robot_localization`) is the **sole** broadcaster of `odom -> base_footprint`. Gazebo `DiffDrive`'s TF topic is never bridged.
- **Static transforms:** Broadcast solely by `robot_state_publisher` from the URDF/Xacro (`use_sim_time: true` in sim). Never duplicate static links with extra `static_transform_publisher` calls.
- **`base_footprint` origin:** Placed directly on the ground plane at the midpoint of the rear drive axle so pure angular rotation ($\omega$) occurs about `(0, 0)` with zero lateral ICR offset.

---

## 4. Structured Local World Model (`world_model_node` — Option B)

To satisfy PDF §5.3 (*Environment representation*) without heavy SLAM or Nav2 costmaps, `world_model_node` (located in `optimus_perception`) maintains a deterministic 3-part world model in `odom` and publishes it on `/environment/state` (`optimus_interfaces/EnvironmentState`):

1. **Vision-Anchored Lane Corridor (Road Geometry):**
   - Continuously updates a run-local origin `T_run_origin` (snapshotted on `/world_model/reset`) and smoothed track reference `(track_y_offset, track_heading)` in `odom` from `/perception/lane_state` + `/odometry/filtered` (using timestamp-matched `tf2` lookups at `LaneState.header.stamp`).
   - Tracks `num_lanes` (`1` for Task 1, `2` for Task 2), `lane_width` (`0.40 m`), `progress_s` along `track_heading`, and recent lane-detection confidence / tape-visibility flags (needed by `behavior_planner_node` for end-of-tape finish detection and heading-hold coasting).
2. **Persistent Tracked Obstacle List (Object-Level Map):**
   - Transforms raw per-frame `ObstacleArray` detections from `base_footprint` into `odom` via `tf2` at `ObstacleArray.header.stamp`.
   - Performs nearest-neighbor association, EMA smoothing, temporal confirmation (`hits >= min_confirm_frames`, e.g., `3`), and lane assignment (`LANE_RIGHT` / `LANE_LEFT` / `LANE_BOTH`).
   - Retains confirmed obstacles in `odom` after they exit the forward camera FOV so `behavior_planner_node` never cuts back early and clips an obstacle's rear corner.
3. **Drivable Corridor Semantics & RViz Projection:**
   - Computes `right_lane_blocked` / `left_lane_blocked` and exposes the full tracked obstacle geometry in `odom` so `behavior_planner_node` can construct per-point drivable `[left_bound, right_bound]` corridors along `LocalTrajectory.points[]`.
   - Projects the entire world model onto `/environment/markers` (`visualization_msgs/MarkerArray`) for RViz2 inspection and §8 code defense.

---

## 5. Command Arbitration & Safety Boundary (`twist_mux`)

- `motion_controller_node` publishes to `/cmd_vel_nav` (never directly to `/cmd_vel`).
- **Lane guard** (`optimus_control/lane_guard.hpp`): compares every robot corner, now and `lane_guard_horizon_s` ahead, with the tape edges in `left_bound`/`right_bound`. It slows down near a tape, crawls when a corner is or will be over it, and stops when the robot cannot recover. The clearance is published on `/control/lane_clearance`.
- `twist_mux` arbitrates inputs into the single `/cmd_vel` output:
  - **Lock:** `/safety/estop_active` (`priority: 255`, `timeout: 0.5 s` — missing heartbeat or `true` masks all motion inputs).
  - **Teleop:** `/cmd_vel_teleop` (`priority: 100`, `timeout: 0.5 s` — operator overrides autonomy during testing).
  - **Autonomy:** `/cmd_vel_nav` (`priority: 10`, `timeout: 0.25 s`).
- In Milestone 1 simulation, `motion_controller_node` also enforces its own `0.25 s` upstream staleness watchdog on `/planning/trajectory` and `/odometry/filtered`. In Milestone 2 hardware, the **firmware-layer MCU watchdog (`200 ms` silence → PWM = 0)** and a physical motor-power cutoff switch provide independent crash safety (see [`hardware_and_deferred.md`](./hardware_and_deferred.md)).

---

## 6. Two-Level Decoupling & Algorithm Swapping Pattern

Skip heavy C++ `pluginlib` boilerplate across a 7–8 student team. Enforce modularity at two clean levels:

1. **Node-Level Swapping (Cross-Language, Launch-Time):** Any subsystem can be swapped via launch arguments in `optimus_bringup` as long as it honors the frozen topic contracts in [`interfaces.md`](./interfaces.md) (e.g., swapping a Python prototype MPC node for a C++ LTV-MPC node on `/planning/trajectory → /cmd_vel_nav`).
2. **Wrapper-vs-Algorithm Separation (Inside Every Custom Package):**
   - **Thin ROS 2 Shell (`*_node`):** Subscriptions, publishers, `tf2`, parameters, QoS, timers, and diagnostics only.
   - **Pure Algorithm Core (`core/` or `include/`):** Zero `rclpy`/`rclcpp` imports. Plain structs/arrays in, plain results out (`LaneDetectorBase`, `ObstacleDetectorBase`, `LocalWorldModel`, `TrajectoryGeneratorBase`, `TrackerBase`).
   - **Payoff:** Every algorithm is unit-tested in milliseconds with `pytest`/`gtest` without starting Gazebo, and algorithms swap cleanly via YAML parameters.
