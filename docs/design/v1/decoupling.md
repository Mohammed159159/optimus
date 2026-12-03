You can make every subsystem hot-swappable without over-engineering the stack by combining **two decoupling patterns** and designing `optimus_interfaces` around **algorithm-agnostic seams**.

## 1. Two-Level Flexibility Pattern

Skip heavy C++ `pluginlib` boilerplate for a 7–8 student project—it forces everyone into one language and slows down iteration. Instead, use two lightweight levels of modularity:

1. **Node-Level Swapping (Cross-Language, Launch-Time):** Every subsystem communicates strictly through frozen `optimus_interfaces` and standard ROS 2 topics. Two teammates can write competing implementations (even one in Python and one in C++) as separate executables. Swapping algorithms is just changing a launch argument in `optimus_bringup` (e.g., selecting `obstacle_detector:=depth_roi` vs. `virtual_scan`, or `controller:=pid` vs. `pp`). 
2. **Wrapper-vs-Algorithm Separation (Inside Each Node):** Split every custom node into two files/modules:
* **ROS 2 Shell:** Handles subscriptions, publishers, TF lookups, parameters, QoS, and watchdog timers.
* **Pure Algorithm Core:** Zero `rclpy`/`rclcpp` imports. Takes plain data structures in, returns plain results out (e.g., `PIDController`, `StanleyController`, `PurePursuitController` sharing one abstract base interface).
* **Payoff:** You can unit-test every algorithm in milliseconds with `pytest`/`gtest` without launching Gazebo, and you can swap strategies via a single YAML parameter.



## 2. Designing Algorithm-Agnostic Seams (`optimus_interfaces`)

Flexibility lives or dies by what crosses the boundary between subsystems. If a message exposes *how* an algorithm works instead of *what* the vehicle needs to know, changing the algorithm breaks downstream nodes.

```mermaid
flowchart LR
    SIM["Sim / Hardware<br/>(Standard sensor_msgs & Twist)"]
    EST["State Estimation<br/>(Wheel Odom | EKF | UKF)"]
    LANE["Lane Perception<br/>(Threshold | IPM | Sliding Window)"]
    OBS["Obstacle Perception<br/>(Depth ROI | Virtual LaserScan)"]
    PLAN["Behavior & Local Planner<br/>(Step Offset | Cubic | Quintic)"]
    CTRL["Motion Controller<br/>(PID | Stanley | Pure Pursuit)"]

    SIM -->|"Raw Sensors"| EST
    SIM -->|"RGB + CameraInfo"| LANE
    SIM -->|"Depth + CameraInfo"| OBS
    EST -->|"nav_msgs/Odometry + TF"| PLAN
    EST -->|"nav_msgs/Odometry"| CTRL
    LANE -->|"optimus_interfaces/LaneState"| PLAN
    OBS -->|"optimus_interfaces/ObstacleArray"| PLAN
    PLAN -->|"optimus_interfaces/LocalTrajectory"| CTRL
    CTRL -->|"geometry_msgs/Twist"| SIM

```

To support multiple algorithms behind each boundary without rewriting neighbors, design the four seams as follows:

| Subsystem Seam                                 | Message Contract                                                                                                                                                                              | Why It Stays Algorithm-Agnostic                                                                                                                                                                                                                                                                                                                                               |
| ---------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **State Estimation $\rightarrow$ Downstream**  | Standard `nav_msgs/Odometry` on `/odometry/filtered` + `odom -> base_footprint` TF                                                                                                            | Downstream nodes never care whether `/odometry/filtered` comes from raw wheel odometry, `robot_localization` or anything else. Only one estimator runs at a time, and its publisher/TF toggle is controlled by launch config.                                                                                                                                                 |
| **Lane Perception $\rightarrow$ Planning**     | `optimus_interfaces/LaneState` (header, `lateral_error`, `heading_error`, `lane_width`, `confidence`, `left_detected`, `right_detected`, plus optional `centerline_points[]` in `base_footprint`) | Works identically for simple OpenCV row-centroid tracking, Hough line fitting, or bird's-eye IPM polynomial fitting. The planner consumes errors or centerline points without caring how pixels were processed.                                                                                                                                                               |
| **Obstacle Perception $\rightarrow$ Planning** | `optimus_interfaces/ObstacleArray` of `Obstacle` (header in `base_footprint`, `x`, `y`, `width`, `min_distance`, `confidence`)                                                                    | Keeps geometry separate from road semantics. Whether you use Depth ROI cropping, `depthimage_to_laserscan` clustering, or 3D point-cloud filtering, the output is just obstacle geometry in `base_footprint`. The planner maps `(x, y)` against lane boundaries to decide if a lane switch is needed.                                                                         |
| **Planning $\rightarrow$ Control**             | `optimus_interfaces/LocalTrajectory` (header, `mode`, `target_speed`, instantaneous `lateral_error` & `heading_error`, plus a dense `waypoints[]` array in `base_footprint`)                      | **This is the most important seam.** During lane keeping, the planner emits a straight/curved centerline; during a lane switch, it emits a smooth 40 cm S-curve (step, cubic, or quintic). PID reads `(lateral_error, heading_error)`, Stanley reads the nearest waypoint + tangent, and Pure Pursuit picks the waypoint at lookahead $L_d$—all from the exact same message.  |

See [[interfaces]] for full description. One question: is this custom interface rock solid or is there an already standard thing that is better to use, without overengineering
## 3. Workspace Structure & Experimentation Workflow

Organizing the colcon workspace into thin, role-aligned packages lets teammates experiment on separate branches with zero merge conflicts:

* **`optimus_interfaces`**: Only `.msg` and `.srv` files. Freeze early and review changes carefully since every package depends on it.
* **`optimus_description`**: Robot URDF/Xacro, sensor frames, and physical parameters.
* **`optimus_simulation`**: Gazebo worlds (Task 1 straight 10 m lane, Task 2 two-lane with obstacles at 4 m and 8 m), bridge configs, and spawn launch files.
* **`optimus_estimation`**: `robot_localization` EKF YAML profiles plus any custom estimator nodes.
* **`optimus_perception`**: Separate lane and obstacle wrapper nodes with pluggable algorithm modules.
* **`optimus_planning`**: Task 1 / Task 2 FSM and swappable trajectory generators.
* **`optimus_control`**: Controller wrapper node with swappable tracking strategies + velocity/acceleration limiter.
* **`optimus_bringup`**: Master launch files, per-algorithm YAML configs, and RViz2 layouts.

**Built-In Benchmarking Bonus:** Because every algorithm plugs into the same topics, you can record one simulation run with `rosbag2` (raw sensors + ground-truth pose from Gazebo) and replay it offline against different perception and state-estimation nodes. For planning and control, running identical Task 1/Task 2 Gazebo launches with different launch flags lets you log completion time, max lateral error, and tape-touch count in PlotJuggler—giving you clean A/B comparison plots directly for the Performance Analysis section of the technical report.

## 4. Two Humble-Specific Choices to Lock Now

On **ROS 2 Humble** (Ubuntu 22.04), `geometry_msgs/Twist` (unstamped) is the default across `diff_drive_controller` and `ros_gz_bridge`, and every node must respect `use_sim_time:=true` during simulation. Before we finalize the exact `optimus_interfaces` fields and package skeleton:

1. **Gazebo Variant on Humble:** Are you standardizing on **Gazebo Fortress (`ros_gz`)** (recommended, actively supported on Humble) or **Gazebo Classic 11 (`gazebo_ros_pkgs`)**?
2. **Implementation Language Policy:** Do you want pure **Python (`rclpy`)** across the custom nodes for fast team iteration, or a **Python/C++ split** (e.g., Python for perception/planning, C++ for control/estimation)?
