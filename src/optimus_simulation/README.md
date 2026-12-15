# `optimus_simulation`

Gazebo Fortress (`ign` / `ros_gz`) simulation environment, `ros_gz` bridges, `twist_mux` command arbitration, and dev-only mock harnesses for the **Optimus** ROS 2 Humble AMR stack, following [`docs/design/v2/simulation_and_workspace.md`](../../docs/design/v2/simulation_and_workspace.md) and [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md).

---

## 1. Launch & Architecture (`launch/sim.launch.py`)

`sim.launch.py` starts the Gazebo Fortress server/GUI, spawns the `optimus` robot from `/robot_description` (`optimus_description/launch/description.launch.py`), bridges sensors and `/clock`, arbitrates velocity commands via `twist_mux`, and optionally launches `sim_evaluator_node` and `sim_hud_node` from `optimus_eval`.

```bash
ros2 launch optimus_simulation sim.launch.py task:=2 headless:=false
```

### Launch Arguments

| Argument | Default | Description |
|---|---|---|
| `task` | `1` | Competition task world (`1` = single lane, `2` = two-lane with obstacles) |
| `headless` | `false` | Run Gazebo Fortress server headless (`-r -s`) without GUI |
| `use_sim_time` | `true` | Use simulation `/clock` time across all nodes |
| `enable_evaluator` | `true` | Run ground-truth `sim_evaluator_node` from `optimus_eval` |
| `enable_hud` | `true` | Launch PyQt5 `sim_hud_node` scoreboard (automatically disabled when `headless:=true`) |
| `spawn_x` | `0.0` | Initial spawn X in world [m] |
| `spawn_y` | `0.0` | Initial spawn Y in world [m] |
| `spawn_yaw` | `0.0` | Initial spawn yaw in world [rad] |

*(Note: `spawn_robot_node` spawns `optimus` at `z = 0.01` m.)*

---

## 2. Gazebo Fortress Worlds (`worlds/`)

Both worlds use a `1 ms` physics step (`max_step_size: 0.001`, `real_time_factor: 1.0`), OGRE2 (`ogre2`) rendering, and the required Gazebo Fortress system plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Imu`, `Sensors`). Both follow REP-103 (`+x` forward, `+y` left) with the robot starting at `(x=0.0, y=0.0, yaw=0.0)`:

| World File | Task | Track & Obstacle Layout |
|---|---|---|
| [`worlds/task1_world.sdf`](worlds/task1_world.sdf) | Task 1 | Single-lane track (`task1_lane_tapes`): centerline `y = 0.0 m`, `40 cm` wide, `x = -0.5..10.5 m` |
| [`worlds/task2_world.sdf`](worlds/task2_world.sdf) | Task 2 | Two-lane track (`task2_lane_tapes`): right lane `y = 0.0 m`, left lane `y = +0.40 m`, `x = -0.5..10.5 m`, with obstacles in right and left lanes |

---

## 3. Bridges (`ros_gz_bridge` & `ros_gz_image`)

Bridging is split into two nodes so `/clock` and `/cmd_vel` never experience image-serialization jitter:

1. **`ros_gz_parameter_bridge`** ([`config/bridge_config.yaml`](config/bridge_config.yaml)) — bridges scalar/odometry/IMU/metadata topics using native `ignition.msgs.*` types:

| ROS 2 Topic | ROS 2 Type | Gazebo Type | Direction |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `ignition.msgs.Clock` | `GZ_TO_ROS` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `ignition.msgs.Twist` | `ROS_TO_GZ` |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | `ignition.msgs.Odometry` | `GZ_TO_ROS` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `ignition.msgs.IMU` | `GZ_TO_ROS` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `ignition.msgs.CameraInfo` | `GZ_TO_ROS` |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | `ignition.msgs.Odometry` | `GZ_TO_ROS` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `ignition.msgs.Model` | `GZ_TO_ROS` |

> **TF Rule:** Gazebo's `/tf` is **never** bridged; `optimus_estimation` (`ekf_filter_node` or `wheel_odom_estimator_node`) is the sole `odom -> base_footprint` TF broadcaster.

2. **`ros_gz_image_bridge`** (`ros_gz_image/image_bridge`) — bridges `/camera/image` and `/camera/depth_image` with `qos: 'sensor_data'` and remaps them to canonical ROS 2 topics:
   - `/camera/image` → `/camera/image_raw` *(plus `compressed` and `theora`)*
   - `/camera/depth_image` → `/camera/depth/image_raw` *(plus `compressed` and `compressedDepth`)*

---

## 4. Velocity Arbitration (`twist_mux`)

`twist_mux` ([`config/twist_mux.yaml`](config/twist_mux.yaml)) arbitrates all velocity inputs and outputs the winning command on `/cmd_vel`:

| Input / Lock | Topic | Priority | Timeout [s] | Role |
|---|---|---|---|---|
| **Topic** `navigation` | `/cmd_vel_nav` | `10` | `0.25` | Autonomous controller (`optimus_control`) |
| **Topic** `teleop` | `/cmd_vel_teleop` | `100` | `0.5` | Manual teleop & `mock_controller_node` |
| **Lock** `estop` | `/safety/estop_active` | `255` | `0.5` | Safety E-stop lock (`true` zeros `/cmd_vel`) |

---

## 5. Dev-Only Mock & Verifier Nodes (`scripts/`)

> **Dev-only guardrail:** These nodes exist solely to unblock parallel `dev_mode` development and automated L3 Gazebo benches in [`sim_bringup.launch.py`](../optimus_bringup/launch/sim_bringup.launch.py). They are **never** launched in `dev_mode:=disabled` or deployed on physical hardware.

| Executable | Replaces / Role | Key Contracts (Topics / Services) | Used In `dev_mode` |
|---|---|---|---|
| [`mock_environment_node`](scripts/mock_environment_node.py) | Perception (`world_model_node`) | Subscribes `/ground_truth/odom`; publishes `/environment/state` (`20 Hz`, Task 2 obstacles at `x=3.90, y=0.0` & `x=7.90, y=0.40`, tape-end loss); serves `/world_model/reset` | `planning_only` |
| [`mock_trajectory_node`](scripts/mock_trajectory_node.py) | Planning (`behavior_planner_node`) | Publishes static 10.5 m `/planning/trajectory` (Task 1 straight or Task 2 quintic double S-curve) & `/mission/status` (`20 Hz`); serves `/mission/start`, `/mission/stop`, `/mission/reset` | `control_only`, `estimation_only` |
| [`mock_controller_node`](scripts/mock_controller_node.py) | Control (`motion_controller_node`) | Subscribes `/planning/trajectory`, `/mission/status`, and `pose_topic` (default `/ground_truth/odom`); drives `/cmd_vel_teleop`; holds `/safety/estop_active` `false`; optional `auto_start` on `/mission/start` | `planning_only` *(when `mock_controller:=true`)*, `estimation_only` |
| [`gt_odom_shim_node`](scripts/gt_odom_shim_node.py) | Estimation (`ekf_filter_node`) | Relays `/ground_truth/odom` → `/odometry/filtered` (`Reliable`) | `control_only`, `planning_only` *(when `odom_source:=ground_truth`)* |
| [`l3_trace_node`](scripts/l3_trace_node.py) | Planning L3 observer | Subscribes `/mission/status` & `/planning/trajectory`; prints state/mode transitions and emits `L3 VERDICT: PASS\|FAIL` | `planning_only` *(when `trace:=true`)* |
| [`l3_estimation_verifier_node`](scripts/l3_estimation_verifier_node.py) | Estimation L3 observer | Compares `/odometry/filtered` vs `/ground_truth/odom`, checks `odom -> base_footprint` TF, covariances, and `/set_pose` reset; emits `L3 ESTIMATION VERDICT: PASS\|FAIL` | `estimation_only` *(when `trace:=true`)* |
