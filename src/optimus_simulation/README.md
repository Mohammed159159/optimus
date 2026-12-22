# `optimus_simulation`

Gazebo Harmonic (`gz` / `ros_gz`) and MuJoCo (`sim_backend:=mujoco`) simulation environments, `ros_gz` bridges, `twist_mux` command arbitration, and dev-only mock harnesses for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/design/v2/simulation_and_workspace.md`](../../docs/design/v2/simulation_and_workspace.md) and [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md).

---

## 1. Launch & Architecture (`launch/sim.launch.py`)

`sim.launch.py` launches the selected physics/rendering backend (`sim_backend:=gazebo` by default, or `sim_backend:=mujoco`), spawns `optimus` from `optimus_description`, exposes identical ROS 2 sensor/odometry/control topics, arbitrates velocity commands via `twist_mux`, and optionally launches `sim_evaluator_node` and `sim_hud_node` from `optimus_eval`.

```bash
# Gazebo Harmonic (default)
ros2 launch optimus_simulation sim.launch.py task:=2 headless:=false

# MuJoCo backend (requires ./scripts/setup_mujoco_env.sh)
ros2 launch optimus_simulation sim.launch.py task:=2 sim_backend:=mujoco headless:=false
```

### Launch Arguments

| Argument | Default | Description |
|---|---|---|
| `sim_backend` | `gazebo` | Simulation backend (`gazebo` = Gazebo Harmonic + `ros_gz`, `mujoco` = `mujoco_sim_node`) |
| `task` | `1` | Competition task world (`1` = single lane, `2` = two-lane with obstacles) |
| `headless` | `false` | Run simulator headless without GUI (`-r -s` in Gazebo; offscreen `MUJOCO_GL` in MuJoCo) |
| `use_sim_time` | `true` | Use simulation `/clock` time across all nodes |
| `enable_evaluator` | `true` | Run ground-truth `sim_evaluator_node` from `optimus_eval` |
| `enable_hud` | `true` | Launch PyQt5 `sim_hud_node` scoreboard (automatically disabled when `headless:=true`) |
| `spawn_x` | `0.0` | Initial spawn X in world [m] |
| `spawn_y` | `0.0` | Initial spawn Y in world [m] |
| `spawn_yaw` | `0.0` | Initial spawn yaw in world [rad] |

*(Note: `spawn_robot_node` spawns `optimus` at `z = 0.01` m in Gazebo.)*

---

## 2. Simulation Worlds (`worlds/`)

Both backends use a `1 ms` physics step (`0.001 s`), `real_time_factor: 1.0`, REP-103 coordinates (`+x` forward, `+y` left), and identical track/obstacle layouts starting at `(x=0.0, y=0.0, yaw=0.0)`:

| Gazebo SDF (`sim_backend:=gazebo`) | MuJoCo MJCF (`sim_backend:=mujoco`) | Task | Track & Obstacle Layout |
|---|---|---|---|
| [`worlds/task1_world.sdf`](worlds/task1_world.sdf) | [`worlds/mujoco/task1_world.xml`](worlds/mujoco/task1_world.xml) | Task 1 | Single-lane track (`task1_lane_tapes`): centerline `y = 0.0 m`, `40 cm` wide, `x = -0.5..10.5 m` |
| [`worlds/task2_world.sdf`](worlds/task2_world.sdf) | [`worlds/mujoco/task2_world.xml`](worlds/mujoco/task2_world.xml) | Task 2 | Two-lane track (`task2_lane_tapes`): right lane `y = 0.0 m`, left lane `y = +0.40 m`, `x = -0.5..10.5 m`, with obstacles in right (`x = 4.0, y = 0.0`) and left (`x = 8.0, y = 0.40`) lanes |

---

## 3. Gazebo Bridges (`ros_gz_bridge` & `ros_gz_image`)

When `sim_backend:=gazebo`, bridging is split into two nodes so `/clock` and `/cmd_vel` never experience image-serialization jitter:

1. **`ros_gz_parameter_bridge`** ([`config/bridge_config.yaml`](config/bridge_config.yaml)) — bridges scalar/odometry/IMU/metadata topics using native `gz.msgs.*` types:

| ROS 2 Topic | ROS 2 Type | Gazebo Type | Direction |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | `GZ_TO_ROS` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `gz.msgs.Twist` | `ROS_TO_GZ` |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | `GZ_TO_ROS` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `gz.msgs.IMU` | `GZ_TO_ROS` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `gz.msgs.CameraInfo` | `GZ_TO_ROS` |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | `GZ_TO_ROS` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `gz.msgs.Model` | `GZ_TO_ROS` |

> **TF Rule:** Gazebo's `/tf` is **never** bridged; `optimus_estimation` (`ekf_filter_node` or `wheel_odom_estimator_node`) is the sole `odom -> base_footprint` TF broadcaster.

2. **`ros_gz_image_bridge`** (`ros_gz_image/image_bridge`) — bridges `/camera/image` and `/camera/depth_image` with `qos: 'sensor_data'` and remaps them to canonical ROS 2 topics:
   - `/camera/image` → `/camera/image_raw` *(plus `compressed` and `theora`)*
   - `/camera/depth_image` → `/camera/depth/image_raw` *(plus `compressed` and `compressedDepth`)*

---

## 4. MuJoCo Backend (`mujoco_sim_core.py` & `mujoco_sim_node`)

When `sim_backend:=mujoco`, `sim.launch.py` replaces Gazebo and the `ros_gz` bridges with `mujoco_sim_node` while keeping `robot_state_publisher`, `twist_mux`, `sim_evaluator_node`, and `sim_hud_node` unchanged:

- **Core/ROS 2 split:** Pure-Python [`mujoco_sim_core.py`](scripts/mujoco_sim_core.py) (zero ROS 2 imports; L1 unit-testable) attaches `optimus_description/mjcf/optimus.xml` into `worlds/mujoco/task{1,2}_world.xml` via `mujoco.MjSpec`, computes differential-drive wheel targets from `(v, ω)`, steps physics (`1 ms`), integrates RK2 wheel odometry, synthesizes noisy IMU data, and renders `640×480` RGB (`rgb8`) and metric depth (`32FC1`, `0.10–10.0 m`) frames.
- **ROS 2 interface parity:** [`mujoco_sim_node`](scripts/mujoco_sim_node.py) runs a single GL-owning simulation thread publishing `/clock`, `/wheel/odom` (`50 Hz`), `/ground_truth/odom` (`50 Hz`), `/joint_states` (`50 Hz`), `/imu/data` (`100 Hz`), `/camera/image_raw`, `/camera/depth/image_raw`, and `/camera/camera_info` (`30 Hz`), while subscribing to `/cmd_vel`. Like Gazebo, it **never** publishes `/tf`.
- **Pose reset service:** Serves `/sim/reset_pose` (`std_srvs/srv/Trigger`) to reset `qpos`/`qvel` and odometry back to `(spawn_x, spawn_y, spawn_yaw)` in-memory via `mj_forward`.
- **Headless vs. GUI OpenGL:** Headed runs (`headless:=false`) open `mujoco.viewer.launch_passive`; headless runs (`headless:=true`) default to `MUJOCO_GL=egl` with automatic `osmesa` fallback when EGL is unavailable.

---

## 5. Velocity Arbitration (`twist_mux`)

`twist_mux` ([`config/twist_mux.yaml`](config/twist_mux.yaml)) arbitrates all velocity inputs and outputs the winning command on `/cmd_vel`. `use_stamped: false` is required because the Jazzy release defaults to `TwistStamped`, while every node here uses plain `Twist`:

| Input / Lock | Topic | Priority | Timeout [s] | Role |
|---|---|---|---|---|
| **Topic** `navigation` | `/cmd_vel_nav` | `10` | `0.25` | Autonomous controller (`optimus_control`) |
| **Topic** `teleop` | `/cmd_vel_teleop` | `100` | `0.5` | Manual teleop & `mock_controller_node` |
| **Lock** `estop` | `/safety/estop_active` | `255` | `0.5` | Safety E-stop lock (`true` zeros `/cmd_vel`) |

---

## 6. Dev-Only Mock & Verifier Nodes (`scripts/`)

> **Dev-only guardrail:** These nodes exist solely to unblock parallel `dev_mode` development and automated L3 Gazebo benches in [`sim_bringup.launch.py`](../optimus_bringup/launch/sim_bringup.launch.py). They are **never** launched in `dev_mode:=disabled` or deployed on physical hardware.

| Executable | Replaces / Role | Key Contracts (Topics / Services) | Used In `dev_mode` |
|---|---|---|---|
| [`mock_environment_node`](scripts/mock_environment_node.py) | Perception (`world_model_node`) | Subscribes `/ground_truth/odom`; publishes `/environment/state` (`20 Hz`, Task 2 obstacles at `x=3.90, y=0.0` & `x=7.90, y=0.40`, tape-end loss); serves `/world_model/reset` | `planning_only` |
| [`mock_trajectory_node`](scripts/mock_trajectory_node.py) | Planning (`behavior_planner_node`) | Publishes static 10.5 m `/planning/trajectory` (Task 1 straight or Task 2 quintic double S-curve) & `/mission/status` (`20 Hz`); serves `/mission/start`, `/mission/stop`, `/mission/reset` | `control_only`, `estimation_only` |
| [`mock_controller_node`](scripts/mock_controller_node.py) | Control (`motion_controller_node`) | Subscribes `/planning/trajectory`, `/mission/status`, and `pose_topic` (default `/ground_truth/odom`); drives `/cmd_vel_teleop`; holds `/safety/estop_active` `false`; optional `auto_start` on `/mission/start` | `planning_only` *(when `mock_controller:=true`)*, `estimation_only` |
| [`gt_odom_shim_node`](scripts/gt_odom_shim_node.py) | Estimation (`ekf_filter_node`) | Relays `/ground_truth/odom` → `/odometry/filtered` (`Reliable`) | `control_only`, `planning_only` *(when `odom_source:=ground_truth`)* |
| [`l3_trace_node`](scripts/l3_trace_node.py) | Planning L3 observer | Subscribes `/mission/status` & `/planning/trajectory`; prints state/mode transitions and emits `L3 VERDICT: PASS\|FAIL` | `planning_only` *(when `trace:=true`)* |
| [`l3_estimation_verifier_node`](scripts/l3_estimation_verifier_node.py) | Estimation L3 observer | Compares `/odometry/filtered` vs `/ground_truth/odom`, checks `odom -> base_footprint` TF, covariances, and `/set_pose` reset; emits `L3 ESTIMATION VERDICT: PASS\|FAIL` | `estimation_only` *(when `trace:=true`)* |
