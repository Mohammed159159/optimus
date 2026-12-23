# `optimus_bringup`

Simulation and hardware launch orchestration, `supervisor_node` (shared reset & software E-stop), and speed profile presets for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md) and [`docs/design/v2/operator_workflow.md`](../../docs/design/v2/operator_workflow.md).

---

## 1. Master Launch (`launch/sim_bringup.launch.py`)

`sim_bringup.launch.py` is the single entry point for running the full autonomy stack (`dev_mode:=disabled`) or isolated subsystem dev benches in Gazebo Harmonic (`sim_backend:=gazebo`, default) or MuJoCo (`sim_backend:=mujoco`).

```bash
# Full autonomy stack (default: task:=1, profile:=safe, dev_mode:=disabled, sim_backend:=gazebo)
ros2 launch optimus_bringup sim_bringup.launch.py task:=2 profile:=safe

# Full stack on MuJoCo backend
ros2 launch optimus_bringup sim_bringup.launch.py task:=2 profile:=safe sim_backend:=mujoco

# Planning L3 bench with EKF odometry and RViz2
ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=planning_only odom_source:=ekf rviz:=true
```

### `dev_mode` Isolation Matrix

Any value outside the 6 valid modes raises a fail-fast `RuntimeError`.

| `dev_mode` | Subsystems & Nodes Launched | Use Case |
|---|---|---|
| **`disabled`** *(default)* | `sim` + `estimation` + `perception` + `planning` + `control` + `supervisor_node` | Full integration & benchmarking (zero mocks) |
| **`control_only`** | `sim` + `odom_launch` (`gt_odom_shim_node` or `estimation`) + `mock_trajectory_node` + `control` + `supervisor_node` | Tune tracking & speed profiles without Planning/Perception |
| **`planning_only`** | `sim` + `odom_launch` + `mock_environment_node` + `planning` + `supervisor_node` + *(optional)* `mock_controller_node` + *(optional)* `l3_trace_node` | Planning L3 FSM & lane-switch verification |
| **`estimation_only`** | `sim` + `estimation` + `mock_trajectory_node` + `mock_controller_node` + `supervisor_node` + *(optional)* `l3_estimation_verifier_node` | Benchmark `ekf_rl` vs `wheel_only` against `/ground_truth/odom` |
| **`perception_sim`** | `sim` + `estimation` + `perception` + `supervisor_node` | Live Gazebo perception tuning (drive via `/cmd_vel_teleop`) |
| **`perception_bag`** | `perception` only *(pair with `scripts/replay_bag.sh`)* | Offline bag replay tuning |

### Launch Arguments

| Argument | Default | Options / Description |
|---|---|---|
| `sim_backend` | `gazebo` | Simulation backend (`gazebo \| mujoco`), forwarded to `sim.launch.py` and `supervisor_node` |
| `dev_mode` | `disabled` | `disabled \| control_only \| planning_only \| estimation_only \| perception_sim \| perception_bag` |
| `task` | `1` | Competition task (`1` = single lane, `2` = two-lane with obstacles) |
| `profile` | `safe` | Speed profile preset (`safe \| fast \| turbo`); loads `config/profiles/<profile>.yaml` |
| `odom_source` | `ground_truth` | Dev-mode odometry feed (`ground_truth` = `gt_odom_shim_node`, `ekf` = `optimus_estimation`) |
| `headless` | `false` | Run simulator headless without GUI |
| `rviz` | `false` | Launch `rviz2` alongside simulation |
| `rviz_config` | `""` | RViz2 config path or filename in `optimus_eval/rviz` (defaults to `e2e_debug.rviz`) |
| `enable_hud` | `true` | Launch PyQt5 `sim_hud_node` scoreboard (disabled when `headless:=true`) |
| `enable_evaluator` | `true` | Run ground-truth `sim_evaluator_node` |
| `use_sim_time` | `true` | Use simulation `/clock` time across all nodes |
| `auto_start` | `true` | Dev benches: `mock_controller_node` auto-calls `/mission/start` when planner is ready |
| `mock_controller` | `true` | `planning_only`: drive via `mock_controller_node` instead of real control |
| `trace` | `true` | Run `l3_trace_node` (`planning_only`) or `l3_estimation_verifier_node` (`estimation_only`) |
| `estimator` | `ekf_rl` | State estimator backend (`ekf_rl \| wheel_only \| custom_ekf`) |
| `lane_algo` | `ipm_sliding_window` | Lane algorithm (`threshold_centroid \| ipm_sliding_window`) |
| `obstacle_algo` | `depth_roi` | Obstacle algorithm (`depth_roi \| virtual_scan`) |
| `planner_algo` | `quintic_spline` | Planner algorithm (`step_offset \| cubic_spline \| quintic_spline`) |
| `controller` | `pure_pursuit` | Controller backend (`pid \| stanley \| pure_pursuit \| mpc`) |

---

## 2. Hardware Launch (`launch/hw_bringup.launch.py`)

Runs the stack on the robot with an ESP32 (micro-ROS over serial) and a RealSense D435i. Install dependencies first with [`scripts/setup_jetson_env.sh`](../../scripts/README.md), which also makes new terminals load everything by themselves.

```bash
# Wheels lifted: sensors, odometry and EKF only
ros2 launch optimus_bringup hw_bringup.launch.py autonomy:=false

# Full stack
ros2 launch optimus_bringup hw_bringup.launch.py task:=1 profile:=safe serial_port:=/dev/ttyUSB0
```

**Keep the robot still for about 2 s after launch** while the gyro bias is measured. `/wheel/odom` is held back until then, so the planner cannot reach `READY` early.

| Source | Node | Output |
|---|---|---|
| ESP32 `JointState` | `joint_state_odom_node` | `/wheel/odom` |
| D435i IMU (`/camera/imu`, optical axes) | `imu_frame_node` | `/imu/data` in `base_footprint`, bias removed |
| D435i colour and aligned depth | `realsense2_camera` ([`config/realsense.yaml`](config/realsense.yaml)) | `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` |

### ESP32 Firmware Contract

- **Publish `sensor_msgs/JointState`** on `/wheel_states` (or set `joint_state_topic`). Fill `name` with `left_wheel_joint` and `right_wheel_joint` (or set `left_joint` / `right_joint`). Use radians and rad/s, positive when driving forward. Velocity is used if present, otherwise it is derived from position.
- **Subscribe to `/wheel_cmd`** (`std_msgs/Float32MultiArray`, `[left, right]` in rad/s) and run the wheel PID. `wheel_command_node` (`optimus_control`) converts `/cmd_vel` into it, scaling both wheels together above `max_wheel_speed`.
- **Stop the motors if `/wheel_cmd` goes silent** (500 ms in the current firmware). `twist_mux` goes silent rather than sending zeros when the E-stop locks, so `wheel_command_node` sends zeros once `/cmd_vel` has been silent for 200 ms; the firmware timeout covers a crash of that node or a lost link.
- **Sync the clock** with `rmw_uros_sync_session()`. Without it, odometry uses arrival time and wheel TF is unavailable.

### Main Arguments

| Argument | Default | Description |
|---|---|---|
| `autonomy` | `true` | `false` skips perception, planning and control |
| `serial_port`, `serial_baud` | `/dev/ttyUSB0`, `115200` | micro-ROS agent connection |
| `wheel_radius`, `wheel_separation` | `0.0418`, `0.273` | From the CAD; check on the robot [m] |
| `max_wheel_speed` | `24.0` | Firmware wheel speed limit [rad/s], about `1.0 m/s` with the default radius |
| `camera_x`, `camera_y`, `camera_z`, `camera_pitch_deg` | `0.292`, `0.0325`, `0.153`, `18.0` | Position of the **colour lens** [m, deg], applied to both the URDF and perception |
| `manage_estop` | `true` | Set `false` if the ESP32 publishes `/safety/estop_active`; one of them must, or `twist_mux` stays locked |

Run with `--show-args` for the full list.

### Operator PC

`hw_bringup.launch.py` starts the robot stack only. Watch and control the run (arcade HUD and RViz) from an operator PC with [`optimus_operator`](../optimus_operator/README.md).

---

## 3. Reset, Speed Profile & E-Stop Supervisor (`supervisor_node`)

[`supervisor_node.py`](optimus_bringup/supervisor_node.py) runs under a `MultiThreadedExecutor` (`num_threads=4`) with a `MutuallyExclusiveCallbackGroup` for `/optimus/reset_run` and a `ReentrantCallbackGroup` for outgoing service clients, preventing service deadlocks.

### Ordered `/optimus/reset_run` (`std_srvs/srv/Trigger`)

Calling `/optimus/reset_run` executes the following sequence strictly in order (skipping unavailable services cleanly):

1. **`/mission/stop`** (`std_srvs/srv/Trigger`) — halt active mission
2. **Simulator `set_pose`** *(when `sim_mode:=true`)* — routes by `sim_backend`:
   - `gazebo`: calls `/world/task<task>_world/set_pose` via `gz service` to snap `robot_name` back to `(spawn_x, spawn_y, spawn_z, spawn_yaw)` + `0.1 s` settle
   - `mujoco`: calls `/sim/reset_pose` (`std_srvs/srv/Trigger`) on `mujoco_sim_node` + `0.1 s` settle
3. **`/set_pose`** (`robot_localization/srv/SetPose`) — reset EKF pose in `odom` + `0.15 s` settle so `/odometry/filtered` updates before world-model reset
4. **`/world_model/reset`** (`std_srvs/srv/Trigger`) — snapshot fresh run origin and clear perception buffers
5. **`/eval/reset`** (`std_srvs/srv/Trigger`) — reset evaluator metrics
6. **`/mission/reset`** (`std_srvs/srv/Trigger`) — return mission FSM to `READY` and clear `_estop_active`

### Speed Profiles

`supervisor_node` owns the speed profiles in [`config/profiles/`](config/profiles/) (`safe`, `fast`, `turbo`), so they exist only where the stack runs. The launch files load the chosen `profile` into the planner and controller at startup and pass it to `supervisor_node`.

- **Switch live** by setting the `profile` parameter, as the HUD buttons do:
  ```bash
  ros2 param set /supervisor_node profile fast
  ```
  The supervisor loads the YAML ([`profiles.py`](optimus_bringup/profiles.py)) and sets it on `/behavior_planner_node` and `/motion_controller_node`. The change is accepted only once they have applied it. A node that is not running (dev modes) is skipped; an unknown profile, a running node that rejects a value or does not answer, or neither node running rejects the change with the reason.
- **Active profile** is published on `/optimus/profile` (`std_msgs/String`, `TRANSIENT_LOCAL`).

### `/safety/estop_active` Management

When `manage_estop` is `true`, `supervisor_node` subscribes to `/mission/status` (`TRANSIENT_LOCAL`) and publishes `std_msgs/msg/Bool` on `/safety/estop_active` at `estop_rate_hz` (`10.0 Hz`):

- **Locked (`true`):** `STATE_STOPPED` or `STATE_ERROR`
- **Unlocked (`false`):** Boot default, `STATE_READY`, `STATE_FOLLOW_RIGHT`, `STATE_SWITCH_LEFT`, `STATE_FOLLOW_LEFT`, `STATE_SWITCH_RIGHT`, `STATE_FINISH`, and after `/optimus/reset_run`
- **Preserved:** `STATE_IDLE` retains the current E-stop state

*(In `estimation_only`, and in `planning_only` when `mock_controller:=true`, `sim_bringup.launch.py` sets `manage_estop:=false` because `mock_controller_node` publishes `/safety/estop_active` directly. This is a software stop only; it does not replace a physical power cutoff.)*

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `sim_mode` | `true` | Teleport the simulated robot on reset |
| `sim_backend` | `'gazebo'` | Active simulator backend (`'gazebo'` or `'mujoco'`); routes reset to `gz` `set_pose` or `/sim/reset_pose` |
| `manage_estop` | `true` | Publish `/safety/estop_active` |
| `task` | `1` | Active task (`1` or `2`), selects `/world/task<task>_world/set_pose` |
| `robot_name` | `'optimus'` | Gazebo entity name for reset teleport |
| `spawn_x`, `spawn_y`, `spawn_z`, `spawn_yaw` | `0.0, 0.0, 0.01, 0.0` | Reset target pose |
| `estop_rate_hz` | `10.0` | `/safety/estop_active` publish rate [Hz] |
| `profile` | `'safe'` | Active speed profile; set it to switch live (see [Speed Profiles](#speed-profiles)) |

---

## 4. Speed Profile Presets (`config/profiles/`)

`sim_bringup.launch.py` passes `config/profiles/<profile>.yaml` into both `planning.launch.py` and `control.launch.py` (`profile_params_file`). Each YAML uses leading-slash node FQNs (`/behavior_planner_node`, `/motion_controller_node`) so the same files work at launch time and for live switching through `supervisor_node` (HUD buttons, `scripts/run.sh` `[p]`; see [Speed Profiles](#speed-profiles)):

| Profile | `/behavior_planner_node` `target_speed` [m/s] | `/motion_controller_node` `v_max` [m/s] | `omega_max` [rad/s] | `a_max` [m/s²] | `alpha_max` [rad/s²] | File |
|---|---|---|---|---|---|---|
| **`safe`** *(default)* | `0.85` | `0.90` | `2.20` | `1.40` | `4.50` | [`safe.yaml`](config/profiles/safe.yaml) |
| **`fast`** | `1.40` | `1.50` | `3.00` | `2.20` | `6.50` | [`fast.yaml`](config/profiles/fast.yaml) |
| **`turbo`** | `1.85` | `2.00` | `3.80` | `2.80` | `8.50` | [`turbo.yaml`](config/profiles/turbo.yaml) |

---

## 5. Verification

Run unit tests for `supervisor_node` pure helper logic ([`test/test_supervisor_logic.py`](test/test_supervisor_logic.py)):

```bash
source /opt/ros/jazzy/setup.bash
colcon test --packages-select optimus_bringup --pytest-args test/test_supervisor_logic.py
colcon test-result --test-result-base build/optimus_bringup --verbose
```
