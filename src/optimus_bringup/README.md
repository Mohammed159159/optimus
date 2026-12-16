# `optimus_bringup`

Master simulation launch orchestration, `supervisor_node` (shared reset & simulation E-stop), and speed profile presets for the **Optimus** ROS 2 Humble AMR stack, following [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md) and [`docs/design/v2/operator_workflow.md`](../../docs/design/v2/operator_workflow.md).

---

## 1. Master Launch (`launch/sim_bringup.launch.py`)

`sim_bringup.launch.py` is the single entry point for running the full autonomy stack (`dev_mode:=disabled`) or isolated subsystem dev benches in Gazebo Fortress (`sim_backend:=gazebo`, default) or MuJoCo (`sim_backend:=mujoco`).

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

## 2. Reset & Sim E-Stop Supervisor (`supervisor_node`)

[`supervisor_node.py`](optimus_bringup/supervisor_node.py) runs under a `MultiThreadedExecutor` (`num_threads=4`) with a `MutuallyExclusiveCallbackGroup` for `/optimus/reset_run` and a `ReentrantCallbackGroup` for outgoing service clients, preventing service deadlocks.

### Ordered `/optimus/reset_run` (`std_srvs/srv/Trigger`)

Calling `/optimus/reset_run` executes the following sequence strictly in order (skipping unavailable services cleanly):

1. **`/mission/stop`** (`std_srvs/srv/Trigger`) — halt active mission
2. **Simulator `set_pose`** *(when `sim_mode:=true`)* — routes by `sim_backend`:
   - `gazebo`: calls `/world/task<task>_world/set_pose` via `ign service` (or `gz service`) to snap `robot_name` back to `(spawn_x, spawn_y, spawn_z, spawn_yaw)` + `0.1 s` settle
   - `mujoco`: calls `/sim/reset_pose` (`std_srvs/srv/Trigger`) on `mujoco_sim_node` + `0.1 s` settle
3. **`/set_pose`** (`robot_localization/srv/SetPose`) — reset EKF pose in `odom` + `0.15 s` settle so `/odometry/filtered` updates before world-model reset
4. **`/world_model/reset`** (`std_srvs/srv/Trigger`) — snapshot fresh run origin and clear perception buffers
5. **`/eval/reset`** (`std_srvs/srv/Trigger`) — reset evaluator metrics
6. **`/mission/reset`** (`std_srvs/srv/Trigger`) — return mission FSM to `READY` and clear `_estop_active`

### Simulation `/safety/estop_active` Management

When both `sim_mode` and `manage_estop` are `true`, `supervisor_node` subscribes to `/mission/status` (`TRANSIENT_LOCAL`) and publishes `std_msgs/msg/Bool` on `/safety/estop_active` at `estop_rate_hz` (`10.0 Hz`):

- **Locked (`true`):** `STATE_STOPPED` or `STATE_ERROR`
- **Unlocked (`false`):** Boot default, `STATE_READY`, `STATE_FOLLOW_RIGHT`, `STATE_SWITCH_LEFT`, `STATE_FOLLOW_LEFT`, `STATE_SWITCH_RIGHT`, `STATE_FINISH`, and after `/optimus/reset_run`
- **Preserved:** `STATE_IDLE` retains the current E-stop state

*(In `estimation_only`, and in `planning_only` when `mock_controller:=true`, `sim_bringup.launch.py` sets `manage_estop:=false` because `mock_controller_node` publishes `/safety/estop_active` directly. When `sim_mode:=false`, `supervisor_node` never publishes `/safety/estop_active` so physical hardware safety remains authoritative.)*

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `sim_mode` | `true` | Enable simulator teleport on reset and simulation E-stop management |
| `sim_backend` | `'gazebo'` | Active simulator backend (`'gazebo'` or `'mujoco'`); routes reset to `ign`/`gz` `set_pose` or `/sim/reset_pose` |
| `manage_estop` | `true` | Publish `/safety/estop_active` when `sim_mode` is `true` |
| `task` | `1` | Active task (`1` or `2`), selects `/world/task<task>_world/set_pose` |
| `robot_name` | `'optimus'` | Gazebo entity name for reset teleport |
| `spawn_x`, `spawn_y`, `spawn_z`, `spawn_yaw` | `0.0, 0.0, 0.01, 0.0` | Reset target pose |
| `estop_rate_hz` | `10.0` | `/safety/estop_active` publish rate [Hz] |

---

## 3. Speed Profile Presets (`config/profiles/`)

`sim_bringup.launch.py` passes `config/profiles/<profile>.yaml` into both `planning.launch.py` and `control.launch.py` (`profile_params_file`). Each YAML uses leading-slash node FQNs (`/behavior_planner_node`, `/motion_controller_node`) so the same files work at launch time and via live `ros2 param load` / `scripts/run.sh` profile switching:

| Profile | `/behavior_planner_node` `target_speed` [m/s] | `/motion_controller_node` `v_max` [m/s] | `omega_max` [rad/s] | `a_max` [m/s²] | `alpha_max` [rad/s²] | File |
|---|---|---|---|---|---|---|
| **`safe`** *(default)* | `0.85` | `0.90` | `2.20` | `1.40` | `4.50` | [`safe.yaml`](config/profiles/safe.yaml) |
| **`fast`** | `1.40` | `1.50` | `3.00` | `2.20` | `6.50` | [`fast.yaml`](config/profiles/fast.yaml) |
| **`turbo`** | `1.85` | `2.00` | `3.80` | `2.80` | `8.50` | [`turbo.yaml`](config/profiles/turbo.yaml) |

---

## 4. Verification

Run unit tests for `supervisor_node` pure helper logic ([`test/test_supervisor_logic.py`](test/test_supervisor_logic.py)):

```bash
source /opt/ros/humble/setup.bash
colcon test --packages-select optimus_bringup --pytest-args test/test_supervisor_logic.py
colcon test-result --test-result-base build/optimus_bringup --verbose
```
