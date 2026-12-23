# `optimus_planning`

10-state mission FSM and local trajectory generator for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/design/v2/architecture.md`](../../docs/design/v2/architecture.md), [`docs/design/v2/interfaces.md`](../../docs/design/v2/interfaces.md), [`docs/design/v2/mission_and_fsm.md`](../../docs/design/v2/mission_and_fsm.md), and [`docs/design/v2/implementation_notes.md`](../../docs/design/v2/implementation_notes.md).

---

## 1. Two-Level Decoupling

`optimus_planning` separates deterministic planning logic from ROS 2 orchestration:

| Layer | Location | Responsibility | ROS 2 Imports |
|---|---|---|---|
| **Level 1 — Algorithm Core** | [`optimus_planning/core/`](optimus_planning/core) | 10-state `MissionFSM` and swappable S-curve / lane-keep trajectory generators | **Zero `rclpy` imports** |
| **Level 2 — ROS 2 Wrapper** | [`behavior_planner_node.py`](optimus_planning/behavior_planner_node.py) | Input staleness watchdog, 20 Hz planning loop, 10 Hz `TransientLocal` status, `/mission/*` services, live `target_speed` parameter updates, and RViz visualization | `rclpy`, `nav_msgs`, `optimus_interfaces`, `std_srvs` |

### Core Modules (`optimus_planning/core/`)

- [`mission_fsm.py`](optimus_planning/core/mission_fsm.py): Implements `MissionFSM`, `MissionFSMConfig`, `MissionState` (10 states: `SEARCH_LANE`, `IDLE`, `READY`, `STOPPED`, `ERROR`, `FOLLOW_RIGHT`, `SWITCH_LEFT`, `FOLLOW_LEFT`, `SWITCH_RIGHT`, `FINISH`), `TrajectoryMode`, `Lane`, and `PassLock`:
  - **Lifecycle:** Auto-arms `IDLE -> READY` when inputs are healthy and the lane is locked; with no lane, `/mission/start` turns the robot in place (`SEARCH_LANE`) until it finds and faces one; `/mission/start` transitions `READY -> FOLLOW_RIGHT` (or resumes from `STOPPED`, reverting an interrupted `SWITCH_*` back to its source lane to re-decide); stale inputs transition `READY` or running states to sticky `ERROR`; `/mission/reset` returns to `IDLE`.
  - **Obstacle-triggered Task 2 switching:** Triggers lane changes strictly on confirmed obstacles inside the speed-adaptive window `d_trigger(v) = L_switch(v) + trigger_margin_m`, where `L_switch(v) = clamp(v * switch_time_s, switch_length_min_m, switch_length_max_m)`.
  - **Safety gates:** Checks adjacent-lane clearance over `[s - clearance_behind_m, s + L_switch + clearance_ahead_m]` and enforces `PassLock` until the passed obstacle's rear edge is `pass_clearance_margin_m` behind the rear axle.
  - **Gated two-signal finish rule:** Arms at `finish_arm_x`, measures rollout `tape_end_rollout_m` from the first lost frame once `finish_tape_lost_frames` is reached (when `use_tape_end_finish` is enabled), and enforces an odometry backstop at `track_length_m + finish_overshoot_x`.
- [`trajectory_generator_base.py`](optimus_planning/core/trajectory_generator_base.py): Implements `TrajectoryGeneratorBase`, `TrajectoryGeneratorConfig`, `TrajectoryPointData`, `ObstacleCorridor`, and `create_trajectory_generator(...)` with three swappable backends:
  - `quintic_spline` (`QuinticSplineTrajectoryGenerator`, default): Minimum-jerk quintic smoothstep S-curve (`C2` smooth, zero endpoint curvature).
  - `cubic_spline` (`CubicSplineTrajectoryGenerator`): `C1`-smooth cubic Hermite S-curve.
  - `step_offset` (`StepOffsetTrajectoryGenerator`): Baseline immediate lateral jump.
  - Emits spatially anchored `odom` waypoints with raw physical corridor bounds (`left_bound`, `right_bound`) narrowed around confirmed obstacles.

---

## 2. Nodes, Topics, Services & Config

### `behavior_planner_node` Interface

| Direction | Name | Type / QoS | Notes |
|---|---|---|---|
| **Subscribes** | `/environment/state` | `optimus_interfaces/msg/EnvironmentState` (`Reliable`) | Track frame, `progress_s`, `tape_lost_frames`, and `tracked_obstacles` |
| **Subscribes** | `/odometry/filtered` | `nav_msgs/msg/Odometry` (`Reliable`) | Current robot pose and forward speed |
| **Publishes** | `/planning/trajectory` | `optimus_interfaces/msg/LocalTrajectory` (`Reliable`, `20 Hz`) | `frame_id='odom'`; empty points in `MODE_STOP`; `target_speed = 0.0` in `MODE_STOP` / `MODE_FINISH` |
| **Publishes** | `/mission/status` | `optimus_interfaces/msg/MissionStatus` (`Reliable`, `TransientLocal`, `10 Hz`) | Active `state`, `task_mode`, `elapsed_time_s`, `progress_s`, `ready_for_start`, `status_message` |
| **Publishes** | `/planning/path_viz` | `nav_msgs/msg/Path` (`Reliable`, `20 Hz`) | RViz visualization of `/planning/trajectory` |
| **Publishes** | `/planning/markers` | `visualization_msgs/msg/MarkerArray` (`Reliable`) | Speed-adaptive `d_trigger` horizon bar (published only when subscribed) |
| **Services** | `/mission/start`, `/mission/stop`, `/mission/reset` | `std_srvs/srv/Trigger` | Mission lifecycle controls (orchestrated externally by [`scripts/run.sh`](../../scripts/run.sh) / `supervisor_node`) |

### Config & Launch

- **Parameters:** [`config/planning_params.yaml`](config/planning_params.yaml) configures `behavior_planner_node` (note: sets `trigger_margin_m: 0.80`, overriding the `MissionFSMConfig` dataclass default of `0.40`).
- **Live parameter updates:** `target_speed` can be updated at runtime (e.g. via `safe` / `fast` / `turbo` speed profiles in [`scripts/run.sh`](../../scripts/run.sh)).
- **Launch file:** [`launch/planning.launch.py`](launch/planning.launch.py) starts `behavior_planner_node` and exposes:
  - `task` (`1` or `2`, default `1`)
  - `use_sim_time` (default `true`)
  - `planner_algo` (`step_offset | cubic_spline | quintic_spline`, default `quintic_spline`)
  - `input_timeout_s` (default `0.5`)
  - `profile_params_file` (optional YAML override for speed profiles)

---

## 3. Current Implementation Status

| Component | Status | Notes |
|---|---|---|
| `MissionFSM` (10 states) | **Implemented** | Full lifecycle, Task 1 & 2 obstacle-triggered switching, pass-clearance locks, gated two-signal finish rule |
| `quintic_spline`, `cubic_spline`, `step_offset` | **Implemented** | All three `TrajectoryGeneratorBase` strategies and raw corridor bound narrowing are implemented and tested |
| `behavior_planner_node` | **Implemented** | 20 Hz planning loop, 10 Hz `TransientLocal` status, `/mission/*` services, live `target_speed` updates, RViz `Path` & `d_trigger` markers |

---

## 4. Verification & L3 Workflows

### L1 Pure-Python Unit Tests (`pytest`, no ROS 2 runtime required)

```bash
PYTHONPATH=src/optimus_planning python3 -m pytest src/optimus_planning/test -v
```

Covers 44 unit tests across [`test_mission_fsm.py`](test/test_mission_fsm.py) and [`test_trajectory_generator.py`](test/test_trajectory_generator.py).

### Build & `colcon test`

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_planning --symlink-install
source install/setup.bash
colcon test --packages-select optimus_planning
colcon test-result --test-result-base build/optimus_planning --verbose
```

### L3 Gazebo Bench (`dev_mode:=planning_only` via [`scripts/run_l3_planning.sh`](../../scripts/run_l3_planning.sh))

Runs real `optimus_planning` against `mock_environment_node` (perception), `gt_odom_shim_node` or `ekf_rl` (estimation), and `mock_controller_node` (control), with `l3_trace_node` verifying the FSM transition trace:

```bash
# Task 2 headless CI verification (ground-truth odom shim)
./scripts/run_l3_planning.sh --task 2 --verify --headless

# Task 1 headless CI verification
./scripts/run_l3_planning.sh --task 1 --verify --headless

# Task 2 with real EKF odometry
./scripts/run_l3_planning.sh --task 2 --verify --headless odom_source:=ekf
```
