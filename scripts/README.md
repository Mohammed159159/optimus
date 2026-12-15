# `scripts/`

Operator, environment-setup, rosbag, and L3 Gazebo verification scripts for the **Optimus** ROS 2 Humble workspace.

See [`docs/system.md`](../docs/system.md) and the v2 design specs:
- [`docs/design/v2/operator_workflow.md`](../docs/design/v2/operator_workflow.md) — `run.sh`, `rviz.sh`, & live profile switching
- [`docs/design/v2/parallel_workflow.md`](../docs/design/v2/parallel_workflow.md) — L3 subsystem benches & MCAP bag workflows
- [`docs/design/v2/simulation_and_workspace.md`](../docs/design/v2/simulation_and_workspace.md) — apt/`rosdep` environment setup & L0–L3 verification

---

## 1. Quick Reference

| Script | Purpose | When to Use |
|---|---|---|
| [`setup_humble_env.sh`](./setup_humble_env.sh) | Install ROS 2 Humble apt packages & `rosdep` dependencies | Fresh machine / container setup before `colcon build` |
| [`run.sh`](./run.sh) | Interactive operator console (`start`, `stop`, `reset`, `profile`, `rviz`) | Driving Task 1/2 runs in Gazebo or on hardware |
| [`rviz.sh`](./rviz.sh) | Launch an `optimus_eval/rviz/*.rviz` layout with auto `use_sim_time` | Inspecting simulation or hardware topics in RViz2 |
| [`run_l3_estimation.sh`](./run_l3_estimation.sh) | One-command Estimation L3 bench (`ekf_rl` / `wheel_only`) | Testing or CI-verifying `optimus_estimation` |
| [`run_l3_planning.sh`](./run_l3_planning.sh) | One-command Planning L3 bench (`planning_only`) | Testing or CI-verifying `optimus_planning` FSM & planner |
| [`run_l3_control.sh`](./run_l3_control.sh) | One-command Control L3 bench (`control_only`) | Testing `optimus_control` controllers in Gazebo |
| [`record_bag.sh`](./record_bag.sh) | Record an MCAP rosbag2 (camera, depth, IMU, TF, eval) | Capturing runs for `dev_mode:=perception_bag` replay |
| [`replay_bag.sh`](./replay_bag.sh) | Replay an MCAP rosbag2 with `--clock` | Offline Perception / World Model tuning |

---

## 2. Environment Setup

### `setup_humble_env.sh`
Installs all required ROS 2 Humble system packages (`ros-humble-ros-gz`, `ros-humble-robot-localization`, `ros-humble-depthimage-to-laserscan`, `ros-humble-twist-mux`, `ros-humble-rmw-cyclonedds-cpp`, `ros-humble-rosbag2-storage-mcap`, `ros-humble-xacro`, `ros-humble-cv-bridge`, `ros-humble-plotjuggler-ros`, `python3-pytest`) and runs `rosdep update` + `rosdep install --from-paths src --ignore-src -r -y`.

```bash
./scripts/setup_humble_env.sh
```

---

## 3. Operator & Visualization Scripts

### `run.sh`
Interactive terminal operator console that auto-detects active mode (`sim` via Gazebo/`/clock`, `hardware` via `hw_bringup.launch.py`/`/mission/status`, or `offline`) and task (`1` or `2` from `/mission/status`).

```bash
./scripts/run.sh [TASK] [PROFILE]   # defaults: TASK=auto-detect (fallback 1), PROFILE=safe
```

**Keybindings:**
- `[s]` **Start** — calls `/mission/start` (`std_srvs/srv/Trigger`)
- `[x]` **Stop** — calls `/mission/stop` (zero velocity; engages E-stop in sim)
- `[r]` **Reset / Next Run** — calls `/optimus/reset_run` (or local fallback: `/mission/stop`, Gazebo `set_pose`, `/set_pose`, `/world_model/reset`, `/eval/reset`, `/mission/reset`)
- `[p]` **Switch Profile** — loads `src/optimus_bringup/config/profiles/{safe,fast,turbo}.yaml` onto `/behavior_planner_node` and `/motion_controller_node`
- `[v]` **Open RViz2 layout** — picks from `rviz.sh --list` and launches in background (`log/rviz_<layout>.log`)
- `[d]` **Re-detect mode & task**
- `[q]` **Quit console** (leaves bringup and Gazebo running)

### `rviz.sh`
Launches any `.rviz` layout from `src/optimus_eval/rviz/` (or installed `optimus_eval` share dir) and automatically sets `use_sim_time:=true` when Gazebo or `/clock` is active, or `false` otherwise. See [`src/optimus_eval/rviz/README.md`](../src/optimus_eval/rviz/README.md) for layout descriptions.

```bash
./scripts/rviz.sh                      # interactive layout picker
./scripts/rviz.sh e2e_debug            # launch e2e_debug.rviz directly
./scripts/rviz.sh perception_debug.rviz
./scripts/rviz.sh /path/to/custom.rviz
./scripts/rviz.sh --list               # print available layout filenames
```

---

## 4. L3 Gazebo Verification Benches

Each `run_l3_*.sh` script launches `optimus_bringup/sim_bringup.launch.py` in an isolated `dev_mode` so one subsystem can be tested against deterministic mocks.

### `run_l3_estimation.sh`
Tests `optimus_estimation` (`ekf_rl` or `wheel_only`) against `mock_trajectory_node` + `mock_controller_node` (`dev_mode:=estimation_only`, `auto_start:=true`, `trace:=true`).

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task world |
| `--estimator` | `ekf_rl` *(default)* \| `wheel_only` | Estimation backend (`custom_ekf` is deferred) |
| `--headless` | flag *(default `false`)* | Run Gazebo headless |
| `--hud` | flag *(default `false`)* | Launch `sim_hud_node` |
| `--verify` | flag *(default `false`)* | CI mode: isolates `ROS_LOCALHOST_ONLY=1` & `ROS_DOMAIN_ID=47`, waits for `L3 ESTIMATION VERDICT: PASS`, exits `0`/`1` |
| *extra args* | e.g. `use_sim_time:=true` | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_estimation.sh --task 2 --estimator ekf_rl --verify --headless
```

### `run_l3_planning.sh`
Tests `optimus_planning` against `mock_environment_node`, `gt_odom_shim_node`, and `mock_controller_node` (`dev_mode:=planning_only`, `odom_source:=ground_truth`, `auto_start:=true`, `mock_controller:=true`).

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task 1 (`READY -> FOLLOW_RIGHT -> FINISH`) or Task 2 (full lane-switch sequence) |
| `--headless` | flag *(default `false`)* | Run Gazebo headless |
| `--hud` | flag *(default `false`)* | Launch `sim_hud_node` |
| `--verify` | flag *(default `false`)* | CI mode: clears stale `/dev/shm/fastrtps_*`, waits up to 150 s for `L3 VERDICT: PASS`, exits `0`/`1` |
| *extra args* | e.g. `odom_source:=ekf` | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_planning.sh --task 2 --verify --headless
```

### `run_l3_control.sh`
Tests `optimus_control` (`motion_controller_node`) against `mock_trajectory_node` (`dev_mode:=control_only`). Clears stale Gazebo/ROS processes and `/dev/shm/fastrtps_*` on startup and tears down the entire process group on exit.

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task world |
| `--controller` | `pid` \| `stanley` \| `pure_pursuit` *(default)* \| `mpc` | Controller algorithm under test |
| `--odom` | `ground_truth` *(default)* \| `ekf` | Odometry source (`odom_source:=`) |
| `--headless` | flag *(default `false`)* | Run Gazebo headless |
| `--no-hud` | flag *(HUD enabled by default)* | Disable `sim_hud_node` |
| *extra args* | any `key:=value` | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit
# In a second terminal: ./scripts/run.sh 2
```

---

## 5. Rosbag Recording & Replay

> **Note:** For offline subsystem benchmarking with `analyze_*.py` (Planning, Control, Perception, Estimation), use [`src/optimus_eval/benchmarks/record_eval_bag.sh`](../src/optimus_eval/benchmarks/record_eval_bag.sh) instead; see [`src/optimus_eval/benchmarks/README.md`](../src/optimus_eval/benchmarks/README.md).

### `record_bag.sh`
Records an MCAP rosbag2 containing raw sensor & state topics (`/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`, `/odometry/filtered`, `/imu/data`, `/tf`, `/tf_static`, `/ground_truth/odom`, `/mission/status`, `/eval/elapsed_time`, `/eval/tape_touches`, `/eval/obstacle_collisions`, `/eval/finished`). Excludes `/clock` so replay can drive time with `--clock`.

```bash
./scripts/record_bag.sh [TASK] [OUT_DIR]   # defaults: TASK=2, OUT_DIR=bags/optimus_task<TASK>_<YYYYmmdd_HHMMSS>
```

### `replay_bag.sh`
Replays a recorded MCAP rosbag2 with `--clock` for offline Perception / World Model tuning (pair with `ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=perception_bag`).

```bash
./scripts/replay_bag.sh <bag_dir> [--rate <r>] [--loop]
```
