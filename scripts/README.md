# `scripts/`

Operator, environment-setup, rosbag, and L3 simulation verification scripts (Gazebo Harmonic & MuJoCo) for the **Optimus** ROS 2 Jazzy workspace.

See [`docs/system.md`](../docs/system.md) and the v2 design specs:
- [`docs/design/v2/operator_workflow.md`](../docs/design/v2/operator_workflow.md) — `run.sh`, `rviz.sh`, & live profile switching
- [`docs/design/v2/parallel_workflow.md`](../docs/design/v2/parallel_workflow.md) — L3 subsystem benches & MCAP bag workflows
- [`docs/design/v2/simulation_and_workspace.md`](../docs/design/v2/simulation_and_workspace.md) — apt/`rosdep` environment setup & L0–L3 verification

---

## 1. Quick Reference

| Script | Purpose | When to Use |
|---|---|---|
| [`setup_jazzy_env.sh`](./setup_jazzy_env.sh) | Install ROS 2 Jazzy apt packages & `rosdep` dependencies (optional `--mujoco`) | Fresh machine / container setup before `colcon build` |
| [`setup_mujoco_env.sh`](./setup_mujoco_env.sh) | Install OpenGL libs + user-site `mujoco>=3.2,<4.0` and verify offscreen rendering | Standalone MuJoCo setup on an existing ROS 2 Jazzy machine |
| [`setup_jetson_env.sh`](./setup_jetson_env.sh) | Install ROS 2 Jazzy, runtime & build dependencies on a Jetson (no simulators or desktop tools) | Preparing the onboard computer before `colcon build` |
| [`setup_operator_env.sh`](./setup_operator_env.sh) | Build only what an operator PC needs (HUD and RViz) on ROS 2 Humble or Jazzy | Preparing a laptop to watch and control the robot |
| [`run.sh`](./run.sh) | Interactive operator console (`start`, `stop`, `reset`, `profile`, `rviz`) | Driving Task 1/2 runs in simulation (Gazebo or MuJoCo) or on hardware |
| [`rviz.sh`](./rviz.sh) | Launch an `optimus_eval/rviz/*.rviz` layout with auto `use_sim_time` | Inspecting simulation or hardware topics in RViz2 |
| [`run_l3_estimation.sh`](./run_l3_estimation.sh) | One-command Estimation L3 bench (`ekf_rl` / `wheel_only`) | Testing or CI-verifying `optimus_estimation` |
| [`run_l3_planning.sh`](./run_l3_planning.sh) | One-command Planning L3 bench (`planning_only`) | Testing or CI-verifying `optimus_planning` FSM & planner |
| [`run_l3_control.sh`](./run_l3_control.sh) | One-command Control L3 bench (`control_only`) | Testing `optimus_control` controllers in simulation |
| [`record_bag.sh`](./record_bag.sh) | Record an MCAP rosbag2 (camera, depth, IMU, TF, eval) | Capturing runs for `dev_mode:=perception_bag` replay |
| [`replay_bag.sh`](./replay_bag.sh) | Replay an MCAP rosbag2 with `--clock` | Offline Perception / World Model tuning |

---

## 2. Environment Setup

### `setup_jazzy_env.sh`
Installs all required ROS 2 Jazzy system packages (`ros-jazzy-ros-gz`, `ros-jazzy-robot-localization`, `ros-jazzy-depthimage-to-laserscan`, `ros-jazzy-twist-mux`, `ros-jazzy-rmw-cyclonedds-cpp`, `ros-jazzy-rosbag2-storage-mcap`, `ros-jazzy-xacro`, `ros-jazzy-cv-bridge`, `ros-jazzy-plotjuggler-ros`, `python3-pytest`) and runs `rosdep update` + `rosdep install --from-paths src --ignore-src -r -y`. Pass `--mujoco` to also run [`setup_mujoco_env.sh`](./setup_mujoco_env.sh) afterward:

```bash
./scripts/setup_jazzy_env.sh           # Default: ROS 2 Jazzy + Gazebo Harmonic
./scripts/setup_jazzy_env.sh --mujoco  # Also install optional MuJoCo dependencies
```

### `setup_jetson_env.sh`
Prepares an NVIDIA Jetson as the onboard computer for an ESP32 (micro-ROS) and a RealSense D435i. It needs **JetPack 7.x (Ubuntu 24.04)**; Orin boards need JetPack 7.2 or newer. It stops on JetPack 6 (Ubuntu 22.04), which has no Jazzy apt packages.

- Adds the ROS 2 apt repository if missing, then installs `ros-base` and the autonomy, bag-recording and build dependencies.
- Builds the micro-ROS agent, which has no Jazzy apt package, in `/opt/optimus_deps` (change with `OPTIMUS_DEPS_WS`).
- Builds librealsense there with its USB backend, because Jetson kernels lack the drivers the apt build needs to read the D435i IMU.
- Skips Gazebo, MuJoCo, RViz and PlotJuggler, which belong on a workstation.
- Stops rather than removing JetPack packages if apt finds a conflict.
- Adds a block to `~/.bashrc` that loads ROS 2, these dependencies and Optimus, so new terminals need no `source` commands. systemd services and `ssh robot 'command'` do not read it.
- Adds your user to the `dialout` and `video` groups for serial and camera access.

```bash
./scripts/setup_jetson_env.sh --dry-run  # Check the board and print the commands
./scripts/setup_jetson_env.sh            # Install
```

Then start the robot with [`hw_bringup.launch.py`](../src/optimus_bringup/README.md#2-hardware-launch-launchhw_bringuplaunchpy).

### `setup_operator_env.sh`
Prepares an operator PC to watch and control the robot with [`optimus_operator`](../src/optimus_operator/README.md) (arcade HUD and RViz with the robot model). ROS 2 Humble or Jazzy must already be installed.

- Installs PyQt5, PyYAML, colcon, RViz and xacro for the installed distribution (`ROS_DISTRO` if set, otherwise Jazzy, then Humble, from `/opt/ros`).
- Builds only `optimus_operator` and what it needs (`colcon build --packages-up-to optimus_operator`): `optimus_interfaces`, `optimus_eval` and `optimus_description`. Nothing that needs Jazzy, Gazebo or the robot hardware.
- Adds the same `~/.bashrc` block as `setup_jetson_env.sh`, loading ROS 2 and the workspace. `--domain-id N` also sets `ROS_DOMAIN_ID` there; use the robot's value.

```bash
./scripts/setup_operator_env.sh --dry-run        # Print the commands
./scripts/setup_operator_env.sh --domain-id 7    # Install, build, set ROS_DOMAIN_ID=7
```

### `setup_mujoco_env.sh`
Standalone setup script for enabling `sim_backend:=mujoco` on an already-configured ROS 2 Jazzy (Ubuntu 24.04 / Python 3.12) machine:

- Installs missing OpenGL libraries (`libegl1`, `libgl1`, `libglfw3`, plus `libosmesa6` when `OPTIMUS_MUJOCO_APT=1`) via `apt`.
- Installs `mujoco>=3.2,<4.0` into user-site Python 3.12 (`python3 -m pip install --user --break-system-packages --upgrade "mujoco>=3.2,<4.0"`) so `ros2 launch` imports it natively without a virtualenv wrapper.
- Runs an offscreen `mujoco.Renderer` smoke test (`MUJOCO_GL=egl`, falling back to `osmesa`).

```bash
./scripts/setup_mujoco_env.sh
```

---

## 3. Operator & Visualization Scripts

### `run.sh`
Interactive terminal operator console that auto-detects active mode (`sim`, `hardware` or `offline`, from `supervisor_node`'s `sim_mode`, falling back to running processes and topics), task (`1` or `2` from `/mission/status`) and speed profile (`/optimus/profile` from `supervisor_node`). Works from another machine on the same `ROS_DOMAIN_ID`, such as an operator PC set up with `setup_operator_env.sh`.

```bash
./scripts/run.sh [TASK] [PROFILE]   # defaults: auto-detect, falling back to TASK=1 and PROFILE=safe
```

**Keybindings:**
- `[s]` **Start** — calls `/mission/start` (`std_srvs/srv/Trigger`)
- `[x]` **Stop** — calls `/mission/stop` (zero velocity; engages software E-stop)
- `[r]` **Reset / Next Run** — calls `/optimus/reset_run` (or local fallback: `/mission/stop`, `/sim/reset_pose` when running MuJoCo or `gz` `set_pose` for Gazebo, `/set_pose`, `/world_model/reset`, `/eval/reset`, `/mission/reset`)
- `[p]` **Switch Profile** — sets `supervisor_node`'s `profile` parameter (`safe`, `fast` or `turbo`); the supervisor applies that profile to `/behavior_planner_node` and `/motion_controller_node` and reports why if it cannot. The same path as the HUD buttons, so both always show the same profile
- `[v]` **Open RViz2 layout** — picks from `rviz.sh --list` and launches in background (`log/rviz_<layout>.log`)
- `[i]` **Robot status** — mission state, E-stop, ESP32 link (hardware only), odometry and camera
- `[d]` **Re-detect mode, task & profile**
- `[q]` **Quit console** (leaves bringup running)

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

## 4. L3 Simulation Verification Benches

Each `run_l3_*.sh` script launches `optimus_bringup/sim_bringup.launch.py` in an isolated `dev_mode` so one subsystem can be tested against deterministic mocks. Gazebo Harmonic (`sim_backend:=gazebo`) is the default; append `sim_backend:=mujoco` to any `run_l3_*.sh` command to run the same bench on MuJoCo.

### `run_l3_estimation.sh`
Tests `optimus_estimation` (`ekf_rl` or `wheel_only`) against `mock_trajectory_node` + `mock_controller_node` (`dev_mode:=estimation_only`, `auto_start:=true`, `trace:=true`).

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task world |
| `--estimator` | `ekf_rl` *(default)* \| `wheel_only` | Estimation backend (`custom_ekf` is deferred) |
| `--headless` | flag *(default `false`)* | Run simulator headless |
| `--hud` | flag *(default `false`)* | Launch `sim_hud_node` |
| `--verify` | flag *(default `false`)* | CI mode: isolates `ROS_LOCALHOST_ONLY=1` & `ROS_DOMAIN_ID=47`, waits for `L3 ESTIMATION VERDICT: PASS`, exits `0`/`1` |
| *extra args* | e.g. `sim_backend:=mujoco`, `use_sim_time:=true` | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_estimation.sh --task 2 --estimator ekf_rl --verify --headless
./scripts/run_l3_estimation.sh --task 2 --estimator ekf_rl --verify --headless sim_backend:=mujoco
```

### `run_l3_planning.sh`
Tests `optimus_planning` against `mock_environment_node`, `gt_odom_shim_node`, and `mock_controller_node` (`dev_mode:=planning_only`, `odom_source:=ground_truth`, `auto_start:=true`, `mock_controller:=true`).

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task 1 (`READY -> FOLLOW_RIGHT -> FINISH`) or Task 2 (full lane-switch sequence) |
| `--headless` | flag *(default `false`)* | Run simulator headless |
| `--hud` | flag *(default `false`)* | Launch `sim_hud_node` |
| `--verify` | flag *(default `false`)* | CI mode: clears stale `/dev/shm/fastrtps_*`, waits up to 150 s for `L3 VERDICT: PASS`, exits `0`/`1` |
| *extra args* | e.g. `sim_backend:=mujoco`, `odom_source:=ekf` | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_planning.sh --task 2 --verify --headless
./scripts/run_l3_planning.sh --task 2 --verify --headless sim_backend:=mujoco
```

### `run_l3_control.sh`
Tests `optimus_control` (`motion_controller_node`) against `mock_trajectory_node` (`dev_mode:=control_only`). Clears stale Gazebo/ROS processes and `/dev/shm/fastrtps_*` on startup and tears down the entire process group on exit.

| Flag | Values / Default | Description |
|---|---|---|
| `--task` | `1` \| `2` *(default `2`)* | Task world |
| `--controller` | `pid` \| `stanley` \| `pure_pursuit` *(default)* \| `mpc` | Controller algorithm under test |
| `--odom` | `ground_truth` *(default)* \| `ekf` | Odometry source (`odom_source:=`) |
| `--headless` | flag *(default `false`)* | Run simulator headless |
| `--no-hud` | flag *(HUD enabled by default)* | Disable `sim_hud_node` |
| *extra args* | any `key:=value` (e.g. `sim_backend:=mujoco`) | Forwarded to `sim_bringup.launch.py` |

```bash
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit sim_backend:=mujoco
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
