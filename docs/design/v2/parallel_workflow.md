# Parallel Sub-Team Development & Evaluation Workflow

Because [`optimus_interfaces`](./interfaces.md) (`v0.2.0`) is frozen and every subsystem separates its thin ROS 2 wrapper from a pure C++/Python algorithm core (`architecture.md` §6), **Control**, **Planning**, and **Perception** can develop and verify completely in parallel without blocking on each other.

---

## 1. Launch Isolation Matrix (`dev_mode` in `sim_bringup.launch.py`)

Default is **`dev_mode:=disabled`** (the full, real autonomy stack with zero mocks). Any invalid value (such as `dev_mode:=true` or `dev_mode:=enabled`) triggers a fail-fast `RuntimeError` listing all valid options:

| `dev_mode` | Nodes / Launch Included | `use_sim_time` | Team & Use Case |
|---|---|---|---|
| **`disabled`** *(default)* | `sim` + real `estimation` + real `perception` + real `planning` + real `control` | `true` | **Integration Day & benchmarking** — full real stack, zero mocks |
| **`control_only`** | `sim` + odom (`ground_truth` \| `ekf`) + `mock_trajectory_node` + real `control` | `true` | **Control** — tune tracking and speed presets without Planning/Perception |
| **`planning_only`** | `sim` + odom (`ground_truth` \| `ekf`) + `mock_environment_node` + real `planning` + `mock_controller_node` + auto-start | `true` | **Planning L3** — one-command FSM / lane-switch / finish test without Perception, estimation, or a real controller |
| **`estimation_only`** | `sim` + real `estimation` + `mock_trajectory_node` + `mock_controller_node` + `l3_estimation_verifier_node` | `true` | **Estimation L3** — compare `ekf_rl` or `wheel_only` against `/ground_truth/odom` (`./scripts/run_l3_estimation.sh`) |
| **`perception_sim`** | `sim` + real `estimation` + real `perception` *(drive via `/cmd_vel_teleop`)* | `true` | **Perception (live Gazebo)** — live tuning against Gazebo RGB-D frames + `/environment/markers` |
| **`perception_bag`** | real `perception` only *(no Gazebo/EKF; pair with `scripts/replay_bag.sh`)* | `true` | **Perception (offline bag)** — fast, repeatable tuning over recorded Gazebo or real-world bags |

Dev-mode odometry: `odom_source:=ground_truth` (default) relays `/ground_truth/odom` onto `/odometry/filtered` via `gt_odom_shim_node` to isolate upstream subsystems; pass `odom_source:=ekf` to run `optimus_estimation` (`ekf_rl` with covariance conditioning, or `estimator:=wheel_only` for benchmarking; `custom_ekf` is deferred/not implemented). `mock_controller_node` is a dev stand-in for `optimus_control`; it follows `/planning/trajectory` (mode or `points`) and holds the `twist_mux` E-stop unlocked. It must never be used in `dev_mode:=disabled` or on hardware.

---

## 2. Sub-Team Unblocking Playbook (L1 + L3)

### 2.1 Control (`optimus_control`)
- **L1 (`gtest`, milliseconds, no Gazebo):** Run `src/optimus_control/test/test_tracker_core.cpp` against `computeTrackingError`, `VelocitySmoother` (verifying pre-deadband feedback), and `TrackerBase` implementations (`PID`, `Stanley`, `PurePursuit`, `CorridorMPC`) using synthetic straight lines and `0.40 m` S-curves.
- **L3 (Gazebo without Planning/Perception):**
  ```bash
  ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=control_only
  ./scripts/run.sh   # [s] Start sends the static LocalTrajectory; [r] resets
  ```
  `mock_trajectory_node` publishes a static 10.5 m trajectory in `odom` (straight for `task:=1`, smooth quintic double S-curve for `task:=2`) on `/planning/trajectory` at `20 Hz` and handles `/mission/start|stop|reset`.

### 2.2 Planning (`optimus_planning`)
- **L1 (`pytest`, milliseconds, no Gazebo):** Run `src/optimus_planning/test/test_mission_fsm.py` feeding synthetic `EnvironmentState` snapshots (confirmed obstacles, pass-clearance checks, `tape_lost_frames` after `progress_s >= 9.20 m`).
- **L3 (Gazebo without Perception) — one command:**
  ```bash
  ./scripts/run_l3_planning.sh --task 2                     # headed, watch it run
  ./scripts/run_l3_planning.sh --task 2 --verify            # wait for verdict; exit 0/1
  ./scripts/run_l3_planning.sh --task 2 --verify --headless # CI (no GUI)
  # equivalent to:
  ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=planning_only
  ```
  Real subsystem: `optimus_planning`. Dev mocks: `mock_environment_node` (perception), `gt_odom_shim_node` (`odom_source:=ground_truth`, estimation), and `mock_controller_node` (control). `auto_start:=true` fires `/mission/start` once the planner is `READY` (after a 2 s settle). `l3_trace_node` prints the live state/mode trace and a greppable `L3 VERDICT: PASS|FAIL` line plus the evaluator `SCORECARD` (including `collisions=` and `min_obs_clr=`); `--verify` turns that into an exit code. The mock controller mirrors the planner's `L_switch = clamp(v * switch_time_s, min, max)` so the S-curve finishes before the obstacle. Expected FSM trace:

  `READY -> FOLLOW_RIGHT -> SWITCH_LEFT -> FOLLOW_LEFT -> SWITCH_RIGHT -> FOLLOW_RIGHT -> FINISH`

  If a run shows no odom or random motion, the script's pre-flight already warns about leftover nodes and clears stale DDS shared memory on every start; to do it by hand, `pkill -KILL -f '<ws>/install/optimus_'` then `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`. `mock_environment_node` reads `/ground_truth/odom` strictly inside `optimus_simulation` (never inside autonomy packages), publishes range-gated Task 2 obstacles and tape-end loss on `/environment/state`, and exposes `/world_model/reset`. Switch to real odometry with `odom_source:=ekf` and to real control with `mock_controller:=false` once those subsystems are implemented.

### 2.3 Perception (`optimus_perception`) — Three Workflows
Because `optimus_perception` only reads `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`, and `/odometry/filtered`, the exact same code runs across three sources:

| Workflow | Command | `use_sim_time` | Notes |
|---|---|---|---|
| **Offline bag replay** *(sim or real bag)* | Record once via `./scripts/record_bag.sh 2`; then terminal 1: `ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=perception_bag`; terminal 2: `./scripts/replay_bag.sh bags/<bag_dir> --loop` | `true` | Fast repeatable tuning of lane/obstacle/world-model nodes against `/perception/debug_image` and `/environment/markers` |
| **Live Gazebo sim** | `ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=perception_sim` | `true` | Drive manually via `/cmd_vel_teleop` and inspect RViz2 live |
| **Live real-world hardware** | Launch hardware camera/IMU/odom drivers, then `ros2 launch optimus_perception perception.launch.py task:=2 use_sim_time:=false` | `false` | Tune directly on real floor glare, black electrical tape, and physical bags/boxes |

- **L1 (`pytest`, no Gazebo):** Run `src/optimus_perception/test/test_world_model.py` to test timestamp-matched transforms, temporal confirmation (`hits >= K`), and post-FOV obstacle retention.

---

## 3. Centralized Evaluation, Benchmarking & Debug Tools (`optimus_eval`)

`src/optimus_eval` houses shared evaluation math, HUDs, and team debug/benchmarking artifacts without cluttering `optimus_simulation` or production autonomy packages:

- **`optimus_eval/evaluator.py`:** Shared pure-Python 2D SAT geometry, hysteresis, finish-timing, and freeze logic.
- **`sim_evaluator_node` + `sim_hud_node`:** Consumes `/ground_truth/odom` + exact SDF coordinates for **true** outer-tape touches, obstacle collisions, and finish times.
- **`hw_evaluator_node` + `hw_hud_node` *(Milestone 2 skeletons)*:** Consumes `/odometry/filtered` + `/environment/state` + `/mission/status` (no `/ground_truth/odom` on physical hardware) to track **run timing, speed/accel profiles, and estimated tracking error**, alongside MCU watchdog, battery voltage, and E-stop status.
### How to Add Visualization, Debug & Benchmark Assets

Choose the location based on what you are writing:

1. **ROS 2 visualization / debug nodes (`ros2 run optimus_eval <name>`):**
   - Place the Python module under `src/optimus_eval/optimus_eval/` (or a subpackage such as `optimus_eval/viz/`) and register its entry point in `console_scripts` inside `src/optimus_eval/setup.py`.
   - **Rule of thumb:** Keep core node-owned RViz topics (`/environment/markers`, `/planning/path_viz`, `/perception/debug_image`) inside `optimus_perception` / `optimus_planning` per [`architecture.md`](./architecture.md#22-visualization-debug--benchmarking-topics). Put extra debug/comparison visualizers (especially anything touching `/ground_truth/odom`, such as live tracking-error arrows or multi-run overlays) in `optimus_eval/optimus_eval/`.
2. **Standalone Python scripts (offline bag analyzers, matplotlib plotters, benchmark sweeps):**
   - Place them under `src/optimus_eval/benchmarks/{control,planning,perception}/` (see `src/optimus_eval/benchmarks/README.md`) and execute them directly (`python3 src/optimus_eval/benchmarks/...`), since `setup.py` currently only installs `benchmarks/README.md` into `share/`.
3. **RViz2 & PlotJuggler layouts (`.rviz` / `.xml`):**
   - Save subsystem debug layouts in `src/optimus_eval/rviz/` and `src/optimus_eval/plotjuggler/` — both directories are glob-installed into `share/optimus_eval/` by `setup.py` (keep default bringup RViz configs in `optimus_bringup`).

---

## 4. Integration Day Checklist

1. Every sub-team passes L1 (`colcon test`) and its isolated L3 (`dev_mode:=control_only`, `planning_only`, `perception_bag`/`perception_sim`).
2. Launch the full stack with mocks off (the default):
   ```bash
   ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=disabled
   ```
3. Run `./scripts/run.sh`, record clean MCAP runs for Task 1 and Task 2, and tune `safe` / `fast` / `turbo` presets against `sim_evaluator_node` + `optimus_eval/benchmarks/`.
