# Optimus System Overview & Engineering Workflow

This document gives a high-level, end-to-end view of how **Optimus** works, why it is structured the way it is, and how the team develops, simulates, tests, and evaluates each subsystem in parallel.

For authoritative specifications, message definitions, and implementation guardrails, see [`docs/design/v2/`](design/v2/README.md).

---

## 1. End-to-End Runtime Flow

Optimus is built as a **strict, unidirectional 6-stage ROS 2 Humble pipeline** from sensors (Gazebo Fortress or physical hardware) to wheel commands:

```mermaid
flowchart LR
    SIM["Gazebo Fortress / Hardware<br/>(RGB-D, IMU, Wheel Encoders)"]
    EST["optimus_estimation<br/>(sensor_covariance + ekf_node)"]
    PERC["optimus_perception<br/>(lane_detector + obstacle_detector)"]
    WM["world_model_node<br/>(Local World Model in odom)"]
    PLAN["optimus_planning<br/>(behavior_planner_node + MissionFSM)"]
    CTRL["optimus_control<br/>(motion_controller_node)"]
    MUX["twist_mux<br/>(Sole /cmd_vel Owner)"]

    SIM -->|"/wheel/odom, /imu/data"| EST
    SIM -->|"/camera/image_raw, /camera/depth/image_raw"| PERC
    EST -->|"/odometry/filtered & TF (odom → base_footprint)"| WM
    EST -->|"/odometry/filtered"| PLAN
    EST -->|"/odometry/filtered"| CTRL
    PERC -->|"/perception/lane_state, /perception/obstacles"| WM
    WM -->|"/environment/state"| PLAN
    PLAN -->|"/planning/trajectory"| CTRL
    CTRL -->|"/cmd_vel_nav"| MUX
    MUX -->|"/cmd_vel"| SIM
```

Alongside the autonomy pipeline, **`optimus_bringup`** and **`optimus_eval`** handle orchestration and scoring:
- **`supervisor_node`** (`optimus_bringup`) is the single source of truth for ordered run resets (`/optimus/reset_run`: stop mission → Gazebo `set_pose` → EKF `/set_pose` → `/world_model/reset` → `/eval/reset` → `/mission/reset`) and manages `/safety/estop_active` in simulation.
- **`sim_evaluator_node` & `sim_hud_node`** (`optimus_eval`) observe `/ground_truth/odom` and `/mission/status` to compute objective competition scorecards and provide the PyQt5 operator HUD (`START`, `STOP`, `RESET`, live `safe`/`fast`/`turbo` profile switching, and RViz2 launching).
- **`scripts/run.sh`** provides the same operator controls from a clean second terminal (`[s]`, `[x]`, `[r]`, `[p]`, `[v]`, `[q]`).

See [`docs/design/v2/architecture.md`](design/v2/architecture.md) and [`docs/design/v2/operator_workflow.md`](design/v2/operator_workflow.md) for the full topic, QoS, and reset specifications.

---

## 2. Core Design Choices & Clean Development Workflow

Optimus was designed so a multi-person team can move fast without breaking each other's code or coupling algorithms to ROS 2 boilerplate.

### 2.1 Separating ROS 2 from Core Logic (Two-Level Decoupling)
Every custom autonomy package separates **transport** from **math**:
1. **Thin ROS 2 Shell (`*_node`):** Handles only subscriptions, publishers, `tf2` lookups, QoS, parameters, timers, and watchdogs.
2. **Pure Algorithm Core (`core/` in Python or `include/` in C++):** Contains **zero `rclpy` or `rclcpp` imports**. Pure functions/classes take plain structs or NumPy/Eigen arrays and return plain outputs (e.g., `TrackerBase`, `VelocitySmoother`, `computeTrackingError`, `MissionFSM`, `TrajectoryGeneratorBase`, `LocalWorldModel`).
3. **Node-Level Swapping:** Because every node honors the same frozen topic contracts, an entire node (e.g., a Python prototype vs. a C++ controller, or `ekf_rl` vs. `wheel_only`) can be swapped at launch time via `optimus_bringup` arguments.

**Why this matters:**
- **Millisecond L1 unit tests:** Algorithms run under `pytest` or `gtest` with synthetic inputs—no ROS 2 runtime, no Gazebo, and no flakiness.
- **Zero-friction algorithm swapping:** Switching `pid` ↔ `pure_pursuit` or `ekf_rl` ↔ `wheel_only` is a single launch argument or YAML parameter.
- **Hardware portability:** The same core logic runs identically in Gazebo (`use_sim_time:=true`) and on physical hardware (`use_sim_time:=false`).

### 2.2 Frozen Interface Contracts (`optimus_interfaces` v0.2.0)
All inter-package messages (`LaneState`, `Obstacle`, `ObstacleArray`, `EnvironmentState`, `TrajectoryPoint`, `LocalTrajectory`, `MissionStatus`) and services (`/mission/start|stop|reset`, `/world_model/reset`, `/set_pose`, `/eval/reset`, `/optimus/reset_run`) are frozen in [`src/optimus_interfaces/`](../src/optimus_interfaces/README.md). No sub-team needs to wait on another team's implementation to code against the contract.

### 2.3 Single-Owner Invariants
- **`odom -> base_footprint` TF:** Owned solely by `optimus_estimation` (`ekf_node` or `wheel_odom_estimator_node`, or `gt_odom_shim_node` in ground-truth dev mode). Gazebo's `DiffDrive` TF is never bridged.
- **`/cmd_vel`:** Owned solely by `twist_mux`, which arbitrates `/safety/estop_active` (priority 255 lock), `/cmd_vel_teleop` (priority 100), and `/cmd_vel_nav` (priority 10).
- **`/optimus/reset_run`:** Owned solely by `supervisor_node`, preventing race conditions between Gazebo teleport, EKF state, world model history, and evaluator counters.

### 2.4 Verification Ladder (L0–L6)
- **L0:** Static review & design specs (`docs/design/v2/`).
- **L1:** Fast pure-core unit tests (`colcon test` with `pytest` / `gtest`, no Gazebo).
- **L2:** `colcon build --symlink-install` + launch smoke checks.
- **L3:** Closed-loop Gazebo verification—both **isolated per subsystem** (`dev_mode:=control_only`, `planning_only`, `estimation_only`, `perception_sim`, `perception_bag`) and **full stack** (`dev_mode:=disabled`).
- **L4–L6:** Physical hardware commissioning (see [`docs/design/v2/hardware_and_deferred.md`](design/v2/hardware_and_deferred.md)).

---

## 3. Simulation Environment

Optimus simulates in **Gazebo Fortress** (`gz-sim`) bridged to ROS 2 Humble via `ros_gz_bridge` and `ros_gz_image`:
- **Robot Model ([`optimus_description`](../src/optimus_description/README.md)):** Parameterized URDF/Xacro (`optimus.urdf.xacro`) with differential-drive wheels, caster, IMU, and RGB-D camera. All physical dimensions live in Xacro/YAML so hardware geometry updates are a single config edit.
- **Worlds ([`optimus_simulation`](../src/optimus_simulation/README.md)):**
  - **Task 1 (`task1.sdf`):** 10 m single-lane track with outer boundary tapes.
  - **Task 2 (`task2.sdf`):** 10 m two-lane track with three parallel tapes and obstacle boxes requiring dynamic lane switching.
- **Sim-Specific Guardrails:**
  - `use_sim_time: true` everywhere, driven by a single `/clock` bridge.
  - `sensor_covariance_node` in [`optimus_estimation`](../src/optimus_estimation/README.md) fills zero-valued covariances emitted by Gazebo's `DiffDrive` and `Imu` plugins so `robot_localization`'s EKF never diverges (while passing positive hardware covariances through untouched).

---

## 4. Mock System & Parallel Development (`dev_mode`)

To prevent bottlenecks across **Control**, **Planning**, **Estimation**, and **Perception**, [`sim_bringup.launch.py`](../src/optimus_bringup/README.md) exposes a fail-fast `dev_mode` argument and `odom_source` (`ground_truth` | `ekf`):

| `dev_mode` | Active Real Subsystem(s) | Mocks / Shims Injected | Typical Command |
|---|---|---|---|
| **`disabled`** *(default)* | Full stack (`estimation`, `perception`, `planning`, `control`) | None | `ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=disabled` |
| **`control_only`** | `optimus_control` | `mock_trajectory_node` + `gt_odom_shim_node` | `./scripts/run_l3_control.sh --task 2 --controller pure_pursuit` |
| **`planning_only`** | `optimus_planning` | `mock_environment_node` + `mock_controller_node` + `gt_odom_shim_node` | `./scripts/run_l3_planning.sh --task 2 --verify` |
| **`estimation_only`** | `optimus_estimation` | `mock_trajectory_node` + `mock_controller_node` | `./scripts/run_l3_estimation.sh --task 2 --estimator ekf_rl --verify` |
| **`perception_sim`** | `optimus_estimation` + `optimus_perception` | Teleop via `/cmd_vel_teleop` | `ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=perception_sim` |
| **`perception_bag`** | `optimus_perception` | Offline MCAP replay (`scripts/replay_bag.sh`) | `ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=perception_bag` |

All Gazebo-only mocks (`mock_environment_node`, `mock_trajectory_node`, `mock_controller_node`, `gt_odom_shim_node`, `l3_trace_node`) live strictly inside [`optimus_simulation`](../src/optimus_simulation/README.md) so autonomy packages never import `/ground_truth/odom`. See [`docs/design/v2/parallel_workflow.md`](design/v2/parallel_workflow.md) for details.

---

## 5. GitHub Workflow & Branching

The repository follows a clean trunk-based Pull Request workflow:
1. **Never push directly to `main`:** Every feature, fix, or documentation update is developed on a dedicated branch created from `main` (e.g., `feat/estimation-ekf`, `feat/mission-fsm-task2`, `feat/eval`, `feat/operator-workflow-and-viz`, `docs/agentic-toolkit`).
2. **Verify locally before opening a PR:**
   - Build cleanly: `colcon build --symlink-install`
   - Pass L1 unit tests: `colcon test --ctest-args -E xmllint && colcon test-result --verbose`
   - Pass the relevant L3 closed-loop Gazebo check (`./scripts/run_l3_*.sh --verify --headless` or `dev_mode:=disabled`).
3. **Pull Request standards:** Include a concise summary, L1/L3 test outputs, `optimus_eval` metrics (lap time, tracking error, tape touches, collisions), and visuals (Gazebo, RViz2, PlotJuggler, or HUD screenshots) when behavior changes.
4. **Repository privacy:** Keep the GitHub repository **private** until the Week 15 course submission deadline.

---

## 6. Evaluation & Observability (`optimus_eval`)

[`optimus_eval`](../src/optimus_eval/README.md) centralizes all scoring, live HUDs, and offline analysis without cluttering autonomy packages:
- **Ground-Truth Scoring (`sim_evaluator_node` + `evaluator.py`):** Uses pure-Python 2D Separating Axis Theorem (SAT) geometry against exact SDF track/obstacle coordinates to measure `outer_tape_touches`, `center_tape_touches`, `obstacle_collisions`, `min_tape_clearance`, `min_obstacle_clearance`, and `elapsed_time`.
- **Automated L3 Verifiers:** `l3_trace_node` and `run_l3_*.sh --verify` print machine-greppable `L3 VERDICT: PASS|FAIL` lines and `SCORECARD` summaries for CI and regression checks.
- **Live & Offline Debugging:**
  - **PyQt5 HUD (`sim_hud_node`):** Live telemetry, run controls, speed profile switching, and one-click RViz2 launcher.
  - **RViz2 (`src/optimus_eval/rviz/`, `./scripts/rviz.sh`):** Pre-configured layouts including `e2e_debug.rviz`, plus subsystem layouts.
  - **PlotJuggler (`src/optimus_eval/plotjuggler/`):** Time-series layouts for comparing `/odometry/filtered` vs. `/ground_truth/odom` and `/cmd_vel` tracking.
  - **Benchmarks (`src/optimus_eval/benchmarks/`):** Standalone offline analysis scripts per subsystem.

---

## 7. Package & Documentation Map

### ROS 2 Packages (`src/`) & Scripts
- [`optimus_interfaces`](../src/optimus_interfaces/README.md) — Frozen `v0.2.0` `.msg` contracts.
- [`optimus_description`](../src/optimus_description/README.md) — Parameterized URDF/Xacro robot model.
- [`optimus_simulation`](../src/optimus_simulation/README.md) — Gazebo Fortress worlds, bridges, `twist_mux`, and `dev_mode` mocks.
- [`optimus_estimation`](../src/optimus_estimation/README.md) — `ekf_rl` (`robot_localization` + `sensor_covariance_node`) and `wheel_only` benchmark backend.
- [`optimus_perception`](../src/optimus_perception/README.md) — Lane/obstacle detectors and `world_model_node` (Option B).
- [`optimus_planning`](../src/optimus_planning/README.md) — 9-state `MissionFSM` and `TrajectoryGeneratorBase`.
- [`optimus_control`](../src/optimus_control/README.md) — C++17 `motion_controller_node`, `TrackerBase` (`pid`, `pure_pursuit`), and `VelocitySmoother`.
- [`optimus_eval`](../src/optimus_eval/README.md) — `evaluator.py`, `sim_evaluator_node`, PyQt5 `sim_hud_node`, benchmarks, RViz2, and PlotJuggler assets.
- [`optimus_bringup`](../src/optimus_bringup/README.md) — `sim_bringup.launch.py`, `supervisor_node`, and `safe`/`fast`/`turbo` presets.
- [`scripts/`](../scripts/README.md) — Setup, operator console (`run.sh`), L3 verifiers (`run_l3_*.sh`), RViz2 launcher (`rviz.sh`), and MCAP bag tools.

### Design & Progress Docs
- [`docs/design/v2/README.md`](design/v2/README.md) — Full v2 specification index.
- [`docs/progress/README.md`](progress/README.md) — Milestone 1 completion status and sub-team backlog.
- [`docs/agentic_toolkit.md`](agentic_toolkit.md) — AI-agent skills and MCP servers for ROS 2/Gazebo workflows.
