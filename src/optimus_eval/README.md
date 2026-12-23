# `optimus_eval`

Centralized ground-truth evaluation, operator HUDs, subsystem debug visualization, and offline bag benchmarking for the **Optimus** ROS 2 Jazzy AMR stack.

See [`docs/system.md`](../../docs/system.md) and the v2 design specs:
- [`docs/design/v2/architecture.md`](../../docs/design/v2/architecture.md) — system pipeline & topic/QoS contracts
- [`docs/design/v2/operator_workflow.md`](../../docs/design/v2/operator_workflow.md) — HUD controls, live profile switching, & `rviz.sh`
- [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md) — `dev_mode` isolation & centralized benchmarking
- [`docs/design/v2/simulation_and_workspace.md`](../../docs/design/v2/simulation_and_workspace.md) — Task 1/2 world geometry & robot footprint baseline
- [`docs/design/v2/hardware_and_deferred.md`](../../docs/design/v2/hardware_and_deferred.md) — Milestone 2 hardware evaluator/HUD scope
- [`docs/design/v2/championship_playbook.md`](../../docs/design/v2/championship_playbook.md) — competition scoring & `safe`/`fast`/`turbo` strategy

---

## 1. Package Layout & Sub-Guides

| Path | Purpose | Guide |
|---|---|---|
| [`optimus_eval/evaluator.py`](optimus_eval/evaluator.py) | Pure-Python 2D SAT geometry, hysteresis, & scorecard core | [Section 2](#2-pure-python-evaluator-core-evaluatorpy) |
| [`optimus_eval/metrics.py`](optimus_eval/metrics.py) | Pure-Python Control, Planning, Perception, & Estimation metrics | [Section 2](#2-pure-python-evaluator-core-evaluatorpy) |
| [`optimus_eval/sim_evaluator_node.py`](optimus_eval/sim_evaluator_node.py) | ROS 2 wrapper evaluating `/ground_truth/odom` in Gazebo | [Section 3](#3-simulation-evaluator--arcade-hud) |
| [`optimus_eval/sim_hud_node.py`](optimus_eval/sim_hud_node.py) | PyQt5 always-on-top arcade scoreboard, mission & profile controls | [Section 3](#3-simulation-evaluator--arcade-hud) |
| [`optimus_eval/hud_base.py`](optimus_eval/hud_base.py) | Shared PyQt5 Nord styling, RViz launcher, & profile YAML loader | [Section 3](#3-simulation-evaluator--arcade-hud) |
| [`optimus_eval/hw_evaluator_node.py`](optimus_eval/hw_evaluator_node.py) | Milestone 2 hardware evaluator skeleton (no `/ground_truth/odom`) | [Section 4](#4-hardware-evaluation--hud) |
| [`optimus_eval/hw_hud_node.py`](optimus_eval/hw_hud_node.py) | Hardware data source for the same arcade HUD | [Section 4](#4-hardware-evaluation--hud) |
| [`optimus_eval/debug_viz_node.py`](optimus_eval/debug_viz_node.py) | Live subsystem error metrics & `/eval/debug_markers` (`MarkerArray`) | [Section 5](#5-live-debug-visualization--offline-benchmarks) |
| [`config/evaluator_params.yaml`](config/evaluator_params.yaml) | Default geometry & hysteresis parameters for `sim_evaluator_node` | — |
| [`benchmarks/`](benchmarks/README.md) | Offline MCAP bag analyzers & benchmark scripts | [`benchmarks/README.md`](benchmarks/README.md) |
| [`rviz/`](rviz/README.md) | Pre-configured RViz2 layouts (`e2e_debug.rviz`, per-subsystem views) | [`rviz/README.md`](rviz/README.md) |
| [`plotjuggler/`](plotjuggler/README.md) | PlotJuggler `.xml` layouts for odometry, tracking, & latency | [`plotjuggler/README.md`](plotjuggler/README.md) |

---

## 2. Pure-Python Evaluator Core (`evaluator.py`)

`optimus_eval/evaluator.py` has **zero ROS dependencies**, making it fast to unit-test with `pytest` and reusable across simulation, offline bag analysis, and future hardware tooling.

### 2D SAT Geometry (`sat_obb_aabb_clearance`)
- **World entities (`AxisAlignedBox`):**
  - **Task 1:** outer tapes `tape_right` (`y = -0.20 m`) and `tape_left` (`y = +0.20 m`), spanning `tape_x_min` (`-0.50 m`) to `tape_x_max` (`10.50 m`), width `0.020 m`.
  - **Task 2:** outer tapes at `y = -0.20 m` and `y = +0.60 m`, plus `tape_center` at `y = +0.20 m` (tracked separately), and static obstacles `obstacle_1_box` (`cx=4.0, cy=0.0, hx=0.12, hy=0.11`) and `obstacle_2_bag` (`cx=8.0, cy=0.40, hx=0.13, hy=0.11`).
- **Robot footprints (`OrientedBox` via `obb_from_robot_local`):**
  - **Tape checks (`footprint_mode`):** `'wheels'` *(default)* checks left/right drive wheel OBBs (`wheel_separation=0.273`, `wheel_width=0.033`, `wheel_radius=0.0418`) and both ball casters (`caster_x=0.2088`, `caster_y=0.083`, `caster_radius=0.0105`); `'chassis'` checks the full chassis envelope.
  - **Obstacle collisions:** always checked against the full physical robot OBBs (chassis + left/right drive wheels).
- **Exact 2D Separating Axis Theorem (`sat_obb_aabb_clearance`):** projects onto world X/Y and OBB local X/Y axes, returning signed clearance (`> 0.0` when separated, `<= 0.0` when touching or intersecting).

### Rising-Edge Hysteresis (`RisingEdgeContactTracker`)
To prevent a single graze from spamming touch/collision counts across consecutive ticks:
1. A contact increments `count` **strictly on the rising edge** (`clearance_m <= 0.0` while `not active`).
2. `active` only clears after `clearance_m >= clear_threshold_m` for `clear_ticks_required` consecutive ticks (defaults: `tape_clear_threshold_m=0.005`, `tape_clear_ticks=3`; `obstacle_clear_threshold_m=0.010`, `obstacle_clear_ticks=3`).

### Run Timing & Scorecard (`SimulationEvaluatorCore.step`)
- **Timer start:** latches `sim_time_s` once `x >= motion_start_x` (`0.020 m`).
- **Finish detection:** tracks both `nose_crossed` (front of chassis OBB `x_front >= finish_x`, `10.00 m` — freezes contact counters) and `full_cleared` (rear of chassis OBB `x_rear >= finish_x`).
- **Metrics (`EvalSnapshot`):** `tape_touches`, `center_tape_touches`, `obstacle_collisions`, `min_tape_clearance`, `min_obstacle_clearance`, `elapsed_time_s`, `nose_cross_time_s`, `full_clear_time_s`, and newly triggered event lists.

> **Pure-Python Subsystem Metrics (`metrics.py`):** Complements `evaluator.py` with ROS-free helpers for Control (`compute_tracking_error`, `summarize_control_run`), Planning (`evaluate_trajectory_horizon`, `summarize_planning_run`), Perception (`compute_gt_lane_error`, `match_obstacles_frame`, `summarize_lane_perception`, `summarize_obstacle_perception`), and Estimation (`compute_estimation_error`, `summarize_estimation_run`).

---

## 3. Simulation Evaluator & Arcade HUD

### `sim_evaluator_node`
Wraps `SimulationEvaluatorCore` for Gazebo runs (configured via [`config/evaluator_params.yaml`](config/evaluator_params.yaml)):

- **Subscription:** `/ground_truth/odom` (`nav_msgs/msg/Odometry`, `SensorDataQoS`)
- **Publishers (`Reliable`, `Volatile`):**
  - `/eval/tape_touches` (`std_msgs/msg/Int32`)
  - `/eval/center_tape_touches` (`std_msgs/msg/Int32`)
  - `/eval/obstacle_collisions` (`std_msgs/msg/Int32`)
  - `/eval/finished` (`std_msgs/msg/Bool`)
  - `/eval/min_tape_clearance` (`std_msgs/msg/Float64`)
  - `/eval/min_obstacle_clearance` (`std_msgs/msg/Float64`)
  - `/eval/elapsed_time` (`std_msgs/msg/Float64`)
- **Reset Service:** `/eval/reset` (`std_srvs/srv/Trigger`) — resets all counters, clearances, and hysteresis latches.
- **Scorecard Log:** Once `full_cleared` becomes `True`, logs a single `[SCORECARD]` summary line with `nose_time`, `full_clear_time`, `outer_tape_touches` (and penalty `tape_touches // 3`), `center_crosses`, `collisions`, `min_tape_clr`, and `min_obs_clr`.

### `sim_hud_node` (PyQt5 Arcade HUD)
`SimHudNode` + `ArcadeHudWindow` provide an always-on-top, draggable dark-mode overlay subscribing to `/eval/*` and exposing:

| Control | Action |
|---|---|
| **START / STOP** | Calls `/mission/start` and `/mission/stop` (`std_srvs/srv/Trigger`) asynchronously |
| **RESET** | Calls `/optimus/reset_run` (supervisor); if unavailable (standalone `sim.launch.py`), falls back to Gazebo `set_pose` teleport (`gz`) + `/eval/reset` |
| **SAFE / FAST / TURBO** | Sets the `profile` parameter of `supervisor_node`, which applies the preset to the planner and controller (see [`optimus_bringup`](../optimus_bringup/README.md#speed-profiles)). The highlighted button follows `/optimus/profile`, so it shows the profile actually in use and snaps back if a switch is rejected. No profile files are needed on the HUD's machine |
| **RViz Launcher** | Dropdown populated from `share/optimus_eval/rviz/*.rviz` (defaults to `e2e_debug.rviz`) + **RVIZ** button spawning `rviz2` with `use_sim_time:=true` |
| **Scoreboard & Confetti** | Live timer, personal `BEST`, status pill (`READY` / `RACING` / `FINISHED`), touch/collision counters with `-(touches // 3)` penalty, cm clearances, and finish confetti |

---

## 4. Hardware Evaluation & HUD

Physical hardware has no `/ground_truth/odom`, so Milestone 2 separates hardware evaluation and trackside monitoring into two nodes (`hw_evaluator_node` is still a skeleton):

- **`hw_evaluator_node` ([`optimus_eval/hw_evaluator_node.py`](optimus_eval/hw_evaluator_node.py)):**
  - Subscribes to `/odometry/filtered` (`Odometry`), `/environment/state` (`EnvironmentState`), and `/mission/status` (`MissionStatus`, `TransientLocal`), and exposes `/eval/elapsed_time`, `/eval/finished`, and `/eval/reset`.
  - *TODO(milestone2):* wire callbacks to compute estimated speed/accel profiles, perceived corridor clearances, and `MissionStatus`-latched start/finish times.
- **`hw_hud_node` ([`optimus_eval/hw_hud_node.py`](optimus_eval/hw_hud_node.py)):**
  - The same window and controls as `sim_hud_node`: `HwHudNode` subclasses `SimHudNode` and replaces only the data sources and metric rows. Change the shared window in `sim_hud_node.py`.
  - Shows mission state, planner message, timer, progress, speed, ESP32 link (`/wheel_states`), camera (`/camera/camera_info`), and E-stop lock. Tape touches and collisions are not scored, since there is no ground truth.
  - RESET only calls `/optimus/reset_run`. Put the robot back at the start line first.
  - Runs on an operator PC on the same `ROS_DOMAIN_ID` as the robot, started by [`optimus_operator`](../optimus_operator/README.md): `ros2 launch optimus_operator operator.launch.py`.
  - *TODO(milestone2):* battery voltage, once the firmware publishes it.

---

## 5. Live Debug Visualization & Offline Benchmarks

- **`debug_viz_node` ([`optimus_eval/debug_viz_node.py`](optimus_eval/debug_viz_node.py)):** Subscribes to `/ground_truth/odom`, `/odometry/filtered`, `/planning/trajectory`, and `/perception/lane_state` to publish live subsystem error topics (`/eval/tracking_error_y`, `/eval/tracking_error_psi`, `/eval/planning_peak_curvature`, `/eval/planning_min_corridor_margin`, `/eval/perception_lane_err_y`, `/eval/perception_lane_err_psi`, `/eval/estimation_err_xy`, `/eval/estimation_err_yaw`) and `/eval/debug_markers` (`MarkerArray`) for RViz2.
- **Offline Bag Analyzers & Recording:** See [`benchmarks/README.md`](benchmarks/README.md) for `record_eval_bag.sh` and per-subsystem analyzers (`analyze_planning.py`, `analyze_control.py`, `analyze_perception.py`, `analyze_estimation.py`).
- **RViz2 & PlotJuggler Layouts:** See [`rviz/README.md`](rviz/README.md) and [`plotjuggler/README.md`](plotjuggler/README.md).

---

## 6. Unit Tests

Run the pure-Python evaluator and metrics unit tests (`test/test_evaluator.py`, `test/test_metrics.py`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_eval --symlink-install
source install/setup.bash
pytest src/optimus_eval/test
```
