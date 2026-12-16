# Optimus — Project Progress & Sub-Team Implementation Roadmap

This tracker summarizes what is already built in Milestone 1 and what each sub-team implements next.

---

## Completed So Far (Milestone 1 — 9-Package ROS 2 Skeleton Anchored)

- **Step 1: Reproducible Humble host setup ([`scripts/setup_humble_env.sh`](../../scripts/setup_humble_env.sh)) — Done**
- **Step 2: Frozen `optimus_interfaces` (`v0.2.0`, 7 messages) — Done** ([`interfaces.md`](../design/v2/interfaces.md))
- **Step 3: `optimus_description` + `optimus_simulation` — Done**
  Parameterized URDF/Xacro, Task 1 & Task 2 Gazebo Fortress worlds, `ros_gz_bridge` + `ros_gz_image`, `twist_mux`, and Gazebo-only dev mocks (`mock_trajectory_node`, `mock_environment_node`).
- **Step 4: `optimus_eval` (Centralized Evaluation, HUDs & Debug Tools) — Done**
  Shared pure-Python `evaluator.py` + `hud_base.py`, `sim_evaluator_node`, PyQt5 arcade `sim_hud_node`, Milestone 2 `hw_evaluator_node` / `hw_hud_node` skeletons, `benchmarks/`, `rviz/`, `plotjuggler/`, and 6/6 pytest unit tests.
- **Step 5: `optimus_estimation` — Done**
  `robot_localization` EKF (`ekf_rl`) with C++17 `sensor_covariance_node` (fixes Gazebo Fortress zero-covariance output while preserving calibrated hardware covariances), `wheel_only` RK2 benchmarking backend (`wheel_odom_estimator_node`), L1 GTests (`test_estimation_core`), and L3 Gazebo verifier (`scripts/run_l3_estimation.sh`). (`custom_ekf` is deferred/not implemented.)
- **Step 6: Autonomy Skeletons + L1 Test Stubs — Done**
  - `optimus_perception` (`ament_python`): thin-shell `lane_detector_node`, `obstacle_detector_node`, `world_model_node` (Option B), pure-Python cores, and `test/test_world_model.py`.
  - `optimus_planning` (`ament_python`): thin-shell `behavior_planner_node` (9-state `MissionFSM`, `/mission/status`, `/mission/start|stop|reset`), pure-Python `TrajectoryGeneratorBase`, and `test/test_mission_fsm.py`.
  - `optimus_control` (`ament_cmake`, C++17): thin-shell `motion_controller_node` (`rclcpp::create_timer` + `now == 0` / `dt <= 0` guards + `0.25 s` watchdog), pure-C++ `TrackerBase` & `VelocitySmoother`, and `test/test_tracker_core.cpp` (GTest).
- **Step 7: `optimus_bringup` & Operator Scripts — Done**
  `sim_bringup.launch.py` wiring all packages with fail-fast `dev_mode` isolation (`disabled | control_only | planning_only | perception_sim | perception_bag`), speed profile configs (`safe`/`fast`/`turbo`), interactive console [`scripts/run.sh`](../../scripts/run.sh), [`scripts/record_bag.sh`](../../scripts/record_bag.sh), and [`scripts/replay_bag.sh`](../../scripts/replay_bag.sh).

---

## Next Up — What Needs to Be Implemented (Parallel Sub-Team Backlog)

Because `optimus_interfaces` (`v0.2.0`) is frozen, each sub-team works in parallel using its own `dev_mode` and L1 tests (see [`docs/design/v2/parallel_workflow.md`](../design/v2/parallel_workflow.md)):

### 1. Perception (`optimus_perception`)
- Implement `LaneDetectorBase` backends (`threshold_centroid`, `ipm_sliding_window`) populating `tape_offsets_y[]` for Task 2's 3-tape layout and `/perception/debug_image`.
- Implement `ObstacleDetectorBase` (`depth_roi`, `virtual_scan`) outputting `x_front`, `y_center`, and conservative bounding boxes on `/perception/obstacles`.
- Implement `LocalWorldModel` (`world_model_node`): run-local `T_run_origin`, vision-anchored `(track_y_offset, track_heading)`, timestamp-matched `tf2` transform into `odom`, K-frame temporal confirmation, post-FOV obstacle retention, and `/environment/markers`.
- **Verify:** `colcon test` (`test_world_model.py`), live Gazebo (`dev_mode:=perception_sim`), and offline MCAP bag replay (`dev_mode:=perception_bag` + `scripts/replay_bag.sh`).

### 2. Planning (`optimus_planning`)
- Implement obstacle-triggered Task 2 transitions in `MissionFSM` (never hardcoded `4 m`/`8 m`), back-to-back pass-clearance lock (`0.35 m`), and the gated two-signal finish rule (`progress_s >= 9.20 m`).
- Implement `TrajectoryGeneratorBase` backends (`step_offset`, `cubic_spline`, `quintic_spline`) producing `LocalTrajectory` in `odom` with raw `left_bound`/`right_bound` corridor bounds and RViz `/planning/path_viz`.
- **Verify:** `colcon test` (`test_mission_fsm.py`) and Gazebo closed-loop (`dev_mode:=planning_only`).

### 3. Control (`optimus_control`)
- Implement `computeTrackingError` (REP-103 closest-point projection in `odom`) and `VelocitySmoother::smooth` (pre-deadband velocity/accel ramp feedback).
- Implement `TrackerBase` backends (`PIDTracker`, `StanleyTracker`, `PurePursuitTracker` with curvature feedforward `v * kappa_ref`, and optional `CorridorMpcTracker`).
- **Verify:** `colcon test` (`test_tracker_core` GTest) and Gazebo closed-loop (`dev_mode:=control_only`).

### 4. Estimation, Bringup & Integration Day (`optimus_estimation`, `optimus_bringup`, `optimus_eval`)
- `optimus_estimation` L1 & L3 verified (`ekf_rl` vs. `wheel_only` via `./scripts/run_l3_estimation.sh`, plus `planning_only` with `odom_source:=ekf`); inspect `/odometry/filtered` vs. `/ground_truth/odom` in PlotJuggler during full-stack runs as needed.
- Wire `profile:=safe|fast|turbo` YAML overrides into planning & control inside `sim_bringup.launch.py` and add a default RViz2 bringup config.
- **TODO (`optimus_eval` HUD & `scripts/run.sh`):** Add runtime task switching (`1 <-> 2`) from the PyQt5 HUD and `scripts/run.sh` (cleanly tearing down and relaunching `sim_bringup.launch.py` / `hw_bringup.launch.py` while preserving launch args and keeping sim/hardware in sync).
- On **Integration Day**, launch the full real stack (`dev_mode:=disabled`), run `./scripts/run.sh`, and tune speed presets against `optimus_eval`.
- **Implemented & Verified (`optimus_description`, `optimus_simulation`, `optimus_bringup`, `feat/simulation-mujoco`):** Opt-in MuJoCo simulation backend (`sim_backend:=mujoco`) alongside Gazebo Fortress — see [`simulation/MUJOCO_INTEGRATION_PLAN.md`](simulation/MUJOCO_INTEGRATION_PLAN.md).

### 5. Milestone 2 (Hardware) & Deferred Deliverables
Tracked in [`docs/design/v2/hardware_and_deferred.md`](../design/v2/hardware_and_deferred.md):
- Physical AMR build & `optimus_hardware` driver (MCU 200–500 Hz velocity PID + 200 ms firmware watchdog, udev rules, 6-DOF IMU).
- Complete `hw_evaluator_node` + `hw_hud_node` in `optimus_eval` and run the L4–L6 commissioning ladder.
- Optional MATLAB/Simulink bonus (`matlab/`), mathematical modeling write-up, Team Responsibility Sheet (§9.4), Technical Report (§9.1), and 5–10 min Video (§9.3).
