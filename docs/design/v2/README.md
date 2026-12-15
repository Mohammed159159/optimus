# Optimus — MCT443s Autonomous Mobile Robot Design Specification (v2)

This directory is the **single source of truth** for the **Optimus** ROS 2 Humble stack for **MCT443s Design of Autonomous Systems**. All contradictions from `v1` have been resolved and archived under [`../v1/`](../v1/) (with review notes under [`../v1/review/`](../v1/review/)).

---

## 1. Document Map

Each document owns one concern so teammates can reference the exact contract they need without wading through a monolith:

| Document | Authoritative Scope |
|---|---|
| [`architecture.md`](./architecture.md) | 6-stage ROS 2 pipeline, canonical topic/frame/QoS contract, TF tree, `world_model_node` (Option B), `twist_mux` arbitration, and two-level decoupling pattern |
| [`interfaces.md`](./interfaces.md) | Frozen `optimus_interfaces` (`v0.2.0`) definitions (7 `.msg` files), mission/world-model/EKF service contracts, `CMakeLists.txt`, `package.xml`, and contract verification commands |
| [`mission_and_fsm.md`](./mission_and_fsm.md) | 9-state mission FSM (Task 1 & Task 2), state-to-mode mapping, gated two-signal finish detection, tape-end coasting, and `< 30 s` between-run reset workflow |
| [`simulation_and_workspace.md`](./simulation_and_workspace.md) | 9-package workspace layout (`optimus_eval` extracted), configurable robot geometry baseline, Task 1/2 world coordinates, explicit Gazebo Fortress URDF `<topic>` scoping, `ros_gz_bridge` (`ignition.msgs.*`) & `ros_gz_image`, EKF guardrails, bringup presets, apt/`rosdep` environment setup, and L0–L3 verification |
| [`parallel_workflow.md`](./parallel_workflow.md) | Parallel sub-team development & evaluation workflow: `sim_bringup.launch.py` `dev_mode` isolation matrix (`disabled` default), Gazebo mock harnesses, MCAP bag recording/replay, Perception's 3 modes, and centralized `optimus_eval` benchmarking |
| [`operator_workflow.md`](./operator_workflow.md) | Operator workflow & runtime tooling: `supervisor_node` (`/optimus/reset_run` + sim E-stop), live `safe/fast/turbo` profile switching, `scripts/run.sh`, `scripts/rviz.sh`, and HUD operator controls |
| [`implementation_notes.md`](./implementation_notes.md) | Implementation-stage guardrails and pitfalls to honor when writing code: C++ `use_sim_time` timers, live `odom` tracking-error math, pre-deadband velocity smoothing, camera FOV & 3-tape vision traps, vision-anchored lane switching, corridor-MPC widening, and obstacle hysteresis |
| [`hardware_and_deferred.md`](./hardware_and_deferred.md) | Milestone 2 hardware notes (compute OS/Docker, MCU 200–500 Hz velocity PID + firmware watchdog, IMU mag-off, DDS Wi-Fi config, L4–L6 commissioning ladder) and deferred deliverables (mathematical modeling, MATLAB/Simulink bonus, Team Responsibility Sheet, report & video) |
| [`championship_playbook.md`](./championship_playbook.md) | Competition strategy to win 1st place (+5 speed bonus, zero tape-touch penalties, MATLAB bonus): curvature physics, future chassis/drivetrain sizing, curvature feedforward + LTV-MPC, `safe/fast/turbo` 3-run race plan, and automated Gazebo evaluator |

---

## 2. Current Milestone Scope & Key Locked Decisions

- **Active Focus (Milestone 1):** ROS 2 Humble software skeleton and full Gazebo Fortress (`ros_gz`) simulation for Task 1 (10 m single-lane keeping) and Task 2 (10 m two-lane obstacle avoidance with lane switching at 4 m and 8 m).
- **Sensor Stack (TA-Approved):** RGB-D camera (RGB for lane detection + Depth for obstacle detection — **approved by course TA** as satisfying §3.3), IMU, and wheel encoders. Downstream obstacle perception remains sensor-agnostic via `/perception/obstacles` so a 2D LiDAR or ultrasonic array can still plug in without modifying planning or control.
- **Environment Representation (§5.3):** Explicit **`world_model_node` (Option B)** living inside `optimus_perception`, publishing `/environment/state` (`optimus_interfaces/EnvironmentState`) and `/environment/markers` (`visualization_msgs/MarkerArray`).
- **Robot Geometry Baseline:** Keep `0.24 m` outer width (`0.215 m` wheel separation, `0.025 m` tire width, `0.035 m` wheel radius) for now, with **every physical dimension (`robot_width`, `wheel_separation`, `safety_margin`, etc.) externalized in Xacro and YAML** so tightening to `18–20 cm` when purchasing hardware is a single config edit.
- **Deferred Until After Skeleton Is Anchored:**
  - Physical hardware build, firmware, and `optimus_hardware` driver (captured in [`hardware_and_deferred.md`](./hardware_and_deferred.md)).
  - Optional MATLAB/Simulink bonus track (§5.7 / §7.4).
  - Mathematical modeling derivation, Team Responsibility Sheet (§9.4), Technical Report (§9.1), and 5–10 min Video (§9.3).
- **Repository Privacy Mandate (§9.2):** Keep the GitHub repository **private** throughout development and flip it **public only at Week 15 submission**.

---

## 3. Summary of v1 → v2 Upgrades

1. **Eliminated all cross-doc contradictions:** One canonical prefix (`optimus_*`), one canonical routing graph (`Perception → World Model → Planning → Control → twist_mux → Sim/HW`), and one canonical topic/QoS table.
2. **Upgraded `optimus_interfaces` (`v0.1.0` → `v0.2.0`):**
   - Removed dual-frame corruption from `LocalTrajectory.msg` (now 100% strictly in `odom`).
   - Replaced ambiguous `Obstacle.x` with unambiguous `x_front`, `y_center`, `width`, `length`, `height`, `lane_id`, and `confirmed`.
   - Added `tape_offsets_y[]` to `LaneState.msg` so Task 2's three parallel black tapes are representable cleanly.
   - Froze `TrajectoryPoint.left_bound` / `right_bound` as **raw drivable clearance**; `robot_width` and `safety_margin` live in YAML.
   - Added `EnvironmentState.msg` (including lane detection status for finish-line & coasting logic) and `MissionStatus.msg` (all 9 FSM states).
   - Added `/mission/start`, `/mission/stop`, `/mission/reset`, `/world_model/reset`, and `/set_pose` service contracts.
3. **Anchored ROS 2 Humble & Gazebo Fortress guardrails:** Native `ignition.msgs.*` types, explicit URDF `<topic>` scoping (including Fortress `rgbd_camera` `/camera/image` & `/camera/depth_image` sub-topic naming), `/clock` isolation, explicit QoS rules, C++ `rclcpp::create_timer` + startup/reset guards, locked EKF configuration, `twist_mux` command arbitration, and a reproducible `apt`/`rosdep` setup script spec.
4. **Reconciled subtle review-stage edge cases:**
   - Wired `world_model_node` into the canonical graph *and* into the `/mission/reset` sequence (preventing stale `progress_s` / cached obstacles on Run 2+).
   - Distinguished `MODE_STOP` (immediate zero velocity) from `MODE_FINISH` (smooth ramp-to-zero through the acceleration limiter while holding straight heading).
   - Preserved pre-deadband velocity feedback in the acceleration limiter and non-deadlocking ROS 2 service orchestration rules.
