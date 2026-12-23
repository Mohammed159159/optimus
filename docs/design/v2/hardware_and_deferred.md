# Postponed Hardware Notes, Commissioning Ladder (L4–L6) & Deferred Deliverables

Milestone 1 focuses strictly on the ROS 2 Jazzy simulation stack and software skeleton. Everything below is deliberately deferred until the skeleton is anchored—and recorded here so zero critical hardware, safety, or grading requirements are lost when Milestone 2 and final deliverables begin.

---

## 1. Milestone 2 Hardware Integration Notes

The physical AMR keeps the **same ROS 2 topic boundary** as Gazebo (`/cmd_vel`, `/wheel/odom`, `/imu/data`, RGB-D camera topics), so no autonomy code changes. No separate `optimus_hardware` package is needed: the ESP32 runs micro-ROS, `realsense2_camera` drives the D435i, and `optimus_bringup/launch/hw_bringup.launch.py` starts them with two adapter nodes from `optimus_estimation`. See the [hardware launch and firmware contract](../../../src/optimus_bringup/README.md).

### 1.1 Sensor Stack & TA Approval Record
- **Approved configuration:** RGB-D camera (TA-approved substitute covering both lane detection and obstacle detection under §3.3), IMU, and wheel encoders.
- **Swap readiness:** Because `obstacle_detector_node` publishes sensor-agnostic `/perception/obstacles` (`ObstacleArray`), if real-world RGB-D depth struggles with glossy/black bags or CPU load on the onboard computer, a 2D LiDAR (`/scan`) or ultrasonic array can still drop in with zero changes to `world_model_node`, `optimus_planning`, or `optimus_control`.

### 1.2 Onboard Compute Platform & OS / Docker Traps (PDF §3.2)
Verify Ubuntu 24.04 / ROS 2 Jazzy compatibility **before** buying the compute board:
- **Raspberry Pi 4 (4/8 GB):** Runs Ubuntu 24.04 Server + native ROS 2 Jazzy apt packages.
- **Raspberry Pi 5:** Supported by official Ubuntu 24.04 images, so ROS 2 Jazzy apt packages install natively (no Docker needed).
- **NVIDIA Jetson Nano (original 2/4 GB):** Officially maxes out at JetPack 4.6 (Ubuntu 18.04) — **cannot** `apt install ros-jazzy-*` natively without Docker or source build. **Jetson Orin Nano** on JetPack 7.2 or newer is Ubuntu 24.04, so Jazzy apt packages install natively (run `scripts/setup_jetson_env.sh`). JetPack 6 is Ubuntu 22.04 and would need a container or source build.
- **ESP32/Arduino + Wireless External Laptop:** High risk for RGB-D cameras! Uncompressed 640×480@30fps RGB + `32FC1` Depth requires `~30–50 MB/s`, which saturates university Wi-Fi and causes severe latency spikes. Strongly prefer **onboard compute** (Pi 4 / Orin Nano); if wireless offload is unavoidable, use a dedicated 5 GHz hotspot + compressed transport (`image_transport` MJPEG) and never ship raw depth frames over Wi-Fi.

### 1.3 Drivetrain, Low-Level Wheel PID & Firmware-Layer Watchdog
- **Closed-loop MCU velocity PID (`200–500 Hz`):** Gazebo's `DiffDrive` plugin translates `/cmd_vel` into exact wheel speeds automatically. On real hardware with 2 rear DC motors, run a quadrature-encoder wheel-velocity PID loop on an MCU (ESP32/STM32/Arduino) to reject battery voltage sag across the 3 timed runs, motor deadband, and left/right motor asymmetry.
- **Firmware-Layer Watchdog (Mandatory Crash Safety):** ROS 2 node destructors do not run on `SIGKILL`, segfault, or Wi-Fi/USB drop. Implement a **hardware/firmware timeout inside the MCU**: if no valid velocity frame arrives over serial/micro-ROS for `200 ms`, immediately force motor PWM to `0` (coast/brake).
- **Physical E-Stop:** Wire an easily reachable physical power-cutoff switch in series with motor driver power (independent of compute/ROS 2).
- **Persistent Device Naming (`udev`):** Add udev rules (`/dev/optimus_mcu`, `/dev/optimus_imu`, `/dev/optimus_cam`) so USB re-enumeration never breaks bringup.

### 1.4 IMU Magnetometer Trap
- Cheap 9-DOF IMUs (BNO055, MPU9250) experience `20–40°` yaw jumps indoors due to DC motor currents and floor rebar.
- On a 10-second run, **disable the magnetometer**: run 6-DOF gyro+accel (`IMUPLUS` mode on BNO055, or calibrated gyro $\dot{\psi}$ on ICM-20948 / MPU6050) with static gyro-bias calibration during the `1 s` standstill before `/mission/start`.

### 1.5 DDS Networking & Time Sync (M1 vs. M2)
- Milestone 1 uses `ROS_LOCALHOST_ONLY=1` for lab isolation.
- In Milestone 2, when connecting a monitoring laptop (RViz2 / PlotJuggler / `run.sh`) wirelessly:
  - Set `ROS_LOCALHOST_ONLY=0`, assign a unique `ROS_DOMAIN_ID` (`0–101`), and configure **CycloneDDS (`rmw_cyclonedds_cpp`) with explicit unicast peers** (`AllowMulticast=false`) so university Wi-Fi multicast filtering does not break discovery.
  - Synchronize robot and laptop clocks with **`chrony`** (`makestep` at boot only) if comparing cross-machine `header.stamp` values.

### 1.6 Milestone 2 Hardware HUD (`hw_hud_node` & `hw_evaluator_node` in `optimus_eval`)
- **Shared window, separate data:** `hw_hud_node` reuses the `sim_hud_node` window and mission controls with hardware data sources. `sim_hud_node` and `sim_evaluator_node` rely on `/ground_truth/odom` and Gazebo's `/world/*/set_pose` teleport service, neither of which exists on the physical vehicle.
- **Shared core in `optimus_eval`:**
  - `hw_evaluator_node` reuses `optimus_eval.evaluator` alongside `/odometry/filtered`, `/environment/state`, and `/mission/status` to measure **run timing, peak speed/accel profiles, and estimated tracking error** (never true physical tape touches).
  - `hw_hud_node` shares `optimus_eval.hud_base` widgets/theming, subscribes to `/mission/status` (`optimus_interfaces/MissionStatus`) for live FSM state, elapsed run time, and `progress_s`, and displays **hardware-specific health telemetry** from `optimus_hardware`: **MCU watchdog heartbeat/timeout status**, **battery voltage** (3S LiPo sag monitor), and **physical/software E-stop state**.
- **Future In-HUD Mission Control:** Both `sim_hud_node` and `hw_hud_node` can later embed direct mission-control buttons (`Start`, `Stop`, `Reset`, and `safe / fast / turbo` profile selectors) calling `/mission/start`, `/mission/stop`, and `/mission/reset` directly—complementing or replacing `scripts/run.sh`.

---

## 2. Hardware Commissioning Ladder (L4–L6)

Do not jump straight from passing Gazebo (L3) to full-speed physical runs. Gate Milestone 2 through three explicit physical verification levels:

| Level | Physical Setup | Required Evidence Before Advancing |
|---|---|---|
| **L4** Hardware powered, wheels lifted | Robot on blocks (motors mechanically isolated or disabled) | Confirm udev symlinks, `ros2 topic hz` rates for camera/depth/IMU/encoders, `ros2 topic info -v` QoS matches, TF tree (`view_frames`), intrinsic/extrinsic camera calibration, and encoder tick signs (`+x` forward, `+yaw` CCW) |
| **L5** Controlled low-speed motion & fault injection | Bounded test track, operator present with physical cutoff switch | 1. Measure minimum actuation-onset velocity (deadband) and set YAML limits from it.<br>2. Verify MCU wheel-velocity PID step response.<br>3. **Firmware watchdog kill test:** command slow forward motion, `kill -9` `motion_controller_node` (or unplug serial), and verify wheels stop within `< 250 ms`. |
| **L6** Supervised timed track runs | Full 10 m Task 1 & Task 2 taped arena, MCAP `rosbag2` recording enabled | Execute `safe → fast → turbo` presets; verify zero collisions, tape-touch count, finish-line stop margin, and `< 30 s` between-run resets |

---

## 3. Deferred Project Deliverables Backlog (PDF §2, §5.1, §5.7, §9)

To be completed after the ROS 2 skeleton is anchored and running in Gazebo:

1. **Mathematical Modeling (PDF §5.1 & §9.1 #3):** Document differential-drive forward/inverse kinematics ($v, \omega \leftrightarrow \omega_L, \omega_R$), nonholonomic motion equations, lateral tire-slip/curvature acceleration bounds ($a_y = v^2\kappa$), and EKF state/measurement Jacobians.
2. **Optional MATLAB/Simulink Bonus (PDF §1, §5.7, §7.4):** Create `matlab/` containing:
   - Kinematic/dynamic diff-drive Simulink plant matching `optimus_description` parameters (`wheel_separation`, `wheel_radius`, motor time constant).
   - Task 1 & Task 2 simulation comparing PID vs. Stanley / Pure Pursuit / LTV-MPC.
   - Side-by-side validation plots (**MATLAB vs. Gazebo vs. Real Hardware** bags) directly feeding Technical Report §9.1 #10.
3. **Team Responsibility Sheet (PDF §2 & §9.4):** Explicitly map all 7–8 team members across the 8 required PDF subsystems (Modeling/Sim + MATLAB, ROS 2 Architecture/Interfaces/Bringup, Lane Perception, Obstacle Perception + World Model, State Estimation, Planning & Control, Hardware/MCU Integration, Testing/Evaluation/Report/Video) rather than treating `optimus_interfaces` as a full-semester role.
4. **Final Deliverables (PDF §9, Week 15 Deadline):**
   - **Technical Report (§9.1):** All 11 required sections backed by automated Gazebo & hardware evaluation plots.
   - **Code & README (§9.2):** Organized repo with complete run instructions; **keep GitHub repository PRIVATE until the Week 15 submission deadline, then make it PUBLIC**.
   - **Project Video (§9.3):** 5–10 minutes demonstrating the robot, Gazebo simulation, ROS 2 architecture (`rqt_graph` + RViz world model), hardware execution of both tasks, and performance conclusions.
   - **Section 8 Discussion Prep:** Walkthrough of pure-algorithm cores, obstacle-triggered Task 2 FSM transitions, and live/replayed RViz `/environment/markers` proving zero hardcoded 4 m / 8 m switches.
