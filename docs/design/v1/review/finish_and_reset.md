Ran check robot_localization SetPose service
Ran verify SetPose service name in ros_filter.hpp

Here is a clean, competition-safe way to solve all three parts without adding complexity or risking an early stop.

---

### 1. Reliable Finish Detection (Never Stop at `9.9 m`)

Do **not** trigger finish on raw `x >= 10.0` alone (wheel slip or start-line placement could stop you at `9.9 m`) and do **not** trigger on raw tape loss alone (because the camera looks `~0.4–1.0 m` ahead of `base_footprint`, the tape leaves the camera ROI around `x ≈ 9.0–9.5 m`, and brief vision dropouts happen mid-run).

Use a **gated two-signal finish rule** in `behavior_planner_node`:

1. **Arming gate (`x_run >= 9.2 m`):** Ignore finish triggers until run-local progress passes `9.2 m` (prevents false stops during lane switches or glare earlier on the track).
2. **Primary trigger (tape-end + calibrated rollout):** Inside `x_run >= 9.2 m`, if both left and right tapes disappear from the near-field camera ROI for `N` consecutive frames (e.g., `5` frames), switch to a short straight rollout for `camera_near_roi_offset + finish_margin` (e.g., `0.40 m + 0.25 m`) so the **entire chassis** clears the `10.0 m` line.
3. **Odometry backstop (`x_run >= 10.35 m`):** If the track tape extends past `10.0 m` (like your Gazebo `10.5 m` world) or tape-end isn't cleanly seen, force `MODE_FINISH` unconditionally at `10.0 m + finish_overshoot_m` (e.g., `0.35 m` absorbs ~3% slip + start alignment tolerance).
4. **Make it 1-line tunable:** Expose `finish_arm_x`, `finish_overshoot_x`, and `use_tape_end_finish` in YAML so you can adapt in 10 seconds once you see whether the venue tape ends right at `10.0 m` or extends past it.

---

### 2. What Happens When the Tape Ends at `10 m`

Handle the end-of-tape transition in **two phases** so the robot never swerves on missing pixels or skids at the line:

1. **Heading-Hold Coast (inside the final `~0.5–1.0 m` when tape disappears):**
   - As soon as `lane.confidence < min_conf` (or `left_detected == right_detected == false`) while `x_run >= 9.2 m`, **stop feeding `LaneState` into the lateral/heading correction**.
   - Hold the last vision-anchored track heading (`psi_lane_odom`) and extend a straight `LocalTrajectory` segment past `10.5 m`. EKF + IMU gyro will hold heading within `< 0.5°` over that final `< 1 m`.
2. **Controlled `MODE_FINISH` Stop:**
   - Once the finish condition triggers, `behavior_planner_node` latches `MODE_FINISH` and emits `target_speed = 0.0` (instead of cutting motor PWM abruptly).
   - `optimus_control` ramps `v -> 0` through its acceleration limiter to a smooth standstill and locks out motion until reset.

---

### 3. Fast Reset Between the 3 Timed Runs (No Rebooting)

To hit a `< 30 s` turnaround (well inside PDF §7.3's `5 min` limit), keep all ROS 2 nodes running and add a **`/mission/reset`** + **`/mission/start`** (`std_srvs/srv/Trigger`) workflow:

1. **Pose & Odometry Reset (Two-Layer):**
   - **Never fuse absolute wheel pose `(x, y)` into EKF:** Configure `ekf_node` (`robot_localization`) to fuse wheel **velocities (`vx`, optionally `vyaw`)** + IMU **`vyaw`** (not raw wheel `(x, y)` counters). That way an ongoing encoder count at `x = 10 m` cannot fight a reset.
   - **Run-local origin inside `behavior_planner_node` (primary):** On `/mission/reset`, once the robot is placed back at the start line and stationary for `~0.5–1.0 s`, snapshot `T_run_origin = current_ekf_pose`. Compute all `x_run, y_run, psi_run` relative to `T_run_origin`! This instantaneously resets the planner's coordinate frame to `(0, 0, 0)` in `1 ms` even if `imu0_relative` in `robot_localization` only latched at node boot.
   - **Clean RViz/PlotJuggler reset (secondary):** Also call `ekf_node`'s built-in `set_pose` service (`robot_localization/srv/SetPose` — verified in `/opt/ros/humble/share/robot_localization/srv/SetPose.srv` and `ros_filter.hpp`) with `(0, 0, 0)` so plots and TF also restart cleanly at the origin.
2. **Planner & Perception State Reset:**
   - `/mission/reset` transitions the FSM back to `IDLE` (`MODE_STOP`), clears obstacle persistence counters and `passed_obstacles` flags, resets the vision-anchored lane offset estimator, and keeps `/cmd_vel = 0`.
3. **Between-Run Operator Sequence (~15 seconds total):**
   1. Place robot on the start jig in the right lane (wait `1 s` still).
   2. Run `./scripts/next_run.sh safe|fast|turbo` — calls `/mission/reset`, sets the speed preset YAML/params (`safe` → `fast` → `turbo`), starts a fresh `rosbag2` (`run_<k>`), and waits for Enter (or calls `/mission/start`).
