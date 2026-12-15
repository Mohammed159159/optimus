# Simulation, Workspace Layout, EKF & Environment Setup (Milestone 1)

This document locks the Milestone 1 ROS 2 Humble workspace structure, configurable robot geometry, Gazebo Fortress (`ros_gz`) bridging rules, `robot_localization` EKF guardrails, bringup presets, and host dependency setup.

---

## 1. Workspace Layout & Language Split

Split the `colcon` workspace (`src/`) into **9 thin, role-aligned packages** so 7–8 teammates work on isolated branches with minimal merge conflicts:

| Package | Build Type | Language | Responsibility | Swap Mechanism |
|---|---|---|---|---|
| `optimus_interfaces` | `ament_cmake` | `.msg` | Frozen data contracts (7 messages; auto-generates C++ & Python) | Versioned (`v0.2.0`) |
| `optimus_description` | `ament_cmake` | Xacro / URDF | Parameterized chassis, wheels, IMU, RGB-D camera frames & inertials | Xacro args / YAML |
| `optimus_simulation` | `ament_cmake` | SDF / YAML / Py | Task 1 & Task 2 Gazebo Fortress worlds, `ros_gz_bridge` YAML, spawn launch, Gazebo-only dev mocks (`mock_trajectory_node`, `mock_environment_node`) | Launch args (`task`, `dev_mode`) |
| `optimus_eval` | `ament_python` | Python | Shared pure-Python `evaluator.py` core, `hud_base.py`, `sim_evaluator_node`, `sim_hud_node`, M2 `hw_evaluator_node`/`hw_hud_node` skeletons, `benchmarks/`, `rviz/`, `plotjuggler/` | Launch args (`enable_evaluator`, `enable_hud`) |
| `optimus_estimation` | `ament_cmake` | C++ / YAML | `robot_localization` EKF YAML profiles + optional custom C++ EKF/UKF | Launch arg (`estimator:=ekf_rl\|custom`) |
| `optimus_perception` | `ament_python` | Python | `lane_detector_node`, `obstacle_detector_node`, and **`world_model_node`** (PDF §5.3 environment representation) | YAML params (`lane_algo`, `obstacle_algo`) |
| `optimus_planning` | `ament_python` | Python | `behavior_planner_node` (9-state Task 1/2 FSM + swappable trajectory generators) | YAML params (`planner_algo`, `task_mode`) |
| `optimus_control` | `ament_cmake` | C++17 | `motion_controller_node` (`TrackerBase` → PID, Stanley, Pure Pursuit, LTV-MPC) + accel limiter | YAML param (`controller_type`) |
| `optimus_bringup` | `ament_python` | Python / YAML | Top-level launch files (`dev_mode` isolation, `rviz:=false`, `profile:=safe\|fast\|turbo`), `supervisor_node` (`/optimus/reset_run` + sim E-stop), `twist_mux` config, speed profiles (`safe/fast/turbo`) | Single entry point |

**Top-level repository folders (outside `src/`):**
- `docs/design/v2/` — Authoritative design specification (including [`parallel_workflow.md`](./parallel_workflow.md); v1 archived under `docs/design/v1/`).
- `scripts/` — `setup_humble_env.sh` (reproducible apt/`rosdep` install), `run.sh` (interactive `[s]`/`[x]`/`[r]`/`[p]`/`[t]`/`[v]`/`[q]` mission, profile, task, and RViz console for sim & hardware), `rviz.sh` (layout picker from `optimus_eval/rviz/` with automatic sim/wall-time detection), `record_bag.sh`, and `replay_bag.sh`.
- `matlab/` *(deferred)* — Optional MATLAB/Simulink bonus models & comparison scripts (§5.7).
- `src/optimus_hardware/` *(deferred to Milestone 2)* — Physical robot driver, udev rules, and MCU serial/micro-ROS bridge.

> **Why this C++ / Python split works:** C++17 in `optimus_control` and `optimus_estimation` delivers jitter-free `50–100 Hz` execution and clean `TrackerBase` polymorphism. Python in `optimus_perception` and `optimus_planning` enables rapid OpenCV/NumPy/FSM iteration and effortless walkthroughs during the §8 code defense. Any CPU-bound perception node can later be rewritten in C++ behind the exact same topic contract.

---

## 2. Configurable Robot Geometry Baseline (`optimus_description`)

Keep `0.24 m` outer wheel-to-wheel width as the Milestone 1 baseline, with **all dimensions parameterized via Xacro properties and shared YAML (`robot_width`, `wheel_separation`, `wheel_radius`, `safety_margin`, etc.)** so tightening the physical robot to `18–20 cm` when purchasing hardware requires zero code changes.

| Parameter | Xacro / YAML Key | Baseline Value | Design Rationale |
|---|---|---|---|
| **Total Outer Width** | `robot_width` | `0.240 m` | Fits 40 cm lane with `±0.08 m` nominal margin (below 30 cm max; easily tightened later via YAML/Xacro) |
| **Chassis Body ($L \times W \times H$)** | `chassis_length/width/height` | `0.28 × 0.18 × 0.08 m` | Leaves clearance for side-mounted drive wheels within `robot_width` |
| **Wheel Separation ($b$) & Tire Width** | `wheel_separation`, `wheel_width` | `0.215 m`, `0.025 m` | Outer envelope $= 0.215 + 0.025 = 0.240\text{ m}$ |
| **Wheel Radius ($r$)** | `wheel_radius` | `0.035 m` | 7 cm wheel diameter |
| **Drive Layout & Frame Origin** | — | Rear diff-drive + front low-friction caster (`mu = 0.01`) | `base_footprint` / `base_link` centered on rear drive axle midpoint (zero lateral ICR offset) |
| **RGB-D Camera Mount** *(TA-approved)* | `camera_x/z/pitch` | `x = +0.13 m`, `z = 0.18 m`, pitch `= +15°` down | Ground enters frame at `~0.345 m` ahead of `base_footprint`; single-lane tapes enter at `~0.41 m`; upper ray clears `+10°` above horizon for `2–4 m` obstacle detection (see [`implementation_notes.md`](./implementation_notes.md#31-corrected-camera-fov-and-blind-zone-geometry)) |
| **IMU Mount** | `imu_x/y/z` | `(0.0, 0.0, 0.05) m` | Centered over drive axle to minimize tangential acceleration coupling |

> **Static Optical Frame Guardrail:** Define `camera_optical_frame` as a fixed child of `camera_link` rotated by `rpy="${-pi/2} 0 ${-pi/2}"` (REP-103 optical convention: $+z$ forward, $+x$ right, $+y$ down) and explicitly set `<ignition_frame_id>camera_optical_frame</ignition_frame_id>` in the Gazebo sensor block.

---

## 3. World Coordinate Convention (`optimus_simulation`)

Use one consistent REP-103 frame (`+x` forward, `+y` left) across both Gazebo Fortress worlds:
- **Start Pose (Task 1 & Task 2):** `(x = 0.0, y = 0.0, yaw = 0.0)`.
- **Right Lane (and Task 1 Single Lane):** Centerline at `y = 0.0 m`; black electrical tape borders (`~0.02 m` wide) centered at `y = -0.20 m` and `y = +0.20 m`, running `x = -0.5 m` to `10.5 m` (configurable end at `10.0 m` to test tape-end finish detection!).
- **Left Lane (Task 2 only):** Centerline at `y = +0.40 m`; shared center tape at `y = +0.20 m`, outer left tape at `y = +0.60 m`.
- **Task 2 Obstacles:** Box/bag collision+visual models centered at `(x = 4.0 m, y = 0.0 m)` (right lane) and `(x = 8.0 m, y = +0.40 m)` (left lane) — test with both light cardboard and **dark/black bag textures**!
- **Finish Line:** `x = 10.0 m`.

---

## 4. Explicit Gazebo Fortress URDF `<topic>` Scoping & `ros_gz_bridge`

### 4.1 Explicit Unscoped `<topic>` Tags in URDF
Always declare flat `<topic>` tags inside `<gazebo>` blocks so Gazebo Fortress never auto-generates brittle `/model/<name>/...` or `/world/<w>/...` paths:

```xml
<!-- DiffDrive plugin: disable/ignore TF bridging so ekf_node is sole TF owner -->
<gazebo>
  <plugin filename="ignition-gazebo-diff-drive-system"
          name="ignition::gazebo::systems::DiffDrive">
    <left_joint>left_wheel_joint</left_joint>
    <right_joint>right_wheel_joint</right_joint>
    <wheel_separation>${wheel_separation}</wheel_separation>
    <wheel_radius>${wheel_radius}</wheel_radius>
    <topic>/cmd_vel</topic>
    <odom_topic>/wheel/odom</odom_topic>
    <tf_topic>/gazebo/unused_tf</tf_topic>
    <frame_id>odom</frame_id>
    <child_frame_id>base_footprint</child_frame_id>
    <odom_publish_frequency>50</odom_publish_frequency>
  </plugin>
</gazebo>

<!-- Ground-Truth OdometryPublisher (Benchmarking & PlotJuggler ONLY) -->
<gazebo>
  <plugin filename="ignition-gazebo-odometry-publisher-system"
          name="ignition::gazebo::systems::OdometryPublisher">
    <odom_frame>odom</odom_frame>
    <robot_base_frame>base_footprint</robot_base_frame>
    <odom_topic>/ground_truth/odom</odom_topic>
    <tf_topic>/gazebo/unused_gt_tf</tf_topic>
    <dimensions>2</dimensions>
    <odom_publish_frequency>50</odom_publish_frequency>
  </plugin>
</gazebo>

<!-- TA-Approved RGB-D Camera (Fortress publishes <topic>/image, <topic>/depth_image, <topic>/camera_info) -->
<gazebo reference="camera_link">
  <sensor name="rgbd_camera" type="rgbd_camera">
    <always_on>true</always_on>
    <update_rate>30</update_rate>
    <topic>/camera</topic>
    <ignition_frame_id>camera_optical_frame</ignition_frame_id>
    <camera>
      <horizontal_fov>1.2217</horizontal_fov> <!-- 70 deg -->
      <image><width>640</width><height>480</height><format>R8G8B8</format></image>
      <clip><near>0.10</near><far>10.0</far></clip>
      <noise><type>gaussian</type><mean>0.0</mean><stddev>0.005</stddev></noise>
    </camera>
  </sensor>
</gazebo>

<!-- IMU with realistic Gaussian noise from Day 1 -->
<gazebo reference="imu_link">
  <sensor name="imu" type="imu">
    <always_on>true</always_on>
    <update_rate>100</update_rate>
    <topic>/imu/data</topic>
    <ignition_frame_id>imu_link</ignition_frame_id>
    <imu>
      <angular_velocity>
        <z><noise type="gaussian"><mean>0.0</mean><stddev>0.002</stddev></noise></z>
      </angular_velocity>
    </imu>
  </sensor>
</gazebo>
```

> **Note on Fortress `rgbd_camera` sub-topics:** Setting `<topic>/camera</topic>` on a Fortress `rgbd_camera` sensor creates Ignition topics `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, and `/camera/points`. Always run `ign topic -l` after spawning to confirm exact names before starting the bridges. *(If a 2D LiDAR is ever swapped in later, attach a `<sensor type="gpu_lidar">` on `<topic>/scan</topic>` with `<ignition_frame_id>lidar_link</ignition_frame_id>`.)*

### 4.2 Bridge Splitting & Native Fortress Types (`ignition.msgs.*`)
Isolate lightweight control/clock topics in `ros_gz_bridge` (`parameter_bridge`) from heavy camera image streams in `ros_gz_image` (`image_bridge`) so `/clock` never jitters.

**Lightweight `parameter_bridge` YAML (uses native Fortress `ignition.msgs.*` — verify against installed `ros_gz_bridge` via `ign topic -i` & `--help`):**

| Gazebo Fortress Topic | ROS 2 Topic | Native Fortress Type → ROS 2 Type | Direction | Notes |
|---|---|---|---|---|
| `/clock` | `/clock` | `ignition.msgs.Clock` → `rosgraph_msgs/msg/Clock` | `GZ_TO_ROS` | Mandatory for `use_sim_time: true` |
| `/cmd_vel` | `/cmd_vel` | `geometry_msgs/msg/Twist` → `ignition.msgs.Twist` | `ROS_TO_GZ` | Sole publisher is `twist_mux` |
| `/wheel/odom` | `/wheel/odom` | `ignition.msgs.Odometry` → `nav_msgs/msg/Odometry` | `GZ_TO_ROS` | `Reliable` |
| `/imu/data` | `/imu/data` | `ignition.msgs.IMU` → `sensor_msgs/msg/Imu` | `GZ_TO_ROS` | Verify matched QoS with `ekf_node` |
| `/camera/camera_info` | `/camera/camera_info` | `ignition.msgs.CameraInfo` → `sensor_msgs/msg/CameraInfo` | `GZ_TO_ROS` | `SensorDataQoS` on subscribers |
| `/ground_truth/odom` | `/ground_truth/odom` | `ignition.msgs.Odometry` → `nav_msgs/msg/Odometry` | `GZ_TO_ROS` | Eval / PlotJuggler only |

**Image Streams (`ros_gz_image` `image_bridge`, separate process):**
- Bridge `/camera/image` and `/camera/depth_image` with `-p qos:=sensor_data` and remap to canonical ROS 2 topics:
  - `/camera/image` → `/camera/image_raw`
  - `/camera/depth_image` → `/camera/depth/image_raw` (`32FC1`, meters; sanitize `NaN`/`Inf`!)
- Do **not** bridge `/camera/points` unless specifically needed (avoids unnecessary DDS bandwidth).
- **Never bridge Gazebo `/tf`**.

### 4.3 Ground-Truth Simulation Evaluator (Option A — `sim_evaluator_node` in `optimus_eval`)
`sim.launch.py` launches `sim_evaluator_node` from `optimus_eval` (enabled by default via `enable_evaluator:=true`) against `/ground_truth/odom` (`SensorDataQoS`, `use_sim_time: true`):
- **Rising-edge tape intersection with hysteresis:** Computes exact 2D SAT signed clearance between the robot footprint (`footprint_mode: "wheels"` matching PDF §7.2, or `"chassis"` for full-envelope checks) and world tape strips (`0.02 m` wide). Per-tape latches require `>= 5 mm` separation for `3` consecutive ticks before re-arming so hovering on a tape counts once. In Task 2, shared center-tape (`y = +0.20 m`) crosses are published separately on `/eval/center_tape_touches` so valid lane switches do not inflate penalty counts.
- **Rising-edge obstacle collision counting:** Runs 2D SAT intersection between the full chassis + wheel OBBs and Task 2 static obstacle boxes (`obstacle_1_box`, `obstacle_2_bag`) with `10 mm` / `3`-tick separation hysteresis, publishing `/eval/obstacle_collisions` and continuous `/eval/min_obstacle_clearance`.
- **Finish-line crossing & scorecard:** Starts the elapsed sim timer on first movement (`x >= 0.02 m`), latches `/eval/finished` on rising-edge nose crossing (`x_front >= 10.0 m`), records both `nose_cross_time_s` and `full_clear_time_s` (`x_rear >= 10.0 m`), and logs an end-of-run scorecard. Call `/eval/reset` (`std_srvs/srv/Trigger`) between runs.
- **Future upgrade path:** Pure-Python geometry in `optimus_eval/optimus_eval/evaluator.py` is shared with Milestone 2 `hw_evaluator_node` while keeping SDF worlds and bridge configs untouched; if 3D physics contact confirmation is ever needed later, Gazebo Fortress `ignition-gazebo-touchplugin-system` (Option C) can be added cleanly alongside `sim_evaluator_node`.

### 4.4 Live Arcade Scoreboard HUD (Option 1 — `sim_hud_node` in `optimus_eval`)
`sim.launch.py` launches `sim_hud_node` from `optimus_eval` (PyQt5 always-on-top scoreboard built on `hud_base.py`, active when `enable_hud:=true` and `headless:=false`):
- **Live HUD telemetry:** Displays task mode, `READY / RACING / FINISHED` status pill, elapsed race clock (`/eval/elapsed_time`), session clean Personal Best (`BEST`), outer tape touches + penalty, Task 2 center-tape crosses, obstacle collision warnings, and live tape/obstacle clearances.
- **1-Click `RESET RUN`:** Calls the shared `/optimus/reset_run` (`std_srvs/srv/Trigger`) service on `supervisor_node` so Gazebo teleport, `/set_pose` (EKF), `/world_model/reset`, `/eval/reset`, and `/mission/reset` all execute in strict order (falling back to local Gazebo `set_pose` + `/eval/reset` only if launched standalone without `supervisor_node`).
- **Future In-HUD Mission Control & Hardware Split:** Later on, direct mission-control buttons (`Start`, `Stop`, `Reset`, `safe/fast/turbo` profile switching calling `/mission/*`) can be added directly into `sim_hud_node`. Milestone 2 physical hardware uses **`hw_hud_node` + `hw_evaluator_node`** inside `optimus_eval` (see [`hardware_and_deferred.md`](./hardware_and_deferred.md#16-milestone-2-hardware-hud-hw_hud_node--hw_evaluator_node-in-optimus_eval)) because `/ground_truth/odom` and Gazebo `set_pose` do not exist on the physical vehicle.
- **Alternative HUD Options (Documented for Future Upgrades):**
  - **Option 2 — Native Ignition Gazebo GUI6 Plugin (C++ / Qt5 QML):** Dock a custom `ignition::gui::Plugin` natively inside Gazebo's QML viewport via `--gui-config`, consuming bridged `ignition.msgs.StringMsg` telemetry and calling `set_pose` directly (ideal for single-window §9.3 video capture; requires `libignition-gui6-dev`).
  - **Option 3 — Local Web HUD:** Serve an HTML/CSS/WebSocket scoreboard at `localhost:8080` for phone/tablet trackside viewing during Milestone 2.
  - **Option 4 — Gazebo 3D World Markers (`/marker`):** Render 3D gate/status indicators directly inside the Gazebo scene (no reset button).

---

## 5. Locked `robot_localization` EKF Configuration (`optimus_estimation`)

Anchor these four guardrails in `ekf_node` YAML from Day 1:

1. **`two_d_mode: true`:** Strictly required on flat indoor tracks so IMU pitch/roll/gravity noise never leaks into $z$ or tilts TF.
2. **Velocity-only wheel fusion (`odom0`):** Fuse **`vx`** (and optionally `vy = 0` pseudo-constraint or high-variance `vyaw`). **Never** fuse raw wheel pose `(x, y, yaw)` — otherwise wheel pose fights IMU yaw and breaks `/set_pose` resets between runs.
3. **Gyro-dominant IMU fusion (`imu0`):** Fuse calibrated gyro **`vyaw`**. If also fusing IMU orientation `yaw` (in sim or 6-DOF IMU mode), set **`imu0_relative: true`** so `yaw = 0` aligns with startup heading. **Never** fuse IMU linear acceleration `(ax, ay)` on a vibrating DC-motor chassis.
4. **Non-zero sensor covariances:** Gazebo Fortress plugins can emit all-zero covariance matrices, causing EKF divergence or overconfidence. Ensure non-zero realistic diagonal covariances are set in SDF/bridge/relay (and inject Gaussian sensor noise in Gazebo from Day 1 so EKF matrices are genuinely validated).

---

## 6. Single Bringup Entry Point (`optimus_bringup`)

Drive every simulation experiment and competition run from one launch entry point with composable YAML presets:

```bash
ros2 launch optimus_bringup sim_bringup.launch.py \
  dev_mode:=disabled \              # disabled (default) | control_only | planning_only | perception_sim | perception_bag
  task:=2 \
  profile:=safe \                   # safe | fast | turbo
  rviz:=false \                     # true launches RViz2 (default layout: optimus_eval/rviz/e2e_debug.rviz)
  rviz_config:=e2e_debug.rviz \     # optional filename in optimus_eval/rviz/ or absolute .rviz path
  estimator:=ekf_rl \               # ekf_rl | wheel_only | custom_ekf
  lane_algo:=ipm_sliding_window \   # threshold_centroid | ipm_sliding_window
  obstacle_algo:=depth_roi \        # depth_roi | virtual_scan
  planner_algo:=quintic_spline \    # step_offset | cubic_spline | quintic_spline
  controller:=pure_pursuit         # pid | stanley | pure_pursuit | mpc
```
- `sim_bringup.launch.py` also launches `supervisor_node` (`sim_mode:=true`), which serves `/optimus/reset_run` and manages `/safety/estop_active` (`false` by default in sim, `true` on `STATE_STOPPED`/`STATE_ERROR`, `false` on `STATE_READY`/running/reset) so `twist_mux` stays unlocked in `dev_mode:=disabled`.
- To open additional RViz2 windows on demand without restarting the stack, run `./scripts/rviz.sh` (interactive layout picker over `optimus_eval/rviz/*.rviz` with automatic `use_sim_time` detection for simulation vs. hardware).
- Pass `use_sim_time: true` globally to **every** node in simulation (`robot_state_publisher`, `ekf_node`, `twist_mux`, `rviz2`, and all `optimus_*` nodes).
- Set `ROS_LOCALHOST_ONLY=1` (or unique `ROS_DOMAIN_ID`) during Milestone 1 lab simulation so teammates on university Wi-Fi do not cross-subscribe.

---

## 7. Reproducible Humble Host Setup (`scripts/setup_humble_env.sh`)

Verified on this host: `/opt/ros/humble` currently has `robot-localization`, `depthimage-to-laserscan`, and `rmw-fastrtps-cpp`, but is **missing** `ros-humble-ros-gz`, `ros-humble-rmw-cyclonedds-cpp`, `ros-humble-twist-mux`, and MCAP bag storage. Maintain `scripts/setup_humble_env.sh` so all 7–8 machines stay pinned to identical dependencies:

```bash
#!/usr/bin/env bash
set -euo pipefail
sudo apt update
sudo apt install -y \
  ros-humble-ros-gz \
  ros-humble-robot-localization \
  ros-humble-depthimage-to-laserscan \
  ros-humble-twist-mux \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-xacro \
  ros-humble-cv-bridge \
  ros-humble-plotjuggler-ros \
  python3-pytest
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

---

## 8. Milestone 1 Verification Strategy (L0–L3)

*(L4–L6 hardware commissioning gates live in [`hardware_and_deferred.md`](./hardware_and_deferred.md#2-hardware-commissioning-ladder-l4l6).)*

| Level | Scope | Verification Method & Pass Gate |
|---|---|---|
| **L0** | Static review | Consistent topic/frame/QoS specs across `docs/design/v2/`, valid URDF/Xacro (`check_urdf`), static QoS audit |
| **L1** | Pure algorithm cores | `pytest` (Python) & `gtest` (C++): REP-103 sign conventions, `NaN`/`Inf` depth rejection, 3-tape disambiguation, S-curve continuity, live `e_y/e_psi` math, pre-deadband smoother logic — runs in milliseconds without Gazebo |
| **L2** | Build & launch smoke | `colcon build` with `-Wall -Wextra -Wpedantic`, `colcon test` linters pass, all nodes configure and load YAML parameters cleanly |
| **L3** | Full Gazebo Fortress closed-loop | 1. Verify `ign topic -l` and `ros2 topic info <topic> -v` (zero QoS mismatches; `twist_mux` sole `/cmd_vel` publisher).<br>2. Pause-sim test: pause Gazebo 5 s → zero watchdog trips.<br>3. `rosbag2` (MCAP) + PlotJuggler comparing `/odometry/filtered` vs `/ground_truth/odom`.<br>4. Automated Gazebo evaluator script logging completion time, min wheel-to-tape clearance, tape-touch count, max/RMS lateral error, and min obstacle clearance for Task 1 & Task 2. |

### Recommended Skeleton Build Order
1. Run `scripts/setup_humble_env.sh` across the team and verify `ign gazebo` + `ros_gz_bridge` versions.
2. Scaffold, build, and freeze **`optimus_interfaces` (`v0.2.0`)** first.
3. Stand up **`optimus_description` + `optimus_simulation`** (parameterized URDF, Task 1 & Task 2 worlds, bridges, `twist_mux`, teleop smoke test).
4. Wire **`optimus_estimation`** (`ekf_node` verified against `/ground_truth/odom`).
5. Scaffold empty thin-shell + pure-core skeletons for **`optimus_perception`** (including `world_model_node`), **`optimus_planning`**, **`optimus_control`**, and **`optimus_bringup`** so all teammates branch cleanly in parallel.
