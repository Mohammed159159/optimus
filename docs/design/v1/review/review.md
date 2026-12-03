# MCT443s Proposal Grill & ROS 2 Humble Design Review

**Review Scope & Verification Level:** **L0 (Static review + local Humble environment check)** against [MCT443s Design of Autonomous Systems Project v1.0.pdf](file:///home/mohany/Projects/optimus/MCT443s%20Design%20of%20Autonomous%20Systems%20Project%20v1.0.pdf) and your five proposal notes ([architecture.md](file:///home/mohany/Projects/optimus/architecture.md), [decoupling.md](file:///home/mohany/Projects/optimus/decoupling.md), [layout.md](file:///home/mohany/Projects/optimus/layout.md), [decisions.md](file:///home/mohany/Projects/optimus/decisions.md), [interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md)). Read-only review — no workspace files were modified.

### Executive Verdict

**What you got right:** The Sim-to-Real driver boundary, wrapper-vs-pure-algorithm separation, single-TF-owner rule (`ekf_node` owns `odom -> base_footprint`), ground-truth Gazebo benchmarking topic, and thin 8-package team split are strong ROS 2 engineering instincts.

**What will hurt or disqualify you right now:**
1. **Direct spec violation (PDF §3.3):** Your stack uses an **RGB-D camera only** and drops the **mandatory Ultrasonic or LiDAR** sensor.
2. **Severe perception & control bugs waiting to happen:** Task 2 has **three black tapes** plus **dark bags/boxes** (your `LaneState` contract has no multi-lane/tape disambiguation), the camera FOV math in [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L17) is mathematically off, and anchoring lane switches to raw `odom` `y = 0.0 / 0.40` guarantees tape hits under even 1° of start misalignment.
3. **ROS 2 Humble / Gazebo Fortress traps:** Mixing `gz.msgs.*` with Fortress, `ros_gz_bridge` / `ros_gz_image` QoS defaults, C++ `create_wall_timer` breaking `use_sim_time`, zero-covariance EKF blow-ups, and zero hardware/MCU stop path.
4. **Leaving guaranteed competition marks on the table:** No **MATLAB/Simulink bonus** plan (PDF §1, §5.7, §7.4), no **3-run race strategy** (PDF §7.3), no **finish-line/start-reset protocol**, and **24 cm robot width** sacrifices avoidable tape-touch margin.

---

## 1. Requirement Compliance Audit (MCT443s PDF vs. Proposal)

| PDF Requirement | Status | Gap / Risk in Proposal Notes |
|---|---|---|
| **§3.3 Mandatory Sensors:** Camera (lane), IMU (orientation), **Ultrasonic or LiDAR** (obstacle), Wheel encoders (odom/speed) — *"every one of them must be installed on the vehicle and used"* | **FAIL (Blocker)** | All 5 docs use an **RGB-D camera only** ([architecture.md](file:///home/mohany/Projects/optimus/architecture.md#L12-L16), [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L17)). No LiDAR or Ultrasonic exists in URDF, bridge, or perception. Examiners can deduct or reject non-compliant hardware unless explicitly waived. Furthermore, stereo depth cameras struggle on dark/textureless bags and cost \$200–\$350+. |
| **§3.1–3.2 & §6 Hardware Implementation:** 2 rear DC motors, ≤30 cm width, Pi / Jetson Nano / wireless ESP32+laptop, motor drivers, ROS 2 interface | **MISSING** | Milestone 2 hardware is completely unarchitected: no compute board choice, no motor/encoder/MCU velocity PID layer, no `optimus_hardware` package, no wireless bandwidth budget. **OS trap:** an original **Jetson Nano** maxes out at JetPack 4.6 (Ubuntu 18.04 — no native ROS 2 Humble apt packages without Docker); a **Raspberry Pi 5** needs Ubuntu 24.04 + Docker for Humble, whereas **Pi 4** runs Ubuntu 22.04 + Humble natively. |
| **§4.1–4.2 Finish Condition & §7.3 Multi-Run Ops:** 10 m track completion; 3 runs/task, ≤5 min between runs | **MISSING** | `MODE_FINISH = 4` exists in [interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L132), but nothing specifies **how finish is detected** (stopping at `x = 9.9 m` due to wheel slip = DNF!), what happens when the tape ends at 10 m, or how you start/reset EKF + FSM between the 3 timed runs without rebooting. |
| **§5.1 & §9.1 #3 Mathematical Modeling:** Kinematics & motion equations | **MISSING** | Neither kinematic equations ($v, \omega \leftrightarrow \omega_L, \omega_R$), tire-slip/dynamics limits, nor EKF state/measurement models are documented in the design notes. |
| **§5.3 Environment Representation** | **PARTIAL** | Mentioned in one phrase in [architecture.md](file:///home/mohany/Projects/optimus/architecture.md#L56) (`MarkerArray`), then dropped from [decisions.md](file:///home/mohany/Projects/optimus/decisions.md), [interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md), and [layout.md](file:///home/mohany/Projects/optimus/layout.md). Needs an explicit world-model contract (lane corridor + tracked obstacle list + RViz visualization topics). |
| **§5.7 & §7.4 MATLAB/Simulink Bonus** | **MISSING** | Mentioned **3 times** in the PDF (pp. 1, 4, 5) for **bonus marks**, yet completely absent from the proposal and workspace layout. |
| **§2 & §9.4 Team of 7–8 vs. Packages** | **MISALIGNED** | [layout.md](file:///home/mohany/Projects/optimus/layout.md#L8-L19) claims 8 packages = 7–8 owners, but `optimus_interfaces` is a 15-minute Day-1 artifact while **Hardware Integration**, **Testing/Validation**, and **Documentation/Video/MATLAB** have no mapped owners or folders. |
| **§9.2 Private Repo Until Deadline** | **MISSING** | Must be a Day-1 team rule: keep the GitHub repo **private** until Week 15 submission, then flip public; add a top-level `README.md` + `docs/` + `matlab/`. |

---

## 2. Cross-Document Contradictions & Draft Hygiene

Your five notes show clear iteration drift and currently contradict each other — if teammates branch from different files, integration will break on Day 1:

1. **Truncated file:** [layout.md](file:///home/mohany/Projects/optimus/layout.md#L64) ends abruptly mid-link (`See [[decisions`).
2. **Message count mismatch:** [layout.md](file:///home/mohany/Projects/optimus/layout.md#L29) says *"three custom messages"*, while [interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L11-L16) defines **five**.
3. **Frame & field mismatch for `LocalTrajectory`:** [decoupling.md](file:///home/mohany/Projects/optimus/decoupling.md#L47) specifies `waypoints[]` in **`base_footprint`**, while [interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L95-L143) specifies `points[]` in **`odom`** (and mixes `base_footprint` error fields inside the same `odom`-headered message!).
4. **Topic & package naming drift:** [architecture.md](file:///home/mohany/Projects/optimus/architecture.md#L70-L99) uses `amr_interfaces`, `/perception/obstacle_state`, `/planning/reference`, and routes `lane_detector` directly to `motion_controller`; [decoupling.md](file:///home/mohany/Projects/optimus/decoupling.md#L33-L36) and [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L85) switch to `optimus_*` and `/planning/trajectory`, with no single canonical topic table for the custom topics.

**Fix:** Freeze **one** canonical System Spec (e.g., `SPEC.md` or updated `decisions.md`) with a single topic/frame/QoS table, and mark superseded drafts clearly.

---

## 3. ROS 2 Humble, `ros_gz`, EKF & Safety Technical Grill

### 3.1 Local Environment Inventory (Verified on This Host)
- `/opt/ros/humble` is installed with `ros-humble-robot-localization` (`3.5.4`), `ros-humble-depthimage-to-laserscan` (`2.5.1`), and `ros-humble-rmw-fastrtps-cpp` (`6.2.10`).
- **Not installed yet on this host:** `ros-humble-ros-gz` / Ignition Fortress, `ros-humble-rmw-cyclonedds-cpp`, and `ros-humble-twist-mux`. Add an explicit `rosdep` / apt setup script so all 7–8 machines have identical package versions.

### 3.2 `ros_gz_bridge` & Gazebo Fortress Traps ([decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L44-L53))
1. **`gz.msgs.*` vs. `ignition.msgs.*` mismatch:** [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L22) correctly notes `<ignition_frame_id>` for Gazebo Fortress, but [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L46-L53) writes `gz.msgs.Clock`, `gz.msgs.Twist`, `gz.msgs.Odometry`, `gz.msgs.IMU`, `gz.msgs.CameraInfo`. On apt-installed `ros-humble-ros-gz` (Fortress 6), native Gazebo Transport types use **`ignition.msgs.*`** (verify with `ign topic -i` and `ros2 run ros_gz_bridge parameter_bridge --help` once installed — mixing namespaces causes immediate `Failed to create a bridge` failures).
2. **QoS Silent-Failure Trap:** [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L46-L53) lists `/imu/data`, `/camera/*`, and `/clock` as `SensorDataQoS` / `Best Effort`. In Humble, both `parameter_bridge` and `ros_gz_image`'s `image_bridge` default to **`RELIABLE`** unless explicitly configured (`qos_profile: SENSOR_DATA` in bridge YAML where supported, or `-p qos:=sensor_data` for `image_bridge`).
   - **Rule:** Make all **sensor subscribers** (`lane_detector`, `obstacle_detector`, `ekf_node` where supported) use **`SensorDataQoS` (`BEST_EFFORT`)** — because a `RELIABLE` publisher (Gazebo) satisfies a `BEST_EFFORT` subscriber, *and* a `BEST_EFFORT` real hardware driver also satisfies it. The reverse (`BEST_EFFORT` pub → `RELIABLE` sub) **silently drops 100% of messages**. Verify every topic at L3 with `ros2 topic info <topic> -v`.
3. **Default Gazebo Topic Scoping:** Fortress `DiffDrive` and sensors default to scoped names (`/model/<name>/cmd_vel`, `/world/<w>/model/<m>/link/<l>/sensor/<s>/...`) unless `<topic>` is explicitly declared in URDF `<gazebo>` blocks. Specify exact `<topic>` tags in URDF.
4. **Isolate `/clock` from heavy streams:** Good call using `ros_gz_image` for images rather than routing them through the same `parameter_bridge` as `/clock` — keep `/clock` + `/cmd_vel` + `/wheel/odom` + `/imu/data` + `/scan` lightweight so `/clock` never jitters.

### 3.3 C++ `use_sim_time` Timer Trap ([decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L83-L99))
- [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L99) says *"dedicated wall/sim timer"*.
- **Critical ROS 2 C++ bug:** `this->create_wall_timer(...)` **ignores `use_sim_time: true`**. If Gazebo pauses or runs at RTF < 1.0, a wall timer fires at real-time speed, tripping your 0.25 s watchdog and corrupting MPC/PID `dt`.
- **Fix:** In C++ `optimus_control`, always use `rclcpp::create_timer(this, this->get_clock(), period, cb)` and measure message staleness with `this->get_clock()->now()` (in Python, `self.create_timer()` respects `use_sim_time` automatically).

### 3.4 EKF (`robot_localization`) Failure Modes ([architecture.md](file:///home/mohany/Projects/optimus/architecture.md#L53), [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L116))
Your notes say *"fuses wheel odometry $(v_x, \dot{\psi})$ with IMU $(\psi, \dot{\psi})$"* without locking four EKF settings that routinely blow up indoor robots:
1. **Set `two_d_mode: true`:** Without it, IMU roll/pitch/gravity leakage drifts $z$ and tilts TF.
2. **Magnetometer poisoning on real hardware:** Cheap 9-DOF IMUs (BNO055/MPU9250) suffer 20–40° heading jumps from DC motor currents and indoor floor rebar. On a 10-second run, **never use magnetometer yaw** — run 6-DOF gyro+accel (`IMUPLUS` mode on BNO055, or static-bias-calibrated gyro $\dot{\psi}$ on MPU6050/ICM-20948).
3. **Avoid fighting yaw sources & align start heading:** Fuse wheel `vx` (and `vy = 0` pseudo-measurement or high-variance wheel `vyaw`) + IMU `vyaw` (and if fusing IMU `yaw`, set **`imu0_relative: true`** so `yaw = 0` locks to your start-line heading!). **Never fuse wheel pose `(x, y, yaw)` alongside IMU yaw**, and **never fuse IMU linear acceleration `(ax, ay)`** on a vibrating DC-motor chassis.
4. **Zero-covariance Gazebo bug:** Gazebo Fortress plugins often emit all-zero `covariance` arrays, causing `robot_localization` to either ignore or massively over-trust a sensor. Explicitly populate non-zero diagonal covariances in SDF/driver config.

### 3.5 Safety, Stop-Path & Command Arbitration Gap ([decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L85))
- **Single-point failure:** Putting the only watchdog inside `motion_controller_node` fails dangerously if `motion_controller_node` crashes or hangs — motors keep holding the last velocity straight into a wall or spectator.
- **No teleop/autonomy arbitration:** Launching teleop alongside `motion_controller_node` creates two competing publishers on `/cmd_vel`.
- **Fix (from `ros2-engineering-skills` safety patterns):**
  1. Route `/cmd_vel_nav` and `/cmd_vel_teleop` through **`twist_mux`** (priority: `estop_lock: 255` > `teleop: 100` > `autonomy: 10`) into a single output publisher on `/cmd_vel`.
  2. Enforce a **fail-safe motion permit** ("silence stops the robot") + **hardware MCU command timeout** (e.g., if ESP32/Arduino receives no valid command for `200 ms`, PWM immediately drops to 0) + **physical motor-power cutoff switch** on the chassis.
  3. **Velocity-smoother deadband pitfall:** If you apply motor deadband clamping in `optimus_control`, feed back the **pre-deadband** ramped velocity into the acceleration limiter, not the zeroed output (otherwise the robot gets stuck at zero).

### 3.6 DDS Networking & Missing L4–L6 Verification
- **DDS M1 vs. M2:** [layout.md](file:///home/mohany/Projects/optimus/layout.md#L45) sets `ROS_LOCALHOST_ONLY=1` — great for Gazebo in a university lab, **must be switched to `ROS_LOCALHOST_ONLY=0` + unique `ROS_DOMAIN_ID` + CycloneDDS unicast peer XML** on Milestone 2 if a monitoring laptop connects wirelessly (and never stream uncompressed RGB/Depth over Wi-Fi!).
- **Missing Hardware Verification Ladder:** [layout.md](file:///home/mohany/Projects/optimus/layout.md#L51-L56) stops at **L3 (Gazebo simulation)**. Add explicit gates for:
  - **L4 (Powered hardware, wheels lifted):** Verify udev symlinks (`/dev/lidar`, `/dev/mcu`), sensor rates (`ros2 topic hz`), TF sanity, camera calibration, and encoder tick direction/scaling.
  - **L5 (Contained low-speed motion + stop-path test):** Measure minimum motor deadband velocity, verify wheel-speed PID step response, and prove the MCU watchdog stops the wheels when you kill `motion_controller_node`.
  - **L6 (Supervised timed track runs):** Full 10 m runs with MCAP `rosbag2` recording (`ros2 bag record -s mcap` — note Humble defaults to `sqlite3`, so explicitly install/select `mcap` or keep `sqlite3` consistent).

---

## 4. Answering Your Open Question & Fixing `optimus_interfaces`

In [decoupling.md](file:///home/mohany/Projects/optimus/decoupling.md#L49), you asked:
> *"is this custom interface rock solid or is there an already standard thing that is better to use, without overengineering"*

**Verdict:** A thin dedicated `optimus_interfaces` package **is the right call** (no standard ROS 2 message cleanly carries lane errors + dual-tape flags, or a trajectory with per-point `v`, `omega`, `curvature`, and corridor bounds — `nav_msgs/Path` lacks all of those). **However, pair it with standard RViz debug topics** (`nav_msgs/Path` and `visualization_msgs/MarkerArray`) because RViz2 cannot render custom messages natively.

**Six concrete bugs to fix before freezing `optimus_interfaces` `v0.1.0`:**

1. **Dual-frame corruption in `LocalTrajectory.msg` ([interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L124-L143)):** `header.frame_id` is `"odom"` for `points[]`, yet `lateral_error` and `heading_error` inside the same message are in `"base_footprint"`. **Fix:** Keep `LocalTrajectory` purely in `odom` and let the 50–100 Hz C++ controller compute `(e_y, e_psi)` live against 50–100 Hz `/odometry/filtered` (removes 30–70 ms of planner latency from PID/Stanley!), or cleanly separate frame semantics.
2. **`LaneState.msg` cannot represent Task 2's 3 tapes ([interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L27-L54)):** Task 2 has three parallel black tapes (`y = -0.20, +0.20, +0.60`). `LaneState` only reports one lane's `(lateral_error, heading_error)` with no lane ID and no multi-line output. **Fix:** Either report **all detected tape polylines / lateral offsets** (`float64[] tape_offsets_y`, `float64 heading_error`, `float64[] confidences`) so perception stays pure geometry and `optimus_planning` associates tapes to the active lane, **or** include `uint8 detected_lane_id` + `float64[] all_tape_y`.
3. **Ambiguous obstacle `x` in `Obstacle.msg` ([interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L66-L75)):** Comment says *"Centroid position of the obstacle front face or bounding box"* — for a 35 cm deep box, those differ by 17.5 cm! Cutting back 17.5 cm early clips the box. **Fix:** Replace `x` with unambiguous `x_front` (nearest leading edge in `base_footprint`), `y_center`, `width`, `length` (depth along $+x$, with a conservative default when rear is occluded), `height`, `min_distance`, `confidence`.
4. **Underspecified corridor bounds in `TrajectoryPoint.msg` ([interfaces.md](file:///home/mohany/Projects/optimus/interfaces.md#L110-L113)):** Don't say *"e.g., 0.20 m nominal half-lane minus safety margin"* in a frozen spec. **Fix:** Define `left_bound` / `right_bound` strictly as **raw drivable clearance from waypoint center to the physical corridor boundary** (tape or obstacle edge); the controller subtracts its own `robot_half_width + safety_margin` from YAML.
5. **Missing mission control & status contracts:** Add `std_srvs/Trigger` services (`/mission/start`, `/mission/stop`, `/mission/reset`) or a lightweight `MissionStatus.msg` so you can arm, trigger, and reset between the 3 competition runs in 5 seconds.
6. **Spatial vs. time indexing for `TrajectoryPoint.t_from_start`:** Specify that geometric trackers (Pure Pursuit / Stanley) index `points[]` by **spatial closest-point projection**, not `t_from_start`, so motor lag never causes the reference point to run away ahead of the robot; reserve `t_from_start` for MPC horizon sampling.

---

## 5. Perception, Geometry & Control Failure Modes (Math-Checked)

### 5.1 Camera Geometry Math Error ([decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L17))
With camera at `x = +0.13 m`, `z = 0.18 m`, downward pitch $\theta_0 = 15^\circ$, HFOV $= 70^\circ$, VFOV $= 50^\circ$:
- **Near ground cutoff:** Bottom ray is at $15^\circ + 25^\circ = 40^\circ$ below horizon $\implies d_{\text{near}} = 0.18 / \tan(40^\circ) = 0.215\text{ m}$ ahead of camera (`0.345 m` ahead of rear axle). At that distance, visible half-width is only `0.178 m` — **neither tape of the 40 cm lane is visible** until ~`0.28 m` ahead of the camera (`0.41 m` ahead of `base_footprint`).
- **Dual-lane visibility error:** You claimed *"both 40 cm lanes (0.80 m wide) are visible by 0.60 m ahead"*. That only holds if the robot is straddling the center tape (`y = +0.20 m`). When driving in the right lane (`y = 0.0 m`), the outer left tape is at `y = +0.60 m`, which requires $Z_c \ge 0.60 / \tan(35^\circ) \approx 0.86\text{ m}$ — i.e., **~`0.98 m` ahead of `base_footprint`**, not `0.60 m`!
- **Real-world vision traps not addressed:**
  1. **Dark bags / shadows = fake black tape:** PDF §4.2 says obstacles may be **bags or cardboard boxes**. A black backpack/bag or box shadow will trigger naive dark-pixel thresholding unless you **mask out detected obstacle footprints** (using LiDAR/depth projection) before lane fitting!
  2. **University floor glare & tile grout:** Never rely on global grayscale thresholding. Use **adaptive local thresholding / Black-Hat morphological filter** + **bird's-eye IPM** + **parallel 0.40 m dual-line RANSAC / sliding-window fit** (rejecting lines whose width $\neq 1.5\text{–}3.5\text{ cm}$ or whose spacing $\neq 0.40 \pm 0.05\text{ m}$).

### 5.2 `odom`-Drift vs. Vision-Anchored Lane Switching
- [decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L30-L36) implies tracking fixed world coordinates `y = 0.0` (right lane) and `y = +0.40` (left lane).
- **Failure math:** Just a **1.0° start-line placement error** (or tiny gyro bias) creates $10 \sin(1^\circ) = 17.5\text{ cm}$ of lateral drift by the finish line — **more than double your 8 cm clearance!**
- **Fix — Vision-Anchored Corridor Estimator:** Continuously estimate the track's live `(y_lane_odom, psi_lane_odom)` in `odom` by smoothing vision `(e_y, e_psi)` against `/odometry/filtered`. When an obstacle triggers a lane change, generate the S-curve laterally by **`±0.40 m` relative to the live vision-anchored lane center along `psi_lane_odom`** — then track that S-curve smoothly via EKF while crossing the center tape (where vision is transiently ambiguous) and blend back into vision centering once inside the target lane!

### 5.3 Corridor-MPC Infeasibility During Lane Switches ([decisions.md](file:///home/mohany/Projects/optimus/decisions.md#L108))
- You wrote: *"encode the exact 0.40 m lane width minus your 0.12 m half-robot width (leaving ±0.08 m lateral slack)"*.
- **Trap:** During `MODE_SWITCH_LEFT` / `MODE_SWITCH_RIGHT`, the robot **must cross the center tape (`y = +0.20 m`)**! A fixed ±0.08 m single-lane bound makes the QP **infeasible** the instant a switch starts.
- **Fix:** Dynamically set `left_bound` and `right_bound` per `TrajectoryPoint`:
  - **Lane keeping:** constrained to the active 0.40 m lane (`[-0.20, +0.20]` or `[+0.20, +0.60]`).
  - **Lane switching:** widened to the **two-lane union (`[-0.20, +0.60]`) minus the inflated obstacle keep-out box** (`x ∈ [x_front - margin, x_rear + margin]`). Also account for **front chassis corner sweep** during yaw: $y_{\text{sweep}} = x_{\text{front}} \sin|\theta| + \frac{W}{2}\cos\theta$.

### 5.4 Obstacle Trigger Hysteresis & Back-to-Back Obstacle Safety (Task 2)
- **False-positive rejection:** Require temporal persistence (e.g., obstacle confirmed in active lane for $\ge 3$ consecutive frames, or EMA-tracked) before triggering a lane change.
- **Don't clip Obstacle 1 when spotting Obstacle 2:** A 2D LiDAR can already see Obstacle 2 (`8 m`) while you're still passing Obstacle 1 (`4 m`). Your FSM must enforce:
  1. Speed-adaptive trigger distance $d_{\text{trigger}}(v) = L_{\text{switch}}(v) + d_{\text{margin}}$ (e.g., `1.6–2.2 m`), not a huge unconstrained lookahead.
  2. **Adjacent-lane clearance check** before switching.
  3. **Pass-clearance lock** after switching until the passed obstacle is behind the rear axle (`x_obs < x_robot - 0.35 m`).

---

## 6. Championship Playbook: Maximizing Chances of 1st Place

Look at the exact scoring formula in PDF §7: **Task Success (both tasks) + Navigation Quality (3 tape touches = -1 mark) + Speed Rank Bonus (1st = +5 marks) + MATLAB/Simulink Bonus**. Here is how you dominate all four:

### 1. Sensor Stack That Wins Speed + Guarantees §3.3 Compliance
- **Recommended Stack:** **2D LiDAR (e.g., RPLIDAR A1/C1 or YDLIDAR X2/X4) + Wide-Angle USB/CSI RGB Camera (90–120° HFOV, 30–60 fps) + 6-DOF IMU (ICM-20948 / BNO055 mag-off) + Quadrature Encoders**.
- **Why this crushes RGB-D-only and Ultrasonic-only teams:**
  - **100% §3.3 compliant** (explicit LiDAR + Camera + IMU + Encoders).
  - **Physics of winning Task 2:** For a quintic lane change of $\Delta y = 0.40\text{ m}$ over distance $L_s$, peak curvature is:
    $$\kappa_{\max} \approx \frac{5.77\,\Delta y}{L_s^2}$$
    - If a rival uses cheap HC-SR04 ultrasonics (reliable range ~0.8–1.0 m, especially poor on soft bags!), they are forced into a short $L_s \approx 0.6\text{ m}$ switch ($\kappa_{\max} = 6.4\text{ m}^{-1}$), capping their speed around `0.4–0.5 m/s` or spinning out.
    - With a **2D LiDAR**, you cleanly detect boxes *and* soft/black bags at **`2.0–3.0 m`**, enabling a smooth **`1.5–1.8 m` flying quintic S-curve at full `1.5–1.8 m/s` cruise speed** ($\kappa_{\max} \approx 1.0\text{ m}^{-1}$, $a_y \approx 2.3\text{ m/s}^2$, zero braking!).
  - **10× lower CPU** on a Raspberry Pi 4 than depth image processing — leaving headroom for 60 fps lane vision + 100 Hz C++ control.
  - *(If you already own a RealSense D435i and want to use it, add a cheap \$3 ultrasonic or 2D LiDAR and fuse both into `obstacle_detector_node` so you never fail §3.3!)*

### 2. Shrink Robot Outer Width from `24 cm` to `18–20 cm`
- Standard black electrical tape is ~`1.9 cm` wide; if the 40 cm lane is measured center-to-center, inner clear width is ~`38 cm`.
- At `24 cm` outer width, you only have `7–8 cm` clearance per side. At **`19–20 cm` outer width** (e.g., `b = 0.17 m` track + `2.5 cm` tires, short `20–22 cm` length), your lateral margin jumps to **`9–10 cm` per side (+25–40% tape-touch margin)** and your chassis corner sweep during lane switches shrinks drastically.

### 3. Hardware Drivetrain That Actually Hits `1.5–2.0 m/s` Cleanly
- **Avoid** cheap yellow TT plastic gearmotors (`~0.4 m/s`, huge backlash) and **L298N** drivers (drops 2–3 V in heat).
- **Use:** 12V metal-gear **DC motors with built-in Hall quadrature encoders** (e.g., JGA25-370 / JGB37-520 @ 400–600 RPM, `65–70 mm` grippy rubber wheels → ~`1.8–2.2 m/s` top speed) + MOSFET driver (**TB6612FNG / Cytron MDD3A / DRV8871**) + **3S LiPo**.
- **Low-level MCU (ESP32/STM32) at 200–500 Hz:** Runs closed-loop **wheel velocity PID** (compensates battery voltage sag across all 3 runs + left/right motor mismatch!) + hardware `200 ms` `/cmd_vel` watchdog.

### 4. Control Architecture for Zero Tape-Touch at High Speed
- Don't rely on pure PID during lane switches — PID lags curvature and overshoots onto the outer tape.
- Ship **Pure Pursuit / Stanley + Curvature Feedforward** ($\omega_{\text{cmd}} = v \cdot \kappa_{\text{ref}} + \omega_{\text{fb}}$) as your rock-solid primary controller in C++ (`100 Hz`), and build **Corridor-Constrained LTV-MPC** (`OSQP`/`acados`) as your stretch/turbo controller behind the exact same `TrackerBase` interface.

### 5. Exploit the 3-Run Rule (PDF §7.3) with `safe / fast / turbo` Presets
Only your **best of 3 runs** per task counts, with ≤5 min between runs:
- **Run 1 (`profile:=safe`, ~`0.8 m/s`):** Bank a guaranteed 0-touch completion for Task Success & Navigation Quality.
- **Run 2 (`profile:=fast`, ~`1.3–1.5 m/s`):** Smooth flying quintic lane changes — likely already 1st-place pace (~7–8 s).
- **Run 3 (`profile:=turbo`, ~`1.8–2.0+ m/s`):** Full send with zero downside since Runs 1 & 2 are already banked!
- Build a **1-command start/reset script** + **30-second PlotJuggler check** so you use <2 minutes between runs.

### 6. Lock In Guaranteed Bonus Marks + Examiner Wow Factor
- **Add a `matlab/` folder (PDF §5.7, §7.4):** Model the exact same `optimus` diff-drive kinematics/dynamics in Simulink, run Task 1 & Task 2 with PID vs. Stanley/Pure Pursuit/MPC, and plot **MATLAB vs. Gazebo vs. Real Hardware** side-by-side in Technical Report §9.1 #10!
- **Add an automated Gazebo Evaluator (`optimus_evaluation` script):** Subscribes to `/ground_truth/odom` and auto-computes **completion time, wheel-to-tape minimum clearance, tape-touch count, max/RMS lateral error, and min obstacle clearance** — giving you instant A/B tables for every algorithm swap and zero guesswork when tuning speed.
- **Map all 7–8 team roles cleanly** across PDF §2's 8 subsystems (e.g.: (1) Modeling/URDF/Sim + MATLAB, (2) ROS 2 Architecture/Interfaces/Bringup/Safety, (3) Lane Vision, (4) Obstacle Perception + Environment Rep, (5) State Estimation EKF, (6) Planning FSM + Motion Control C++, (7) Hardware/MCU/Electronics Integration, (8) Testing/Evaluation/Report/Video — merging or splitting 3–4 & 7–8 based on whether you have 7 or 8 students).

---

## 7. Key Decisions to Lock Before Updating Your Proposal Notes

Before I rewrite and consolidate your proposal notes into a single rock-solid, competition-ready specification (and optionally scaffold `optimus_interfaces`), please confirm your calls on these five items:

1. **Obstacle Sensor (§3.3 Compliance):** Switch to **2D LiDAR + RGB camera** (recommended for speed, range on bags/boxes, CPU, and §3.3 compliance), use **RGB-D + Ultrasonic/LiDAR**, or confirm if your instructor explicitly approved RGB-D alone?
2. **Milestone 2 Onboard Compute:** **Raspberry Pi 4 (Ubuntu 22.04 native Humble)**, **Jetson Orin Nano**, **Pi 5 / Jetson Nano via Docker**, or **ESP32 + wireless laptop**?
3. **Robot Outer Width:** Tighten to **`18–20 cm`** (recommended for +25–40% tape clearance) or keep `24 cm` based on chassis parts you already bought?
4. **MATLAB/Simulink Bonus (§5.7 / §7.4):** Include a compact `matlab/` Simulink validation track in the architecture & team plan? (Strongly recommended for easy bonus marks.)
5. **Doc Format:** Should I consolidate all five notes into one authoritative `DESIGN_SPEC.md` (keeping or archiving the drafts), or update the existing five Obsidian files in-place so their `[[wikilinks]]` stay intact?
