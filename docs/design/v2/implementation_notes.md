# Implementation Guardrails & Known Pitfalls

> **Purpose:** We are anchoring the ROS 2 skeleton first rather than implementing every algorithm at once. Every item below is a concrete implementation-phase trap uncovered during design review—keep this document open when coding `optimus_perception`, `optimus_planning`, and `optimus_control` so these bugs never enter the codebase.

---

## 1. C++ `use_sim_time` Timer & Watchdog Guardrails (`optimus_control`)

Never use `this->create_wall_timer(...)` in C++ nodes that run under simulation (`use_sim_time: true`). `create_wall_timer` ignores `/clock`, causing timers to fire during paused Gazebo sessions or slow RTF and triggering spurious watchdogs or corrupted `dt`.

**Required C++ pattern:**
```cpp
// Member variable MUST be TimerBase::SharedPtr (WallTimer::SharedPtr will not compile)
rclcpp::TimerBase::SharedPtr control_timer_;

control_timer_ = rclcpp::create_timer(
  this,
  this->get_clock(),
  rclcpp::Duration::from_seconds(1.0 / control_rate_hz_),
  std::bind(&MotionControllerNode::controlLoop, this));
```
*(In Python `rclpy`, `self.create_timer(...)` respects `use_sim_time` automatically.)*

**Four mandatory runtime guards in `MotionControllerNode::controlLoop()`:**
1. **Startup `now == 0` guard:** Before `ros_gz_bridge` publishes the first `/clock` tick, `this->get_clock()->now().nanoseconds()` is `0`. Skip control and watchdog calculations until `now.nanoseconds() > 0`.
2. **Negative / zero `dt` guard (Gazebo reset):** Resetting Gazebo without restarting `optimus_control` makes sim time jump backward (`dt <= 0.0`). On `dt <= 0.0`, reset PID integrators and `prev_time_`, emit zero `/cmd_vel_nav`, and return cleanly.
3. **Deliberate watchdog timestamp policy (`0.25 s` staleness timeout):**
   - Comparing `this->get_clock()->now()` against `rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type())` catches both dead upstream nodes *and* delayed sensor/planning frames in single-machine simulation.
   - *(Milestone 2 note: if running across two machines without tight `chrony` sync, cross-machine `header.stamp` checks can false-trip — log `last_rx_time_ = this->get_clock()->now()` on arrival or enforce `chrony` sync.)*
4. **10-Second Verification Test:** Once `optimus_control` builds, launch Gazebo, press **Pause** for 5 seconds, and watch logs + `ros2 topic hz /cmd_vel_nav`. Callbacks must freeze cleanly while paused and resume with **zero** watchdog trips on Play.

---

## 2. Control Loop, Tracking Error & MPC Guardrails (`optimus_control`)

### 2.1 Shared Live Tracking-Error Helper (Strictly in `odom`)
Because `LocalTrajectory.msg` carries `points[]` strictly in `odom`, `optimus_control` computes `(e_y, e_psi)` live at `50–100 Hz` against the latest `/odometry/filtered` pose $(x, y, \theta)$ and the nearest spatial reference point $(x_r, y_r, \theta_r)$:

$$e_y = -\sin(\theta_r)(x - x_r) + \cos(\theta_r)(y - y_r)$$

$$e_\psi = \operatorname{wrap\_to\_pi}(\theta - \theta_r)$$

Under REP-103 (`+x` forward, `+y` left), $e_y > 0$ means the vehicle is to the **left** of the reference path, and $e_\psi > 0$ means the nose is angled **left** of the path tangent. Put this in one shared pure-C++ helper used by PID, Stanley, and Pure Pursuit alike.

### 2.2 Mode & Empty-Trajectory Guard
Check mode and trajectory validity **before** running nearest-point lookup:
- `mode == MODE_STOP || points.empty()` → immediately publish zero `/cmd_vel_nav` and reset integrators.
- `mode == MODE_FINISH` → hold straight heading along `points[]` while smoothly ramping `v -> 0` through the acceleration limiter; once `|v| < v_stop_eps`, latch zero `/cmd_vel_nav` until a new non-finish trajectory arrives after reset.

### 2.3 Trajectory Indexing Contract (`t_from_start` vs. Spatial Projection)
- **Geometric trackers (PID, Stanley, Pure Pursuit):** Always index `points[]` by **spatial closest-point projection** (never by `now - stamp` against `t_from_start`), so motor lag never causes the reference target to outrun the robot.
- **Horizon controllers (MPC):** Anchor index `0` at the closest spatial point on `points[]`, then sample horizon states spaced by `t_from_start`.

### 2.4 Velocity-Smoother Pre-Deadband Feedback Trap
When applying acceleration saturation ($a_{\max}, \alpha_{\max}$) alongside a minimum actuation deadband clamp (`|v| < v_deadband -> 0`), **always feed back the pre-deadband ramped velocity state into the next tick's ramp integrator**, and apply the deadband only to the published `/cmd_vel_nav` output. Feeding back the zeroed post-deadband value erases each tick's ramp increment and permanently pins the robot at zero.

### 2.5 Geometry-Agnostic Corridor Margin Consumption
`TrajectoryPoint.left_bound` and `right_bound` contain **raw drivable clearance** from the waypoint centerline to physical tape/obstacle boundaries. `optimus_control` loads `robot_width` and `safety_margin` from YAML and computes:

$$w_{\text{eff}} = \frac{\text{robot\_width}}{2} + \text{safety\_margin}$$

locally, so changing chassis width never requires modifying planner code.

### 2.6 MPC-Ready Real-Time Guardrails
1. **Per-controller frequency in YAML:** Read `control_rate_hz` from the active controller YAML (`50–100 Hz` for PID/Stanley/Pure Pursuit; `15–25 Hz` for nonlinear MPC). Log a startup warning if rate is below minimum for PID/Pure Pursuit or above safe budget for nonlinear MPC.
2. **Never solve inside a subscription callback:** Cache the latest `/odometry/filtered` and `/planning/trajectory` messages inside lightweight callbacks; run the controller/optimizer exclusively inside the `rclcpp::create_timer` callback (warm-started by shifting the previous MPC horizon by one step).
3. **Solver path:** Use **C++ LTV-MPC (`OSQP` / `qpOASES` / `acados`)** for `< 1 ms` `50–100 Hz` solves on embedded hardware; prototype freely in Python (`CasADi`/`IPOPT`) as a node-level swap on the exact same `/planning/trajectory → /cmd_vel_nav` topics.
4. **Corridor-MPC infeasibility during lane switches:** Never hardcode a static single-lane `±0.08 m` slack across all modes—during `MODE_SWITCH_LEFT` / `MODE_SWITCH_RIGHT`, the robot crosses the shared center tape (`y = +0.20 m`). Dynamically widen `left_bound` / `right_bound` to the two-lane union minus the obstacle keep-out box, and account for front-chassis yaw corner sweep:
   $$y_{\text{sweep}} = x_{\text{front}}\sin|\theta| + \frac{W_{\text{chassis}}}{2}\cos\theta$$

---

## 3. Perception Implementation Notes (`optimus_perception`)

### 3.1 Corrected Camera FOV and Blind-Zone Geometry
With the baseline RGB-D camera at `x = +0.13 m`, `z = 0.18 m`, downward pitch `15°`, `70°` HFOV, `50°` VFOV:
- **Near ground cutoff:** Bottom ray hits the ground at $0.18 / \tan(40^\circ) = 0.215\text{ m}$ ahead of the camera (`0.345 m` ahead of `base_footprint`). At that edge, visible half-width is only `0.178 m` (`< 0.20 m`).
- **Single-lane tape entry:** Both tapes of the current 40 cm lane enter the FOV at `~0.28 m` ahead of the camera (`~0.41 m` ahead of `base_footprint`).
- **Task 2 outer-left tape visibility:** When centered in the right lane (`y = 0.0 m`), the outer-left tape sits at `y = +0.60 m`, which requires $Z_c \ge 0.60 / \tan(35^\circ) \approx 0.86\text{ m}$ — i.e., **~`0.98 m` ahead of `base_footprint`** (not `0.60 m`, which only holds while straddling the center tape). Place IPM / sliding-window ROIs accordingly (`0.45 m – 1.80 m` ahead).

### 3.2 Task 2 Three-Tape Disambiguation
Task 1 has **two** black tapes (`-0.20, +0.20`); Task 2 has **three** (`-0.20, +0.20, +0.60`).
- Populate `LaneState.tape_offsets_y[]` with all detected tape lines sorted ascending (right-to-left) in `base_footprint`.
- Never let a naive "find leftmost and rightmost dark lines" detector latch onto the outer-right (`-0.20`) and outer-left (`+0.60`) tapes as a fake 80 cm lane, or jump discontinuously by `±0.40 m` mid-switch. Enforce expected spacing `0.40 ± 0.05 m` and let `world_model_node` associate tapes against the active lane prior.

### 3.3 Dark Bags, Shadows & Floor Glare Traps
- **Obstacle masking before lane thresholding:** PDF §4.2 states obstacles may be **bags or cardboard boxes**. A black bag or dark box shadow will fool a dark-pixel tape detector unless `lane_detector_node` masks out regions corresponding to nearby obstacle depth footprints (or rejects blobs wider than expected electrical tape width `~1.5–3.5 cm`).
- **Illumination invariance:** Avoid global grayscale thresholds (glossy university tile floors produce bright fluorescent glare and dark grout lines). Use **adaptive local thresholding or morphological Black-Hat filtering** + **bird's-eye IPM** + **parallel-line RANSAC / sliding-window fit**.

### 3.4 Depth Image Hygiene (`32FC1`)
- Gazebo Harmonic depth frames (`32FC1`, meters) emit `inf` and `NaN` for sky, out-of-range, or clipped pixels. Explicitly filter `np.isfinite(depth) & (depth >= min_range) & (depth <= max_range)` before ROI percentiles or clustering.
- Crop or geometrically reject the ground plane (using camera height `z` and downward pitch `15°`) so floor depth returns never register as phantom obstacles.
- Note real RGB-D blind zones (`~0.30–0.45 m` minimum depth on stereo cameras) when setting obstacle trigger distances.

### 3.5 Timestamp-Matched `tf2` Lookups
When `world_model_node` projects `LaneState` or `ObstacleArray` from `base_footprint` into `odom`, **always look up `odom -> base_footprint` at `msg.header.stamp`** (with a small timeout or `tf2::MessageFilter`), **never at `Time(0)` ("latest")**. At `1.5 m/s`, even `40 ms` of vision latency causes `6 cm` of longitudinal projection error if stamped with `Time(0)`.

---

## 4. World Model & Planning Implementation Notes (`world_model_node`, `optimus_planning`)

### 4.1 Vision-Anchored Track Frame (Eliminating `odom` Drift)
Never anchor trajectories to hardcoded `odom` `y = 0.0` and `y = +0.40`. Just a `1.0°` initial placement angle error produces $10\sin(1^\circ) = 17.5\text{ cm}$ of lateral error by the end of the 10 m track.
- During `LANE_KEEP`, continuously update a low-pass / EKF-smoothed track frame `(track_y_offset, track_heading)` in `world_model_node` using valid `LaneState` observations projected into `odom`.
- On `SWITCH_LEFT` / `SWITCH_RIGHT`, generate the S-curve laterally by **`±lane_width` (`±0.40 m`) relative to the live vision-anchored centerline along `track_heading`**, follow it cleanly on EKF while crossing the ambiguous center tape, and smoothly blend vision centering back in once inside the target lane.

### 4.2 Obstacle Confirmation & Back-to-Back Switch Hysteresis (Task 2)
1. **Temporal confirmation:** Require an obstacle track in `world_model_node` to accumulate `hits >= min_confirm_frames` (e.g., `3` consecutive frames) before setting `confirmed = true`, rejecting single-frame depth noise.
2. **Speed-adaptive trigger window:** Trigger a lane change when `d_front <= d_trigger(v)` where $d_{\text{trigger}}(v) = L_{\text{switch}}(v) + d_{\text{margin}}$ (typically `1.6–2.2 m`), **not** as soon as a distant obstacle enters sensor range (otherwise Obstacle 2 at `8 m` could trigger a premature switch back right while still beside Obstacle 1 at `4 m`!).
3. **Adjacent-lane clearance check:** Before entering `SWITCH_LEFT` / `SWITCH_RIGHT`, verify no confirmed obstacle occupies the target lane in `[s_now - 0.35 m, s_now + L_switch + 0.50 m]`.
4. **Pass-clearance lock:** Do not allow switching back into the previous lane until the passed obstacle's rear edge (`x_front + length`) is strictly behind the robot's rear axle by `>= pass_clearance_margin` (e.g., `0.35 m`).
