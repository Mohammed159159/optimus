# Mission FSM, Finish Detection & Fast Multi-Run Reset

This document defines the deterministic Finite State Machine in `behavior_planner_node`, the gated finish-line stopping logic, and the `< 30 s` between-run reset workflow required to exploit PDF §7.3's 3-run rule.

---

## 1. Ten-State Mission FSM

### 1.1 State Catalog & `LocalTrajectory.mode` Mapping

| FSM State (`MissionStatus`) | Active in Task 1? | Active in Task 2? | Emitted `LocalTrajectory.mode` | Motion Behavior |
|---|---|---|---|---|
| `STATE_IDLE` | Yes | Yes | `MODE_STOP` | Initial / disarmed state; `target_speed = 0.0`; waits for reset |
| `STATE_READY` | Yes | Yes | `MODE_STOP` | Sensors, EKF, and lane lock verified at `(0, 0)`; holding zero velocity; waits for `/mission/start` |
| `STATE_STOPPED` | Yes | Yes | `MODE_STOP` | Operator triggered `/mission/stop`; immediate zero velocity until reset |
| `STATE_ERROR` | Yes | Yes | `MODE_STOP` | Sensor, world-model, or EKF staleness/fault; immediate zero velocity until reset |
| `STATE_FOLLOW_RIGHT` | Yes *(single lane)* | Yes *(right lane)* | `MODE_LANE_KEEP` | Track vision-anchored centerline at cruise speed |
| `STATE_SWITCH_LEFT` | No | Yes | `MODE_SWITCH_LEFT` | Execute smooth `+lane_width` (`+0.40 m`) S-curve into left lane |
| `STATE_FOLLOW_LEFT` | No | Yes | `MODE_LANE_KEEP` | Track left lane centerline until Obstacle 2 triggers switch back |
| `STATE_SWITCH_RIGHT` | No | Yes | `MODE_SWITCH_RIGHT` | Execute smooth `-lane_width` (`-0.40 m`) S-curve back into right lane |
| `STATE_SEARCH_LANE` | Yes | Yes | `MODE_SEARCH` | Turn in place (`turn_rate`) to find and face the lane; only after `/mission/start` |
| `STATE_FINISH` | Yes | Yes | `MODE_FINISH` | Reached `10.0 m` finish line; smooth deceleration ramp `v -> 0` along straight heading, then latch standstill |

> **Section 8 Code-Review Compliance:** Transitions out of `STATE_FOLLOW_RIGHT` and `STATE_FOLLOW_LEFT` are triggered **strictly by confirmed obstacles in `/environment/state`** (`right_lane_blocked` / `left_lane_blocked` and distance-to-obstacle thresholds), **never** by hardcoded `x = 4.0 m` or `x = 8.0 m` track positions.

### 1.2 State Transition Diagram

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> READY : inputs fresh & lane locked (automatic)
    IDLE --> SEARCH_LANE : /mission/start with no lane locked
    READY --> SEARCH_LANE : /mission/start while tilted
    SEARCH_LANE --> READY : lane locked & robot facing it (started from IDLE)
    SEARCH_LANE --> FOLLOW_RIGHT : robot faces the lane (started from READY)
    SEARCH_LANE --> IDLE : full sweep without finding a lane
    SEARCH_LANE --> STOPPED : /mission/stop
    SEARCH_LANE --> ERROR : sensor/EKF/world_model timeout
    READY --> FOLLOW_RIGHT : /mission/start

    FOLLOW_RIGHT --> SWITCH_LEFT : [Task 2] confirmed right-lane obstacle in trigger window & left lane clear & no pass lock
    SWITCH_LEFT --> FOLLOW_LEFT : lateral progress reached left lane & yaw aligned (or L_switch + fallback travelled)
    FOLLOW_LEFT --> SWITCH_RIGHT : [Task 2] confirmed left-lane obstacle in trigger window & right lane clear & pass lock released
    SWITCH_RIGHT --> FOLLOW_RIGHT : lateral progress reached right lane & yaw aligned (or L_switch + fallback travelled)

    FOLLOW_RIGHT --> FINISH : gated finish trigger
    FOLLOW_LEFT --> FINISH : gated finish trigger
    SWITCH_LEFT --> FINISH : odometry backstop
    SWITCH_RIGHT --> FINISH : odometry backstop

    READY --> STOPPED : /mission/stop
    FOLLOW_RIGHT --> STOPPED : lane lost for lane_lost_stop_s before finish_arm_x
    FOLLOW_LEFT --> STOPPED : lane lost for lane_lost_stop_s before finish_arm_x
    FOLLOW_RIGHT --> STOPPED : /mission/stop
    SWITCH_LEFT --> STOPPED : /mission/stop
    FOLLOW_LEFT --> STOPPED : /mission/stop
    SWITCH_RIGHT --> STOPPED : /mission/stop
    FINISH --> STOPPED : /mission/stop

    STOPPED --> FOLLOW_RIGHT : /mission/start (stopped from READY, FOLLOW_RIGHT or SWITCH_LEFT)
    STOPPED --> FOLLOW_LEFT : /mission/start (stopped from FOLLOW_LEFT or SWITCH_RIGHT)

    READY --> ERROR : sensor/EKF/world_model timeout
    FOLLOW_RIGHT --> ERROR : sensor/EKF/world_model timeout
    SWITCH_LEFT --> ERROR : sensor/EKF/world_model timeout
    FOLLOW_LEFT --> ERROR : sensor/EKF/world_model timeout
    SWITCH_RIGHT --> ERROR : sensor/EKF/world_model timeout

    FINISH --> IDLE : /mission/reset
    STOPPED --> IDLE : /mission/reset
    ERROR --> IDLE : /mission/reset
```

### 1.3 `MODE_STOP` vs. `MODE_FINISH` Semantics (Critical Distinction)
- **`MODE_STOP` (`IDLE`, `READY`, `STOPPED`, `ERROR`):** `optimus_control` commands **immediate zero `/cmd_vel`** and resets integrators — safety takes absolute priority.
- **`MODE_FINISH` (`STATE_FINISH`):** `behavior_planner_node` latches `STATE_FINISH`, continues emitting a short straight extension of `points[]` along `track_heading` with `target_speed = 0.0`, and `optimus_control` **ramps `v -> 0` smoothly through the deceleration limiter** while holding heading so the robot does not skid or swerve across the tape at high speed. Once `|v| < v_stop_eps`, motion latches to zero until reset.

### 1.4 Lifecycle & Operator Services
- The robot starts in `STATE_IDLE`. Once `/environment/state` and `/odometry/filtered` are both fresh (`input_timeout_s`, default `0.5 s`), and `EnvironmentState.lane_locked` is true, the FSM transitions **automatically** to `STATE_READY`.
- With no lane locked, the robot stays in `IDLE` and does not move. `/mission/start` then starts `STATE_SEARCH_LANE`: it turns in place up to `search_angle_rad` to each side, holds still while a lane is in view so `world_model_node` can lock it, turns to face it, and arms `READY`. A second `/mission/start` begins the run.
- `/mission/start` from `READY` with the robot tilted more than `start_face_tol_rad` passes through `STATE_SEARCH_LANE` to face the lane, then continues to `FOLLOW_RIGHT` on its own.
- While running before `finish_arm_x`, `lane_age_s > lane_lost_slow_s` limits the speed to `lane_lost_speed`, and `lane_age_s > lane_lost_stop_s` transitions to `STOPPED` (resumable with `/mission/start`).
- `/mission/start` from `READY` transitions to `FOLLOW_RIGHT` (run memory cleared, `elapsed_time_s = 0`).
- `/mission/stop` transitions any `READY` / running / `FINISH` state to `STOPPED` (immediate zero velocity). `IDLE` and `ERROR` already hold zero velocity and are unchanged.
- `/mission/start` from `STOPPED` **resumes the previous lane**: `FOLLOW_*` resumes as-is; an interrupted `SWITCH_*` reverts to its **source** lane's `FOLLOW_*`, drops that switch's pass lock, and re-decides on the next tick. A run stopped from `FINISH` is not resumable. Start is rejected while inputs are stale.
- `/mission/reset` transitions any state to `IDLE` (run memory cleared); `READY` is then re-armed automatically.
- `elapsed_time_s` accumulates only while running and is frozen in `STOPPED` / `FINISH`.

---

## 2. Gated Two-Signal Finish Detection (Never Stop at `9.9 m`)

Do **not** trigger finish on raw `x >= 10.0 m` alone (wheel slip or start-line placement could stop the robot short at `9.9 m` = DNF), and do **not** trigger on raw tape loss alone (camera lookahead is `~0.35–1.0 m` ahead of `base_footprint`, so tape exits the ROI before the chassis reaches `10.0 m`, and brief glare dropouts happen mid-run).

Use a **gated two-signal finish rule** in `behavior_planner_node` driven by `/environment/state`:

1. **Arming Gate (`progress_s >= finish_arm_x`, default `9.2 m`):**
   - Ignore all finish triggers until `EnvironmentState.progress_s >= finish_arm_x`.
2. **Primary Trigger — Tape-End + Calibrated Rollout (enabled via `use_tape_end_finish: true`):**
   - `s_tape_end` is recorded at the **first** lost frame (not at confirmation), so the `N`-frame confirmation delay (`~0.25 m` at `1 m/s`, `20 Hz`) does not push the rollout past the backstop. It is cleared if the tapes reappear before confirmation (glare dropout) and clamped to `>= finish_arm_x`.
   - While `progress_s >= finish_arm_x`, if `EnvironmentState.tape_lost_frames >= finish_tape_lost_frames` (e.g., `5` consecutive frames with `left_tape_detected == false` and `right_tape_detected == false`), record `s_tape_end = progress_s` and roll straight for `camera_near_roi_offset + finish_margin` (e.g., `0.40 m + 0.25 m`) so the **entire chassis** clears `10.0 m`, then transition to `STATE_FINISH`.
3. **Odometry Backstop (`progress_s >= 10.0 + finish_overshoot_x`, default `10.35 m`):**
   - Unconditionally forces `STATE_FINISH` even if track tape extends beyond `10.0 m` (as in the `10.5 m` Gazebo world) or if tape-end detection misses. The `0.35 m` margin absorbs up to ~3% slip plus start-line alignment tolerance.
4. **Venue-Tunable YAML Parameters:**
   - Expose `finish_arm_x`, `finish_overshoot_x`, `use_tape_end_finish`, `finish_tape_lost_frames`, and `tape_end_rollout_m` in YAML so the team can adapt to the real test venue in 10 seconds on competition day.

### Two-Phase End-of-Tape Coasting
1. **Heading-Hold Coast (final `~0.5–1.0 m` when tape leaves FOV):**
   - As soon as `progress_s >= finish_arm_x` and `lane_confidence < min_lane_confidence` (or both tapes disappear), `world_model_node` **freezes `(track_y_offset, track_heading)`** and stops applying vision corrections.
   - `behavior_planner_node` extends a straight `LocalTrajectory` segment past `10.5 m` along the frozen `track_heading`. EKF + gyro holds heading within `< 0.5°` over the final `< 1 m`.
2. **Controlled `MODE_FINISH` Standstill:**
   - Once either finish trigger fires, `behavior_planner_node` latches `STATE_FINISH` and `optimus_control` ramps `v -> 0` smoothly to a stop.

---

## 3. Fast Between-Run Reset Workflow (`< 30 s`, Zero Rebooting)

PDF §7.3 allows **3 runs per task with at most 5 minutes between runs** (best completion time counts). Keep all ROS 2 nodes alive across runs and reset cleanly in three ordered layers:

1. **Layer 1 — Velocity-Only EKF + Clean Origin Reset:**
   - Configure `ekf_node` to fuse wheel **velocities (`vx`)** + IMU **`vyaw`** (never raw encoder pose `(x, y)`), so cumulative encoder distance from Run 1 never fights a Run 2 reset.
   - Call `/set_pose` (`robot_localization/srv/SetPose`) with `(0, 0, 0)` once the robot is stationary on the start mark so TF, RViz2, and PlotJuggler restart cleanly at the origin.
2. **Layer 2 — World Model Reset (`/world_model/reset`):**
   - Because `world_model_node` owns persistent run state under Option B, `/world_model/reset` MUST run on every reset:
     - Snapshots `T_run_origin = current_ekf_pose` (guarantees instant `progress_s = 0.0` in `1 ms` even if `imu0_relative` only latched at node boot).
     - Clears `tracked_obstacles`, confirmation hit counters, passed-obstacle flags, `tape_lost_frames`, and resets the vision-anchored lane offset estimator.
3. **Layer 3 — Planner Reset (`/mission/reset`):**
   - Resets FSM to `STATE_IDLE`, clears `elapsed_time_s`, verifies fresh `/odometry/filtered`, `/environment/state`, and lane lock, and transitions to `STATE_READY` (`ready_for_start = true`).

### Between-Run Operator Console (`scripts/run.sh`)
```bash
# 1. Bring up the stack in terminal 1:
ros2 launch optimus_bringup sim_bringup.launch.py task:=2 profile:=fast

# 2. Launch the interactive operator console in terminal 2:
./scripts/run.sh
```
`scripts/run.sh` works identically across simulation and hardware: it auto-detects the active mode (`sim` vs. `hardware`) and active task from `/mission/status` (`task_mode`), and delegates resets to `supervisor_node` (`/optimus/reset_run` with a `MultiThreadedExecutor` + separate callback groups to avoid any ROS 2 service deadlock):
- **`[s]` Start:** Calls `/mission/start` (`std_srvs/srv/Trigger`).
- **`[x]` Stop:** Calls `/mission/stop` (immediate zero velocity; engages `/safety/estop_active` in sim while keeping Gazebo and all nodes alive).
- **`[r]` Reset / Next Run:** Calls `/optimus/reset_run` (`supervisor_node` executes `/mission/stop` → Gazebo `set_pose` teleport if `sim_mode` → `/set_pose` `(0, 0, 0)` → `/world_model/reset` → `/eval/reset` → `/mission/reset`, arming `STATE_READY` in `< 30 s`).
- **`[p]` Switch Profile (`safe` | `fast` | `turbo`):** Loads `config/profiles/<profile>.yaml` live into `/behavior_planner_node` and `/motion_controller_node` via `ros2 param load` without restarting.
- **`[v]` Open RViz2 Layout:** Picks and launches an RViz2 config from `optimus_eval/rviz/` via `scripts/rviz.sh` (automatically setting `use_sim_time`).
- **`[q]` Quit:** Exits the operator console cleanly while leaving bringup and Gazebo running in Terminal 1.
