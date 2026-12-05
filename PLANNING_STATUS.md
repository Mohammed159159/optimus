# Optimus Planning Sub-Team — Implementation Status

## Executive Summary
The **Mission FSM** is fully implemented and tested (26 pytest tests passing). The remaining work is implementing **TrajectoryGeneratorBase backends** and integrating them into the `behavior_planner_node` to produce real `LocalTrajectory` messages with populated `points[]`, `left_bound`/`right_bound` corridor bounds, and RViz path visualization.

---

## ✅ Completed: Mission FSM (9-state deterministic FSM)

All core FSM logic is implemented and verified by `src/optimus_planning/test/test_mission_fsm.py`:

### Lifecycle & Transitions
- **IDLE → READY** on fresh inputs
- **READY → FOLLOW_RIGHT** via `/mission/start`
- **FOLLOW_RIGHT → STOPPED** via `/mission/stop`
- **STOPPED → READY** (resumes previous lane) via `/mission/start`
- **Any state → IDLE** via `/mission/reset`
- **Stale inputs → ERROR** (sticky, requires reset)

### Task 1 (Single Lane) — No Lane Switches
- `task_mode=1` keeps robot in `FOLLOW_RIGHT` regardless of obstacles
- Obstacles are ignored for switching

### Task 2 (Two-Lane with Obstacles) — Obstacle-Triggered Switches
- **No hardcoded distances**: Switch trigger distance is `d_trigger(v) = L_switch(v) + trigger_margin_m`
- `L_switch(v) = clamp(v * switch_time_s, switch_length_min_m, switch_length_max_m)`
  - With `switch_time_s=1.5, min=1.2, max=1.8`: `d_trigger(1.0m/s) = 1.5 + 0.40 = 1.9m`
- Switches are triggered by obstacles ahead in the current lane, within the speed-adaptive trigger window
- Target lane must be clear of obstacles for the full S-curve duration (`L_switch + clearance_ahead_m`)
- Pass-clearance lock (`0.35m` behind rear axle) prevents back-to-back cut-backs

### Finish Rule (Gated Two-Signal)
Two conditions must both be satisfied:

1. **Odometry backstop**: `progress_s >= track_length_m + finish_overshoot_x` (default: `10.0 + 0.35 = 10.35m`)
2. **Tape-end confirmation** (if `use_tape_end_finish=true`):
   - First frame both tapes lost: record `s` as `tape_end_s`
   - `progress_s >= finish_arm_x` (default: `9.20m`) to arm the gate
   - `tape_lost_frames >= finish_tape_lost_frames` (default: `5`) to confirm
   - `progress_s >= tape_end_s + tape_end_rollout_m` (default: `tape_end_s + 0.65m`)
- Brief dropouts (1-2 frames) after arming do NOT finish
- If `use_tape_end_finish=false`: only odometry backstop applies

### Switch Completion
A switch from `FOLLOW_RIGHT` → `SWITCH_LEFT` → `FOLLOW_LEFT` completes when:
- **Aligned**: `|lateral_offset - target_y| <= switch_lateral_tol_m (0.05m)` AND `|heading_error| <= switch_heading_tol_rad (0.10rad)`
- **Fallback**: After traveling `L_switch + switch_fallback_extra_m (0.30m)` from switch start
- Target `y` position: `lane_width (0.40m)` for left lane, `0.0` for right lane

### Test Coverage (26 tests)
All transition scenarios are verified, including:
- Lifecycle: test_lifecycle_auto_ready_start_stop_reset
- Stale inputs: test_stale_inputs_trigger_error_and_reset_recovers
- Task 2 full sequence: test_task2_full_sequence_is_obstacle_triggered (3 parametrized obstacle layouts)
- Task 2 back-and-forth weave: test_task2_back_and_forth_left_right_left
- Speed-adaptive triggering: test_trigger_distance_is_speed_adaptive
- Unconfirmed/other-lane obstacles don't trigger: test_unconfirmed_and_other_lane_obstacles_do_not_trigger
- Task 1 never switches: test_task1_never_switches
- Blocked target lane holds current: test_blocked_target_lane_holds_current_lane
- Switch completes on alignment and fallback: test_switch_completes_on_alignment_and_fallback
- Pass-clearance lock: test_pass_clearance_lock_blocks_early_cut_back, test_pass_lock_respects_rear_axle_offset
- FOLLOW_LEFT resume: test_resume_follow_left_after_stop, test_resume_follow_left_reached_via_switch
- Finish rule: test_finish_ignored_before_arm_gate, test_tape_end_rollout_measured_from_first_lost_frame, test_task2_tape_end_finish, test_brief_dropout_after_arm_does_not_finish, test_odometry_backstop_and_disabled_tape_end, test_backstop_fires_mid_switch

---

## ❌ Remaining Work: TrajectoryGeneratorBase Backends

The abstract base class `TrajectoryGeneratorBase` exists at:
`src/optimus_planning/core/trajectory_generator_base.py`

But **no concrete implementations** exist for the three strategies listed in the TODO:

### Required Implementations

| Strategy | Abstract Interface | Required Output |
|----------|-------------------|----------------|
| `step_offset` | Not yet implemented | Simple step-based horizon |
| `cubic_spline` | Not yet implemented | Cubic spline through waypoints |
| `quintic_spline` | Not yet implemented | Quintic spline with continuous curvature (DEFAULT: `planner_algo='quintic_spline'`) |

#### Key Requirements (from `trajectory_generator_base.py` TODO)
1. **Anchor lane centerlines** and `+/-lane_width` S-curves to live vision-anchored `(track_y_offset, track_heading)` in odom
2. **Populate exact curvature** `kappa = omega / v` and feedforward `(v, omega)` per point so C++ Pure Pursuit / Stanley + curvature feedforward tracks tightly
3. **Populate `left_bound` & `right_bound`** as **RAW drivable clearance** to physical lane tape / obstacle keep-out boundaries
   - **DO NOT** subtract `robot_width` or `safety_margin` here — `optimus_control` subtracts those locally from YAML
4. **During SWITCH_LEFT / SWITCH_RIGHT**: Widen bounds to the two-lane union minus inflated obstacle keep-out boxes so Corridor-MPC stays feasible

#### Expected `TrajectoryPointData` Fields (plain odom)
```python
@dataclass
class TrajectoryPointData:
    x: float        # [m] position along horizon
    y: float        # [m] lateral position from track center
    theta: float    # [rad] heading angle
    v: float        # [m/s] forward speed
    omega: float    # [rad/s] angular speed
    curvature: float # [1/m] kappa = omega / v
    left_bound: float # [m] raw left corridor boundary
    right_bound: float # [m] raw right corridor boundary
    t_from_start: float # [s] time from trajectory start
```

#### Expected `LocalTrajectory.msg` Population
```python
traj = LocalTrajectory()
traj.header.stamp = now_msg
traj.header.frame_id = 'odom'
traj.mode = int(self._fsm.current_trajectory_mode())
traj.target_speed = 0.0 if traj.mode in (MODE_STOP, MODE_FINISH) else self._target_speed
# Populate from TrajectoryGeneratorBase:
traj.points = [TrajectoryPoint(msg) for each TrajectoryPointData]
```

---

## ⚠️ Partially Implemented: behavior_planner_node._plan_loop()

The plan loop at `src/optimus_planning/optimus_planning/behavior_planner_node.py:183-217` currently publishes **empty** `LocalTrajectory`:

```python
# TODO(planning): Populate traj.points[] via TrajectoryGeneratorBase and mirror to Path.
traj = LocalTrajectory()
traj.header.stamp = now_msg
traj.header.frame_id = 'odom'
traj.mode = int(self._fsm.current_trajectory_mode())
traj.target_speed = (
    0.0
    if traj.mode in (LocalTrajectory.MODE_STOP, LocalTrajectory.MODE_FINISH)
    else self._target_speed
)
self._traj_pub.publish(traj)  # ← points[] is EMPTY!
viz_path = Path()
viz_path.header = traj.header
self._path_viz_pub.publish(viz_path)  # ← empty Path
```

**Fix needed**: Instantiate a `TrajectoryGeneratorBase` subclass from `self._planner_algo` and call `.generate()` with FSM state info.

---

## 📊 Implementation Priority Matrix

| Priority | Task | Effort | Dependencies | Blocked By |
|----------|------|--------|--------------|------------|
| **P0** | Implement `TrajectoryGeneratorBase.step_offset()` | Medium | None | Planning sub-team |
| **P0** | Implement `TrajectoryGeneratorBase.cubic_spline()` | High | P0 | — |
| **P0** | Implement `TrajectoryGeneratorBase.quintic_spline()` | High | P0 | — |
| **P1** | Integrate generator into `behavior_planner_node._plan_loop()` | Medium | P0 | — |
| **P1** | Publish RViz `Path` marker from trajectory points | Medium | P1 | — |
| **P2** | Implement `TrackerBase` backends in `optimus_control` (PID/Stanley/PurePursuit) | High | P1 | Control sub-team |
| **P3** | Wire `profile:=safe|fast|turbo` YAML overrides into planning & control | Medium | P2, Estimation/Bringup | Integration day |

---

## 🔧 Integration Notes

### How Planning ↔ Control Exchange Data
1. **`behavior_planner_node`** publishes `/planning/trajectory` (`LocalTrajectory`) at 20 Hz
   - `trajectory.mode` maps from `MissionState` → `TrajectoryMode` (already implemented)
   - `trajectory.target_speed` = `_target_speed` (1.0m/s default) or `0.0` on STOP/FINISH
   - **`trajectory.points[]`** = raw trajectory samples in `odom` frame (NOT YET IMPLEMENTED)

2. **`motion_controller_node`** (`optimus_control`) subscribes to `/planning/trajectory`
   - Currently has TODO: "Instantiate TrackerBase subclass from controller_type_"
   - Will use `computeTrackingError()` + `VelocitySmoother::smooth()` to produce `/cmd_vel_nav`
   - `ControlLimits` includes `robot_width=0.240, safety_margin=0.020`; `effectiveHalfWidth() = 0.5*robot_width + safety_margin = 0.140m`
   - **Critical**: `left_bound`/`right_bound` from trajectory are raw clearance; controller subtracts `effectiveHalfWidth()` locally

### QoS & Timing
- `/planning/trajectory`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=5)`
- `/environment/state`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=5)`
- `/odometry/filtered`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=10)`
- Input freshness check: `_inputs_fresh(now_s)` in `behavior_planner_node` — ERROR if either topic stale > 0.5s

---

## 🧪 Verification Plan

Once trajectory generators are implemented, verify:

1. **Unit tests**: `colcon test --packages-select optimus_planning` — should pass existing FSM tests
2. **Closed-loop Gazebo**: `dev_mode:=planning_only` — robot should follow lane keep and execute switches
3. **PlotJuggler**: Compare `/odometry/filtered` vs `/ground_truth/odom` during runs
4. **RPViz2**: Visualize `/planning/trajectory` points and `/environment/markers`
5. **Full stack**: `dev_mode:=disabled` → `./scripts/run.sh` → tune speed presets against `optimus_eval`