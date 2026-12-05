# Optimus Planning Sub-Team — Implementation Status

## Executive Summary
The **Mission FSM** is fully implemented and tested (26 pytest tests passing), and the **`dev_mode:=planning_only` Gazebo L3 bench** is implemented and passing end-to-end for **Task 1** and **Task 2** (`READY → … → FINISH`, zero collisions). The remaining work is implementing **TrajectoryGeneratorBase backends** and integrating them into the `behavior_planner_node` to produce real `LocalTrajectory` messages with populated `points[]`, `left_bound`/`right_bound` corridor bounds, and RViz path visualization.

> **Scope of the current L3 pass:** the bench validates the **FSM / decision layer** in a closed Gazebo loop. The planner still emits `points=0`, and the mock controller follows the published `mode` (`LANE_KEEP` / `SWITCH_LEFT` / `SWITCH_RIGHT` / `FINISH`) as a lane reference. Trajectory geometry, tracking by the real controller, and corridor bounds remain outstanding.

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
  - With `switch_time_s=1.5, min=1.2, max=1.8, trigger_margin_m=0.80`: `d_trigger(1.0m/s) = 1.5 + 0.80 = 2.3m`
  - In the Gazebo bench at the observed approach speed, the trigger fired at `d_trigger=2.00m` (e.g. `obstacle 1 at d=2.00 m <= d_trigger=2.00 m`)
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

## ✅ Completed: `dev_mode:=planning_only` Gazebo L3 Bench

`planning_only` is now a **self-contained closed-loop harness** for `optimus_planning`. It runs the real `behavior_planner_node` against Gazebo without Perception, Estimation, or the real controller, and emits a machine-checkable verdict.

### One-command run (`scripts/run_l3_planning.sh`)

```bash
./scripts/run_l3_planning.sh --task 1                     # headed, watch it run
./scripts/run_l3_planning.sh --task 2                     # expected double lane change
./scripts/run_l3_planning.sh --task 2 --headless          # no GUI
./scripts/run_l3_planning.sh --task 2 --hud               # arcade HUD
./scripts/run_l3_planning.sh --task 2 --verify            # CI: exit 0 = PASS / 1 = FAIL
./scripts/run_l3_planning.sh --task 2 --verify --headless # CI headless
```

Equivalent direct launch:

```bash
ros2 launch optimus_bringup sim_bringup.launch.py \
  task:=2 dev_mode:=planning_only headless:=true \
  odom_source:=ground_truth auto_start:=true mock_controller:=true
```

### Node composition

| Role | Node | Notes |
|------|------|-------|
| **Real subsystem** | `behavior_planner_node` (`optimus_planning`) | Mission FSM + `/planning/trajectory` (`mode`, `target_speed`) |
| Simulation | Gazebo world + robot + bridges + `twist_mux` + `sim_evaluator_node` | `task1_world.sdf` / `task2_world.sdf`; evaluator prints `SCORECARD` |
| Perception mock | `mock_environment_node` | Reads sim ground truth inside `optimus_simulation`, publishes range-gated obstacles / tape-end loss on `/environment/state` |
| Estimation mock | `gt_odom_shim_node` | Relays `/ground_truth/odom` → `/odometry/filtered` (`odom_source:=ground_truth`) |
| Control mock | `mock_controller_node` | Holds E-stop released, drives `/cmd_vel_teleop`; in this bench follows the published `mode` as a lane reference and mirrors the planner's `L_switch` |
| Observer / verdict | `l3_trace_node` | Prints state + mode trace and `L3 VERDICT: PASS|FAIL`; `--verify` turns that into an exit code |

Key dev-mode wiring:
- `auto_start:=true` calls `/mission/start` once `/mission/status.ready_for_start` is true, after a **2 s settle** to avoid startup transients.
- `input_timeout_s:=3.0` in `planning_only` (vs `0.5` in production) so sim-clock/Gazebo startup jitter cannot latch a sticky input-timeout `ERROR`.
- `mock_controller_node` mirrors the planner's `L_switch = clamp(v * switch_time_s, min, max)` so the S-curve completes before the obstacle.
- `--verify` clears stale FastRTPS shared-memory segments, runs the launch in its own process group, waits up to 150 s for the verdict, then prints the filtered trace.

### Verified results (headless, `2026-12-06`)

Both tasks pass with **exit code 0**, zero collisions, and zero outer-tape touches:

| Task | Verdict | Observed FSM trace | Elapsed | Key scorecard values |
|------|---------|--------------------|---------|----------------------|
| **1** | **PASS** | `READY → FOLLOW_RIGHT → FINISH` | 20.9 s | `nose_time=19.600s`, `outer_tape_touches=0`, `center_crosses=0`, `collisions=0`, `min_tape_clr=0.070m` |
| **2** | **PASS** | `READY → FOLLOW_RIGHT → SWITCH_LEFT → FOLLOW_LEFT → SWITCH_RIGHT → FOLLOW_RIGHT → FINISH` | 21.2 s | `nose_time=19.900s`, `outer_tape_touches=0`, `center_crosses=4`, `collisions=0`, `min_tape_clr=0.047m`, `min_obs_clr=0.184m` |

`center_crosses=4` in Task 2 is expected: each of the two S-curves crosses the lane centerline twice. No crossing is an outer-tape touch (`outer_tape_touches=0`).

Task 2 transition evidence from the trace:
- `SWITCH_LEFT` at `s=1.93m` — `obstacle 1 at d=2.00 m <= d_trigger=2.00 m`
- `FOLLOW_LEFT` at `s=3.36m` — `switch complete (aligned)`
- `SWITCH_RIGHT` at `s=5.91m` — `obstacle 2 at d=1.99 m <= d_trigger=2.00 m`
- `FOLLOW_RIGHT` at `s=7.39m` — `switch complete (aligned)`
- `FINISH` at `s=10.29m` — `tape end at s=9.61 m + rollout 0.65 m`

Raw verdict lines:

```text
L3 VERDICT: PASS task=1 trace=[READY, FOLLOW_RIGHT, FINISH] elapsed=20.9s reason=FINISH
L3 VERDICT: PASS task=2 trace=[READY, FOLLOW_RIGHT, SWITCH_LEFT, FOLLOW_LEFT, SWITCH_RIGHT, FOLLOW_RIGHT, FINISH] elapsed=21.2s reason=FINISH
```

### What this proves — and what it does not

**Proven in Gazebo closed loop:**
- Fresh inputs arm `READY`; auto-start enters `FOLLOW_RIGHT`; finish is reached and published as `FINISH` with `target_speed=0`.
- Task 1 never switches and reaches `FINISH` on the single-lane world.
- Task 2 performs both obstacle-triggered switches at the speed-adaptive trigger distance, completes each on alignment, and finishes through the gated tape-end + rollout rule.
- The evaluator confirms no collisions and no outer-tape touches with the mock controller.

**Not yet proven (still open):**
- `/planning/trajectory.points[]` is **empty** (`points=0` in every trace). The bench does not exercise trajectory geometry, curvature, corridor `left_bound`/`right_bound`, or RViz path output.
- The mock controller follows `mode`, not `points[]`, so this does **not** validate tracking by the real `optimus_control`.
- Perception, estimation, and the real controller are mocked, so this is an L3 planning-isolation test, not a full-stack test.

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

The plan loop at `src/optimus_planning/optimus_planning/behavior_planner_node.py:183-221` currently publishes **empty** `LocalTrajectory`:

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

**Already done:** `dev_mode:=planning_only` + `scripts/run_l3_planning.sh`, with Task 1 and Task 2 passing in Gazebo (see above). The rows below are the remaining work.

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
   - The `planning_only` bench uses `mock_controller_node`, which follows `mode` while `points[]` is empty; it is **not** a substitute for validating `optimus_control`

### QoS & Timing
- `/planning/trajectory`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=5)`
- `/environment/state`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=5)`
- `/odometry/filtered`: `QoS(reliability=RELIABLE, history=KEEP_LAST, depth=10)`
- Input freshness check: `_inputs_fresh(now_s)` in `behavior_planner_node` — ERROR if either topic is stale beyond `input_timeout_s` (`0.5s` default, `3.0s` in the `planning_only` dev bench)

---

## 🧪 Verification Plan

### Already verified (FSM + planning-only L3)

1. **Unit tests**: `colcon test --packages-select optimus_planning` — 26 FSM tests pass.
2. **Closed-loop Gazebo, Task 1**:
   ```bash
   ./scripts/run_l3_planning.sh --task 1 --verify --headless   # exit 0, PASS
   ```
3. **Closed-loop Gazebo, Task 2**:
   ```bash
   ./scripts/run_l3_planning.sh --task 2 --verify --headless   # exit 0, PASS
   ```
4. **Scorecard**: `sim_evaluator_node` reports `collisions=0` and `outer_tape_touches=0` for both tasks.

### Pending after trajectory generators are implemented

1. **Unit tests**: add generator tests (`step_offset`, `cubic_spline`, `quintic_spline`) for geometry, curvature `kappa = omega / v`, corridor bounds, and switch widening.
2. **Planning-only L3 with real points**: confirm `/planning/trajectory.points[]` is non-empty and `mock_controller_node` switches from mode-following to pure-pursuit point tracking (it already supports `points`).
3. **RViz2 / Path**: visualize `/planning/trajectory` points and the mirrored `/planning/path_viz` `Path` (currently empty).
4. **PlotJuggler**: compare `/odometry/filtered` vs `/ground_truth/odom` during runs.
5. **Real controller L3**: `mock_controller:=false` once `optimus_control` implements `TrackerBase`; verify corridor bounds and feedforward `(v, omega)`.
6. **Full stack**: `dev_mode:=disabled` → `./scripts/run.sh` → tune speed presets against `optimus_eval`.