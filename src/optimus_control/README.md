# `optimus_control`

C++17 trajectory-tracking controllers and velocity/acceleration safety limiter for **Optimus**.

```text
/odometry/filtered  ─┐
/planning/trajectory ┼─► motion_controller_node (4 Guards + 0.25 s Watchdog)
                     │     └─► computeTrackingError ──► TrackerBase (pid | pure_pursuit)
                     │                                     └─► VelocitySmoother (pre-deadband)
                     │                                           └─► /cmd_vel_nav ──► twist_mux ──► /cmd_vel
```

---

## 1. Choosing a Controller

`motion_controller_node` selects the active `TrackerBase` implementation via the `controller_type` parameter:

| `controller_type` | Implementation | Status | Main Tuning Parameters |
|---|---|---|---|
| `pid` | `PIDTracker` (`include/optimus_control/pid_tracker.hpp`) — curvature feedforward + path-frame PD/PID | **Ready** | `pid_ky`, `pid_kpsi`, `pid_ki`, `pid_integral_limit`, `pid_use_feedforward` |
| `pure_pursuit` | `PurePursuitTracker` (`include/optimus_control/pure_pursuit_tracker.hpp`) — adaptive lookahead circular arc | **Ready** *(default)* | `pp_lookahead_min`, `pp_lookahead_max`, `pp_lookahead_gain` |
| `stanley` | `StanleyTracker` | Planned *(falls back to `pid`)* | — |
| `mpc` | `CorridorMpcTracker` | Planned *(falls back to `pid`)* | — |

### Ways to Switch Controllers

1. **Using the one-command Control L3 launcher (`--controller`):**
   ```bash
   ./scripts/run_l3_control.sh --task 2 --controller pid
   ./scripts/run_l3_control.sh --task 2 --controller pure_pursuit
   ```
2. **Using `ros2 launch` directly (`controller:=`):**
   ```bash
   ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=control_only controller:=pid
   ```
3. **Changing the persistent default in [`config/control_params.yaml`](config/control_params.yaml):**
   ```yaml
   motion_controller_node:
     ros__parameters:
       controller_type: "pid"  # pid | stanley | pure_pursuit | mpc
   ```
   *(Because `install/` uses `--symlink-install`, YAML edits take effect on the next launch without rebuilding.)*

---

## 2. Running Control L3 in Gazebo (`scripts/run_l3_control.sh`)

[`scripts/run_l3_control.sh`](../../scripts/run_l3_control.sh) launches `dev_mode:=control_only` (`mock_trajectory_node` + `gt_odom_shim_node` + real `optimus_control` + Gazebo + HUD) in an isolated process group, clears leftover Gazebo/FastRTPS locks on startup, and tears down all processes cleanly on `Ctrl+C` or Gazebo window close.

```bash
cd /home/draaven/autonomus

# Task 2 (two-lane obstacle S-curve) with Pure Pursuit or PID
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit
./scripts/run_l3_control.sh --task 2 --controller pid

# Task 1 (10 m straight lane)
./scripts/run_l3_control.sh --task 1 --controller pid

# Stress-test lateral recovery from a 10 cm off-center spawn
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit spawn_y:=0.10

# Run against real EKF instead of ground-truth shim, or run headless without HUD
./scripts/run_l3_control.sh --task 2 --controller pid --odom ekf
./scripts/run_l3_control.sh --task 2 --controller pure_pursuit --headless --no-hud
```

---

## 3. Interactive Mission Console (`scripts/run.sh`)

Run [`scripts/run.sh`](../../scripts/run.sh) in a **second terminal**, passing the task number (`1` or `2`):

```bash
cd /home/draaven/autonomus
source /opt/ros/jazzy/setup.bash && source install/setup.bash
./scripts/run.sh 2
```

> **Tip — Use 3 separate terminals:**
> - **Terminal 1:** `./scripts/run_l3_control.sh ...` (Gazebo + `motion_controller_node`)
> - **Terminal 2:** `./scripts/run.sh 2` (single-keypress console — press `q` to quit, never paste commands here)
> - **Terminal 3:** Fresh bash shell for `ros2 param set`, `ros2 topic hz`, or teleop

### Console Keys (`[s]`, `[p]`, `[r]`, `[x]`, `[q]`)

| Key | Action | What It Does |
|---|---|---|
| **`s`** | **Start** (`/mission/start`) | Starts the trajectory **and prints `status: RUNNING` + all live `/motion_controller_node` parameters** (`controller_type`, PID gains, Pure Pursuit lookaheads, smoother limits) so you can verify your active config immediately. |
| **`p`** | **Params** (live probe) | Queries `/motion_controller_node/get_parameters` anytime (without starting or resetting) and prints the active controller, `RUNNING` status, and current parameter values. |
| **`r`** | **Reset** (next run) | Stops the robot, teleports Optimus back to start in Gazebo, resets `/eval/reset` (plus `/set_pose` / `/world_model/reset` when present), and calls `/mission/reset` so you are ready to press **`s`** again. |
| **`x`** | **Stop** (`/mission/stop`) | Immediately zeroes velocity while keeping Gazebo and all nodes up. |
| **`q`** | **Quit** | Stops the robot and sends shutdown to Gazebo and launched ROS 2 nodes. |

Example output when pressing **`s`** or **`p`**:

```text
--- Active Controller & Live Parameters ---
  status: RUNNING
  controller_type: pure_pursuit
  control_rate_hz: 50
  pid_ky: 7.5
  pid_kpsi: 5.1
  pid_ki: 0
  pid_integral_limit: 0.5
  pid_use_feedforward: true
  pp_lookahead_min: 0.3
  pp_lookahead_max: 0.9
  pp_lookahead_gain: 0.25
  v_max: 1
  omega_max: 2.5
  a_max: 1.5
  alpha_max: 5
  v_deadband: 0
  v_stop_eps: 0.02
  watchdog_timeout_s: 0.25
-------------------------------------------
```

---

## 4. Live Parameter Editing (`ros2 param set`)

`motion_controller_node` registers `add_on_set_parameters_callback`, so you can tune gains and limits **in RAM without restarting Gazebo**. After changing a value in **Terminal 3**, press **`p`** in Terminal 2 to confirm it applied, then **`r`** → **`s`** to test a fresh run.

> **Persistence rule:** `ros2 param set` only updates the running node in memory. When you relaunch, ROS loads [`config/control_params.yaml`](config/control_params.yaml) again—once you find values you like, copy them into `config/control_params.yaml`.

### PID Examples (`--controller pid`)

```bash
# Terminal 3 (source ROS + workspace first)
source /opt/ros/jazzy/setup.bash && source /home/draaven/autonomus/install/setup.bash

# Compare curvature feedforward OFF vs ON on the Task 2 S-curve
ros2 param set /motion_controller_node pid_use_feedforward false
ros2 param set /motion_controller_node pid_use_feedforward true

# Tune lateral spring (ky), heading damper (kpsi), and optional integral (ki)
ros2 param set /motion_controller_node pid_ky 5.0
ros2 param set /motion_controller_node pid_kpsi 3.5
ros2 param set /motion_controller_node pid_ki 0.2
```

### Pure Pursuit Examples (`--controller pure_pursuit`)

```bash
# 1) Short lookahead test (Ld = 0.12 m -> sharper reaction / potential oscillation)
ros2 param set /motion_controller_node pp_lookahead_gain 0.0
ros2 param set /motion_controller_node pp_lookahead_min 0.12

# 2) Long lookahead test (Ld = 1.40 m -> smooth, but cuts inside S-curve corners)
ros2 param set /motion_controller_node pp_lookahead_max 1.50
ros2 param set /motion_controller_node pp_lookahead_min 1.40

# 3) Restore tuned defaults
ros2 param set /motion_controller_node pp_lookahead_min 0.30
ros2 param set /motion_controller_node pp_lookahead_max 0.90
ros2 param set /motion_controller_node pp_lookahead_gain 0.25
```

### Velocity Smoother & Safety Limits (Any Controller)

```bash
ros2 param set /motion_controller_node v_max 1.2
ros2 param set /motion_controller_node omega_max 3.0
ros2 param set /motion_controller_node a_max 1.8
ros2 param set /motion_controller_node alpha_max 6.0
ros2 param set /motion_controller_node v_deadband 0.08
```

---

### Lane Guard (Any Controller)

[`lane_guard.hpp`](include/optimus_control/lane_guard.hpp) keeps every robot corner between the tapes. Watch it with `ros2 topic echo /control/lane_clearance` (metres to the nearest tape edge, negative = over it).

| Smallest clearance (now or `lane_guard_horizon_s` ahead) | Action |
|---|---|
| Above `lane_guard_slow_margin` (2 cm) | Normal speed |
| 0 to 2 cm | Speed scaled down |
| Below 0 | Crawl at `lane_guard_crawl_speed` while steering back |
| Below 0 for `lane_guard_recover_timeout_s` without improving, or robot centre outside | Stop until `/mission/stop` or a reset |

```bash
ros2 param set /motion_controller_node lane_guard_enabled false
```

---

## 5. Manual Keyboard Teleop Override

`twist_mux` listens to `/cmd_vel_nav` (priority `10`) and `/cmd_vel_teleop` (priority `100`). To drive manually without fighting the controller, remap `cmd_vel` to `/cmd_vel_teleop`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
```

---

## 6. Build, L1 Unit Tests & Adding a New Controller

### Build & Run Tests

```bash
cd /home/draaven/autonomus
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select optimus_control
source install/setup.bash

# Run all optimus_control GTests + linters
colcon test --packages-select optimus_control --ctest-args -E xmllint
colcon test-result --test-result-base build/optimus_control --verbose

# Or run the C++ unit test binary directly
./build/optimus_control/test_tracker_core
```

### Extending With a New `TrackerBase` (e.g. `StanleyTracker`)

1. **Header (`include/optimus_control/<name>_tracker.hpp`):** Inherit from `TrackerBase` (pure C++, zero `rclcpp` imports), reuse `computeTrackingError(pose, points)`, and implement `compute(...)` + `reset()`.
2. **YAML (`config/control_params.yaml`):** Add tunable parameters under `motion_controller_node.ros__parameters`.
3. **Node (`src/motion_controller_node.cpp`):** Declare/read the new params, add the branch in the `controller_type_` factory, update `onSetParameters(...)` for live tuning, and log them in `logActiveStatus(...)`.
4. **Tests (`test/test_tracker_core.cpp`) & Console (`scripts/run.sh`):** Add straight-line + Task 2 S-curve closed-loop GTests, and append the new parameter names to `NAMES` in `scripts/run.sh`.
