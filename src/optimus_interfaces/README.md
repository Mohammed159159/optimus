# `optimus_interfaces`

Algorithm-agnostic ROS 2 message definitions (`v0.2.0`) for the **Optimus** ROS 2 Humble AMR stack, following [`docs/system.md`](../../docs/system.md), [`docs/design/v2/interfaces.md`](../../docs/design/v2/interfaces.md), and [`docs/design/v2/architecture.md`](../../docs/design/v2/architecture.md).

---

## 1. Architecture & Data Flow

`optimus_interfaces` defines the frozen `.msg` contracts between perception, world modeling, behavior planning, and motion control. Every stage is decoupled by explicit frame ownership (`base_footprint` for raw perception vs. `odom` for world state and trajectories) so detectors, planners, or controllers can be swapped without modifying neighboring packages.

```
[Perception]
  ├─ lane_detector_node     ──(LaneState, base_footprint)───────┐
  └─ obstacle_detector_node ──(ObstacleArray, base_footprint)───┼─► [world_model_node]
                                                                │     │
                                                                │     ▼ (EnvironmentState, odom)
                                                                │   [behavior_planner_node]
                                                                │     ├──► MissionStatus
                                                                │     └──► LocalTrajectory (odom, TrajectoryPoint[])
                                                                │            │
                                                                │            ▼
                                                                └──► [motion_controller_node] ──► /cmd_vel
```

No custom `.srv` files are defined here; mission and reset orchestration uses standard ROS 2 services (`std_srvs/srv/Trigger` and `robot_localization/srv/SetPose`).

---

## 2. Message Catalog (7 Messages)

| Message | `header.frame_id` | Producer → Consumer | Purpose |
|---|---|---|---|
| [`LaneState.msg`](msg/LaneState.msg) | `base_footprint` | `lane_detector_node` → `world_model_node` | Bracketed lane errors, confidence, tape visibility, and multi-tape `y` offsets |
| [`Obstacle.msg`](msg/Obstacle.msg) | *(inherited)* | Embedded in `ObstacleArray` / `EnvironmentState` | Single obstacle bounding geometry, leading edge, lane ID, and confirmation flag |
| [`ObstacleArray.msg`](msg/ObstacleArray.msg) | `base_footprint` | `obstacle_detector_node` → `world_model_node` | Raw per-frame obstacle detections (`id = 0`, `confirmed = false`) |
| [`EnvironmentState.msg`](msg/EnvironmentState.msg) | `odom` | `world_model_node` → `behavior_planner_node` | Track-anchored local world model, lane occupancy, and persistent obstacles |
| [`TrajectoryPoint.msg`](msg/TrajectoryPoint.msg) | *(inherited)* | Embedded in `LocalTrajectory` | Reference pose, feedforward twist, curvature, raw corridor bounds, and `t_from_start` |
| [`LocalTrajectory.msg`](msg/LocalTrajectory.msg) | `odom` | `behavior_planner_node` → `motion_controller_node` | Active maneuver `mode`, nominal `target_speed`, and ordered `points[]` |
| [`MissionStatus.msg`](msg/MissionStatus.msg) | *(standard header)* | `behavior_planner_node` → HUD / evaluator / operator | 9-state mission FSM status, active task, timer, `progress_s`, and diagnostics |

---

## 3. Message Details & Key Contracts

### 3.1 Perception (`LaneState.msg`, `Obstacle.msg`, `ObstacleArray.msg`)

- **`LaneState.msg`** (REP-103 `base_footprint`: `+x` forward, `+y` left):
  - `lateral_error` [m]: signed offset from the bracketed lane centerline (`+y` = vehicle is to the **left** of centerline).
  - `heading_error` [rad]: signed angle relative to the lane tangent (positive = nose angled **left**).
  - `lane_width` [m]: estimated bracketed lane width (nominal `0.40 m`).
  - `confidence`: `[0.0, 1.0]`; `world_model_node` ignores vision updates below `min_lane_confidence`.
  - `left_detected`, `right_detected`: visibility flags for the bracketed lane boundary tapes.
  - `tape_offsets_y` (`float64[]`): lateral `y`-positions [m] of **all** detected black tape lines at the nominal lookahead distance, sorted ascending (right-to-left). Used by `world_model_node` to disambiguate Task 2's three parallel tapes (`-0.20`, `+0.20`, `+0.60` m); may be empty for single-lane Task 1 prototypes.
  - `centerline` (`geometry_msgs/Point[]`): optional sampled centerline points (`z = 0.0`) from IPM / polynomial-fit detectors.

- **`Obstacle.msg` & `ObstacleArray.msg`**:
  - Lane constants: `LANE_UNKNOWN = 0`, `LANE_RIGHT = 1`, `LANE_LEFT = 2`, `LANE_BOTH = 3`.
  - `id` (`uint32`): `0` for raw single-frame detections in `ObstacleArray`; persistent `> 0` in `EnvironmentState`.
  - `x_front` [m]: nearest **leading edge** along `+x` (not centroid, preventing early cut-back into deep obstacles).
  - `y_center` [m], `width`, `length`, `height` [m], `min_distance` [m], `confidence` (`[0.0, 1.0]`).
  - `lane_id` (`uint8`) and `confirmed` (`bool`): `LANE_UNKNOWN` / `false` in raw `ObstacleArray`; populated by `world_model_node` after temporal confirmation (`>= K` hits).

### 3.2 World Model (`EnvironmentState.msg`)

- `header.frame_id` **MUST** be `"odom"`.
- **Track reference & progress:** `track_y_offset`, `track_heading`, and longitudinal `progress_s` [m] from `T_run_origin`.
- **Topology & vision health:** `num_lanes` (`1` for Task 1, `2` for Task 2), `lane_width` (nominal `0.40 m`), `lane_confidence`, `left_tape_detected`, `right_tape_detected`, and `tape_lost_frames` (consecutive frames with both tapes absent).
- **Occupancy & tracks:** `right_lane_blocked`, `left_lane_blocked`, and `tracked_obstacles` (`Obstacle[]` in `"odom"`, retained until safely cleared).

### 3.3 Planning & Control (`LocalTrajectory.msg`, `TrajectoryPoint.msg`)

- **`LocalTrajectory.msg`** (`header.frame_id` **MUST** be `"odom"`):
  - `mode` constants:
    - `MODE_STOP = 0` — immediate zero `/cmd_vel` (`IDLE`, `READY`, `STOPPED`, `ERROR`)
    - `MODE_LANE_KEEP = 1` — track lane centerline smoothly
    - `MODE_SWITCH_LEFT = 2` — execute `+lane_width` S-curve into left lane
    - `MODE_SWITCH_RIGHT = 3` — execute `-lane_width` S-curve into right lane
    - `MODE_FINISH = 4` — smooth deceleration ramp `v -> 0` along straight heading, then latch stop
  - `target_speed` [m/s]: nominal cruise speed (`0.0` on `STOP` / `FINISH`).
  - `points` (`TrajectoryPoint[]`): ordered local reference trajectory (`points[0]` is start/nearest reference).

- **`TrajectoryPoint.msg`**:
  - Pose & feedforward: `x` [m], `y` [m], `theta` [rad], `v` [m/s], `omega` [rad/s], `curvature` (`omega / v` [1/m]).
  - **Raw corridor bounds:** `left_bound`, `right_bound` [m] (non-negative lateral clearance to physical tape/obstacle boundary). Do **not** pre-subtract `robot_width` or `safety_margin` here; `optimus_control` subtracts `(robot_width / 2.0 + safety_margin)` locally from YAML so trajectories stay geometry-agnostic.
  - `t_from_start` [s]: geometric trackers (PID / Stanley / Pure Pursuit) **must** index `points[]` via spatial closest-point projection against `/odometry/filtered`, while horizon controllers (MPC) sample along `t_from_start` anchored from that closest point.

### 3.4 Mission FSM (`MissionStatus.msg`)

- **State constants (`state`):** `STATE_IDLE = 0`, `STATE_READY = 1`, `STATE_STOPPED = 2`, `STATE_ERROR = 3`, `STATE_FOLLOW_RIGHT = 4`, `STATE_SWITCH_LEFT = 5`, `STATE_FOLLOW_LEFT = 6`, `STATE_SWITCH_RIGHT = 7`, `STATE_FINISH = 8`.
- **Task constants (`task_mode`):** `TASK_1 = 1` (single-lane keeping), `TASK_2 = 2` (two-lane obstacle avoidance).
- **Telemetry:** `elapsed_time_s` (`0.0` before `/mission/start`; frozen on `FINISH`/`STOPPED`), `progress_s` [m], `ready_for_start` (`bool`), and `status_message` (`string`).

---

## 4. Package Structure & Dependencies

- [`package.xml`](package.xml): `ament_cmake` interface package (`<member_of_group>rosidl_interface_packages</member_of_group>`), depending on `rosidl_default_generators` (build), `rosidl_default_runtime` (exec), `std_msgs`, and `geometry_msgs`.
- [`CMakeLists.txt`](CMakeLists.txt): calls `rosidl_generate_interfaces()` for all 7 `.msg` files and registers `ament_lint_auto` / `ament_lint_common` for `BUILD_TESTING`.

---

## 5. Build & Verification (L2 Smoke Check)

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select optimus_interfaces --symlink-install
source install/setup.bash

# 1. Confirm all 7 messages are registered
ros2 interface package optimus_interfaces

# 2. Inspect expanded definitions & nested references
ros2 interface show optimus_interfaces/msg/EnvironmentState
ros2 interface show optimus_interfaces/msg/LocalTrajectory
ros2 interface show optimus_interfaces/msg/MissionStatus

# 3. Verify Python bindings & constants
python3 -c "
from optimus_interfaces.msg import (
    LaneState, Obstacle, ObstacleArray, EnvironmentState,
    TrajectoryPoint, LocalTrajectory, MissionStatus
)
assert LocalTrajectory.MODE_FINISH == 4
assert MissionStatus.STATE_FOLLOW_RIGHT == 4
assert Obstacle.LANE_LEFT == 2
print('optimus_interfaces v0.2.0 bindings OK')
"

# 4. Run package linters
colcon test --packages-select optimus_interfaces
colcon test-result --test-result-base build/optimus_interfaces --verbose
```
