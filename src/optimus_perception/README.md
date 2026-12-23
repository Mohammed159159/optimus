# `optimus_perception`

Lane detection, depth-based obstacle detection, and structured local world modeling (Option B) for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/design/v2/architecture.md`](../../docs/design/v2/architecture.md), [`docs/design/v2/interfaces.md`](../../docs/design/v2/interfaces.md), and [`docs/design/v2/implementation_notes.md`](../../docs/design/v2/implementation_notes.md).

---

## 1. Two-Level Decoupling

`optimus_perception` separates pure-Python perception logic from ROS 2 transport:

| Layer | Location | Responsibility | ROS 2 Imports |
|---|---|---|---|
| **Level 1 — Algorithm Core** | [`optimus_perception/core/`](optimus_perception/core) | Image processing, pinhole ground/3D projection, track-frame anchoring, and obstacle tracking | **Zero `rclpy` imports** |
| **Level 2 — ROS 2 Wrappers** | [`lane_detector_node.py`](optimus_perception/lane_detector_node.py), [`obstacle_detector_node.py`](optimus_perception/obstacle_detector_node.py), [`world_model_node.py`](optimus_perception/world_model_node.py) | `cv_bridge` conversion, QoS wiring, timestamp-matched odometry interpolation, `/world_model/reset` service, and RViz markers | `rclpy`, `sensor_msgs`, `optimus_interfaces` |

### Core Modules (`optimus_perception/core/`)

- [`lane_detector_base.py`](optimus_perception/core/lane_detector_base.py): Defines `LaneResult` (in `base_footprint`) and the `LaneDetectorBase` ABC.
- [`tape_map.py`](optimus_perception/core/tape_map.py): `TapeMap` stores the tape points seen so far in a 2 cm grid in `odom`, fits one line per tape around the robot, and trusts neighbours only when they are one lane width apart. Published as `EnvironmentState.tape_d` / `tape_measured` and drawn on `/environment/markers` (`tape_points`, `tapes`).
- [`threshold_centroid.py`](optimus_perception/core/threshold_centroid.py): Implements `ThresholdCentroidDetector` (`threshold_centroid`), which crops the floor ROI, applies inverse binary thresholding + morphological closing, links per-row tape-width runs, back-projects pixels to the flat floor (`z = 0`), fits lines, and computes `lateral_error`, `heading_error`, `tape_offsets_y`, `confidence`, and `centerline`.
- [`obstacle_detector_base.py`](optimus_perception/core/obstacle_detector_base.py): Defines `DetectedObstacle` (in `base_footprint`) and the `ObstacleDetectorBase` ABC.
- [`depth_roi.py`](optimus_perception/core/depth_roi.py): Implements `DepthRoiDetector` (`depth_roi`), which filters finite depth in `[min_range, max_range]`, back-projects pixels into `base_footprint`, removes ground/ceiling points (`z_min < z < z_max`) inside the forward corridor, clusters occupied cells on a 2D top-down grid, and extracts percentile-based bounding boxes (`x_front` = nearest leading edge, `confidence` capped on image-border truncation).
- [`local_world_model.py`](optimus_perception/core/local_world_model.py): Implements `LocalWorldModel`, `WorldModelConfig`, `TrackedObstacle`, and `WorldSnapshot`:
  1. **Run-local origin & vision-anchored track frame:** Defines the right-lane centerline `(track_y_offset, track_heading)` in `odom` and EMA-blends confident `LaneResult` measurements using the robot pose at the camera stamp (with Task 2 multi-tape lane disambiguation).
     The frame is fixed (`lane_locked`) by the median of the first `lock_frames` agreeing images; until then the planner does not arm.
  2. **End-of-tape coasting:** Tracks `tape_lost_frames` and freezes the track frame when `lane_confidence < min_lane_confidence`.
  3. **Persistent obstacle tracking:** Transforms `base_footprint` detections into track `(s, d)` coordinates, associates via greedy nearest-neighbor, EMA-smooths, confirms after `min_confirm_frames` hits, retains passed obstacles until `x_rear < progress_s - retention_behind_m`, and computes `right_lane_blocked` / `left_lane_blocked`.

---

## 2. Nodes, Topics, Services & Config

### Runtime Graph

| Node | Subscribes | Publishes | Services |
|---|---|---|---|
| **`lane_detector_node`** | `/camera/image_raw` (`sensor_msgs/msg/Image`, `SensorDataQoS`)<br>`/camera/camera_info` (`sensor_msgs/msg/CameraInfo`, `SensorDataQoS`) | `/perception/lane_state` (`optimus_interfaces/msg/LaneState`, `Reliable`)<br>`/perception/debug_image` (`sensor_msgs/msg/Image`, `SensorDataQoS`, published only when subscribed) | — |
| **`obstacle_detector_node`** | `/camera/depth/image_raw` (`sensor_msgs/msg/Image`, `SensorDataQoS`, `32FC1` m or `16UC1` mm)<br>`/camera/camera_info` (`sensor_msgs/msg/CameraInfo`, `SensorDataQoS`) | `/perception/obstacles` (`optimus_interfaces/msg/ObstacleArray`, `Reliable`)<br>`/perception/obstacle_debug_image` (`sensor_msgs/msg/Image`, `SensorDataQoS`, published only when subscribed) | — |
| **`world_model_node`** | `/odometry/filtered` (`nav_msgs/msg/Odometry`, `Reliable`)<br>`/perception/lane_state` (`optimus_interfaces/msg/LaneState`, `Reliable`)<br>`/perception/obstacles` (`optimus_interfaces/msg/ObstacleArray`, `Reliable`) | `/environment/state` (`optimus_interfaces/msg/EnvironmentState`, `Reliable`, `20 Hz`)<br>`/environment/markers` (`visualization_msgs/msg/MarkerArray`, `Reliable`, published only when subscribed) | `/world_model/reset` (`std_srvs/srv/Trigger`) |

> **Timestamp matching in `world_model_node`:** Rather than blocking on `tf2` lookups at camera rate, `world_model_node` buffers recent `/odometry/filtered` poses (`pose_history_s`) and queues incoming `LaneState` / `ObstacleArray` messages (`max_pending_s`) until odometry covers their camera stamp, then linearly interpolates `(x, y, yaw)`.

### Config & Launch

- **Parameters:** [`config/perception_params.yaml`](config/perception_params.yaml) configures `lane_detector_node`, `obstacle_detector_node`, and `world_model_node`.
- **Launch file:** [`launch/perception.launch.py`](launch/perception.launch.py) starts all three nodes and exposes:
  - `task` (`1` or `2`, default `1` — sets `world_model_node` `num_lanes`)
  - `use_sim_time` (default `true`)
  - `lane_algo` (default `ipm_sliding_window`)
  - `obstacle_algo` (default `depth_roi`)

---

## 3. Current Implementation Status

| Component | Status | Notes |
|---|---|---|
| `ThresholdCentroidDetector` (`lane_algo:=threshold_centroid`) | **Implemented** | Classical grayscale ROI threshold + run-centroid + ground-plane line fit |
| `ipm_sliding_window` (`lane_algo:=ipm_sliding_window`) | **Planned / Fallback** | Default in `perception_params.yaml` & `perception.launch.py`; `lane_detector_node` logs a warning and falls back to `threshold_centroid` |
| `DepthRoiDetector` (`obstacle_algo:=depth_roi`) | **Implemented** | 3D back-projection, floor/ceiling filter, 2D occupancy grid clustering, percentile boxes |
| `virtual_scan` (`obstacle_algo:=virtual_scan`) | **Planned / Fallback** | `obstacle_detector_node` logs a warning and falls back to `depth_roi` |
| `LocalWorldModel` + `world_model_node` | **Implemented** | Vision-anchored track frame, Task 1 & 2 lane disambiguation, persistent obstacle tracking, RViz markers, `/world_model/reset` |

---

## 4. Verification & `dev_mode` Workflows

### L1 Pure-Python Unit Tests (`pytest`, no ROS 2 runtime required)

```bash
PYTHONPATH=src/optimus_perception python3 -m pytest src/optimus_perception/test -v
```

Covers 28 unit tests across [`test_lane_detector.py`](test/test_lane_detector.py), [`test_obstacle_detector.py`](test/test_obstacle_detector.py), and [`test_world_model.py`](test/test_world_model.py).

### Build & `colcon test`

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_perception --symlink-install
source install/setup.bash
colcon test --packages-select optimus_perception
colcon test-result --test-result-base build/optimus_perception --verbose
```

### L3 / `dev_mode` Integration Workflows (`optimus_bringup`)

Configured in [`src/optimus_bringup/launch/sim_bringup.launch.py`](../optimus_bringup/launch/sim_bringup.launch.py) (see also [`docs/design/v2/parallel_workflow.md`](../../docs/design/v2/parallel_workflow.md)):

- **`perception_sim`** — Runs Gazebo simulation + `optimus_estimation` + `optimus_perception` + `supervisor_node` (no planner/controller):
  ```bash
  ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=perception_sim task:=2 rviz:=true
  ```
- **`perception_bag`** — Runs `optimus_perception` (plus optional RViz2) standalone for offline rosbag replay via [`scripts/replay_bag.sh`](../../scripts/replay_bag.sh):
  ```bash
  ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=perception_bag task:=2 rviz:=true
  ```
