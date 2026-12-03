The **`decoupling.md` / `decisions.md` structure (`optimus_*` + strict `Perception → Planning → Control` routing)** is clearly the better design—with one safety/arbitration addition (`twist_mux` on `/cmd_vel`).

Here is why, and the exact canonical routing you should lock in:

### 1. Why Strict Layering Beats `lane_detector → motion_controller`
In `architecture.md`, routing `/perception/lane_state` directly to `motion_controller_node` creates three problems:
* **Split authority:** During `SWITCH_LEFT` / `SWITCH_RIGHT`, the controller receives *both* `/perception/lane_state` (still seeing the old lane or crossing the center tape) *and* `/planning/trajectory` (the S-curve). The controller then has to duplicate planner state logic to know which input to ignore.
* **Latency & rate coupling:** Camera perception runs at ~15–30 Hz with variable latency, while `motion_controller` runs at 50–100 Hz. If the controller tracks `LocalTrajectory` in `odom` against 50–100 Hz `/odometry/filtered`, it gets smooth, high-rate feedback without waiting on camera frames.
* **Algorithm swapping:** Keeping `lane_detector → behavior_planner → motion_controller` means `motion_controller` has **one** input contract (`/planning/trajectory` + `/odometry/filtered`), whether you run PID, Stanley, Pure Pursuit, or LTV-MPC.

### 2. Why `optimus_*` + `/planning/trajectory` + `/perception/obstacles` Wins on Naming
* **`optimus_interfaces`** (over `amr_interfaces`): Matches the rest of your workspace (`optimus_description`, `optimus_control`, etc.) and avoids generic name collisions.
* **`/perception/obstacles`** (`ObstacleArray`, over `/perception/obstacle_state`): Plural matches the array message type cleanly.
* **`/planning/trajectory`** (`LocalTrajectory`, over `/planning/reference`): Self-documenting—tells teammates it carries a full `TrajectoryPoint[]` horizon in `odom`, not just a single setpoint.

### 3. Recommended Canonical Topic & Routing Contract

```text
Sensors ──(/imu/data, /wheel/odom)──────────────────▶ ekf_node ──(/odometry/filtered + TF)──┐
   │                                                                                        ▼
   ├──(/camera/image_raw, /camera_info)──▶ lane_detector ─────(/perception/lane_state)──▶ behavior_planner
   └──(/scan or /camera/depth/image_raw)─▶ obstacle_detector ─(/perception/obstacles)───▶       │
                                                                                                │
                                                                                      (/planning/trajectory)
                                                                                                ▼
Hardware / Sim ◀──(/cmd_vel)── twist_mux ◀──(/cmd_vel_nav)──────────────────────────── motion_controller
                                  ▲
                                  └──(/cmd_vel_teleop, /safety/estop_active)
```

| Topic | Message Type | Producer → Consumer | QoS |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Sim/Cam → `lane_detector` | `SensorDataQoS` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Sim/Cam → Perception | `SensorDataQoS` |
| `/scan` *(or depth)* | `sensor_msgs/LaserScan` | Sim/LiDAR → `obstacle_detector` | `SensorDataQoS` |
| `/imu/data` | `sensor_msgs/Imu` | Sim/IMU → `ekf_node` | `SensorDataQoS` |
| `/wheel/odom` | `nav_msgs/Odometry` | Sim/MCU → `ekf_node` | `Reliable` (10) |
| `/odometry/filtered` | `nav_msgs/Odometry` | `ekf_node` → Planner, Controller | `Reliable` (10) |
| `/perception/lane_state` | `optimus_interfaces/LaneState` | `lane_detector` → `behavior_planner` | `Reliable` (5) |
| `/perception/obstacles` | `optimus_interfaces/ObstacleArray` | `obstacle_detector` → `behavior_planner` | `Reliable` (5) |
| `/planning/trajectory` | `optimus_interfaces/LocalTrajectory` | `behavior_planner` → `motion_controller` | `Reliable` (5) |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `motion_controller` → `twist_mux` | `Reliable` (10) |
| `/cmd_vel` | `geometry_msgs/Twist` | `twist_mux` → Sim/MCU *(sole publisher)* | `Reliable` (10) |

*(Plus standard RViz/eval topics: `/perception/debug_image`, `/perception/obstacle_markers`, `/planning/path_viz`, and `/ground_truth/odom`.)*
