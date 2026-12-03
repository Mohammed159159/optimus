To satisfy PDF §5.3 (*Environment representation*) without dragging in heavy SLAM or Nav2 costmaps, define a **Structured Local World Model** in the `odom` frame—the same paradigm real autonomous-driving stacks use for structured roads—with RViz2 visuals as a *read-only projection* of that model, not the model itself.

---

### 1. The 3-Part World Model

Instead of a 2D pixel occupancy grid, represent the 10 m track with three lightweight, deterministic structures in `odom`:

1. **Vision-Anchored Lane Corridor (Road Geometry)**
   - **Track reference frame:** `(y_ref_odom, psi_ref_odom)` continuously smoothed from `LaneState` + `/odometry/filtered` so start-line angle error or odom drift doesn't shift the map.
   - **Lane topology:** `num_lanes` (`1` for Task 1, `2` for Task 2), `lane_width` (`0.40 m`), `active_lane` (`RIGHT` / `LEFT`), and the outer/center tape rails in `odom`.
   - **Track progress:** longitudinal distance $s$ along `psi_ref_odom` toward the `10.0 m` finish line.

2. **Persistent Tracked Obstacle List (Object-Level Map)**
   - Transform raw per-frame `ObstacleArray` detections (`base_footprint` → `odom` via `tf2`) into a small tracked list using nearest-neighbor association + EMA smoothing + confirmation counters:
     - `id`, `x_front`, `x_rear` (or `length`), `y_center`, `width` (all in `odom` / track `(s, d)` coordinates)
     - `lane_id` (`RIGHT` / `LEFT` / `BOTH`)
     - `hits` / `confirmed` (e.g., confirmed after $\ge 3$ frames) and `last_seen_stamp`
   - **Why it matters:** It rejects single-frame sensor noise *and* remembers Obstacle 1's rear edge after it leaves the front sensor FOV so the planner doesn't cut back early and clip it.

3. **Drivable Corridor Profile (Free-Space Representation)**
   - Combine the lane rails + confirmed obstacles (inflated by `safety_margin`) into lateral drivable bounds $[y_{\min}(s_k),\, y_{\max}(s_k)]$ sampled along the lookahead horizon $s_k \in [s_{\text{now}},\, s_{\text{now}} + L]$.
   - This **directly populates** `TrajectoryPoint.left_bound` and `TrajectoryPoint.right_bound` for Pure Pursuit/Stanley safety checks and Corridor-Constrained LTV-MPC—including widening across the center tape during a lane switch while carving out the obstacle's keep-out box.

---

### 2. Where It Lives in Your ROS 2 Architecture

You have two clean options:

- **Option A (Recommended — Leanest):** Implement `LocalWorldModel` as a pure-Python core class inside `optimus_planning` (zero extra DDS hop, trivially unit-testable with `pytest`). `behavior_planner_node` updates it from `/odometry/filtered`, `/perception/lane_state`, and `/perception/obstacles`, queries it for lane occupancy + corridor bounds, and publishes RViz debug topics.
- **Option B (Explicit Node — Best for `rosbag2` Inspection & §8 Defense):** Run a dedicated `world_model_node` between Perception and Planning that publishes a frozen `optimus_interfaces/EnvironmentState` topic (`/environment/state`), making the environment representation an explicit node in `rqt_graph` and directly inspectable in `rosbag2` / PlotJuggler.

If you pick **Option B**, the contract is just one small message:

```text
# optimus_interfaces/msg/EnvironmentState.msg
std_msgs/Header header              # frame_id: "odom"

# Track frame anchored in odom
float64 track_y_offset              # right-lane centerline y in odom [m]
float64 track_heading               # track yaw in odom [rad]
float64 progress_s                  # robot longitudinal progress [m]

# Lane semantics
uint8 num_lanes                     # 1 (Task 1) or 2 (Task 2)
float64 lane_width                  # nominal 0.40 m
bool right_lane_blocked
bool left_lane_blocked

# Persistent tracked obstacles (in odom)
Obstacle[] tracked_obstacles
```

---

### 3. Standard Visualization Contract (RViz2 Projection)

Because RViz2 cannot render custom messages directly, publish standard visualization topics alongside the model (10–20 Hz, `RELIABLE`, `VOLATILE`):

| Topic | Type | What It Renders |
|---|---|---|
| `/environment/markers` | `visualization_msgs/MarkerArray` | Tape rails (`LINE_STRIP`), free vs. blocked lane strips (translucent green/red `CUBE`), confirmed obstacles (red `CUBE`) + inflated keep-out boxes (orange wireframe), obstacle ID/distance text, and the `10.0 m` finish line |
| `/planning/path_viz` | `nav_msgs/Path` | RViz-native projection of `LocalTrajectory.points[]` |
| `/perception/debug_image` | `sensor_msgs/Image` | Camera view with detected tape lines, bird's-eye IPM fit, and masked obstacle footprints |

### Why This Works for Both Speed and Grading
- **Zero wasted compute:** Updating 2 lanes + 2 tracked obstacles takes `< 0.5 ms` in Python—no grid raytracing overhead on a Raspberry Pi.
- **Directly feeds control & MPC:** The corridor profile `[y_min(s), y_max(s)]` cleanly bridges perception to `LocalTrajectory` bounds.
- **Easy §5.3 & §8 defense:** In your code review and 5–10 min project video (§9.3), examiners see an actual geometric + semantic world model in `odom` (not just raw sensor streams or decorative markers).


Chosen option: **B**
