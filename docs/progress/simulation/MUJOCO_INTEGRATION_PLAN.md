# MuJoCo Simulation Backend Integration Plan (Optimus AMR)

> **Status:** Implemented & Verified (`branch: feat/simulation-mujoco`)  
> **Target Stack:** ROS 2 Humble (Ubuntu 22.04, Python 3.10)  
> **Design Goal:** Add MuJoCo as an opt-in, zero-regression simulation backend (`sim_backend:=mujoco`) alongside the default Gazebo Fortress backend (`sim_backend:=gazebo`) without disturbing the 9-package workspace structure or frozen `optimus_interfaces` (`v0.2.0`) contracts.

---

## 1. Goal & Architectural Guardrails

Integrate **MuJoCo** cleanly so that every existing Gazebo launch command, `dev_mode` bench, L3 verifier script, `optimus_eval` HUD/evaluator, and autonomy node (`optimus_estimation`, `optimus_perception`, `optimus_planning`, `optimus_control`) works seamlessly with either backend:

- **Default unchanged:** `sim_backend:=gazebo` remains the default everywhere.
- **No 10th package:** Reuse the existing 9-package structure (`optimus_description` owns robot models; `optimus_simulation` owns worlds, simulator backend, and `sim.launch.py`; `optimus_bringup` forwards launch args and routes resets).
- **Strict ROS 2 vs. core-logic decoupling:** Implement pure-Python `mujoco_sim_core.py` (zero ROS 2 imports, unit-testable in L1 `pytest`) wrapped by a thin `rclpy` node `mujoco_sim_node.py`.
- **Frozen `optimus_interfaces` (`v0.2.0`):** Zero new custom `.msg`/`.srv` types; pose resets use `std_srvs/srv/Trigger` on `/sim/reset_pose`.
- **TF ownership preserved:** `mujoco_sim_node` never publishes `/tf`. `robot_state_publisher` owns static/joint TFs and `optimus_estimation` owns `odom -> base_footprint`.

```mermaid
flowchart LR
    subgraph Shared["Unchanged ROS 2 Stack"]
        RSP["robot_state_publisher<br/>(optimus.urdf.xacro)"]
        TMUX["twist_mux<br/>(/cmd_vel)"]
        EST["optimus_estimation<br/>(EKF -> /tf odom->base_footprint)"]
        PERC["optimus_perception<br/>(lane + obstacle + world_model)"]
        PLAN["optimus_planning<br/>(MissionFSM + trajectory)"]
        CTRL["optimus_control<br/>(motion_controller_node)"]
        EVAL["optimus_eval<br/>(sim_evaluator + sim_hud)"]
        SUP["supervisor_node<br/>(/optimus/reset_run)"]
    end

    subgraph Backend["sim.launch.py (sim_backend:=gazebo | mujoco)"]
        GZ["Gazebo Fortress<br/>+ ros_gz_bridge + ros_gz_image"]
        MJ["mujoco_sim_node<br/>(wraps mujoco_sim_core.py)<br/>+ mjcf/optimus.xml<br/>+ worlds/mujoco/task{1,2}_world.xml"]
    end

    TMUX -->|"/cmd_vel"| Backend
    Backend -->|"/clock, /wheel/odom, /imu/data,<br/>/ground_truth/odom, /joint_states,<br/>/camera/image_raw, /camera/depth/image_raw,<br/>/camera/camera_info"| Shared
    SUP -->|"/sim/reset_pose (MuJoCo)<br/>or ign service (Gazebo)"| Backend
```

---

## 2. Interface Parity Contract (Gazebo vs. MuJoCo)

| Topic / Service | Type | Rate | QoS | Frame ID / Encoding |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `100–200 Hz` | `BestEffort` (`depth=1`) | Sim time `mjData.time` |
| `/cmd_vel` *(sub)* | `geometry_msgs/msg/Twist` | on msg | `Reliable` (`depth=10`) | `linear.x`, `angular.z` |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | `50 Hz` | `Reliable` (`depth=10`) | `odom` → `base_footprint` *(zero covs; `sensor_covariance_node` fills them)* |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | `50 Hz` | `Reliable` (`depth=10`) | `odom` → `base_footprint` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `50 Hz` | `Reliable` (`depth=10`) | `left_wheel_joint`, `right_wheel_joint` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `100 Hz` | `SensorDataQoS` | `imu_link`, Gaussian noise (`gyro: 0.002`, `accel: 0.020`) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `30 Hz` | `SensorDataQoS` | `camera_optical_frame`, `rgb8` (`640×480`) |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | `30 Hz` | `SensorDataQoS` | `camera_optical_frame`, `32FC1` (meters, `clip 0.10–10.0 m`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `30 Hz` | `SensorDataQoS` | `camera_optical_frame`, `hfov=1.2217 rad` (`fx=fy≈457.15`) |
| `/sim/reset_pose` *(srv)* | `std_srvs/srv/Trigger` | on call | — | Resets `qpos`/`qvel`/odom to `(spawn_x, spawn_y, spawn_yaw)` |

---

## 3. Proposed Changes by Phase

### Phase 1: Dependency Installation & Host Setup

1. **[NEW] `scripts/setup_mujoco_env.sh`**
   - Installs headless/windowed OpenGL libraries via `apt`: `libegl1`, `libgl1`, `libosmesa6`, `libglfw3`.
   - Installs `mujoco>=3.2,<4.0` into user-site Python 3.10 (`python3 -m pip install --user --upgrade "mujoco>=3.2,<4.0"`) so ROS 2 Humble `ros2 launch` picks it up natively with zero venv wrapper hacks.
   - Runs a smoke verification checking `import mujoco`, `MjSpec`, and headless `mujoco.Renderer` (`MUJOCO_GL=egl`, falling back to `osmesa`).
2. **[MODIFY] `scripts/setup_humble_env.sh`**
   - Add an optional `--mujoco` flag that invokes `./scripts/setup_mujoco_env.sh` after ROS 2 `apt`/`rosdep` setup. Default invocation remains unchanged.

### Phase 2: Robot MJCF Model (`optimus_description`)

1. **[NEW] `src/optimus_description/mjcf/optimus.xml`**
   - Pure, reusable MJCF robot asset (no floor/lights, no `<freejoint/>` on the root body) mirroring `urdf/optimus.urdf.xacro` and `config/robot_params.yaml`:
     - REP-103 orientation (`+Z` up, `+X` forward, `+Y` left), `<compiler angle="radian"/>`.
     - Strict visual/collision separation: `class="visual"` (`group="2" contype="0" conaffinity="0" density="0" mass="0"`) vs. `class="collision"` (`group="3" contype="1" conaffinity="1"`) with explicit `<inertial>` matching the URDF masses (`2.2 kg` chassis, `0.25 kg` wheels, `0.10 kg` caster, `0.02 kg` IMU, `0.08 kg` camera).
     - Drive wheels (`left_wheel_joint`, `right_wheel_joint`, hinge axis `0 1 0`, `y = ±0.1075`, `z = 0.035`, `damping="0.02"`, `frictionloss="0.01"`, `armature="0.002"`, high-grip `friction="1.0 0.005 0.0001"`).
     - Front passive caster sphere (`radius="0.015"` at `pos="0.180 0 0.015"`, low friction `friction="0.01 0.001 0.0001" condim="1"`).
     - Velocity actuators on `left_wheel_joint` and `right_wheel_joint`.
     - Sensors: `<site name="imu_site" pos="0 0 0.085"/>` (`gyro`, `accelerometer`, `framequat`) and `<camera name="rgbd_camera" pos="0.130 0 0.180" fovy="55.41" xyaxes="0 -1 0 0.258819 0 0.965926"/>` (matches `+X` forward with `15°` downward pitch and `hfov = 1.2217 rad` at `640×480`).
2. **[MODIFY] `src/optimus_description/CMakeLists.txt`**
   - Install `mjcf` alongside `config`, `launch`, and `urdf` into `share/${PROJECT_NAME}`.

### Phase 3: MuJoCo Worlds & Simulation Engine (`optimus_simulation`)

1. **[NEW] `src/optimus_simulation/worlds/mujoco/task1_world.xml`**
2. **[NEW] `src/optimus_simulation/worlds/mujoco/task2_world.xml`**
   - Exact MJCF equivalents of `worlds/task1_world.sdf` and `worlds/task2_world.sdf`:
     - `<option timestep="0.001" integrator="discrete" gravity="0 0 -9.81"/>`
     - `<visual><global offwidth="640" offheight="480"/><map znear="0.10" zfar="10.0"/></visual>`
     - Indoor lighting & floor plane (`30 × 20 m`, `rgba="0.86 0.86 0.84 1"`).
     - Non-colliding (`contype="0" conaffinity="0"`) black lane tape boxes (`y = ±0.20` for Task 1; `y = -0.20, +0.20, +0.60` for Task 2) and green finish cylinder markers at `x = 10.0 m`.
     - Task 2 static colliding obstacles (`obstacle_1_box` at `(4.0, 0.0, 0.125)`, size `0.24 × 0.22 × 0.25 m`; `obstacle_2_bag` at `(8.0, 0.40, 0.14)`, size `0.26 × 0.22 × 0.28 m`).
3. **[NEW] `src/optimus_simulation/scripts/mujoco_sim_core.py`**
   - Pure-Python simulation engine (zero ROS 2 imports):
     - Composes world + `optimus.xml` via `mujoco.MjSpec` with `<freejoint/>` at `(spawn_x, spawn_y, 0.0, spawn_yaw)`.
     - Diff-drive velocity control (`(v, ω) -> (ω_L, ω_R)`), `mj_step`, and RK2 wheel odometry integration.
     - Ground-truth pose/twist, joint states, noisy IMU (`gyro_std=0.002`, `accel_std=0.020`), and offscreen RGB + metric depth rendering (`mujoco.Renderer`, `640×480`, `32FC1` meters with clip `0.10–10.0 m`).
     - Clean in-memory `reset_pose()` via `mj_forward`.
4. **[NEW] `src/optimus_simulation/scripts/mujoco_sim_node.py`**
   - Thin `rclpy` node wrapping `MujocoSimCore`:
     - Single GL-owning simulation thread (avoids EGL/GLX cross-thread issues), paced to `real_time_factor` (`1.0`).
     - Optional `mujoco.viewer.launch_passive` when `headless:=false`; automatic `MUJOCO_GL=egl` (with `osmesa` fallback) when `headless:=true`.
     - Publishes all topics in Section 2, subscribes to `/cmd_vel` (with `0.5 s` timeout), and serves `/sim/reset_pose`.
5. **[MODIFY] `src/optimus_simulation/launch/sim.launch.py`**
   - Add `sim_backend` launch argument (`default_value='gazebo'`, valid: `gazebo | mujoco`).
   - Conditionally launch either Gazebo + `ros_gz_bridge` + `ros_gz_image` OR `mujoco_sim_node`, while keeping `robot_description_launch`, `twist_mux_node`, `evaluator_node`, and `hud_node` shared.
6. **[MODIFY] `src/optimus_simulation/CMakeLists.txt` & `package.xml`**
   - Install `mujoco_sim_node.py` (`RENAME mujoco_sim_node`) and `mujoco_sim_core.py`; add `sensor_msgs` and `rosgraph_msgs` to `package.xml` `<exec_depend>`.
7. **[NEW] `src/optimus_simulation/test/test_mujoco_sim_core.py`**
   - L1 `pytest` unit tests (no ROS 2 runtime) verifying MJCF compilation, static stability, diff-drive motion, IMU gravity/yaw-rate, RGB/depth rendering, and `reset_pose()`.

### Phase 4: Seamless Bringup, Reset & Operator Scripts

1. **[MODIFY] `src/optimus_bringup/launch/sim_bringup.launch.py`**
   - Declare and validate `sim_backend` (`gazebo | mujoco`, default `gazebo`) and forward it to `sim.launch.py` and `supervisor_node`.
2. **[MODIFY] `src/optimus_bringup/optimus_bringup/supervisor_node.py` & `test/test_supervisor_logic.py`**
   - Add `sim_backend` param and `/sim/reset_pose` client; route `_reset_run_cb` to `/sim/reset_pose` when using MuJoCo instead of shelling out to `ign service`. Add unit test coverage.
3. **[MODIFY] `src/optimus_eval/optimus_eval/sim_hud_node.py` & `scripts/run.sh`**
   - In standalone reset fallback paths (when `supervisor_node` is not running), prefer `/sim/reset_pose` if available before falling back to `ign`/`gz` CLI.

### Phase 5: Documentation Updates

- **`README.md`:** Document optional MuJoCo setup (`./scripts/setup_mujoco_env.sh`) and `sim_backend:=mujoco` in Quick Start / Repository at a Glance.
- **`src/optimus_description/README.md`:** Document `mjcf/optimus.xml`.
- **`src/optimus_simulation/README.md`:** Document `sim_backend:=mujoco`, `worlds/mujoco/`, `mujoco_sim_node`, `/sim/reset_pose`, and headless `MUJOCO_GL`.
- **`src/optimus_bringup/README.md`:** Add `sim_backend` to launch arguments.
- **`scripts/README.md`:** Document `setup_mujoco_env.sh` and `--mujoco` flag in `setup_humble_env.sh`.
- **`docs/progress/README.md`:** Link to this plan (`docs/progress/simulation/MUJOCO_INTEGRATION_PLAN.md`).

---

## 4. Verification Plan

1. **Dependency smoke check:** `./scripts/setup_mujoco_env.sh` exits 0 and validates headless `mujoco.Renderer`.
2. **L1/L2 build & unit tests:**
   ```bash
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   colcon test --ctest-args -E xmllint && colcon test-result --verbose
   ```
3. **Planning L3 (headless MuJoCo):**
   ```bash
   ./scripts/run_l3_planning.sh --task 2 --verify --headless sim_backend:=mujoco
   ```
   Expect: `L3 VERDICT: PASS`.
4. **Estimation L3 (headless MuJoCo):**
   ```bash
   ./scripts/run_l3_estimation.sh --task 2 --headless sim_backend:=mujoco
   ```
   Expect: `L3 ESTIMATION VERDICT: PASS`.
5. **Perception parity (`dev_mode:=perception_sim task:=2 sim_backend:=mujoco`):** Verify `/perception/lane_state` tape offsets and `/perception/obstacles` Obstacle 1 detection at `~3.8–4.0 m`.
6. **Full-stack headed check (`ros2 launch optimus_bringup sim_bringup.launch.py task:=2 sim_backend:=mujoco`):** Verify MuJoCo viewer, PyQt5 HUD, and `[r]` reset in `./scripts/run.sh`.
7. **Gazebo default regression:** `./scripts/run_l3_planning.sh --task 2 --verify --headless` still passes with `sim_backend:=gazebo`.

---

## 5. Verification Results (Observed on `feat/simulation-mujoco`)

- **Host Dependency Setup (`./scripts/setup_mujoco_env.sh`):** Installed `mujoco-3.17.0` into user-site Python 3.10 and verified `MjSpec` + `mujoco.Renderer` with `MUJOCO_GL=egl`.
- **Workspace Build (`colcon build --symlink-install`):** All 9 packages built cleanly.
- **L1 & Linter Checks:**
  - `test_mujoco_sim_core` (`pytest`): 5/5 passed (Task 1 & Task 2 compilation/stability, diff-drive forward & turn, RGB-D rendering & Obstacle 1 depth, `reset_pose()` + monotonic clock).
  - `test_supervisor_logic.py` (`pytest`): 9/9 passed (including `select_sim_reset_backend`).
  - `optimus_description` (`ctest` excluding `xmllint`): 4/4 passed (`copyright`, `flake8`, `lint_cmake`, `pep257`).
  - `optimus_simulation`: `copyright` and `flake8` passed (note: 3 pre-existing `D213` `ament_pep257` warnings remain in untouched scripts `gt_odom_shim_node.py`, `l3_trace_node.py`, `mock_controller_node.py`).
- **L3 Planning Headless MuJoCo (`./scripts/run_l3_planning.sh --task 2 --verify --headless sim_backend:=mujoco`):** `L3 VERDICT: PASS` (`elapsed=21.7s`, `outer_tape_touches=0`, `collisions=0`, `min_tape_clr=0.039m`, `min_obs_clr=0.188m`).
- **L3 Estimation Headless MuJoCo (`./scripts/run_l3_estimation.sh --task 2 --verify --headless sim_backend:=mujoco`):** `L3 ESTIMATION VERDICT: PASS` (`samples=1106`, `rmse_xy=0.0118m`, `max_xy=0.0287m`, `rmse_yaw=0.0018rad`, `tf_ok=True`, `cov_ok=True`, `set_pose_ok=True`).
- **Perception Parity & Reset (`dev_mode:=perception_sim task:=2 sim_backend:=mujoco headless:=true`):**
  - `/perception/lane_state`: `left_detected=true`, `right_detected=true`, `tape_offsets_y=[-0.2013, 0.2025]`, `confidence=1.0`.
  - `/perception/obstacles`: `x_front=3.8808m`, `y_center=0.0040m`, `width=0.2153m`, `height=0.2527m`, `confidence=1.0`.
  - `/optimus/reset_run`: `success=True` (`mujoco_reset:ok, ekf_set_pose:ok, world_model_reset:ok, eval_reset:ok`).
- **Gazebo Default Regression (`./scripts/run_l3_planning.sh --task 2 --verify --headless`):** `L3 VERDICT: PASS` (`elapsed=21.3s`, `outer_tape_touches=0`, `collisions=0`).
- **Pending Manual Check:** Interactive headed viewer (`sim_bringup.launch.py task:=2 sim_backend:=mujoco`) with PyQt5 HUD and `./scripts/run.sh`.
