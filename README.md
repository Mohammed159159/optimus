# Optimus — MATLAB / Simulink / Simscape Autonomous Navigation Stack

Clean MATLAB/Simulink/Simscape Multibody port of the **[Optimus ROS 2 Humble & Gazebo Fortress](https://github.com/Mohammed159159/optimus.git)** autonomous mobile robot stack (**Task 1:** 10 m single-lane keeping; **Task 2:** 10 m two-lane obstacle avoidance), designed so you can **swap the robot URDF in one line** without editing any Simulink or Simscape block.

---

## Architecture (6-Stage Unidirectional Pipeline + 3D Simscape)

`models/optimus_sim.slx` and `models/optimus_simscape_v2.slx` are wired cleanly left-to-right with color-coded subsystems and orthogonal signal routing:

```text
[1_Plant_Sensors] --> [2_Estimation] --> [3_Perception_WM] --> [4_Planning_FSM] --> [5_Control] --> [6_TwistMux_Safety]
       ^                    |                                                                               |
       |                    +------------------> [7_Evaluator] <--------------------------------------------+
       +------------------------------------- cmd_vel_fb (Unit Delay) --------------------------------------+
       |
       +------------------> [8_Simscape_3D_Scene] (World + Track + Obstacles + Imported URDF w/ Spinning Wheels)
```

| Stage | MATLAB Core (`+optimus/`) | Simulink / Simscape Block | Role |
|---|---|---|---|
| **Robot Model** | `+urdf/loadRobotFromURDF.m` | Loaded into `sim_p` + `smimport` | Parses any `.urdf` (wheel radius, separation, width, chassis, caster, camera, IMU, mass) |
| **1. Plant & Sensors** | — | `1_Plant_Sensors` | Diff-drive kinematics with 50 ms DC motor/inertia lag + noisy wheel odom & IMU gyro |
| **2. Estimation** | `+estimation/` | `2_Estimation` | Covariance conditioner + 2D EKF (`vx`, `vy=0`, `omega`) or `wheel_only` |
| **3. Perception & WM** | `+perception/` | `3_Perception_WM` | FOV-aware obstacle/tape detection, local world model, + synthetic RGB-D pinhole camera |
| **4. Planning & FSM** | `+planning/` | `4_Planning_FSM` | 9-state deterministic `MissionFSM` + `quintic_spline` / `cubic_spline` / `step_offset` |
| **5. Control** | `+control/` | `5_Control` | `pure_pursuit` or curvature-FF `pid` tracker + `VelocitySmoother` |
| **6. Twist Mux** | `+safety/` | `6_TwistMux_Safety` | Sole `/cmd_vel` arbiter (`estop` 255 > `teleop` 100 > `nav` 10) |
| **7. Evaluator** | `+eval/` | `7_Evaluator` | Ground-truth URDF footprint clearance, tape touches, collisions & `PASS`/`FAIL` |
| **8. 3D Simscape** | — | `8_Simscape_3D_Scene` | Mechanics Explorer 3D world, track tapes, obstacles, & URDF robot with spinning drive wheels |

---

## Folder Structure

```text
auto_bonus/
├── startup.m                         # Run once per MATLAB session
├── .gitignore                        # Ignores optimus_ref/, slprj/, *.slxc, *.asv
├── config/
│   ├── default_config.m              # Central config (URDF path, gains, speeds, task)
│   └── robot_profiles/
│       ├── optimus.urdf              # Baseline standalone URDF
│       └── full_car_urdf/            # Active SolidWorks URDF + full-resolution STL meshes
│           ├── urdf/full_car_urdf.urdf
│           └── meshes/*.STL          # base_link, camera, left/right_wheel, left/right_ball_wheel
├── +optimus/                         # Pure-MATLAB core (zero Simulink deps)
│   ├── +urdf/                        # Generic URDF parser
│   ├── +world/                       # Task 1 & Task 2 track/obstacle definitions
│   ├── +estimation/                  # Covariance conditioner, EKF, wheel-only
│   ├── +perception/                  # FOV world model + cameraRenderAndDetect.m (RGB-D + pixel detection)
│   ├── +planning/                    # MissionState, TrajectoryMode, FSM, spline gen
│   ├── +control/                     # Tracking error, Pure Pursuit, PID, smoother
│   ├── +safety/                      # twist_mux priority arbiter
│   └── +eval/                        # Footprint clearance & scorecard
├── models/
│   ├── optimus_sim.slx               # Cleanly wired Simulink-only model
│   ├── optimus_simscape.slx          # Baseline 3D Simscape Multibody model
│   ├── optimus_simscape_v2.slx       # Upgraded 3D Simscape model (spinning wheels + 50 ms motor lag)
│   └── full_car_simscape.slx         # Active 3D Simscape model with full-res full_car_urdf STL meshes
└── scripts/
    ├── optimus_live_gui.m            # Interactive live dashboard (1-click 3D + live RGB-D + drawn path)
    ├── build_optimus_model.m         # Programmatically builds models/optimus_sim.slx
    ├── build_optimus_simscape.m      # Builds 3D Simscape model via smimport + spinning wheels
    ├── run_optimus_sim.m             # Simulink-only runner (Task 1/2, URDF swap, plots, scorecard)
    ├── run_optimus_simscape.m        # 3D Simscape runner (Task 1/2, URDF swap, camera snapshots)
    ├── visualize_run.m               # Top-down trajectory, velocity, & FSM plots
    ├── show_camera_snapshots.m       # 4-frame onboard RGB-D camera & pixel detection figure
    └── run_tests.m                   # Fast L1 unit tests (7 tests, no Simulink required)
```

---

## Quick Start Commands (MATLAB R2025b)

Open MATLAB in this folder (`c:\Users\Mostafa\Desktop\auto_bonus`) and run:

### 1. Initialize Path
```matlab
startup
```

### 2. Launch the Interactive Live Dashboard (Recommended!)
```matlab
optimus_live_gui
```
- **Pickers:** `Task`, `Controller` (`Pure Pursuit` / `PID + Curvature FF`), `Planner` (`Quintic` / `Cubic` / `Step`), `Profile` (`safe` / `fast` / `turbo`), `Estimator` (`EKF` / `Wheel Only`), and **`Load URDF...`**.
- **`Launch 3D + Live GUI`:** One click starts the active 3D Simscape model (`full_car_simscape.slx` with full-resolution STL meshes, paced at `1x` real time) while updating the GUI live at `12 Hz`:
  - Top-right **2D Track** with gold live planned path, blue executed trail, red dashed EKF estimate, rotating URDF footprint, and cyan FOV cone.
  - Bottom-left **Live RGB Camera** with cyan lane-tape pixel mask, green obstacle bounding box, and red centroid crosshair.
  - Bottom-right **Live Depth Camera** heatmap (`turbo`).
- **`Stop`:** Stops the timer and pauses/stops the simulation.
- **`Reset & Close All Tabs`:** Stops the simulation, closes all Simulink/Simscape/Mechanics Explorer models and extra figure windows, and resets the dashboard to `READY (t=0.0 s)`.

### 3. Run Fast L1 Unit Tests (7/7)
```matlab
run_tests
```

### 4. Run 3D Simscape from the Command Window
```matlab
% Upgraded model with spinning drive wheels & 50 ms motor lag:
open_system('optimus_simscape_v2');
sim('optimus_simscape_v2');

% Rebuild default model & run with top-down plot + 4-frame onboard RGB-D snapshots:
res = run_optimus_simscape('task', 2, 'controller', 'pure_pursuit', 'planner', 'quintic_spline', 'show_camera', true);

% Swap your own URDF into 3D Simscape (re-imports automatically via smimport):
res = run_optimus_simscape('urdf', 'C:/path/to/your_robot.urdf', 'task', 2, 'rebuild', true);

% Build & inspect the Simscape diagram only:
build_optimus_simscape('task', 2, 'open', true);
```

### 5. Run Fast Simulink-Only Simulations
```matlab
% Build & open the clean Simulink diagram:
build_optimus_model(true)

% Task 2 (two-lane obstacle avoidance):
res = run_optimus_sim('task', 2, 'profile', 'fast', 'controller', 'pure_pursuit', 'planner', 'quintic_spline');

% Task 1 (single-lane keeping):
res = run_optimus_sim('task', 1, 'profile', 'fast', 'controller', 'pid');

% Swap your own URDF (no block edits needed):
res = run_optimus_sim('urdf', 'C:/path/to/your_robot.urdf', 'task', 2, 'plot', true);
```

### 6. Compare Algorithms & Speed Profiles
```matlab
% Controller: 'pure_pursuit' | 'pid'
run_optimus_sim('task', 2, 'controller', 'pid');

% Planner: 'quintic_spline' | 'cubic_spline' | 'step_offset'
run_optimus_sim('task', 2, 'planner', 'cubic_spline');

% Estimator: 'ekf_rl' | 'wheel_only'  (or odom_source: 'ground_truth')
run_optimus_sim('task', 2, 'estimator', 'wheel_only');

% Speed profile: 'safe' | 'fast' | 'turbo'
run_optimus_sim('task', 2, 'profile', 'turbo');
```

---

## Verified Baselines (MATLAB R2025b)

- **`run_tests()`:** `7 passed, 0 failed` (URDF parser, covariance conditioner, EKF propagation, quintic spline, velocity smoother, `twist_mux` priority, synthetic RGB-D camera & pixel detector `obs @ 1.70 m`).
- **Task 2 (`ekf_rl` + `quintic_spline` + `pure_pursuit`, `fast`):** **PASS** — `10.30 s`, `0` outer tape touches, `0` obstacle collisions, `0.050 m` min tape clearance, `0.172 m` min obstacle clearance, `0.0134 m` EKF RMSE.
- **Task 1 (`ekf_rl` + `quintic_spline` + `pid`, `fast`):** **PASS** — `10.18 s`, `0` outer tape touches, `0` obstacle collisions, `0.069 m` min tape clearance, `0.0144 m` EKF RMSE.
- **Upgraded 3D Simscape (`optimus_simscape_v2.slx`):** Spinning wheels wired (`left_wheel_joint`, `right_wheel_joint`), Task 2 reaches `x = 10.74 m`, `y = 0.001 m`.

---

## What the URDF Parser Expects

`+optimus/+urdf/loadRobotFromURDF.m` automatically reads any differential-drive URDF with:
- `<link name="base_link">` (or `chassis` / `body`) with `<visual><geometry><box size="L W H"/></geometry></visual>`
- Left & right wheel joints containing `left`/`wheel` and `right`/`wheel` (with `<cylinder radius="..." length="..."/>` on their child links)
- Optional caster joint containing `caster` (sphere radius)
- Optional IMU joint containing `imu` and camera joint containing `camera`
- `<inertial><mass value="..."/></inertial>` on links

All parsed dimensions feed directly into the plant, controller envelopes, `7_Evaluator` footprint collision checker, and onboard RGB-D camera mount.
