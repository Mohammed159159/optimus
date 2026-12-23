# `optimus_description`

Parameterized URDF/Xacro robot description, MuJoCo MJCF model, shared geometry baseline, and Gazebo Harmonic (`gz-sim-*`) sensor/drive plugins for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/system.md`](../../docs/system.md) and [`docs/design/v2/simulation_and_workspace.md`](../../docs/design/v2/simulation_and_workspace.md#2-configurable-robot-geometry-baseline-optimus_description).

---

## 1. Package Layout

| File | Purpose |
|---|---|
| [`urdf/optimus.urdf.xacro`](urdf/optimus.urdf.xacro) | Parameterized differential-drive robot URDF (chassis, wheels, casters, IMU, RGB-D camera, optical frame) |
| [`urdf/inertial_macros.xacro`](urdf/inertial_macros.xacro) | Standard positive-inertia Xacro macros (`inertial_box`, `inertial_cylinder`, `inertial_sphere`) in REP-103 units |
| [`urdf/optimus_gazebo.xacro`](urdf/optimus_gazebo.xacro) | Surface friction tags and Gazebo Harmonic plugins (`DiffDrive`, `OdometryPublisher`, `JointStatePublisher`, `rgbd_camera`, `imu`) |
| [`mjcf/optimus.xml`](mjcf/optimus.xml) | Standalone MuJoCo MJCF robot asset mirroring `optimus.urdf.xacro` for `sim_backend:=mujoco` |
| [`meshes/`](meshes) | SolidWorks export of the real robot (visuals only; collisions are simple shapes) |
| [`config/robot_params.yaml`](config/robot_params.yaml) | Baseline geometry & `safety_margin` shared across description and downstream control/planning |
| [`launch/description.launch.py`](launch/description.launch.py) | Expands `optimus.urdf.xacro` via `xacro` and launches `robot_state_publisher` |
| [`CMakeLists.txt`](CMakeLists.txt) / [`package.xml`](package.xml) | `ament_cmake` package installing `config/`, `urdf/`, `mjcf/`, `meshes/`, and `launch/` |

---

## 2. Coordinate Frames & Kinematics (REP-103 / REP-105)

`base_footprint` is the ground-plane root (`z = 0`), and `base_link` sits directly above it at the **rear drive axle midpoint** (`z = wheel_radius`), giving zero lateral Instantaneous Center of Rotation (ICR) offset:

```
base_footprint  (ground projection, REP-105 body root)
 └──[fixed: z = wheel_radius]──► base_link  (rear drive axle midpoint; chassis box centered at x = 0.109)
      ├──[continuous, axis +y: y = +wheel_separation/2]──► left_wheel_link
      ├──[continuous, axis +y: y = -wheel_separation/2]──► right_wheel_link
      ├──[fixed: (0.2088, +0.083, caster_radius - wheel_radius)]──► left_caster_link
      ├──[fixed: (0.2088, -0.083, caster_radius - wheel_radius)]──► right_caster_link
      ├──[fixed: (imu_x, imu_y, imu_z)]──► imu_link
      └──[fixed: (camera_x, camera_y, camera_z - wheel_radius), pitch = camera_pitch_deg]──► camera_link
           └──[fixed: rpy = (-pi/2, 0, -pi/2)]──► camera_optical_frame  (+z forward, +x right, +y down)
```

> **Optical Frame Guardrail:** `camera_optical_frame` is a fixed child of `camera_link` rotated by `rpy="${-pi / 2.0} 0.0 ${-pi / 2.0}"` (REP-103 optical convention), and the Gazebo `rgbd_camera` sensor explicitly sets `<gz_frame_id>camera_optical_frame</gz_frame_id>` so depth/RGB images align with `tf2`.

---

## 3. Parameterized Geometry (`config/robot_params.yaml`)

The values come from the SolidWorks export in [`meshes/`](meshes). They are Xacro arguments of [`urdf/optimus.urdf.xacro`](urdf/optimus.urdf.xacro) and [`launch/description.launch.py`](launch/description.launch.py), except where marked.

| Parameter | Value | Description |
|---|---|---|
| `robot_width` | `0.306 m` | Outer wheel-to-wheel width (`wheel_separation + wheel_width`); YAML only |
| `wheel_separation` | `0.273 m` | Track: distance between the wheel centres |
| `wheel_width` | `0.033 m` | Tire width |
| `wheel_radius` | `0.0418 m` | Unloaded tire radius; check with a rolling test |
| `chassis_length` / `chassis_width` / `chassis_height` | `0.371 / 0.228 / 0.183 m` | Collision box, rear connector to camera front (`0.774 kg`) |
| `chassis_center_x` | `0.109 m` | Box centre ahead of the axle (Xacro property) |
| `caster_radius` | `0.0105 m` | Two front ball casters |
| `caster_x` / `caster_y` | `0.2088 / ±0.083 m` | Caster positions; `caster_x` is the wheelbase (Xacro properties) |
| `camera_x` / `camera_y` / `camera_z` | `0.292 / 0.0325 / 0.153 m` | **Colour lens** of the D435i, from the axle, centre line and ground |
| `camera_pitch_deg` | `18.0 deg` | Camera downward pitch |
| `imu_x` / `imu_y` / `imu_z` | `0.0 / 0.0 / 0.050 m` | Not in the CAD; measure on the robot |
| `safety_margin` | `0.020 m` | Lateral margin subtracted in `optimus_control` (YAML only) |

**Changing a dimension:** no node reads `robot_params.yaml`, so also change the copies:

| Value | Also in |
|---|---|
| Wheels | `hw_bringup.launch.py`, `mjcf/optimus.xml`, `mujoco_sim_core.py`, `mujoco_sim_node.py`, `wheel_command_node.cpp`, `control_params.yaml`, `joint_state_odom_node.cpp`, `evaluator_params.yaml` |
| `robot_width` | `control_params.yaml` |
| Camera | `hw_bringup.launch.py`, `perception.launch.py`, `mjcf/optimus.xml` |
| Chassis, casters | `control_params.yaml` (lane guard footprint), `mjcf/optimus.xml`, `evaluator_params.yaml` |

**Differences from the raw export:** `base_link` is moved to the drive axle midpoint, both wheels turn about `+y` (the export gives the right wheel a zero axis), and the ball casters touch the ground (the export has them 3 mm below the wheels).

---

## 4. Gazebo Harmonic Plugins & Sensor Topics (`urdf/optimus_gazebo.xacro`)

[`urdf/optimus_gazebo.xacro`](urdf/optimus_gazebo.xacro) declares explicit, unscoped `<topic>` names so Gazebo Harmonic does not auto-generate `/model/<name>/...` paths:

| Component | Gazebo Plugin / Sensor | Topic(s) | Rate / Key Settings |
|---|---|---|---|
| **Surface Friction** | `<gazebo reference="..."><mu1><mu2>` | — | Drive wheels: `mu1=1.0, mu2=1.0`; `left/right_caster_link`: `mu1=0.01, mu2=0.01` |
| **Drivetrain** | `gz::sim::systems::DiffDrive` | Sub: `/cmd_vel`, Pub: `/wheel/odom` | `50 Hz`, `odom -> base_footprint`; `<tf_topic>/gazebo/unused_tf</tf_topic>` so `ekf_node` is sole TF owner |
| **Ground Truth** | `gz::sim::systems::OdometryPublisher` | Pub: `/ground_truth/odom` | `50 Hz`, `dimensions: 2`, `<tf_topic>/gazebo/unused_gt_tf</tf_topic>` (benchmarking/eval only) |
| **Wheel Joints** | `gz::sim::systems::JointStatePublisher` | Pub: `/joint_states` | `left_wheel_joint`, `right_wheel_joint` |
| **RGB-D Camera** | `rgbd_camera` (`camera_link`) | `/camera` (`/image`, `/depth_image`, `/camera_info`) | `30 Hz`, `640x480` `R8G8B8`, `horizontal_fov: 1.2217` rad, `clip: 0.10–10.0 m`, Gaussian noise `stddev: 0.005`, `gz_frame_id: camera_optical_frame` |
| **IMU** | `imu` (`imu_link`) | `/imu/data` | `100 Hz`, Gaussian noise (`angular_velocity stddev: 0.002`, `linear_acceleration stddev: 0.020`), `gz_frame_id: imu_link` |

> **TF Ownership Note:** Gazebo's `DiffDrive` and `OdometryPublisher` TF topics are routed to `/gazebo/unused_tf` and `/gazebo/unused_gt_tf` and are never bridged to ROS 2. `optimus_estimation` owns `odom -> base_footprint`.

---

## 5. MuJoCo MJCF Model (`mjcf/optimus.xml`)

[`mjcf/optimus.xml`](mjcf/optimus.xml) is a standalone, reusable robot asset (no floor, lights, or root `<freejoint/>`) attached into Task 1/2 worlds by `optimus_simulation` (`mujoco.MjSpec`) when `sim_backend:=mujoco`. It mirrors [`urdf/optimus.urdf.xacro`](urdf/optimus.urdf.xacro) and [`config/robot_params.yaml`](config/robot_params.yaml):

- **Conventions & inertial parity:** REP-103 orientation (`+X` forward, `+Y` left, `+Z` up; `<compiler angle="radian"/>`) with explicit `<inertial>` masses matching the URDF (`0.774 kg` chassis, `0.065 kg` per drive wheel, `0.010 kg` per caster, `0.02 kg` IMU, `0.040 kg` camera).
- **Visual / collision separation:** Non-colliding `class="visual"` geoms (`group="2"`, `contype="0"`, `conaffinity="0"`) are separated from `class="collision"` geoms (`group="3"`, `contype="1"`, `conaffinity="1"`).
- **Wheel & caster friction:** Drive hinges (`left_wheel_joint`, `right_wheel_joint`, axis `+Y` at `y = ±0.1365 m, z = 0.0418 m`) use high-grip tire friction (`1.0 0.005 0.0001`), while the front ball casters (`r = 0.0105 m` at `x = 0.2088 m, y = ±0.083 m`) use low-friction sliding (`0.01 0.001 0.0001`, `condim="1"`).
- **Actuators & sensors:** Velocity actuators on `left_wheel_joint` and `right_wheel_joint`; `imu_site` (`gyro`, `accelerometer`, `framequat` at `imu_link`); and `rgbd_camera` mounted on `camera_link` (`x = 0.292 m`, `y = 0.0325 m`, `z = 0.153 m` above ground, `18°` downward pitch, `fovy = 55.41°` matching `hfov = 1.2217 rad` at `640×480`).

*(Note: `robot_state_publisher` still expands `optimus.urdf.xacro` under both backends so `/robot_description` and static/joint TF frames remain identical.)*

---

## 6. Build, Launch & Verify

### Build & Lint

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_description --symlink-install
source install/setup.bash

colcon test --packages-select optimus_description
colcon test-result --test-result-base build/optimus_description --verbose
```

### Launch `robot_state_publisher`

```bash
# Default simulation baseline (use_sim_time:=true)
ros2 launch optimus_description description.launch.py

# Example geometry / hardware override
ros2 launch optimus_description description.launch.py use_sim_time:=false wheel_separation:=0.270
```

### Expand & Validate Xacro Directly

```bash
xacro src/optimus_description/urdf/optimus.urdf.xacro > /tmp/optimus.urdf
```
