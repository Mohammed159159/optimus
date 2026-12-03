---
dg-publish: true
---
That keeps Milestone 1 lean and avoids `ros2_control` overhead until hardware actually justifies it. With ROS 2 Humble, `ros_gz` (Gazebo Fortress), a Python/C++ split, native Gazebo `DiffDrive`, and a 24 cm robot width locked in, here is the frozen **System Architecture Specification** you can drop straight into Obsidian as your team's Day-1 contract.

## 1. Robot Geometry & Kinematic Baseline (`optimus_description`)

To avoid the 3-touch tape penalty inside a 40 cm lane, treat **24 cm as the outer wheel-to-wheel envelope**, not the chassis body width. That leaves **8 cm of clearance per side** from the tape.

|**Parameter**|**Value**|**Design Rationale**|
|---|---|---|
|**Total Width (Outer-to-Outer)**|`0.24 m`|Fits 40 cm lane with $\pm 0.08\text{ m}$ margin (well below the 30 cm max limit)|
|**Chassis Body ($L \times W \times H$)**|`0.28 m × 0.18 m × 0.08 m`|Leaves room for side-mounted drive wheels without exceeding 24 cm total width|
|**Wheel Separation ($b$) & Width**|`0.215 m` center-to-center, `0.025 m` tire width|Outer width $= 0.215 + 0.025 = 0.240\text{ m}$|
|**Wheel Radius ($r$)**|`0.035 m` (7 cm diameter)|Realistic small optimus ground clearance and angular velocity scaling|
|**Drive Layout & Frame Origin**|Rear-wheel drive + front low-friction caster (`mu=0.01`)|Place `base_footprint` / `base_link` at the **midpoint of the rear drive axle** so pure rotation ($\omega$) happens around $(0,0)$ with zero lateral ICR offset|
|**RGB-D Camera Mount**|`x = +0.13 m`, `z = 0.18 m`, pitch `= +15°` downward|With a standard ~$70^\circ$ HFOV / $50^\circ$ VFOV profile, the ground comes into view at ~`0.21 m` ahead, both 40 cm lanes (`0.80 m` wide) are visible by `0.60 m` ahead, and the upper ray still clears $+10^\circ$ above horizon to spot obstacles $2\text{–}4\text{ m}$ away|
|**IMU Mount**|`x = 0.0 m`, `y = 0.0 m`, `z = 0.05 m`|Centered over the drive axle to minimize tangential acceleration coupling during turns|

> [!warning] Static Frame Guardrail
> 
> Define `camera_optical_frame` as a fixed child of `camera_link` rotated by `rpy="-1.5708 0 -1.5708"` (REP-103 optical convention: $+z$ forward, $+x$ right, $+y$ down) and explicitly set the Gazebo sensor's `<ignition_frame_id>` to `camera_optical_frame`.
> 
>   

## 2. World Coordinate Convention (`optimus_simulation`)

Use one consistent REP-103 coordinate system ($+x$ forward, $+y$ left) across both Gazebo worlds so `odom` matches track geometry directly in RViz2 and PlotJuggler:

- **Start Pose (Task 1 & Task 2):** `(x = 0.0, y = 0.0, yaw = 0.0)`
    
- **Right Lane (and Task 1 Single Lane):** Centerline at `y = 0.0 m` (black electrical tape borders at `y = -0.20 m` and `y = +0.20 m`, running `x = -0.5 m` to `10.5 m`)
    
- **Left Lane (Task 2 only):** Centerline at `y = +0.40 m` (shared center tape at `y = +0.20 m`, outer left tape at `y = +0.60 m`)
    
- **Task 2 Obstacles:** Box/bag models centered at `(x = 4.0 m, y = 0.0 m)` in the right lane and `(x = 8.0 m, y = +0.40 m)` in the left lane
    
- **Finish Line:** `x = 10.0 m`

## 3. `ros_gz_bridge` & TF Ownership Contract

Only bridge the exact topics below. **Never bridge Gazebo's `/tf` topic**—let `ekf_node` be the sole broadcaster of `odom -> base_footprint`.

|**Gazebo Fortress Topic**|**ROS 2 Topic**|**Message Mapping (gz ↔ ros2)**|**Direction**|**QoS**|
|---|---|---|---|---|
|`/clock`|`/clock`|`gz.msgs.Clock` $\rightarrow$ `rosgraph_msgs/msg/Clock`|`GZ -> ROS`|Best Effort|
|`/cmd_vel`|`/cmd_vel`|`geometry_msgs/msg/Twist` $\rightarrow$ `gz.msgs.Twist`|`ROS -> GZ`|Reliable|
|`/wheel/odom`|`/wheel/odom`|`gz.msgs.Odometry` $\rightarrow$ `nav_msgs/msg/Odometry`|`GZ -> ROS`|Reliable|
|`/imu/data`|`/imu/data`|`gz.msgs.IMU` $\rightarrow$ `sensor_msgs/msg/Imu`|`GZ -> ROS`|`SensorDataQoS`|
|`/camera/camera_info`|`/camera/camera_info`|`gz.msgs.CameraInfo` $\rightarrow$ `sensor_msgs/msg/CameraInfo`|`GZ -> ROS`|`SensorDataQoS`|
|`/camera/image_raw`|`/camera/image_raw`|Bridged via `ros_gz_image` (`sensor_msgs/Image`)|`GZ -> ROS`|`SensorDataQoS`|
|`/camera/depth/image_raw`|`/camera/depth/image_raw`|Bridged via `ros_gz_image` (`sensor_msgs/Image`, `32FC1`)|`GZ -> ROS`|`SensorDataQoS`|
|`/ground_truth/odom`|`/ground_truth/odom`|`gz.msgs.Odometry` $\rightarrow$ `nav_msgs/msg/Odometry`|`GZ -> ROS`|Best Effort (Eval only)|

> [!tip] Sim-to-Real Discipline
> 
> Add an `OdometryPublisher` plugin on `/ground_truth/odom` strictly for **benchmarking and PlotJuggler error plots** (comparing EKF drift and wheel-to-tape clearance). No autonomy node is allowed to subscribe to it.
> 
>   

## 4. Frozen `optimus_interfaces` Contract

See [[interfaces]].

## 5. Algorithm-Swapping & Safety Mechanics

- **Single Launch Entry Point (`optimus_bringup`):** Drive every experiment via launch arguments that load modular YAML presets:
    
    - `task:=1|2` (loads world + planner FSM mode)
        
    - `estimator:=ekf_rl|wheel_only|custom_ekf`
        
    - `lane_algo:=threshold_centroid|ipm_sliding_window`
        
    - `obstacle_algo:=depth_roi|virtual_scan`
        
    - `planner_algo:=step_offset|cubic_spline|quintic_spline`
        
    - `controller:=pid|stanley|pure_pursuit`
        
- **C++ Control Loop Guardrails (`optimus_control`):**
    
    - Run at a `50 Hz` timer (configurable from `yaml`) (`use_sim_time: true`).
        
    - Enforce a **command watchdog** (if `/planning/trajectory` or `/odometry/filtered` is stale for $> 0.25\text{ s}$, publish zero `/cmd_vel`).
        
    - Enforce **velocity and acceleration saturation** ($v_{\max}, \omega_{\max}, a_{\max}, \alpha_{\max}$) after the active tracker so aggressive PID/Pure Pursuit gains cannot cause wheel slip or sudden tape crossings.
        
- **Depth & Realistic Noise Guardrails:**
    
    - Inject non-zero Gaussian noise into the Gazebo IMU and depth camera sensors from Day 1 so your EKF covariance matrices and depth filters are validated under realistic conditions rather than ideal simulation outputs.

- **Three ROS 2 & Real-Time Guardrails for future MPC-ready implementation**

Even with the clean message contract, keep three runtime details in mind so MPC drops smoothly into your Humble setup and survives Milestone 2 hardware deployment:

1. **Decouple Solve Rate from Control Rate:** Your `optimus_control` wrapper should read its control frequency from YAML (`50 Hz` for PID/Stanley/Pure Pursuit; `15–25 Hz` for nonlinear MPC). Because your watchdog is `0.25 s`, a `20 Hz` (`50 ms`) MPC node plugs right in without triggering timeouts. A warning should be issued if control rate is too slow for PID/Pure Pursuit or too fast for MPC. Furthermore, we should devise a clean way to allow for automatically changing control frequency. Maybe we could define a control frequency for each controller in the `yaml` file.
    
2. **Never Solve Inside a Subscription Callback:** Cache the latest `/odometry/filtered` and `/planning/trajectory` messages inside lightweight callbacks, and run the optimizer exclusively inside a dedicated wall/sim timer (warm-started by shifting the previous control sequence by one step). This prevents callback queue buildup in `ros_gz`.
    
3. **Solver Choice & Milestone 2 Hardware Risk:**
    
    - If you want **50–100 Hz** on both Gazebo and a Raspberry Pi / Jetson Nano, use a **Linear Time-Varying (LTV) MPC** in C++ (`OSQP` / `qpOASES`) or generated C code from **acados** inside `optimus_control`—a 3-state kinematic diff-drive problem solves in $< 1\text{ ms}$.
        
    - If you want to prototype fast in **Python with CasADi (IPOPT)** during Milestone 1, your node-level swap pattern still protects you: launch a standalone `mpc_controller_node` (Python) on the exact same `/planning/trajectory` $\rightarrow$ `/cmd_vel` topics, then swap back to C++ if IPOPT latency spikes on embedded hardware.
        

> [!tip] Competition Edge For Task 1 and Task 2, **Corridor-Constrained LTV-MPC** is a genuine advantage for the top-5 completion time bonuses: you can encode the exact $0.40\text{ m}$ lane width minus your $0.12\text{ m}$ half-robot width (leaving $\pm 0.08\text{ m}$ lateral slack) as soft constraints so the solver pushes speed right up to the tape margin without taking 3-touch penalties.

## Recommended Build Sequence

1. **Freeze & build `optimus_interfaces`** first (takes ~15 minutes; unblocks the entire 7–8 person team to branch immediately).
    
2. **Stand up the MVP `optimus_description` + `optimus_simulation`** (box-and-cylinder URDF, flat taped Task 1/2 worlds, `ros_gz_bridge`, teleop check).
    
3. **Wire `optimus_estimation`** (`robot_localization` EKF fusing `/wheel/odom` + `/imu/data`, verified against `/ground_truth/odom` in PlotJuggler).
    
4. **Parallelize** `optimus_perception`, `optimus_planning`, and `optimus_control` against the frozen interfaces and recorded `rosbag2` files.
