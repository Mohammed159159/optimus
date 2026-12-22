# `optimus_estimation`

State estimation package for the **Optimus** ROS 2 Jazzy AMR stack, following [`docs/design/v2/architecture.md`](../../docs/design/v2/architecture.md) and [`docs/design/v2/simulation_and_workspace.md`](../../docs/design/v2/simulation_and_workspace.md#5-locked-robot_localization-ekf-configuration-optimus_estimation).

---

## 1. Architecture & Contracts

`optimus_estimation` is the **sole dynamic owner** of the `odom -> base_footprint` TF transform and the `/odometry/filtered` topic (`nav_msgs/msg/Odometry`, `Reliable`, `50 Hz`).

| Backend (`estimator:=`) | Nodes Launched | Description |
|---|---|---|
| **`ekf_rl`** *(default)* | `sensor_covariance_node` + `ekf_filter_node` (`robot_localization::ekf_node`) | Fuses conditioned wheel velocities (`vx`, `vy=0`) and IMU gyro yaw rate (`vyaw`) in `two_d_mode: true` |
| **`wheel_only`** | `wheel_odom_estimator_node` | Pure-C++17 RK2 midpoint wheel-odometry dead reckoning for A/B benchmarking against `ekf_rl` |

On the robot, `joint_state_odom_node` (ESP32 `JointState` to `/wheel/odom`) and `imu_frame_node` (D435i IMU to `/imu/data`, rotated into `base_footprint` with gyro bias removed) supply the two topics Gazebo publishes in simulation. [`hw_bringup.launch.py`](../optimus_bringup/README.md) starts them.
| **`custom_ekf`** | *Not implemented (fails fast)* | Explicitly deferred; see [Section 4](#4-custom_ekf-status-not-implemented) |

### Topic & Service Contract

- **Inputs:** `/wheel/odom` (`nav_msgs/msg/Odometry`, `Reliable`), `/imu/data` (`sensor_msgs/msg/Imu`, `SensorDataQoS`)
- **Conditioned Internal Topics (`ekf_rl`):** `/estimation/wheel/odom`, `/estimation/imu/data`
- **Outputs:** `/odometry/filtered` (`nav_msgs/msg/Odometry`, `Reliable`, `odom -> base_footprint`), `/tf` (`odom -> base_footprint`)
- **Reset Service:** `/set_pose` (`robot_localization/srv/SetPose`) — supported cleanly by both `ekf_rl` and `wheel_only` because neither backend fuses raw encoder pose `(x, y, yaw)`.

---

## 2. Caveat: Sensor Covariance Conditioning (`sensor_covariance_node`)

> **Why this node exists:** Gazebo Harmonic's `DiffDrive` plugin emits all-zero `pose.covariance` and `twist.covariance` matrices on `/wheel/odom`, and its `Imu` plugin emits all-zero `orientation_covariance` (and `0.0` covariance entries if unconfigured). `robot_localization`'s `ekf_node` treats zero variance as near-infinite confidence (replacing `0.0` internally with `1e-6`), causing filter divergence and overconfidence ([`simulation_and_workspace.md` §5](../../docs/design/v2/simulation_and_workspace.md#5-locked-robot_localization-ekf-configuration-optimus_estimation)).

`sensor_covariance_node` (configured via [`config/covariance_conditioner.yaml`](config/covariance_conditioner.yaml)) sits cleanly upstream of `ekf_filter_node` and relays `/wheel/odom -> /estimation/wheel/odom` and `/imu/data -> /estimation/imu/data` with **zero change** to timestamps, frame IDs, or measurement values:

- **`fill_zeros_only: true` (default):** Only diagonal entries that are `<= 0.0` or non-finite (`NaN`/`Inf`) are populated with realistic defaults (`odom_pose_var`, `odom_twist_var`, `imu_orientation_var`, `imu_angular_velocity_var`, `imu_linear_acceleration_var`), and non-finite off-diagonal entries are sanitized to `0.0`.
- **Milestone 2 Hardware Compatibility:** Because `fill_zeros_only` is `true` by default, calibrated real-world drivers that already publish positive diagonal covariances pass through untouched.
- **REP-145 Sentinel Preservation:** `preserve_imu_unknown_sentinel: true` preserves `orientation_covariance[0] == -1.0` ("orientation not provided") on 6-DOF IMUs.
- **Override Mode:** Set `fill_zeros_only: false` in `config/covariance_conditioner.yaml` if you need to force-override a miscalibrated hardware driver's covariances without editing driver code.

---

## 3. `wheel_only` Benchmarking Backend

`wheel_odom_estimator_node` implements a pure-C++17 RK2 midpoint SE(2) integrator ([`include/optimus_estimation/wheel_odometry_integrator.hpp`](include/optimus_estimation/wheel_odometry_integrator.hpp)) consuming `/wheel/odom` `(vx, vyaw)` only (no IMU fusion). It exposes the exact same `/odometry/filtered`, `odom -> base_footprint` TF, and `/set_pose` contract as `ekf_rl` so teammates can quantify IMU fusion gains directly against `/ground_truth/odom`:

```bash
./scripts/run_l3_estimation.sh --task 2 --estimator ekf_rl --verify --headless
./scripts/run_l3_estimation.sh --task 2 --estimator wheel_only --verify --headless
```

---

## 4. `custom_ekf` Status (Not Implemented)

`estimator:=custom_ekf` is **intentionally not implemented**. The team standardized on `robot_localization` (`ekf_rl`) paired with `sensor_covariance_node` as the sole production EKF backend, with `wheel_only` retained for benchmarking.

- Passing `estimator:=custom_ekf` to `estimation.launch.py` fails fast with an explicit `RuntimeError` directing callers to `ekf_rl` or `wheel_only`.
- If a custom C++ EKF/UKF is ever desired in the future, it can be dropped in behind the exact same `/odometry/filtered`, `odom -> base_footprint` TF, and `/set_pose` contract without modifying downstream perception, planning, or control packages.

---

## 5. Verification & L3 Benchmark Results

### L1 / L2 Build & Unit Tests (`test_estimation_core`)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_estimation optimus_simulation optimus_bringup --symlink-install
source install/setup.bash
colcon test --packages-select optimus_estimation --ctest-args -E xmllint
colcon test-result --test-result-base build/optimus_estimation --verbose
```

### L3 Gazebo Headless Benchmarks (`scripts/run_l3_estimation.sh`)

Verified on `dev_mode:=estimation_only` (Task 1 straight 10.5 m & Task 2 double S-curve 10.5 m, including `/set_pose` reset check at run end):

| Task | Estimator | Samples | `rmse_xy` [m] | `max_xy` [m] | `rmse_yaw` [rad] | `max_yaw` [rad] | TF / Cov / `/set_pose` | Verdict |
|---|---|---|---|---|---|---|---|---|
| Task 1 | `ekf_rl` | 1075 | `0.0060` | `0.0078` | `0.0005` | `0.0011` | `True / True / True` | **PASS** |
| Task 2 | `ekf_rl` | 1086 | `0.0046` | `0.0113` | `0.0017` | `0.0041` | `True / True / True` | **PASS** |
| Task 2 | `wheel_only` | 1086 | `0.0799` | `0.1406` | `0.0196` | `0.0354` | `True / True / True` | **PASS** |

Fusing IMU gyro `vyaw` via `ekf_rl` reduces Task 2 XY RMSE by **~17×** (`0.0799 m -> 0.0046 m`) and yaw RMSE by **~11.5×** (`0.0196 rad -> 0.0017 rad`) compared to `wheel_only`.

### Cross-Subsystem Integration (`planning_only` with `odom_source:=ekf`)

```bash
./scripts/run_l3_planning.sh --task 2 --verify --headless odom_source:=ekf
# L3 VERDICT: PASS task=2 trace=[READY, FOLLOW_RIGHT, SWITCH_LEFT, FOLLOW_LEFT, SWITCH_RIGHT, FOLLOW_RIGHT, FINISH]
# SCORECARD: outer_tape_touches=0 | collisions=0 | min_tape_clr=0.047m | min_obs_clr=0.184m
```
