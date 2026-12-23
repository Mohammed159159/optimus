# `optimus_operator`

Runs on an **operator PC** to watch and control the robot: the arcade HUD (`hw_hud_node` from [`optimus_eval`](../optimus_eval/README.md)) and RViz with the robot model. The robot itself runs [`hw_bringup.launch.py`](../optimus_bringup/README.md#2-hardware-launch-launchhw_bringuplaunchpy), which starts no GUI.

This package depends only on what the operator PC needs (`optimus_eval`, `optimus_interfaces`, `optimus_description` and `rviz2`), so it also builds on **ROS 2 Humble**.

## Setup

```bash
./scripts/setup_operator_env.sh --domain-id <robot's ROS_DOMAIN_ID>
```

or build it by hand:

```bash
colcon build --symlink-install --packages-up-to optimus_operator --cmake-args -DBUILD_TESTING=OFF
```

See [`scripts/README.md`](../../scripts/README.md#setup_operator_envsh).

## Launch (`launch/operator.launch.py`)

```bash
ros2 launch optimus_operator operator.launch.py
ros2 launch optimus_operator operator.launch.py rviz:=false            # HUD only
ros2 launch optimus_operator operator.launch.py rviz_config:=perception_debug
```

| Argument | Default | Description |
|---|---|---|
| `hud` | `true` | Open the arcade HUD (`hw_hud_node`) |
| `rviz` | `true` | Open RViz with the robot model |
| `rviz_config` | `e2e_debug` | Path, or file name in [`optimus_eval/rviz`](../optimus_eval/rviz/README.md) |
| `joint_state_topic` | `/wheel_states` | ESP32 `JointState` topic, for the HUD's ESP32 link check |

The HUD reads the task (`/mission/status`) and speed profile (`/optimus/profile`) from the robot, and its SAFE / FAST / TURBO buttons ask the robot's `supervisor_node` to switch, so no profile files are needed here. It stops with an error when there is no display.

## Network

- **Same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`** as the robot, on the same network. If the HUD shows nothing, check these first.
- **Robot model:** RViz reads the URDF from the robot's `/robot_description` (latched, so RViz can start after the robot) and loads the STL meshes from the local `optimus_description`, which is why that package is built here.
- **Humble with a Jazzy robot:** ROS 2 does not officially support mixing distributions. Topics (HUD data, `/tf`, `/robot_description`) usually work; the HUD buttons call services (`/mission/*`, `/optimus/reset_run`), which are less reliable across distributions, so test them before a run. If they fail, run this package in a Jazzy container with host networking.
