# Operator Workflow, Supervisor, and RViz2 Tooling

This document specifies the runtime operator workflow for launching, visualizing, resetting, and switching speed profiles or competition tasks across both Gazebo Harmonic simulation and physical hardware.

---

## 1. Goals & Scope

- **Single source of truth for resets (`/optimus/reset_run`):** Replace split reset logic between the PyQt5 HUD and CLI scripts with one ordered ROS 2 service (`supervisor_node` in `optimus_bringup`).
- **Out-of-the-box simulation motion:** Manage `/safety/estop_active` automatically in simulation so `twist_mux` unlocks on `/mission/start` without manual topic publishing, while leaving hardware safety nodes authoritative on physical hardware.
- **Unified operator controls in both HUD and CLI:** Provide `START`, `STOP`, `RESET`, live speed profile switching (`safe` | `fast` | `turbo`), and on-demand RViz2 layout launching from both `sim_hud_node` and `scripts/run.sh`. Task selection (`task:=1|2`) is set at bringup launch time.
- **Two-terminal launch model:** Keep `ros2 launch` stdout/stderr readable in Terminal 1 and the interactive console (`scripts/run.sh`) clean in Terminal 2.

---

## 2. Shared Reset & E-Stop Supervisor (`supervisor_node`)

`supervisor_node` lives in `optimus_bringup` and is launched by `sim_bringup.launch.py` (`sim_mode:=true`) and future hardware bringup (`sim_mode:=false`).

### Parameters
| Parameter | Default | Semantics |
|---|---|---|
| `sim_mode` | `true` | Enables Gazebo pose teleport on reset and simulation E-stop management |
| `manage_estop` | `true` | Publishes `/safety/estop_active` when `sim_mode` is `true` (disabled in dev modes where `mock_controller_node` owns it) |
| `task` | `1` | Active competition task (`1` or `2`), used to address `/world/task<task>_world/set_pose` |
| `robot_name` | `'optimus'` | Gazebo entity name for reset teleport |
| `spawn_x`, `spawn_y`, `spawn_z`, `spawn_yaw` | `0.0, 0.0, 0.01, 0.0` | Reset target pose |
| `estop_rate_hz` | `10.0` | `/safety/estop_active` heartbeat rate in simulation |

### Ordered Reset (`/optimus/reset_run`, `std_srvs/srv/Trigger`)
`supervisor_node` runs under a `MultiThreadedExecutor` with a `MutuallyExclusiveCallbackGroup` for `/optimus/reset_run` and a `ReentrantCallbackGroup` for outgoing service clients (using `threading.Event` callbacks rather than `spin_until_future_complete`), executing strictly in order:

1. `/mission/stop` (`std_srvs/srv/Trigger`)
2. *(if `sim_mode` is `true`)* Gazebo `set_pose` on `/world/task<task>_world/set_pose`
3. `/set_pose` (`robot_localization/srv/SetPose`) to zero the EKF at `(spawn_x, spawn_y, spawn_yaw)` + `0.15 s` settle for `/odometry/filtered`
4. `/world_model/reset` (`std_srvs/srv/Trigger`) to snapshot `T_run_origin`, clear buffers, and purge stale RViz markers
5. `/eval/reset` (`std_srvs/srv/Trigger`)
6. `/mission/reset` (`std_srvs/srv/Trigger`)

### Simulation E-Stop (`/safety/estop_active`)
When `sim_mode` and `manage_estop` are both `true`, `supervisor_node` subscribes to `/mission/status` (`TRANSIENT_LOCAL`) and publishes `std_msgs/msg/Bool` at `estop_rate_hz`:
- `true` (locked) when `state` is `STATE_STOPPED` or `STATE_ERROR`
- `false` (unlocked) on boot, `STATE_READY`, active driving states, and after `/optimus/reset_run`

When `sim_mode` is `false`, `supervisor_node` does not publish `/safety/estop_active`, leaving physical E-stop hardware/firmware authoritative.

---

## 3. Bringup Arguments & Live Speed Profiles

- **`sim_bringup.launch.py` arguments:**
  - `profile:=safe|fast|turbo` (default `safe`): passes `config/profiles/<profile>.yaml` into `planning.launch.py` and `control.launch.py` (`profile_params_file`).
  - `rviz:=true|false` (default `false`): optionally launches `rviz2` with `use_sim_time`.
  - `rviz_config:=<path|filename>` (default `optimus_eval/rviz/e2e_debug.rviz`): overrides the RViz2 layout when `rviz:=true`.
- **Live profile switching:** Both `behavior_planner_node` (`target_speed`) and `motion_controller_node` (`v_max`, `omega_max`, `a_max`, `alpha_max`) register dynamic parameter callbacks. Profile YAMLs use leading-slash node FQNs (`/behavior_planner_node`, `/motion_controller_node`) so the same files work at launch time and live. Live switches go through `supervisor_node` (`ros2 param set /supervisor_node profile fast`), which loads the YAML and sends it to both nodes with `SetParameters`, without restarting Gazebo.

---

## 4. Operator Console (`scripts/run.sh`) & PyQt5 HUD (`sim_hud_node` / `hw_hud_node`)

Both the HUD (one window, started by `sim_bringup` or `hw_bringup`) and `scripts/run.sh` expose the same core operator actions:

| Action | HUD | CLI (`scripts/run.sh`) | Behavior |
|---|---|---|---|
| **Start** | `START` button | `[s]` | Calls `/mission/start` |
| **Stop** | `STOP` button | `[x]` | Calls `/mission/stop` (engages `/safety/estop_active`) |
| **Reset** | `RESET` button | `[r]` | Calls `/optimus/reset_run` (standalone fallback if `supervisor_node` is absent) |
| **Switch Profile** | `SAFE` / `FAST` / `TURBO` | `[p]` | Applies `safe` / `fast` / `turbo` live: the HUD and `run.sh` both set `supervisor_node`'s `profile` parameter, which applies the preset on the robot and publishes it on `/optimus/profile` |
| **Open RViz2** | Layout selector + `RVIZ` | `[v]` | Opens any `optimus_eval/rviz/*.rviz` layout with auto-detected `use_sim_time` |
| **Exit Console** | — | `[q]` / `Ctrl-C` | Exits `run.sh` cleanly while leaving Terminal 1 bringup & Gazebo running |

`scripts/run.sh` auto-detects simulation vs. hardware mode (`supervisor_node` `sim_mode`, then processes / `/clock`) and active `task_mode` from `/mission/status`. Runtime task switching (`1` ↔ `2`) from the HUD / `run.sh` is tracked as a future TODO in [`docs/progress/README.md`](../../progress/README.md).

---

## 5. Standalone RViz2 Helper (`scripts/rviz.sh`)

`scripts/rviz.sh` lists or opens any `.rviz` layout in `src/optimus_eval/rviz/` (e.g. `./scripts/rviz.sh e2e_debug` or interactive picker with no arguments), detects whether simulation `/clock` or Gazebo is active, and launches `rviz2` with a sanitized unique node name and matching `use_sim_time`.
