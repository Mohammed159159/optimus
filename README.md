# Optimus

ROS 2 Jazzy & Gazebo Harmonic autonomous mobile robot stack for **MCT443s — Design of Autonomous Systems** (Task 1: 10 m single-lane keeping; Task 2: 10 m two-lane obstacle avoidance).

![Optimus Gazebo Simulation](docs/sim.png)

---

## Where to Start

- **[`docs/system.md`](docs/system.md)** — High-level end-to-end overview of the runtime pipeline, ROS 2 vs. core-logic decoupling, Gazebo simulation, `dev_mode` mock system, GitHub PR workflow, and `optimus_eval` benchmarking.
- **[`docs/progress/README.md`](docs/progress/README.md)** — What is already built in Milestone 1 and what each sub-team implements next.
- **[`docs/design/v2/README.md`](docs/design/v2/README.md)** — Authoritative architecture, frozen `optimus_interfaces` (`v0.2.0`), mission FSM, and simulation specs (`v1` archived under `docs/design/v1/`).
- **[`docs/design/v2/parallel_workflow.md`](docs/design/v2/parallel_workflow.md)** — How **Control**, **Planning**, and **Perception** develop in parallel (`dev_mode`), run [L1/L3 tests](#test-levels), and add debug/visualization tools in `optimus_eval`.
- **[`docs/agentic_toolkit.md`](docs/agentic_toolkit.md)** — Recommended AI-agent skills and MCP servers for ROS 2, Gazebo, rosbag analysis, and workflow discipline.

---

## Prerequisites

- **Ubuntu 24.04** (native install or a compatible VM)
- **ROS 2 Jazzy Desktop** with **Gazebo Harmonic** integration *(default simulation backend)*
- **Optional MuJoCo backend:** `mujoco>=3.2,<4.0` (user-site Python 3.12) and OpenGL/EGL libraries (`libegl1`, `libgl1`, `libglfw3`, with optional `libosmesa6` fallback) — installed via `./scripts/setup_jazzy_env.sh --mujoco` or `./scripts/setup_mujoco_env.sh`
- **Git**
- **Python 3**, `pip`, and `venv` support
- `sudo` access for installing apt and ROS dependencies

Install Git and the ROS 2 development tools if they are not already available:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-venv python3-colcon-common-extensions python3-rosdep
sudo rosdep init  # Skip this command if rosdep has already been initialized
rosdep update
```

Make sure ROS 2 Jazzy is sourced before setup or builds:

```bash
source /opt/ros/jazzy/setup.bash
```

---

## Quick Start (ROS 2 Jazzy)

1. **Clone the repository**:
   ```bash
   git clone https://github.com/Mohammed159159/optimus.git optimus
   cd optimus
   ```
2. **Install dependencies** (once per machine):
   - **Default (ROS 2 Jazzy + Gazebo Harmonic):**
     ```bash
     ./scripts/setup_jazzy_env.sh
     ```
   - **Optional MuJoCo backend (`sim_backend:=mujoco`):** pass `--mujoco` during initial setup, or run `./scripts/setup_mujoco_env.sh` standalone at any time on an already-configured machine. This installs required OpenGL libraries (`libegl1`, `libgl1`, `libglfw3`), installs `mujoco>=3.2,<4.0` into user-site Python 3.12 so `ros2 launch` resolves it natively, and verifies headless offscreen rendering (`MUJOCO_GL=egl`, with `osmesa` fallback):
     ```bash
     # Initial setup including MuJoCo:
     ./scripts/setup_jazzy_env.sh --mujoco

     # Or add MuJoCo later on an existing ROS 2 Jazzy machine:
     ./scripts/setup_mujoco_env.sh
     ```
3. **Build and run unit tests ([L1/L2](#test-levels)):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   colcon test --ctest-args -E xmllint && colcon test-result --verbose
   ```
4. **Launch simulation** (`sim_backend:=gazebo` is the default; pass `sim_backend:=mujoco` to run any launch or L3 verifier on MuJoCo):
   ```bash
   # Gazebo Harmonic (default) — full stack or isolated dev_mode
   ros2 launch optimus_bringup sim_bringup.launch.py task:=2 dev_mode:=disabled
   # Isolated modes: control_only | planning_only | estimation_only | perception_sim | perception_bag

   # MuJoCo backend (requires --mujoco / setup_mujoco_env.sh)
   ros2 launch optimus_bringup sim_bringup.launch.py task:=2 sim_backend:=mujoco
   ```
   Planning L3 is a single command (headed, auto-start, no manual estop/teleop):
   ```bash
   ./scripts/run_l3_planning.sh --task 2                                        # watch it run in Gazebo
   ./scripts/run_l3_planning.sh --task 2 --verify                               # wait for PASS/FAIL, exit 0/1
   ./scripts/run_l3_planning.sh --task 2 --verify --headless                    # CI (Gazebo default)
   ./scripts/run_l3_planning.sh --task 2 --verify --headless sim_backend:=mujoco # CI (MuJoCo)
   ```
   Ctrl-C stops it cleanly; the same command re-runs it.

   Control L3 is also a single command (see [`src/optimus_control/README.md`](src/optimus_control/README.md) for controller selection and live `ros2 param set` tuning; append `sim_backend:=mujoco` to run on MuJoCo):
   ```bash
   ./scripts/run_l3_control.sh --task 2 --controller pure_pursuit  # or --controller pid
   ```
5. **Control a run interactively** (`[s]` Start, `[x]` Stop, `[r]` Reset/Next Run, `[p]` Params, `[q]` Quit):
   ```bash
   ./scripts/run.sh
   ```

---

## Test Levels

The `L1`/`L3` labels are verification levels, not package names or test frameworks:

- **L1 — algorithm unit tests:** Fast `pytest` or GTest checks of each pure C++/Python algorithm core, using synthetic inputs and **no ROS 2 runtime or Gazebo**. Run these with `colcon test`.
- **L3 — isolated Gazebo closed-loop tests:** One real subsystem at a time connected to Gazebo through a mock for the missing upstream/downstream subsystem. The `dev_mode` launch modes `control_only`, `planning_only`, `estimation_only`, `perception_sim`, and `perception_bag` provide these tests; they validate behavior in a simulated, closed loop rather than just an algorithm core.

For completeness, **L0** is static review, **L2** is build/launch smoke testing, and the full real-stack simulation is also exercised at **L3** with `dev_mode:=disabled`. Physical commissioning levels **L4–L6** are described in [`hardware_and_deferred.md`](docs/design/v2/hardware_and_deferred.md).

See the full verification ladder in [`simulation_and_workspace.md`](docs/design/v2/simulation_and_workspace.md#8-milestone-1-verification-strategy-l0l3).

---

## Repository at a Glance

- **`src/`** — 9 `colcon` packages (each with its own `README.md`):
  - [`optimus_interfaces`](src/optimus_interfaces/README.md) (`v0.2.0` frozen `.msg` contracts)
  - [`optimus_description`](src/optimus_description/README.md) (parameterized URDF/Xacro & MJCF robot models)
  - [`optimus_simulation`](src/optimus_simulation/README.md) (Task 1/2 Gazebo Harmonic & MuJoCo worlds, `ros_gz` bridges, `mujoco_sim_node`, `twist_mux`, dev mocks)
  - [`optimus_eval`](src/optimus_eval/README.md) (shared `evaluator.py`, PyQt5 `sim_hud_node` / M2 `hw_hud_node`, `benchmarks/`, `rviz/`, `plotjuggler/`)
  - [`optimus_estimation`](src/optimus_estimation/README.md) (`robot_localization` EKF + `sensor_covariance_node` & `wheel_only` benchmark)
  - [`optimus_perception`](src/optimus_perception/README.md) (lane/obstacle detection + `world_model_node`)
  - [`optimus_planning`](src/optimus_planning/README.md) (9-state `MissionFSM` + trajectory generators)
  - [`optimus_control`](src/optimus_control/README.md) (C++17 `motion_controller_node`, `TrackerBase`, `PIDTracker`, `PurePursuitTracker`, `VelocitySmoother`)
  - [`optimus_bringup`](src/optimus_bringup/README.md) (`sim_bringup.launch.py`, `supervisor_node`, & `safe`/`fast`/`turbo` presets)
  - [`optimus_operator`](src/optimus_operator/README.md) (`operator.launch.py`: arcade HUD and RViz on an operator PC; builds on Humble or Jazzy)
- **[`scripts/`](scripts/README.md)** — Host setup (`setup_jazzy_env.sh`, `setup_mujoco_env.sh`), Jetson dependencies (`setup_jetson_env.sh`), mission console (`run.sh`), RViz2 launcher (`rviz.sh`), L3 verifiers (`run_l3_*.sh`), and MCAP bag tools (`record_bag.sh`, `replay_bag.sh`).
- **`docs/`** — [`system.md`](docs/system.md), course specification PDF, [`progress/README.md`](docs/progress/README.md), [`agentic_toolkit.md`](docs/agentic_toolkit.md), and [`design/v2/`](docs/design/v2/README.md).

---

## Contributing

1. **Branch from `main`:** Implement every new feature or fix on a dedicated branch (e.g., `feat/<subsystem>-<name>` or `fix/<issue>`); do not push directly to `main`.
2. **Verify locally before opening a PR:** Build cleanly with `colcon build --symlink-install` and run unit tests (`colcon test --ctest-args -E xmllint && colcon test-result --verbose`) plus the relevant L3 simulation check (`dev_mode` or full stack).
3. **Open a Pull Request** targeting `main` and include:
   - **Summary:** Concise overview of what was completed and any config/parameter changes.
   - **Test cases & results:** L1/L2 `colcon test` output and L3 simulation scenarios verified.
   - **Benchmarks:** Relevant metrics (e.g., `optimus_eval` run summary, lap time, tracking error, tape-touch count).
   - **Visuals:** Screenshots or short clips of Gazebo, RViz2, PlotJuggler, or the `optimus_eval` HUD when behavior or perception/control performance changes.

> **Note (PDF §9.2):** Keep the GitHub repository **private** during development until the Week 15 submission deadline.
