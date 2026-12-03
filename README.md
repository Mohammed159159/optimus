# Optimus

ROS 2 Humble autonomous mobile robot stack for **MCT443s — Design of Autonomous Systems**.

## Design & Architecture

All architecture, interface contracts, mission FSM, simulation setup, and implementation notes live in [`docs/design/v2/README.md`](docs/design/v2/README.md) (authoritative specification; `v1` is archived in `docs/design/v1/`).

## Repository Layout

- `src/` — ROS 2 `colcon` packages (currently `optimus_interfaces`)
- `scripts/` — Environment setup (`setup_humble_env.sh`)
- `docs/` — Course brief and system design specifications (`docs/design/v2/`)

## Quick Start (ROS 2 Humble)

Install system dependencies and `rosdep` packages:

```bash
./scripts/setup_humble_env.sh
```

Build the workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```
