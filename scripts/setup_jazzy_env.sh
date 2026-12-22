#!/usr/bin/env bash
set -euo pipefail

INSTALL_MUJOCO=false
for arg in "$@"; do
  case "${arg}" in
    --mujoco)
      INSTALL_MUJOCO=true
      ;;
    -h|--help)
      echo "Usage: $0 [--mujoco]"
      echo "  --mujoco   Also install optional MuJoCo Python/OpenGL dependencies"
      exit 0
      ;;
    *)
      echo "Unknown argument: ${arg}" >&2
      exit 2
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-robot-localization \
  ros-jazzy-depthimage-to-laserscan \
  ros-jazzy-twist-mux \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-rosbag2-storage-mcap \
  ros-jazzy-xacro \
  ros-jazzy-cv-bridge \
  ros-jazzy-plotjuggler-ros \
  python3-pytest
rosdep update
rosdep install --from-paths src --ignore-src -r -y

if [[ "${INSTALL_MUJOCO}" == "true" ]]; then
  "${SCRIPT_DIR}/setup_mujoco_env.sh"
fi
