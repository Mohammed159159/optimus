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
  ros-humble-ros-gz \
  ros-humble-robot-localization \
  ros-humble-depthimage-to-laserscan \
  ros-humble-twist-mux \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-xacro \
  ros-humble-cv-bridge \
  ros-humble-plotjuggler-ros \
  python3-pytest
rosdep update
rosdep install --from-paths src --ignore-src -r -y

if [[ "${INSTALL_MUJOCO}" == "true" ]]; then
  "${SCRIPT_DIR}/setup_mujoco_env.sh"
fi
