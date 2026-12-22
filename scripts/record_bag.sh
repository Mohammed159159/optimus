#!/usr/bin/env bash
# Copyright 2026 Optimus Team
#
# Record an MCAP rosbag2 for offline Perception / World Model tuning & benchmarking.
# Explicitly includes /tf_static and excludes /clock (replay adds --clock).

set -euo pipefail

TASK="${1:-2}"
STAMP="$(date +%Y%m%d_%H%M%S)"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_DIR="${2:-${REPO_ROOT}/bags/optimus_task${TASK}_${STAMP}}"

if [[ -e "${OUT_DIR}" ]]; then
  echo "[record_bag] Output path already exists: ${OUT_DIR}" >&2
  exit 1
fi

mkdir -p "$(dirname "${OUT_DIR}")"

echo "[record_bag] Recording MCAP bag to: ${OUT_DIR}"
echo "[record_bag] Drive Optimus via /cmd_vel_teleop and press Ctrl+C to finish."

exec ros2 bag record \
  -s mcap \
  -o "${OUT_DIR}" \
  --topics \
  /camera/image_raw \
  /camera/depth/image_raw \
  /camera/camera_info \
  /odometry/filtered \
  /imu/data \
  /tf \
  /tf_static \
  /ground_truth/odom \
  /mission/status \
  /eval/elapsed_time \
  /eval/tape_touches \
  /eval/obstacle_collisions \
  /eval/finished
